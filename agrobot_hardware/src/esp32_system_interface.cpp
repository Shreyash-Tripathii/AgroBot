// Copyright 2026 Agrobot

#include "agrobot_hardware/esp32_system_interface.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <exception>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace agrobot_hardware
{

namespace
{

// Wire order of the ESP32 packet: FL, FR, RL, RR.
constexpr std::array<const char *, kNumWheels> kWheelJointNames = {
  "front_left_wheel_joint", "front_right_wheel_joint",
  "rear_left_wheel_joint", "rear_right_wheel_joint"};

constexpr std::size_t kMaxRxBuffer = kPacketSize * 16;
constexpr int kMaxDrainIterations = 64;
constexpr float kGainEpsilon = 1e-6f;

// Parses a gain from a URDF/xacro string. Rejects empty, non-numeric, non-finite
// and negative values.
bool parse_gain(const std::string & text, float & out)
{
  if (text.empty()) {
    return false;
  }
  try {
    const float v = std::stof(text);
    if (!std::isfinite(v) || v < 0.0f) {
      return false;
    }
    out = v;
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

// Parses any finite double (negative allowed) from a URDF/xacro string.
bool parse_double(const std::string & text, double & out)
{
  if (text.empty()) {
    return false;
  }
  try {
    const double v = std::stod(text);
    if (!std::isfinite(v)) {
      return false;
    }
    out = v;
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

// NaN (no controller command yet) keeps the previous valid value; negatives clamp to 0.
float sanitize_gain(double raw, float fallback)
{
  const auto v = static_cast<float>(raw);
  return std::isfinite(v) ? std::max(v, 0.0f) : fallback;
}

bool gains_differ(const Gains & a, const Gains & b)
{
  return std::fabs(a.kp - b.kp) > kGainEpsilon || std::fabs(a.ki - b.ki) > kGainEpsilon ||
         std::fabs(a.kd - b.kd) > kGainEpsilon;
}

// Fletcher-16 over everything between the 0xAA 0x55 header and the checksum field
// (type byte + payload) of a host -> ESP32 packet.
template<typename Packet>
uint16_t tx_checksum(const Packet & pkt)
{
  return fletcher16(
    reinterpret_cast<const uint8_t *>(&pkt) + kTxBodyOffset,
    sizeof(Packet) - kTxBodyOffset - sizeof(uint16_t));
}

// Records the longest scope duration (microseconds) into `dst`.
class MaxTimer
{
public:
  explicit MaxTimer(double & dst)
  : dst_(dst), t0_(std::chrono::steady_clock::now()) {}
  ~MaxTimer()
  {
    const double us =
      std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0_).count();
    dst_ = std::max(dst_, us);
  }

private:
  double & dst_;
  std::chrono::steady_clock::time_point t0_;
};

// Returns 0 (B0) if the baud rate is not supported.
speed_t baud_to_speed(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 500000: return B500000;
    case 576000: return B576000;
    case 921600: return B921600;
    case 1000000: return B1000000;
    case 1152000: return B1152000;
    case 1500000: return B1500000;
    case 2000000: return B2000000;
    case 2500000: return B2500000;
    case 3000000: return B3000000;
    case 3500000: return B3500000;
    case 4000000: return B4000000;
    default: return B0;
  }
}

}  // namespace

uint16_t fletcher16(const uint8_t * data, std::size_t len)
{
  uint32_t sum1 = 0;
  uint32_t sum2 = 0;
  for (std::size_t i = 0; i < len; ++i) {
    sum1 = (sum1 + data[i]) % 255;
    sum2 = (sum2 + sum1) % 255;
  }
  return static_cast<uint16_t>((sum2 << 8) | sum1);
}

ESP32SystemInterface::~ESP32SystemInterface()
{
  close_port();
}

// ============================================================================
// Initialisation / interface export
// ============================================================================

hardware_interface::CallbackReturn ESP32SystemInterface::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (
    hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // ---- hardware parameters --------------------------------------------------
  const auto & params = info_.hardware_parameters;
  auto get_int = [&](const std::string & key, int & dst) -> bool {
      const auto it = params.find(key);
      if (it == params.end()) {
        return true;  // optional: keep default
      }
      try {
        dst = std::stoi(it->second);
      } catch (const std::exception &) {
        RCLCPP_FATAL(logger_, "Parameter '%s' is not an integer: '%s'", key.c_str(),
          it->second.c_str());
        return false;
      }
      return true;
    };

  const auto port_it = params.find("serial_port");
  if (port_it == params.end() || port_it->second.empty()) {
    RCLCPP_FATAL(logger_, "Hardware parameter 'serial_port' is required.");
    return hardware_interface::CallbackReturn::ERROR;
  }
  serial_port_ = port_it->second;

  int comm_timeout_ms = static_cast<int>(comm_timeout_.count());
  int startup_timeout_ms = static_cast<int>(startup_timeout_.count());
  if (
    !get_int("baud_rate", baud_rate_) || !get_int("comm_timeout_ms", comm_timeout_ms) ||
    !get_int("startup_timeout_ms", startup_timeout_ms))
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  comm_timeout_ = std::chrono::milliseconds(std::max(comm_timeout_ms, 50));
  startup_timeout_ = std::chrono::milliseconds(std::max(startup_timeout_ms, 100));

  if (baud_to_speed(baud_rate_) == B0) {
    RCLCPP_FATAL(logger_, "Unsupported baud_rate: %d", baud_rate_);
    return hardware_interface::CallbackReturn::ERROR;
  }

  // ---- joint validation + mapping to wire slots -----------------------------
  joint_map_.assign(info_.joints.size(), JointMap{});
  std::array<bool, kNumWheels> slot_used{};
  std::array<bool, kNumServos> servo_used{};

  // Optional arm joint: any joint that is not one of the four wheels. It needs a
  // "servo_channel" joint param (0..2), one "position" command interface and
  // "position" (+ optional "velocity") state interfaces. Calibration is read from the
  // joint params; position limits from the command interface min/max; the home pose
  // from the position state interface initial_value.
  auto parse_servo_joint =
    [&](const hardware_interface::ComponentInfo & joint, std::size_t j) -> bool {
      const auto & jp = joint.parameters;
      const auto ch_it = jp.find("servo_channel");
      if (ch_it == jp.end()) {
        RCLCPP_FATAL(logger_,
          "Unexpected joint '%s' (not a wheel, and no 'servo_channel' param).",
          joint.name.c_str());
        return false;
      }
      int ch = -1;
      try {
        ch = std::stoi(ch_it->second);
      } catch (const std::exception &) {
        ch = -1;
      }
      if (ch < 0 || ch >= static_cast<int>(kNumServos) || servo_used[static_cast<std::size_t>(ch)]) {
        RCLCPP_FATAL(logger_, "Joint '%s': invalid or duplicate servo_channel '%s' (0..%zu).",
          joint.name.c_str(), ch_it->second.c_str(), kNumServos - 1);
        return false;
      }

      ServoConfig cfg;
      const std::array<std::pair<const char *, double *>, 5> numeric_params = {{
        {"zero_pulse_us", &cfg.zero_pulse_us}, {"us_per_rad", &cfg.us_per_rad},
        {"min_pulse_us", &cfg.min_pulse_us}, {"max_pulse_us", &cfg.max_pulse_us},
        {"max_velocity", &cfg.max_velocity}}};
      for (const auto & np : numeric_params) {
        const auto it = jp.find(np.first);
        if (it != jp.end() && !parse_double(it->second, *np.second)) {
          RCLCPP_FATAL(logger_, "Joint '%s': param '%s' is not a number: '%s'.",
            joint.name.c_str(), np.first, it->second.c_str());
          return false;
        }
      }

      if (joint.command_interfaces.size() != 1 ||
        joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
      {
        RCLCPP_FATAL(logger_, "Servo joint '%s' needs exactly one 'position' command interface.",
          joint.name.c_str());
        return false;
      }
      const auto & ci = joint.command_interfaces[0];
      if ((!ci.min.empty() && !parse_double(ci.min, cfg.min_pos)) ||
        (!ci.max.empty() && !parse_double(ci.max, cfg.max_pos)))
      {
        RCLCPP_FATAL(logger_, "Servo joint '%s': bad min/max on the position command interface.",
          joint.name.c_str());
        return false;
      }

      bool has_pos_state = false;
      for (const auto & si : joint.state_interfaces) {
        if (si.name == hardware_interface::HW_IF_POSITION) {
          has_pos_state = true;
          if (!si.initial_value.empty() && !parse_double(si.initial_value, cfg.home)) {
            RCLCPP_FATAL(logger_, "Servo joint '%s': bad position initial_value '%s'.",
              joint.name.c_str(), si.initial_value.c_str());
            return false;
          }
        } else if (si.name != hardware_interface::HW_IF_VELOCITY) {
          RCLCPP_FATAL(logger_, "Servo joint '%s': unexpected state interface '%s'.",
            joint.name.c_str(), si.name.c_str());
          return false;
        }
      }
      if (!has_pos_state) {
        RCLCPP_FATAL(logger_, "Servo joint '%s' needs a 'position' state interface.",
          joint.name.c_str());
        return false;
      }

      if (cfg.min_pos >= cfg.max_pos || cfg.min_pulse_us >= cfg.max_pulse_us ||
        cfg.min_pulse_us < 400.0 || cfg.max_pulse_us > 2600.0 || cfg.max_velocity <= 0.0 ||
        cfg.us_per_rad == 0.0)
      {
        RCLCPP_FATAL(logger_,
          "Servo joint '%s': inconsistent limits (pos %.3f..%.3f, pulse %.0f..%.0f us, "
          "max_velocity %.3f, us_per_rad %.2f).",
          joint.name.c_str(), cfg.min_pos, cfg.max_pos, cfg.min_pulse_us, cfg.max_pulse_us,
          cfg.max_velocity, cfg.us_per_rad);
        return false;
      }
      cfg.home = std::clamp(cfg.home, cfg.min_pos, cfg.max_pos);

      const auto idx = static_cast<std::size_t>(ch);
      servo_used[idx] = true;
      servo_configured_[idx] = true;
      servo_cfg_[idx] = cfg;
      joint_map_[j] = JointMap{true, idx};
      any_servo_ = true;
      return true;
    };

  for (std::size_t j = 0; j < info_.joints.size(); ++j) {
    const auto & joint = info_.joints[j];

    const auto slot_it =
      std::find_if(kWheelJointNames.begin(), kWheelJointNames.end(),
        [&](const char * n) {return joint.name == n;});
    if (slot_it == kWheelJointNames.end()) {
      if (!parse_servo_joint(joint, j)) {
        return hardware_interface::CallbackReturn::ERROR;
      }
      continue;
    }
    const auto slot = static_cast<std::size_t>(slot_it - kWheelJointNames.begin());
    if (slot_used[slot]) {
      RCLCPP_FATAL(logger_, "Joint '%s' defined twice.", joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    slot_used[slot] = true;
    joint_map_[j] = JointMap{false, slot};

    // Command interfaces: velocity + kp/ki/kd (any order). The gains must carry an
    // initial_value so the ESP32 is never handed a guessed PID configuration.
    bool has_vel_cmd = false;
    std::array<bool, 3> has_gain{};
    for (const auto & ci : joint.command_interfaces) {
      if (ci.name == hardware_interface::HW_IF_VELOCITY) {
        has_vel_cmd = true;
        continue;
      }
      std::size_t idx = 0;
      float * target = nullptr;
      if (ci.name == kIfKp) {
        idx = 0;
        target = &initial_gains_[slot].kp;
      } else if (ci.name == kIfKi) {
        idx = 1;
        target = &initial_gains_[slot].ki;
      } else if (ci.name == kIfKd) {
        idx = 2;
        target = &initial_gains_[slot].kd;
      } else {
        RCLCPP_FATAL(logger_, "Joint '%s': unexpected command interface '%s'.",
          joint.name.c_str(), ci.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      if (!parse_gain(ci.initial_value, *target)) {
        RCLCPP_FATAL(logger_,
          "Joint '%s': command interface '%s' needs a numeric initial_value >= 0 (got '%s').",
          joint.name.c_str(), ci.name.c_str(), ci.initial_value.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      has_gain[idx] = true;
    }
    if (
      joint.command_interfaces.size() != 4 || !has_vel_cmd || !has_gain[0] || !has_gain[1] ||
      !has_gain[2])
    {
      RCLCPP_FATAL(logger_,
        "Joint '%s' needs exactly four command interfaces: velocity, kp, ki, kd.",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    bool has_vel = false;
    bool has_pos = false;
    for (const auto & si : joint.state_interfaces) {
      has_vel |= (si.name == hardware_interface::HW_IF_VELOCITY);
      has_pos |= (si.name == hardware_interface::HW_IF_POSITION);
    }
    if (joint.state_interfaces.size() != 2 || !has_vel || !has_pos) {
      RCLCPP_FATAL(logger_, "Joint '%s' needs 'velocity' and 'position' state interfaces.",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  for (std::size_t w = 0; w < kNumWheels; ++w) {
    if (!slot_used[w]) {
      RCLCPP_FATAL(logger_, "Missing wheel joint '%s'.", kWheelJointNames[w]);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  hw_commands_.fill(0.0);
  hw_velocities_.fill(0.0);
  hw_positions_.fill(0.0);
  reset_gain_state();
  for (std::size_t i = 0; i < kNumServos; ++i) {
    hw_servo_cmd_[i] = hw_servo_pos_[i] = servo_cfg_[i].home;
    hw_servo_vel_[i] = 0.0;
  }

  RCLCPP_INFO(logger_, "Initialised: port=%s baud=%d, %zu wheel joints, %zu arm servo joints",
    serial_port_.c_str(), baud_rate_, kNumWheels, info_.joints.size() - kNumWheels);
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> ESP32SystemInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  interfaces.reserve(2 * info_.joints.size());
  for (std::size_t j = 0; j < info_.joints.size(); ++j) {
    const auto slot = joint_map_[j].index;
    if (joint_map_[j].is_servo) {
      interfaces.emplace_back(
        info_.joints[j].name, hardware_interface::HW_IF_POSITION, &hw_servo_pos_[slot]);
      interfaces.emplace_back(
        info_.joints[j].name, hardware_interface::HW_IF_VELOCITY, &hw_servo_vel_[slot]);
      continue;
    }
    interfaces.emplace_back(
      info_.joints[j].name, hardware_interface::HW_IF_POSITION, &hw_positions_[slot]);
    interfaces.emplace_back(
      info_.joints[j].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[slot]);
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> ESP32SystemInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.reserve(4 * info_.joints.size());
  for (std::size_t j = 0; j < info_.joints.size(); ++j) {
    const auto slot = joint_map_[j].index;
    const auto & name = info_.joints[j].name;
    if (joint_map_[j].is_servo) {
      interfaces.emplace_back(name, hardware_interface::HW_IF_POSITION, &hw_servo_cmd_[slot]);
      continue;
    }
    interfaces.emplace_back(name, hardware_interface::HW_IF_VELOCITY, &hw_commands_[slot]);
    interfaces.emplace_back(name, kIfKp, &hw_kp_[slot]);
    interfaces.emplace_back(name, kIfKi, &hw_ki_[slot]);
    interfaces.emplace_back(name, kIfKd, &hw_kd_[slot]);
  }
  return interfaces;
}

// ============================================================================
// Lifecycle
// ============================================================================

hardware_interface::CallbackReturn ESP32SystemInterface::on_configure(
  const rclcpp_lifecycle::State &)
{
  close_port();
  if (!open_port()) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  hw_commands_.fill(0.0);
  hw_velocities_.fill(0.0);
  hw_positions_.fill(0.0);
  reset_gain_state();
  for (std::size_t i = 0; i < kNumServos; ++i) {
    hw_servo_cmd_[i] = hw_servo_pos_[i] = servo_cfg_[i].home;
    hw_servo_vel_[i] = 0.0;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ESP32SystemInterface::on_cleanup(const rclcpp_lifecycle::State &)
{
  close_port();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ESP32SystemInterface::on_activate(
  const rclcpp_lifecycle::State &)
{
  if (fd_ < 0 && !open_port()) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  tcflush(fd_, TCIFLUSH);
  rx_buffer_.clear();

  hw_commands_.fill(0.0);
  hw_velocities_.fill(0.0);
  // Arm: hold wherever the estimate says the servos are (no jump on activation).
  hw_servo_cmd_ = hw_servo_pos_;
  hw_servo_vel_.fill(0.0);

  invalidate_gain_cache();
  have_received_ = false;
  last_rx_time_ = SteadyClock::now();
  status_wait_start_ = last_rx_time_;
  last_servo_tx_ = SteadyClock::time_point{};  // re-send servo setpoints immediately
  have_last_write_ = false;
  last_summary_time_ = last_rx_time_;
  max_read_us_ = max_write_us_ = max_write_period_us_ = 0.0;
  servo_frames_window_ = 0;
  packets_ok_ = bad_checksum_count_ = dropped_byte_count_ = 0;
  reported_bad_checksum_ = reported_dropped_bytes_ = 0;

  send_zero_velocity();
  RCLCPP_INFO(logger_, "Activated.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ESP32SystemInterface::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  hw_commands_.fill(0.0);
  send_zero_velocity();
  RCLCPP_INFO(logger_, "Deactivated (wheels commanded to zero). OK packets: %lu",
    static_cast<unsigned long>(packets_ok_));
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ESP32SystemInterface::on_shutdown(const rclcpp_lifecycle::State &)
{
  send_zero_velocity();
  close_port();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ESP32SystemInterface::on_error(const rclcpp_lifecycle::State &)
{
  hw_commands_.fill(0.0);
  send_zero_velocity();  // best effort; ignored if the link is already gone
  close_port();
  return hardware_interface::CallbackReturn::SUCCESS;  // -> unconfigured, can be re-configured
}

// ============================================================================
// read() / write()
// ============================================================================

hardware_interface::return_type ESP32SystemInterface::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  MaxTimer read_timer(max_read_us_);
  const auto now = SteadyClock::now();

  // Port lost (USB unplugged, I/O error)? Try to re-open at a limited rate.
  if (fd_ < 0 && now - last_reconnect_attempt_ >= reconnect_period_) {
    last_reconnect_attempt_ = now;
    if (open_port()) {
      RCLCPP_INFO(logger_, "Serial port re-opened.");
      have_received_ = false;  // ESP32 may have reset on open: use startup timeout
      last_rx_time_ = now;
    }
  }

  std::array<float, kNumWheels> latest{};
  bool got_packet = false;
  if (fd_ >= 0) {
    drain_serial();
    got_packet = extract_latest_packet(latest);
  }

  if (got_packet) {
    if (!have_received_) {
      // First packet after start-up or a comm gap: the ESP32 may have rebooted and
      // lost its PID gains, so push every wheel's gains again.
      invalidate_gain_cache();
    }
    // Integrate position from the wheel velocities reported by the ESP32.
    double dt = 0.0;
    if (have_received_) {
      dt = std::min(std::chrono::duration<double>(now - last_rx_time_).count(), 0.1);
    }
    for (std::size_t i = 0; i < kNumWheels; ++i) {
      hw_velocities_[i] = static_cast<double>(latest[i]);
      hw_positions_[i] += hw_velocities_[i] * dt;
    }
    last_rx_time_ = now;
    have_received_ = true;
    ++packets_ok_;
  } else {
    const auto timeout = have_received_ ? comm_timeout_ : startup_timeout_;
    if (now - last_rx_time_ > timeout) {
      RCLCPP_ERROR_THROTTLE(
        logger_, steady_clock_, 1000,
        "No valid packet from ESP32 for > %ld ms (port %s, %s). Reporting ERROR.",
        static_cast<long>(timeout.count()), serial_port_.c_str(),
        fd_ < 0 ? "disconnected" : "connected");
      return hardware_interface::return_type::ERROR;
    }
  }

  if (
    any_servo_ && !status_seen_ && fd_ >= 0 && now - status_wait_start_ > std::chrono::seconds(3))
  {
    RCLCPP_WARN_THROTTLE(
      logger_, steady_clock_, 10000,
      "No status frame from the ESP32 after 3 s: its firmware has no arm-servo support. "
      "The arm is DISABLED (no servo frames are sent). Reflash agrobot_hardware/firmware.");
  }

  if (
    bad_checksum_count_ != reported_bad_checksum_ || dropped_byte_count_ != reported_dropped_bytes_)
  {
    RCLCPP_WARN_THROTTLE(
      logger_, steady_clock_, 2000,
      "Serial re-sync activity: %lu bad checksums, %lu bytes discarded (totals).",
      static_cast<unsigned long>(bad_checksum_count_),
      static_cast<unsigned long>(dropped_byte_count_));
    reported_bad_checksum_ = bad_checksum_count_;
    reported_dropped_bytes_ = dropped_byte_count_;
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type ESP32SystemInterface::write(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  MaxTimer write_timer(max_write_us_);
  const auto t_start = SteadyClock::now();
  if (have_last_write_) {
    const double gap_us =
      std::chrono::duration<double, std::micro>(t_start - last_write_time_).count();
    max_write_period_us_ = std::max(max_write_period_us_, gap_us);
    if (gap_us > 35000.0) {
      RCLCPP_WARN_THROTTLE(
        logger_, steady_clock_, 2000,
        "Control loop jitter: %.1f ms between write() calls (expected 20 ms).", gap_us / 1000.0);
    }
  }
  last_write_time_ = t_start;
  have_last_write_ = true;
  log_timing_summary(t_start);

  if (any_servo_) {
    update_servo_setpoints(std::clamp(period.seconds(), 0.0, 0.1));
  }

  if (fd_ < 0) {
    return hardware_interface::return_type::OK;  // read() handles reconnect / timeout
  }

  // Type 0x02: only for wheels whose gains changed since the last cycle.
  send_changed_gains();

  // Type 0x01: always, every update cycle (50 Hz).
  std::array<float, kNumWheels> cmd{};
  for (std::size_t i = 0; i < kNumWheels; ++i) {
    const auto v = static_cast<float>(hw_commands_[i]);
    cmd[i] = std::isfinite(v) ? v : 0.0f;  // NaN before first controller update
  }

  float step = 0.0f;
  for (std::size_t i = 0; i < kNumWheels; ++i) {
    step = std::max(step, std::fabs(cmd[i] - prev_cmd_[i]));
  }
  max_cmd_step_ = std::max(max_cmd_step_, static_cast<double>(step));
  if (step > 2.0f) {
    RCLCPP_WARN_THROTTLE(
      logger_, steady_clock_, 100,
      "Wheel command jumped %.1f rad/s in one cycle: [%.1f %.1f %.1f %.1f] -> [%.1f %.1f %.1f %.1f]",
      static_cast<double>(step), static_cast<double>(prev_cmd_[0]), static_cast<double>(prev_cmd_[1]),
      static_cast<double>(prev_cmd_[2]), static_cast<double>(prev_cmd_[3]), static_cast<double>(cmd[0]),
      static_cast<double>(cmd[1]), static_cast<double>(cmd[2]), static_cast<double>(cmd[3]));
  }
  prev_cmd_ = cmd;

  if (!send_packet(cmd)) {
    ++write_fail_window_;
    RCLCPP_WARN_THROTTLE(logger_, steady_clock_, 1000, "Failed to write command packet.");
  }

  // Type 0x03: only once the ESP32 has announced servo support, then on change plus a
  // keep-alive (the ESP32 releases the servos if it hears nothing for 500 ms).
  if (any_servo_ && esp_has_servo_) {
    const auto pulses = compute_servo_pulses();
    if (pulses != last_servo_pulse_ || t_start - last_servo_tx_ >= servo_keepalive_) {
      if (send_servo_packet(pulses)) {
        last_servo_pulse_ = pulses;
        last_servo_tx_ = t_start;
        ++servo_frames_window_;
      } else {
        RCLCPP_WARN_THROTTLE(logger_, steady_clock_, 1000, "Failed to write servo packet.");
      }
    }
  }
  return hardware_interface::return_type::OK;
}

// ============================================================================
// Serial helpers
// ============================================================================

bool ESP32SystemInterface::open_port()
{
  close_port();

  const int fd = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {
    RCLCPP_ERROR_THROTTLE(
      logger_, steady_clock_, 2000, "Cannot open %s: %s", serial_port_.c_str(),
      std::strerror(errno));
    return false;
  }

  ioctl(fd, TIOCEXCL);  // exclusive access: no other process may open the port

  termios tty{};
  if (tcgetattr(fd, &tty) != 0) {
    RCLCPP_ERROR(logger_, "tcgetattr failed: %s", std::strerror(errno));
    ::close(fd);
    return false;
  }

  cfmakeraw(&tty);
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
  tty.c_cflag |= CS8;
  tty.c_iflag &= ~(IXON | IXOFF | IXANY);
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  const speed_t speed = baud_to_speed(baud_rate_);
  cfsetispeed(&tty, speed);
  cfsetospeed(&tty, speed);

  if (tcsetattr(fd, TCSANOW, &tty) != 0) {
    RCLCPP_ERROR(logger_, "tcsetattr failed: %s", std::strerror(errno));
    ::close(fd);
    return false;
  }

  // De-assert DTR/RTS (auto-reset circuit on many ESP32 dev boards).
  int modem_bits = TIOCM_DTR | TIOCM_RTS;
  ioctl(fd, TIOCMBIC, &modem_bits);

  tcflush(fd, TCIOFLUSH);
  fd_ = fd;
  rx_buffer_.clear();
  status_seen_ = false;  // the ESP32 may have been reflashed/reset: re-learn its capabilities
  esp_has_servo_ = false;
  status_wait_start_ = SteadyClock::now();
  last_servo_tx_ = SteadyClock::time_point{};
  RCLCPP_INFO(logger_, "Opened %s @ %d baud (8N1).", serial_port_.c_str(), baud_rate_);
  return true;
}

void ESP32SystemInterface::close_port()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  rx_buffer_.clear();
}

void ESP32SystemInterface::drain_serial()
{
  uint8_t tmp[256];
  for (int iter = 0; iter < kMaxDrainIterations; ++iter) {
    const ssize_t n = ::read(fd_, tmp, sizeof(tmp));
    if (n > 0) {
      rx_buffer_.insert(rx_buffer_.end(), tmp, tmp + n);
      continue;
    }
    if (n == 0) {
      break;  // nothing pending
    }
    if (errno == EINTR) {
      continue;
    }
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      break;
    }
    RCLCPP_ERROR(logger_, "Serial read failed (%s). Closing port, will retry.",
      std::strerror(errno));
    close_port();
    return;
  }

  // Keep only the newest bytes if we fell far behind.
  if (rx_buffer_.size() > kMaxRxBuffer) {
    const std::size_t excess = rx_buffer_.size() - kMaxRxBuffer;
    rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + static_cast<std::ptrdiff_t>(excess));
    dropped_byte_count_ += excess;
  }
}

bool ESP32SystemInterface::extract_latest_packet(std::array<float, kNumWheels> & out)
{
  bool got = false;
  std::size_t pos = 0;

  while (rx_buffer_.size() - pos >= 2) {
    // Re-sync: skip until an 0xAA 0x55 (telemetry) or 0xAA 0x56 (status) header.
    if (
      rx_buffer_[pos] != kHeader0 ||
      (rx_buffer_[pos + 1] != kHeader1 && rx_buffer_[pos + 1] != kStatusHeader1 &&
      rx_buffer_[pos + 1] != kDebugHeader1))
    {
      ++pos;
      ++dropped_byte_count_;
      continue;
    }

    if (rx_buffer_[pos + 1] == kDebugHeader1) {
      if (rx_buffer_.size() - pos < kDebugPacketSize) {
        break;  // partial debug frame
      }
      DebugPacket d{};
      std::memcpy(&d, rx_buffer_.data() + pos, kDebugPacketSize);
      if (d.checksum == fletcher16(rx_buffer_.data() + pos + 2, kDebugPayloadSize)) {
        handle_debug(d);
        pos += kDebugPacketSize;
      } else {
        ++bad_checksum_count_;
        ++pos;
        ++dropped_byte_count_;
      }
      continue;
    }

    if (rx_buffer_[pos + 1] == kStatusHeader1) {
      if (rx_buffer_.size() - pos < kStatusPacketSize) {
        break;  // partial status frame
      }
      StatusPacket st{};
      std::memcpy(&st, rx_buffer_.data() + pos, kStatusPacketSize);
      if (st.checksum == fletcher16(rx_buffer_.data() + pos + kStatusBodyOffset, kStatusPayloadSize)) {
        handle_status(st);
        pos += kStatusPacketSize;
      } else {
        ++bad_checksum_count_;
        ++pos;
        ++dropped_byte_count_;
      }
      continue;
    }

    if (rx_buffer_.size() - pos < kPacketSize) {
      break;  // partial telemetry frame
    }

    SerialPacket pkt{};
    std::memcpy(&pkt, rx_buffer_.data() + pos, kPacketSize);

    const uint16_t expected = fletcher16(rx_buffer_.data() + pos + kPayloadOffset, kPayloadSize);
    bool valid = (pkt.checksum == expected);
    if (valid) {
      for (std::size_t i = 0; i < kNumWheels; ++i) {
        const float v = pkt.velocities[i];
        if (!std::isfinite(v)) {
          valid = false;
          break;
        }
        out[i] = v;
      }
    }

    if (valid) {
      got = true;  // keep scanning: the newest valid packet wins
      pos += kPacketSize;
    } else {
      // False header (0xAA 0x55 inside payload) or corrupted frame: slip one byte.
      ++bad_checksum_count_;
      ++pos;
      ++dropped_byte_count_;
    }
  }

  // Discard leading garbage in the (< 1 packet) tail, keep a possible partial header.
  while (pos < rx_buffer_.size() && rx_buffer_[pos] != kHeader0) {
    ++pos;
    ++dropped_byte_count_;
  }

  rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + static_cast<std::ptrdiff_t>(pos));
  return got;
}

void ESP32SystemInterface::reset_gain_state()
{
  for (std::size_t i = 0; i < kNumWheels; ++i) {
    hw_kp_[i] = initial_gains_[i].kp;
    hw_ki_[i] = initial_gains_[i].ki;
    hw_kd_[i] = initial_gains_[i].kd;
    active_gains_[i] = initial_gains_[i];
    sent_gains_[i] = Gains{};
  }
  invalidate_gain_cache();
}

void ESP32SystemInterface::invalidate_gain_cache()
{
  gains_in_sync_.fill(false);
}

void ESP32SystemInterface::send_changed_gains()
{
  // Resend every wheel's gains once a second: a gain frame the ESP32 dropped would otherwise leave that wheel
  // on stale gains for as long as the scheduler's output stays put.
  const auto now = SteadyClock::now();
  if (now - last_gain_resync_ >= std::chrono::seconds(1)) {
    invalidate_gain_cache();
    last_gain_resync_ = now;
  }
  for (std::size_t i = 0; i < kNumWheels; ++i) {
    const Gains candidate{
      sanitize_gain(hw_kp_[i], active_gains_[i].kp),
      sanitize_gain(hw_ki_[i], active_gains_[i].ki),
      sanitize_gain(hw_kd_[i], active_gains_[i].kd)};
    active_gains_[i] = candidate;
    max_kp_sent_ = std::max(max_kp_sent_, static_cast<double>(candidate.kp));

    if (gains_in_sync_[i] && !gains_differ(candidate, sent_gains_[i])) {
      continue;  // unchanged since the last cycle: nothing to send
    }

    if (!send_gain_packet(i, candidate)) {
      gains_in_sync_[i] = false;  // retry next cycle
      RCLCPP_WARN_THROTTLE(
        logger_, steady_clock_, 1000, "Failed to write gain packet for motor %zu.", i);
      return;  // link is likely down; don't hammer it with the other wheels
    }
    sent_gains_[i] = candidate;
    gains_in_sync_[i] = true;
    RCLCPP_DEBUG(logger_, "Motor %zu gains -> kp=%.4f ki=%.4f kd=%.4f", i,
      static_cast<double>(candidate.kp), static_cast<double>(candidate.ki),
      static_cast<double>(candidate.kd));
  }
}

// Type 0x01
bool ESP32SystemInterface::send_packet(const std::array<float, kNumWheels> & velocities)
{
  VelocityTxPacket pkt{};
  for (std::size_t i = 0; i < kNumWheels; ++i) {
    pkt.velocities[i] = velocities[i];
  }
  pkt.checksum = tx_checksum(pkt);
  return write_all(reinterpret_cast<const uint8_t *>(&pkt), sizeof(pkt));
}

// Type 0x02
bool ESP32SystemInterface::send_gain_packet(std::size_t slot, const Gains & gains)
{
  GainTxPacket pkt{};
  pkt.motor_id = static_cast<uint8_t>(slot);
  pkt.kp = gains.kp;
  pkt.ki = gains.ki;
  pkt.kd = gains.kd;
  pkt.checksum = tx_checksum(pkt);
  return write_all(reinterpret_cast<const uint8_t *>(&pkt), sizeof(pkt));
}

// Open-loop servos: the "measured" position is the command moved towards its target at
// no more than max_velocity, clamped to the joint limits. NaN (no controller yet) holds.
void ESP32SystemInterface::update_servo_setpoints(double dt)
{
  for (std::size_t i = 0; i < kNumServos; ++i) {
    if (!servo_configured_[i]) {
      continue;
    }
    const auto & cfg = servo_cfg_[i];
    const double cmd = hw_servo_cmd_[i];
    const double target = std::isfinite(cmd) ? std::clamp(cmd, cfg.min_pos, cfg.max_pos) :
      hw_servo_pos_[i];
    const double max_step = cfg.max_velocity * dt;
    const double step = std::clamp(target - hw_servo_pos_[i], -max_step, max_step);
    hw_servo_pos_[i] += step;
    hw_servo_vel_[i] = dt > 1e-6 ? step / dt : 0.0;
  }
}

std::array<uint16_t, kNumServos> ESP32SystemInterface::compute_servo_pulses() const
{
  std::array<uint16_t, kNumServos> pulses{};
  for (std::size_t i = 0; i < kNumServos; ++i) {
    if (!servo_configured_[i]) {
      continue;  // unused channel: output off (0)
    }
    const auto & cfg = servo_cfg_[i];
    const double us = std::clamp(
      cfg.zero_pulse_us + cfg.us_per_rad * hw_servo_pos_[i], cfg.min_pulse_us, cfg.max_pulse_us);
    pulses[i] = static_cast<uint16_t>(std::lround(us));
  }
  return pulses;
}

// Type 0x03
bool ESP32SystemInterface::send_servo_packet(const std::array<uint16_t, kNumServos> & pulses)
{
  ServoTxPacket pkt{};
  for (std::size_t i = 0; i < kNumServos; ++i) {
    pkt.pulse_us[i] = pulses[i];
  }
  pkt.checksum = tx_checksum(pkt);
  return write_all(reinterpret_cast<const uint8_t *>(&pkt), sizeof(pkt));
}

void ESP32SystemInterface::handle_status(const StatusPacket & st)
{
  if (!status_seen_) {
    RCLCPP_INFO(logger_, "ESP32 firmware protocol v%u, servo support: %s.",
      static_cast<unsigned>(st.version), st.version >= kStatusVersionServo ? "yes" : "no");
  } else if (st.uptime_ms < last_status_.uptime_ms) {
    RCLCPP_WARN(logger_,
      "ESP32 REBOOTED (uptime %lu ms, was %lu ms): brownout or crash? Re-sending gains and servos.",
      static_cast<unsigned long>(st.uptime_ms),
      static_cast<unsigned long>(last_status_.uptime_ms));
    invalidate_gain_cache();
    last_servo_tx_ = SteadyClock::time_point{};
  } else {
    auto delta = [](uint16_t now, uint16_t before) {
        return static_cast<unsigned>(static_cast<uint16_t>(now - before));
      };
    if (const auto d = delta(st.watchdog_trips, last_status_.watchdog_trips); d > 0) {
      RCLCPP_WARN(logger_,
        "ESP32 link watchdog tripped %u time(s): no valid host packet for >500 ms (motors "
        "stopped, servos released).", d);
      last_servo_tx_ = SteadyClock::time_point{};  // restore the servos right away
    }
    const auto bad = delta(st.rx_bad_checksum, last_status_.rx_bad_checksum);
    const auto skipped = delta(st.rx_skipped_bytes, last_status_.rx_skipped_bytes);
    if (bad > 0 || skipped > 0) {
      RCLCPP_WARN_THROTTLE(logger_, steady_clock_, 2000,
        "ESP32 RX re-sync: +%u bad checksums, +%u bytes skipped in the last second.", bad, skipped);
    }
    if (const auto d = delta(st.pid_mutex_misses, last_status_.pid_mutex_misses); d > 0) {
      RCLCPP_WARN_THROTTLE(logger_, steady_clock_, 2000,
        "ESP32 PID task missed its state mutex %u time(s).", d);
    }
  }
  last_status_ = st;
  status_seen_ = true;
  esp_has_servo_ = st.version >= kStatusVersionServo;
}

// What the ESP32 PID actually ran on, against what the host last sent.
void ESP32SystemInterface::handle_debug(const DebugPacket & d)
{
  ++debug_frames_;
  if (debug_seen_) {
    const uint16_t step = static_cast<uint16_t>(d.seq - last_debug_seq_);
    if (step > 2) {++debug_seq_gaps_;}  // frames are sent at 50 Hz, the PID also runs at 50 Hz
  }
  last_debug_seq_ = d.seq;
  debug_seen_ = true;
  double mismatch = 0.0;
  bool saturated = false;
  for (std::size_t i = 0; i < kNumWheels; ++i) {
    mismatch = std::max(mismatch, std::fabs(static_cast<double>(d.targets[i] - prev_cmd_[i])));
    saturated = saturated || std::abs(d.pwm[i]) >= 250;
  }
  max_target_mismatch_ = std::max(max_target_mismatch_, mismatch);
  if (saturated) {++saturated_cycles_;}
  if (d.period_us > 25000) {++late_cycles_;}
  if (mismatch > 0.5 || saturated || d.period_us > 25000) {
    RCLCPP_WARN_THROTTLE(
      logger_, steady_clock_, 100,
      "ESP32 PID #%u: period %u us, targets [%.2f %.2f %.2f %.2f] (host sent [%.2f %.2f %.2f %.2f]), "
      "pwm [%d %d %d %d], measured [%.1f %.1f %.1f %.1f]",
      static_cast<unsigned>(d.seq), static_cast<unsigned>(d.period_us),
      static_cast<double>(d.targets[0]), static_cast<double>(d.targets[1]), static_cast<double>(d.targets[2]),
      static_cast<double>(d.targets[3]), static_cast<double>(prev_cmd_[0]), static_cast<double>(prev_cmd_[1]),
      static_cast<double>(prev_cmd_[2]), static_cast<double>(prev_cmd_[3]), d.pwm[0], d.pwm[1], d.pwm[2], d.pwm[3],
      hw_velocities_[0], hw_velocities_[1], hw_velocities_[2], hw_velocities_[3]);
  }
}

void ESP32SystemInterface::log_timing_summary(SteadyClock::time_point now)
{
  if (now - last_summary_time_ < std::chrono::seconds(10)) {
    return;
  }
  last_summary_time_ = now;
  const bool slow = max_write_us_ > 5000.0 || max_read_us_ > 5000.0 ||
    max_write_period_us_ > 35000.0;
  const char * fmt =
    "Timing (10 s): read max %.2f ms, write max %.2f ms, write period max %.1f ms, "
    "servo frames %lu | ESP32: up %lu s, rx pass max %u us, PID period max %.1f ms, "
    "wd trips %u, bad ck %u, skipped %u, mutex miss %u | host: cmd step max %.2f rad/s, kp max %.1f, "
<<<<<<< HEAD
    "write fails %lu | esp32 pid: frames %lu, target mismatch max %.2f, saturated %lu, late %lu, seq gaps %lu.";
=======
    "write fails %lu.";
>>>>>>> 7200076ac0c03d8e653ff471ba1a25b68ba8c457
  const auto & st = last_status_;
  if (slow) {
    RCLCPP_WARN(logger_, fmt, max_read_us_ / 1000.0, max_write_us_ / 1000.0,
      max_write_period_us_ / 1000.0, static_cast<unsigned long>(servo_frames_window_),
      static_cast<unsigned long>(st.uptime_ms / 1000), static_cast<unsigned>(st.max_pass_us),
      st.max_pid_period_us / 1000.0, static_cast<unsigned>(st.watchdog_trips),
      static_cast<unsigned>(st.rx_bad_checksum), static_cast<unsigned>(st.rx_skipped_bytes),
      static_cast<unsigned>(st.pid_mutex_misses), max_cmd_step_, max_kp_sent_,
<<<<<<< HEAD
      static_cast<unsigned long>(write_fail_window_), static_cast<unsigned long>(debug_frames_),
      max_target_mismatch_, static_cast<unsigned long>(saturated_cycles_),
      static_cast<unsigned long>(late_cycles_), static_cast<unsigned long>(debug_seq_gaps_));
=======
      static_cast<unsigned long>(write_fail_window_));
>>>>>>> 7200076ac0c03d8e653ff471ba1a25b68ba8c457
  } else {
    RCLCPP_INFO(logger_, fmt, max_read_us_ / 1000.0, max_write_us_ / 1000.0,
      max_write_period_us_ / 1000.0, static_cast<unsigned long>(servo_frames_window_),
      static_cast<unsigned long>(st.uptime_ms / 1000), static_cast<unsigned>(st.max_pass_us),
      st.max_pid_period_us / 1000.0, static_cast<unsigned>(st.watchdog_trips),
      static_cast<unsigned>(st.rx_bad_checksum), static_cast<unsigned>(st.rx_skipped_bytes),
      static_cast<unsigned>(st.pid_mutex_misses), max_cmd_step_, max_kp_sent_,
<<<<<<< HEAD
      static_cast<unsigned long>(write_fail_window_), static_cast<unsigned long>(debug_frames_),
      max_target_mismatch_, static_cast<unsigned long>(saturated_cycles_),
      static_cast<unsigned long>(late_cycles_), static_cast<unsigned long>(debug_seq_gaps_));
=======
      static_cast<unsigned long>(write_fail_window_));
>>>>>>> 7200076ac0c03d8e653ff471ba1a25b68ba8c457
  }
  max_read_us_ = max_write_us_ = max_write_period_us_ = 0.0;
  servo_frames_window_ = 0;
  max_cmd_step_ = max_kp_sent_ = 0.0;
  write_fail_window_ = 0;
<<<<<<< HEAD
  max_target_mismatch_ = 0.0;
  saturated_cycles_ = late_cycles_ = debug_frames_ = debug_seq_gaps_ = 0;
=======
>>>>>>> 7200076ac0c03d8e653ff471ba1a25b68ba8c457
}

bool ESP32SystemInterface::write_all(const uint8_t * raw, std::size_t len)
{
  if (fd_ < 0) {
    return false;
  }

  std::size_t sent = 0;
  while (sent < len) {
    const ssize_t n = ::write(fd_, raw + sent, len - sent);
    if (n > 0) {
      sent += static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && errno == EINTR) {
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      pollfd pfd{fd_, POLLOUT, 0};
      if (::poll(&pfd, 1, 5) <= 0) {
        return false;  // TX buffer stuck; ESP32 parser will re-sync on next frame
      }
      continue;
    }
    RCLCPP_ERROR(logger_, "Serial write failed (%s). Closing port, will retry.",
      std::strerror(errno));
    close_port();
    return false;
  }
  return true;
}

void ESP32SystemInterface::send_zero_velocity()
{
  const std::array<float, kNumWheels> zeros{};
  for (int i = 0; i < 2; ++i) {
    if (!send_packet(zeros)) {
      break;
    }
  }
}

}  // namespace agrobot_hardware

PLUGINLIB_EXPORT_CLASS(agrobot_hardware::ESP32SystemInterface, hardware_interface::SystemInterface)
