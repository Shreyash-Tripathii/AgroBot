// ros2_control SensorInterface for the 3 ultrasonic sensors behind a serial port. read() only drains what is already
// there (non-blocking), so a missing or silent port can never stall the control loop; ranges are then -1 and the port
// is reopened once a second (socat replaces the virtual port when it restarts).
//
// URDF: <ros2_control type="sensor">, hardware param serial_port, one <sensor> per range with param index (0..2),
// optional param max_range (m; readings beyond it are published as it) and state interface "range".
// stale_timeout_s (0.5): readings older than this become -1.
#include <exception>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <limits>
#include <string>
#include <vector>

#include "agrobot_hardware/ultrasonic_line.hpp"
#include "hardware_interface/sensor_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

namespace agrobot_hardware
{

class UltrasonicSerialInterface : public hardware_interface::SensorInterface
{
public:
  ~UltrasonicSerialInterface() override {close_port();}

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override
  {
    if (hardware_interface::SensorInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
      return hardware_interface::CallbackReturn::ERROR;
    }
    const auto & hp = info_.hardware_parameters;
    if (hp.count("serial_port")) {port_ = hp.at("serial_port");}
    try {
    if (hp.count("stale_timeout_s")) {stale_s_ = std::stod(hp.at("stale_timeout_s"));}
    for (const auto & s : info_.sensors) {
      const auto it = s.parameters.find("index");
      const int index = it == s.parameters.end() ? -1 : std::stoi(it->second);
      if (index < 0 || index > 2 || s.state_interfaces.size() != 1 || s.state_interfaces[0].name != "range") {
        RCLCPP_FATAL(log_, "Sensor '%s' needs param index 0..2 and exactly the state interface 'range'.", s.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      index_.push_back(index);
      const auto max = s.parameters.find("max_range");
      max_.push_back(max == s.parameters.end() ? std::numeric_limits<double>::infinity() : std::stod(max->second));
    }
    } catch (const std::exception & e) {   // stoi / stod on a bad URDF value
      RCLCPP_FATAL(log_, "Bad numeric parameter in the ultrasonic URDF block: %s", e.what());
      return hardware_interface::CallbackReturn::ERROR;
    }
    value_.assign(index_.size(), kNoData);
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override
  {
    std::vector<hardware_interface::StateInterface> out;
    for (std::size_t i = 0; i < value_.size(); ++i) {out.emplace_back(info_.sensors[i].name, "range", &value_[i]);}
    return out;
  }

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration &) override
  {
    const double now = time.seconds();
    if (fd_ < 0 && now - last_open_ >= 1.0) {
      last_open_ = last_data_ = now;
      open_port();
    }
    if (fd_ >= 0) {
      char chunk[256];
      ssize_t n;
      while ((n = ::read(fd_, chunk, sizeof(chunk))) > 0) {buffer_.append(chunk, static_cast<std::size_t>(n));}
      if (n < 0 && errno != EAGAIN) {close_port();}
      std::size_t end;
      std::array<double, 3> r{};
      while ((end = buffer_.find('\n')) != std::string::npos) {
        if (parse_ultrasonic_line(buffer_.substr(0, end), r)) {
          for (std::size_t i = 0; i < value_.size(); ++i) {value_[i] = published_range(r[index_[i]], max_[i]);}
          last_data_ = last_good_ = now;
        }
        buffer_.erase(0, end + 1);
      }
      if (buffer_.size() > 512) {buffer_.clear();}
      if (now - last_data_ > 2.0) {close_port();}                    // silent: maybe the port was replaced
    }
    if (now - last_good_ > stale_s_) {
      value_.assign(value_.size(), kNoData);
    }
    return hardware_interface::return_type::OK;                      // a missing sensor never stops the robot's hardware
  }

private:
  void open_port()
  {
    fd_ = ::open(port_.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
      RCLCPP_WARN_ONCE(log_, "Cannot open %s yet; ranges are -1 until it appears.", port_.c_str());
      return;
    }
    termios t{};
    if (tcgetattr(fd_, &t) == 0) {
      cfmakeraw(&t);
      cfsetispeed(&t, B115200);
      tcsetattr(fd_, TCSANOW, &t);
    }
    tcflush(fd_, TCIFLUSH);                                          // never start with old readings
    buffer_.clear();
  }
  void close_port()
  {
    if (fd_ >= 0) {::close(fd_);}
    fd_ = -1;
  }

  rclcpp::Logger log_{rclcpp::get_logger("UltrasonicSerialInterface")};
  std::string port_{"/dev/ttyULTRA"}, buffer_;
  double stale_s_{0.5}, last_open_{-1e9}, last_data_{0.0}, last_good_{-1e9};
  int fd_{-1};
  std::vector<int> index_;
  std::vector<double> value_, max_;
};

}  // namespace agrobot_hardware

PLUGINLIB_EXPORT_CLASS(agrobot_hardware::UltrasonicSerialInterface, hardware_interface::SensorInterface)
