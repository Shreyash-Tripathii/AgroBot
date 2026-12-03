#!/usr/bin/env python3
"""Print checked readings from the ultrasonic ESP32-C3: python3 read_ultra.py [port]"""
import sys


def parse(line):
    """'$US,seq,mm1,mm2,mm3*CS' -> [seq, mm1, mm2, mm3], or None for boot noise / corrupt lines."""
    try:
        body, cs = line.strip().split('$', 1)[1].split('*')
        check = 0
        for c in body:
            check ^= ord(c)
        tag, *values = body.split(',')
        if tag != 'US' or len(values) != 4 or check != int(cs, 16):
            return None
        return [int(v) for v in values]
    except (IndexError, ValueError):
        return None


assert parse('boot junk$US,0,100,-1,250*2C\r\n') == [0, 100, -1, 250] and parse('$US,0,101,-1,250*2C') is None
# stable name, so it never gets mixed up with another USB serial device
PORTS = '/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_*'

if __name__ == '__main__':
    import glob

    import serial
    with serial.Serial(sys.argv[1] if len(sys.argv) > 1 else (glob.glob(PORTS) or ['/dev/ttyACM0'])[0], 115200, timeout=1) as port:
        while True:
            raw = port.readline().decode('ascii', 'replace')
            reading = parse(raw)
            if reading:
                print('seq %d   s1 %d mm   s2 %d mm   s3 %d mm' % tuple(reading))
            elif raw:
                print('ignored:', raw.strip()[:60])
