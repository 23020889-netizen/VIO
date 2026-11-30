"""Kiểm thử bộ thu IMU: phân tích gói firmware, khoá đơn vị, chọn nguồn Xsens, dò cổng trên Jetson."""
import os
import sys
from types import SimpleNamespace
from unittest import mock

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from vio_system import imu_stream  # noqa: E402
from vio_system.imu_stream import ImuStream  # noqa: E402


def test_parse_firmware_lines_old_and_new_precision():
    s = ImuStream(port="none")
    old = "[PX4_EKF] R:  -9.2° P:  -9.1° Y: -80.3° | Acc:[ -0.11, -0.03,  9.79] | Gyr:[ -0.7,  0.2,  0.0] (OPTIMAL)"
    new = "[Xsens  ] R:   1.0° P:   2.0° Y:   3.0° | Acc:[  0.123, -0.045,  9.812] | Gyr:[   0.25,  -1.50,   0.03]"
    a = s._parse_line(old)
    b = s._parse_line(new)
    assert a[0] == "PX4_EKF" and a[6] == 9.79
    assert b[0] == "Xsens" and b[4:7] == (0.123, -0.045, 9.812) and b[7:10] == (0.25, -1.5, 0.03)


def test_parse_esp32c6_xsens_only_firmware_line():
    """Định dạng của firmware/esp32c6/esp32c6.ino (nhánh main, chỉ đọc Xsens)."""
    s = ImuStream(port="none")
    line = "[Xsens] R:  1.25 P: -0.40 Y: 45.10 | Acc:[ 0.012,-0.005, 9.810] | Gyr:[  0.10, -0.05,  0.02]"
    p = s._parse_line(line)
    assert p == ("Xsens", 1.25, -0.40, 45.10, 0.012, -0.005, 9.810, 0.10, -0.05, 0.02)
    assert s._parse_line("[ESP32C6] Xsens MTi-3 Reader Ready.") is None
    assert s._parse_line("[Xsens] Waiting for Xbus packets on UART1...") is None
    # Chỉ có gói Xsens -> chế độ auto chọn Xsens ngay, không phải chờ PX4_EKF
    assert s._select_tag({"Xsens": 0.0}, 0.01) == "Xsens"


def test_accel_unit_latched_once():
    s = ImuStream(port="none")
    for _ in range(19):
        assert s._accel_scale(np.array([0.0, 0.0, 9.8])) is None
    assert s._accel_scale(np.array([0.0, 0.0, 9.8])) == 1.0
    # Mẫu |a| ~ 1.2 m/s^2 (rơi tự do một phần) KHÔNG được nhân 9.8 như bản cũ
    assert s._accel_scale(np.array([0.0, 0.0, 1.2])) == 1.0

    g = ImuStream(port="none")
    for _ in range(20):
        g._accel_scale(np.array([0.0, 0.0, 1.0]))
    assert g.accel_scale == 9.80665


def test_source_selection():
    s = ImuStream(port="none", source="auto")
    assert s._select_tag({}, 0.2) == "__wait__"
    assert s._select_tag({"PX4_EKF": 0.0}, 0.5) == "__wait__"
    assert s._select_tag({"PX4_EKF": 0.0}, 2.0) == "PX4_EKF"
    assert s._select_tag({"PX4_EKF": 0.0, "Xsens": 0.1}, 0.5) == "Xsens"
    assert ImuStream(port="none", source="px4_ekf")._select_tag({"Xsens": 0}, 9) == "PX4_EKF"


def test_port_detection_skips_jetson_onboard_uart():
    ports = [
        SimpleNamespace(device="/dev/ttyS0", description="ttyS0", hwid="n/a", vid=None),
        SimpleNamespace(device="/dev/ttyTHS1", description="ttyTHS1", hwid="n/a", vid=None),
        SimpleNamespace(device="/dev/ttyACM0", description="USB JTAG/serial debug unit", hwid="USB VID:PID=303A:1001", vid=0x303A),
    ]
    with mock.patch.object(imu_stream.serial.tools.list_ports, "comports", return_value=ports):
        assert ImuStream.find_available_port() == "/dev/ttyACM0"
    with mock.patch.object(imu_stream.serial.tools.list_ports, "comports", return_value=ports[:2]):
        assert ImuStream.find_available_port() is None


def test_get_between_half_open():
    s = ImuStream(port="none")
    for t in (1.0, 2.0, 3.0):
        s.samples.append(imu_stream.ImuSample(t, np.zeros(3), np.zeros(3), np.zeros(3)))
    assert [x.timestamp for x in s.get_between(1.0, 3.0)] == [2.0, 3.0]
