from unittest.mock import Mock

import telemetry
from telemetry import Actuators, NavSat, Telemetry


def test_x500_samples_and_timeout(monkeypatch):
    node = Mock()
    monkeypatch.setattr(telemetry, "Node", lambda: node)
    monkeypatch.setenv("X500_MODEL", "x500_mono_cam_0")
    clock = Mock(return_value=10)
    monkeypatch.setattr(telemetry.time, "monotonic", clock)
    data = Telemetry()
    node.subscribe.assert_called_once_with(
        Actuators, "/x500_mono_cam_0/command/motor_speed", data.on_motors)
    gps = "/world/baylands/model/x500_mono_cam_0/link/base_link/sensor/navsat_sensor/navsat"
    node.topic_list.return_value = [gps, gps.replace("cam_0", "cam_1")]
    data.discover()
    node.subscribe.assert_called_with(NavSat, gps, data.on_nav)
    data.on_nav(NavSat(altitude=42, latitude_deg=12, longitude_deg=-25,
                       velocity_east=3, velocity_north=4, velocity_up=10))
    data.on_motors(Actuators(velocity=[100, 150, 200, 250]))
    assert list(data.readings()) == [
        ("42.0 m", "5.00 m/s", "12.000000°", "-25.000000°"),
        ("100", "150", "200", "250"),
    ]
    clock.return_value = 14
    assert list(data.readings()) == [("—",) * 4] * 2
    node.topic_list.return_value = []
    data.discover()
    node.unsubscribe.assert_called_once_with(gps)
