import math

from ugv_rover_bridge.protocol import (
    SERVO_NAMES,
    accel_mps2,
    body_twist,
    bringup_lines,
    choose_host_ipv4,
    camera_torque_command,
    clamp_gimbal,
    gimbal_steady_off,
    led_command,
    oled_host_command,
    gyro_rad_s,
    integrate,
    limit_twist,
    robot_track,
    roarm_commands,
    so101_alignment,
    so101_torque_command,
    so101_commands,
    so101_feedback_radians,
    so101_radians_to_steps,
    so101_steps_to_radians,
    wheel_step_m,
)


def test_track_follows_chassis():
    assert robot_track(2, 0.0) == 0.172
    assert robot_track(1, 0.0) == 0.125
    assert robot_track(3, 0.2) == 0.2


def test_straight_odometry_is_forward_metres():
    dl, dr = wheel_step_m(10, 10, 0, 0)
    x, y, yaw = integrate(0.0, 0.0, 0.0, dl, dr, 0.172)
    assert abs(x - 0.1) < 1e-12
    assert y == 0.0
    assert yaw == 0.0


def test_spin_uses_the_track():
    dl, dr = wheel_step_m(-8.6, 8.6, 0, 0)
    x, y, yaw = integrate(0.0, 0.0, 0.0, dl, dr, 0.172)
    assert abs(x) < 1e-12
    assert abs(y) < 1e-12
    assert abs(yaw - 1.0) < 1e-12


def test_twist_matches_wheel_speeds():
    linear, angular = body_twist(0.2, 0.4, 0.2)
    assert abs(linear - 0.3) < 1e-12
    assert abs(angular - 1.0) < 1e-12


def test_over_limit_twist_is_scaled_and_keeps_curvature():
    linear, angular, limited = limit_twist(3.0, 0.0, 0.172, 2.0)
    assert limited
    assert abs(linear - 2.0) < 1e-9
    assert angular == 0.0
    linear, angular, limited = limit_twist(0.2, 0.1, 0.172, 2.0)
    assert limited is False
    assert linear == 0.2


def test_gravity_count_from_the_sample_packet():
    assert abs(accel_mps2(8192, 8192.0) - 9.80665) < 1e-9
    assert 9.5 < accel_mps2(8306, 8192.0) < 10.1
    assert abs(gyro_rad_s(16.4, 16.4) - math.radians(1.0)) < 1e-9


def _identity():
    return so101_alignment([1, 1, 1, 1, 1, 1], [0.0] * 6)


def test_so101_zero_is_the_driver_homing_step():
    signs, offsets = _identity()
    assert so101_radians_to_steps(0.0, 1, 0.0) == (2047, False)
    assert abs(so101_steps_to_radians(2047, 1, 0.1) - 0.1) < 1e-12
    assert abs(so101_steps_to_radians(2047 + 1024, 1, 0.0) - math.pi / 2) < 1e-12
    forward = so101_steps_to_radians(2047 + 1024, 1, 0.0)
    mirrored = so101_steps_to_radians(2047 + 1024, -1, 0.0)
    assert abs(forward + mirrored) < 1e-12
    for sign in (1, -1):
        for radians in (-1.9, -0.3, 0.0, 0.7, 1.8):
            steps, limited = so101_radians_to_steps(radians, sign, 0.0)
            assert limited is False
            back = so101_steps_to_radians(steps, sign, 0.0)
            assert abs(back - radians) < 2.0 * math.pi / 4096.0
    name, angle = so101_feedback_radians(1, 2047, signs, offsets)
    assert name == "shoulder_pan"
    assert angle == 0.0
    assert so101_feedback_radians(8, 2047, signs, offsets) is None


def test_so101_prefix_is_one_command_and_a_gap_is_not():
    signs, offsets = _identity()
    full, clamped = so101_commands(
        {
            "shoulder_pan": 0.0,
            "shoulder_lift": 0.0,
            "elbow_flex": 0.0,
            "wrist_flex": 0.0,
            "wrist_roll": 0.0,
            "gripper": 0.0,
        },
        400,
        20,
        signs,
        offsets,
    )
    assert clamped == []
    assert full == [{"T": 507, "pos": [2047, 2047, 2047, 2047, 2047, 2047], "spd": 400, "acc": 20}]
    gripper, _clamped = so101_commands({"gripper": 0.0}, 400, 20, signs, offsets)
    assert gripper == [{"T": 506, "id": 6, "pos": 2047, "spd": 400, "acc": 20}]
    gapped, _clamped = so101_commands(
        {"shoulder_pan": 0.0, "elbow_flex": 0.0}, 400, 20, signs, offsets
    )
    assert [line["T"] for line in gapped] == [506, 506]
    assert [line["pos"] for line in gapped] == [2047, 2047]


def test_roarm_all_four_is_t102():
    lines = roarm_commands(
        {"roarm_base": 0.0, "roarm_shoulder": 0.1, "roarm_elbow": 0.2, "roarm_hand": 0.3},
        0,
        10,
    )
    assert lines[0]["T"] == 102
    assert lines[0]["elbow"] == 0.2


def test_bus_id_1_is_the_so101_shoulder():
    assert SERVO_NAMES[1] == "shoulder_pan"
    assert SERVO_NAMES[7] == "camera_tilt"
    assert SERVO_NAMES[8] == "camera_pan"
    assert 11 not in SERVO_NAMES


def test_headlights_use_one_pwm_on_both_channels():
    assert led_command(255) == {"T": 132, "IO4": 255, "IO5": 255}
    assert led_command(0) == {"T": 132, "IO4": 0, "IO5": 0}
    assert led_command(-4)["IO4"] == 0
    assert led_command(400)["IO5"] == 255


def test_bottom_and_camera_lights_are_independent():
    assert led_command(255, 0) == {"T": 132, "IO4": 255, "IO5": 0}
    assert led_command(0, 128) == {"T": 132, "IO4": 0, "IO5": 128}
    assert led_command(300, -1) == {"T": 132, "IO4": 255, "IO5": 0}


def test_oled_host_prefers_the_default_route():
    addresses = {
        "lo": "127.0.0.1",
        "docker0": "172.17.0.1",
        "eth0": "10.0.0.5",
        "wlan0": "192.168.1.42",
    }
    assert choose_host_ipv4(addresses, "wlan0") == ("192.168.1.42", "wlan0")
    assert choose_host_ipv4(addresses, "docker0") == ("192.168.1.42", "wlan0")
    assert choose_host_ipv4({"eth0": "10.0.0.5", "lo": "127.0.0.1"}, "") == ("10.0.0.5", "eth0")
    assert choose_host_ipv4({"end0": "10.1.1.8"}, "") == ("10.1.1.8", "end0")
    assert choose_host_ipv4({"lo": "127.0.0.1", "docker0": "172.17.0.1"}, "lo") == ("", "")
    assert choose_host_ipv4({"tailscale0": "100.64.0.2"}, "tailscale0") == ("100.64.0.2", "tailscale0")
    assert oled_host_command("192.168.1.42", "wlan0") == {
        "T": 32,
        "ip": "192.168.1.42",
        "iface": "wlan0",
    }
    assert oled_host_command("", "wlan0")["ip"] == ""
    assert len(oled_host_command("10.0.0.1", "a" * 40)["iface"]) == 16


def test_camera_torque_is_the_pan_and_tilt_servos():
    assert camera_torque_command() == [
        {"T": 508, "id": 7, "cmd": 1},
        {"T": 508, "id": 8, "cmd": 1},
    ]
    assert gimbal_steady_off() == {"T": 137, "s": 0, "y": 0}
    assert so101_torque_command(True) == {"T": 508, "cmd": 1}
    assert so101_torque_command(False) == {"T": 508, "cmd": 0}
    assert camera_torque_command(False) == [
        {"T": 508, "id": 7, "cmd": 0},
        {"T": 508, "id": 8, "cmd": 0},
    ]


def test_gimbal_clamp_and_bringup():
    pan, tilt, clamped = clamp_gimbal(200.0, -40.0)
    assert (pan, tilt, clamped) == (180.0, -30.0, True)
    lines = bringup_lines(2, 0, 5)
    assert lines[0] == {"T": 900, "main": 2, "module": 0}
    assert lines[2] == {"T": 142, "cmd": 20}
    assert lines[-1] == {"T": 1, "L": 0.0, "R": 0.0}
