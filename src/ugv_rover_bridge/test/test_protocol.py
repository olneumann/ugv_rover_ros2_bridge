import math

from ugv_rover_bridge.protocol import (
    SERVO_NAMES,
    accel_mps2,
    body_twist,
    bringup_lines,
    clamp_gimbal,
    gyro_rad_s,
    integrate,
    limit_twist,
    robot_track,
    roarm_commands,
    so101_commands,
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


def test_so101_prefix_is_one_command_and_a_gap_is_not():
    full = so101_commands(
        {
            "shoulder_pan": 180,
            "shoulder_lift": 180,
            "elbow_flex": 180,
            "wrist_flex": 180,
            "wrist_roll": 180,
            "gripper": 90,
        },
        400,
        20,
    )
    assert full == [
        {"T": 507, "deg": [180, 180, 180, 180, 180, 90], "spd": 400, "acc": 20}
    ]
    gripper = so101_commands({"gripper": 90}, 400, 20)
    assert gripper == [{"T": 506, "id": 6, "deg": 90, "spd": 400, "acc": 20}]
    gapped = so101_commands({"shoulder_pan": 180, "elbow_flex": 90}, 400, 20)
    assert [line["T"] for line in gapped] == [506, 506]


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


def test_gimbal_clamp_and_bringup():
    pan, tilt, clamped = clamp_gimbal(200.0, -40.0)
    assert (pan, tilt, clamped) == (180.0, -30.0, True)
    lines = bringup_lines(2, 0, 5)
    assert lines[0] == {"T": 900, "main": 2, "module": 0}
    assert lines[2] == {"T": 142, "cmd": 20}
    assert lines[-1] == {"T": 1, "L": 0.0, "R": 0.0}
