"""JSON command and telemetry math for the UGV Rover ESP32 firmware.

The wire format is one JSON object per line at 115200 8N1. Distances on the
wire for wheel travel are centimetres. Twist uses metres and radians.
"""

import math

# main id -> (name, track metres). Wheel diameter is applied on the ESP.
ROBOTS = {
    1: ("RaspRover", 0.125),
    2: ("UGV Rover", 0.172),
    3: ("UGV Beast", 0.141),
}

STANDARD_GRAVITY = 9.80665
ODOM_JUMP_M = 0.5

# Joint order matches the SO-101 driver and URDF, then the gripper.
SO101 = {
    "shoulder_pan": 1,
    "shoulder_lift": 2,
    "elbow_flex": 3,
    "wrist_flex": 4,
    "wrist_roll": 5,
    "gripper": 6,
}
# STS3215 counts per turn, and the LeRobot homing step the driver calls zero
# before the per-joint sign and offset. q = sign * (steps - 2047) * 2π / 4096 + offset.
STS_RESOLUTION = 4096
HOMING_STEPS = 2047.0
ROARM = {
    "roarm_base": 1,
    "roarm_shoulder": 2,
    "roarm_elbow": 3,
    "roarm_hand": 4,
}
CAMERA = {
    "camera_tilt": 7,
    "camera_pan": 8,
}
# Servo bus IDs. RoArm logical joints are 1..4 on T:101, but the servos are IDs 11..15.
# T:505 for the arm is IDs 1..6. IDs 7 and 8 are the camera, but their T:505
# degrees are the raw servo frame, not the pan-tilt frame used by T:133.
SERVO_NAMES = {sid: name for name, sid in {**SO101, **CAMERA}.items()}
SO101_BY_ID = {sid: name for name, sid in SO101.items()}

KNOWN_JOINTS = set(SO101) | set(ROARM) | set(CAMERA)


def so101_alignment(signs, offsets):
    """Six signs of -1 or 1 and six offsets, in SO-101 joint order."""
    signs = tuple(int(value) for value in signs)
    offsets = tuple(float(value) for value in offsets)
    if len(signs) != 6 or len(offsets) != 6 or any(sign not in (-1, 1) for sign in signs):
        raise ValueError(
            "so101 alignment needs six signs of -1 or 1 and six offsets in radians"
        )
    return signs, offsets


def _round_half_away(value):
    """Match the SO-101 driver's f64::round: halves go away from zero."""
    if value >= 0.0:
        return int(math.floor(value + 0.5))
    return int(math.ceil(value - 0.5))


def so101_steps_to_radians(steps, sign, offset):
    return sign * (float(steps) - HOMING_STEPS) * math.tau / STS_RESOLUTION + offset


def so101_degrees_to_steps(degrees):
    """Invert the firmware's ``deg = pos * 360 / 4096`` when a reply has no ``pos``."""
    return _round_half_away(float(degrees) * STS_RESOLUTION / 360.0)


def so101_radians_to_steps(radians, sign, offset):
    """Encoder goal for a URDF joint angle. Clamped to the servo's 0..4095."""
    raw = _round_half_away(
        sign * (float(radians) - float(offset)) * STS_RESOLUTION / math.tau + HOMING_STEPS
    )
    steps = min(4095, max(0, raw))
    return steps, steps != raw


def so101_feedback_radians(servo_id, steps, signs, offsets):
    """URDF radians for one SO-101 servo. Camera IDs are left to the pan-tilt stream."""
    name = SO101_BY_ID.get(int(servo_id))
    if name is None:
        return None
    index = int(servo_id) - 1
    return name, so101_steps_to_radians(int(steps), signs[index], offsets[index])


def robot_track(main, track_override):
    if main not in ROBOTS:
        raise ValueError(f"main must be 1, 2, or 3, got {main}")
    if track_override and track_override > 0.0:
        return float(track_override)
    return ROBOTS[main][1]


def limit_twist(linear_x, angular_z, track, limit):
    """Scale a body twist so neither wheel exceeds ``limit`` metres per second.

    The firmware drops the whole command when a wheel would leave ±limit, and
    the previous setpoints stay. Scaling keeps the curvature and still moves.
    """
    left = linear_x - angular_z * track / 2.0
    right = linear_x + angular_z * track / 2.0
    peak = max(abs(left), abs(right))
    if peak > limit > 0.0:
        scale = limit / peak
        return linear_x * scale, angular_z * scale, True
    return linear_x, angular_z, False


def integrate(x, y, yaw, dl, dr, track):
    """Integrate one differential-drive step. ``dl`` and ``dr`` are metres."""
    ds = (dl + dr) / 2.0
    dth = (dr - dl) / track
    mid = yaw + dth / 2.0
    x += ds * math.cos(mid)
    y += ds * math.sin(mid)
    yaw += dth
    return x, y, yaw


def wheel_step_m(odl_cm, odr_cm, prev_odl_cm, prev_odr_cm):
    dl = (odl_cm - prev_odl_cm) / 100.0
    dr = (odr_cm - prev_odr_cm) / 100.0
    return dl, dr


def body_twist(left_mps, right_mps, track):
    linear_x = (left_mps + right_mps) / 2.0
    angular_z = (right_mps - left_mps) / track
    return linear_x, angular_z


def wrap_angle(yaw):
    return math.atan2(math.sin(yaw), math.cos(yaw))


def accel_mps2(counts, lsb_per_g):
    return (counts / lsb_per_g) * STANDARD_GRAVITY


def gyro_rad_s(counts, lsb_per_dps):
    return (counts / lsb_per_dps) * math.pi / 180.0


def mag_tesla(counts, tesla_per_count):
    return counts * tesla_per_count


def yaw_to_quat(yaw):
    half = yaw * 0.5
    return 0.0, 0.0, math.sin(half), math.cos(half)


def clamp_gimbal(pan_deg, tilt_deg):
    pan = min(180.0, max(-180.0, pan_deg))
    tilt = min(90.0, max(-30.0, tilt_deg))
    return pan, tilt, (pan != pan_deg or tilt != tilt_deg)


def so101_commands(name_to_rad, speed, acc, signs, offsets):
    """One T:507 when the goals are a prefix of IDs 1..n, otherwise T:506 each.

    Goals are URDF radians. The wire field is encoder ticks, the same goal the
    SO-101 driver writes. Returns the lines and the joint names that had to be
    clamped into 0..4095.
    """
    present = {}
    clamped = []
    for name, radians in name_to_rad.items():
        if name not in SO101:
            continue
        index = SO101[name] - 1
        steps, limited = so101_radians_to_steps(radians, signs[index], offsets[index])
        present[SO101[name]] = steps
        if limited:
            clamped.append(name)
    if not present:
        return [], clamped
    ids = sorted(present)
    if ids == list(range(1, ids[-1] + 1)):
        lines = [{"T": 507, "pos": [present[i] for i in ids], "spd": int(speed), "acc": int(acc)}]
    else:
        lines = [
            {"T": 506, "id": i, "pos": present[i], "spd": int(speed), "acc": int(acc)} for i in ids
        ]
    return lines, clamped


def roarm_commands(name_to_rad, speed, acc):
    present = {ROARM[name]: rad for name, rad in name_to_rad.items() if name in ROARM}
    if not present:
        return []
    if set(present) == {1, 2, 3, 4}:
        return [
            {
                "T": 102,
                "base": present[1],
                "shoulder": present[2],
                "elbow": present[3],
                "hand": present[4],
                "spd": int(speed),
                "acc": int(acc),
            }
        ]
    return [
        {"T": 101, "joint": i, "rad": present[i], "spd": int(speed), "acc": int(acc)}
        for i in sorted(present)
    ]


def gimbal_command(pan_deg, tilt_deg, speed, acc):
    return {
        "T": 133,
        "X": pan_deg,
        "Y": tilt_deg,
        "SPD": int(speed),
        "ACC": int(acc),
    }


def gimbal_steady_off():
    """``T:137`` with steady mode off.

    While steady mode is on, the pan-tilt poll writes pan 0 and a tilt near 0
    on every loop. A ``T:133`` pose then only twitches before that poll
    recentres the head. This line stops that poll. ``T:133`` on a newer
    firmware also clears the flag.
    """
    return {"T": 137, "s": 0, "y": 0}


def so101_torque_command(enable):
    """``T:508`` for SO-101 IDs 1..6. The camera servos stay as they were."""
    return {"T": 508, "cmd": 1 if enable else 0}


def camera_torque_command(enable=True):
    """``T:508`` for tilt ID 7 and pan ID 8.

    SRAM torque enable comes up at 0. ``T:133`` writes a goal and does not turn
    torque on, so the head stays where it is until these two lines. ``enable``
    false releases those two servos and leaves the arm alone.
    """
    cmd = 1 if enable else 0
    return [
        {"T": 508, "id": CAMERA["camera_tilt"], "cmd": cmd},
        {"T": 508, "id": CAMERA["camera_pan"], "cmd": cmd},
    ]


_VIRTUAL_PREFIXES = ("docker", "br-", "veth", "virbr")
_PREFERRED_IFACES = ("wlan0", "eth0", "end0")


def _real_iface(name):
    return bool(name) and name != "lo" and not name.startswith(_VIRTUAL_PREFIXES)


def choose_host_ipv4(addresses, default_iface=""):
    """One IPv4 and its interface name for the OLED.

    ``addresses`` maps an interface name to an IPv4 string. The default-route
    interface wins when it is a real NIC. Otherwise wlan0, then eth0, then
    end0, then any remaining non-virtual interface.
    """
    usable = {
        name: ip for name, ip in addresses.items() if _real_iface(name) and ip
    }
    if default_iface in usable:
        return usable[default_iface], default_iface
    for name in _PREFERRED_IFACES:
        if name in usable:
            return usable[name], name
    if not usable:
        return "", ""
    name = sorted(usable)[0]
    return usable[name], name


def oled_host_command(ip, iface):
    """``T:32``. An empty ip clears the Pi page on the OLED."""
    return {"T": 32, "ip": ip or "", "iface": (iface or "")[:16]}


def led_command(io4, io5=None):
    """``T:132``. PWM 0 off through 255 full.

    IO4 is the rover bottom lights. IO5 is the camera light. One argument
    still writes that PWM to both, which is what a single headlight command did.
    """
    bottom = min(255, max(0, int(io4)))
    camera = bottom if io5 is None else min(255, max(0, int(io5)))
    return {"T": 132, "IO4": bottom, "IO5": camera}


def read_host_ipv4():
    """IPv4 of this machine. The container uses the host network, so this is the Pi."""
    import fcntl
    import socket
    import struct

    addresses = {}
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        for _index, name in socket.if_nameindex():
            try:
                packed = fcntl.ioctl(
                    sock.fileno(),
                    0x8915,  # SIOCGIFADDR
                    struct.pack("256s", name[:15].encode("ascii", "replace")),
                )
            except OSError:
                continue
            addresses[name] = socket.inet_ntoa(packed[20:24])
    finally:
        sock.close()
    return choose_host_ipv4(addresses, _default_route_iface())


def _default_route_iface():
    best_name = ""
    best_metric = None
    try:
        handle = open("/proc/net/route", encoding="ascii", errors="replace")
    except OSError:
        return ""
    with handle:
        next(handle, None)
        for line in handle:
            fields = line.split()
            if len(fields) < 7 or fields[1] != "00000000":
                continue
            try:
                metric = int(fields[6])
            except ValueError:
                metric = 0
            if best_metric is None or metric < best_metric:
                best_metric = metric
                best_name = fields[0]
    return best_name


def bringup_lines(main, module, feedback_period_ms):
    """Lines sent once after the port opens. Each is its own UART write."""
    period = int(feedback_period_ms)
    if period < 20:
        period = 20
    return [
        {"T": 900, "main": int(main), "module": int(module)},
        {"T": 131, "cmd": 1},
        {"T": 142, "cmd": period},
        {"T": 143, "cmd": 0},
        {"T": 300, "mode": 0, "mac": "00:00:00:00:00:00"},
        {"T": 1, "L": 0.0, "R": 0.0},
    ]
