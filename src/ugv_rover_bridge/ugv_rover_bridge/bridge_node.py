"""Own the ESP32 UART and publish the UGV Rover telemetry as ROS 2 messages."""

import json
import math
import os
import queue
import threading
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, Imu, JointState, MagneticField
from std_msgs.msg import Bool, String, UInt8
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

import serial

from ugv_rover_bridge.clip import ClipPlayer
from ugv_rover_bridge.protocol import (
    KNOWN_JOINTS,
    ODOM_JUMP_M,
    ROBOTS,
    ROARM,
    SO101,
    accel_mps2,
    body_twist,
    bringup_lines,
    camera_torque_command,
    so101_torque_command,
    clamp_gimbal,
    gimbal_command,
    gimbal_steady_off,
    gyro_rad_s,
    led_command,
    integrate,
    limit_twist,
    mag_tesla,
    oled_host_command,
    read_host_ipv4,
    robot_track,
    roarm_commands,
    so101_alignment,
    so101_commands,
    so101_degrees_to_steps,
    so101_feedback_radians,
    wheel_step_m,
    wrap_angle,
    yaw_to_quat,
)

SENSOR_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST, depth=5, reliability=ReliabilityPolicy.BEST_EFFORT
)
STATE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE
)


class UgvBridge(Node):
    def __init__(self):
        super().__init__("ugv_bridge")
        self._declare()
        self._running = True
        self._shut = False
        self._estop = False
        self._wheels_held = True
        self._reader_failed = False
        self._seen_feedback = False
        self._last_feedback = time.monotonic()
        self._last_cmd = None
        self._write_lock = threading.Lock()
        self._rx = queue.Queue(maxsize=200)
        self._ser = None
        self._thread = None

        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._prev_wheels = None
        self._last_twist = (0.0, 0.0)
        self._last_repeat = 0.0
        self._joints = {}
        self._pan_deg = 0.0
        self._tilt_deg = 0.0
        self._so101_torque = False
        self._gimbal_torque = False
        # True until a switch message says otherwise, so the first goal still
        # enables torque when no controller is publishing the switches.
        self._so101_allowed = True
        self._gimbal_allowed = True
        self._bottom_light = 0
        self._camera_light = 0

        main = int(self.get_parameter("main").value)
        module = int(self.get_parameter("module").value)
        if module not in (0, 1, 2):
            raise ValueError("module must be 0, 1, or 2")
        self._main = main
        self._module = module
        self._track = robot_track(main, float(self.get_parameter("track").value))
        self._wheel_limit = float(self.get_parameter("wheel_limit_mps").value)
        self._cmd_timeout = float(self.get_parameter("cmd_vel_timeout").value)
        self._publish_tf = bool(self.get_parameter("publish_tf").value)
        self._odom_frame = str(self.get_parameter("odom_frame").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        self._servo_speed = int(self.get_parameter("servo_speed").value)
        self._servo_acc = int(self.get_parameter("servo_acc").value)
        self._so101_signs, self._so101_offsets = so101_alignment(
            self.get_parameter("so101_signs").value,
            self.get_parameter("so101_offsets_rad").value,
        )
        self._gimbal_speed = int(self.get_parameter("gimbal_speed").value)
        self._gimbal_acc = int(self.get_parameter("gimbal_acc").value)
        self._release = bool(self.get_parameter("release_servos_on_shutdown").value)
        self._accel_lsb = float(self.get_parameter("accel_lsb_per_g").value)
        self._gyro_lsb = float(self.get_parameter("gyro_lsb_per_dps").value)
        self._mag_scale = float(self.get_parameter("mag_tesla_per_count").value)
        period_ms = int(self.get_parameter("feedback_period_ms").value)

        self._odom_pub = self.create_publisher(
            Odometry, self.get_parameter("odom_topic").value, STATE_QOS
        )
        self._imu_pub = self.create_publisher(Imu, self.get_parameter("imu_topic").value, SENSOR_QOS)
        self._mag_pub = self.create_publisher(
            MagneticField, self.get_parameter("mag_topic").value, SENSOR_QOS
        )
        self._bat_pub = self.create_publisher(
            BatteryState, self.get_parameter("battery_topic").value, STATE_QOS
        )
        self._joint_pub = self.create_publisher(
            JointState, self.get_parameter("joint_states_topic").value, STATE_QOS
        )
        if self._publish_tf:
            self._tf = TransformBroadcaster(self)

        self._open_serial()
        self.create_timer(0.02, self._drain)
        self._thread = threading.Thread(target=self._read_loop, name="ugv_uart", daemon=True)
        self._thread.start()
        self._bringup(period_ms)
        self._host_shown = None
        self._host_sent = 0.0
        self._refresh_oled_host()
        self.create_timer(5.0, self._refresh_oled_host)

        self.create_subscription(
            Twist, self.get_parameter("cmd_vel_topic").value, self._on_cmd_vel, STATE_QOS
        )
        self.create_subscription(
            JointState,
            self.get_parameter("joint_goals_topic").value,
            self._on_joint_goals,
            STATE_QOS,
        )
        self.create_subscription(
            UInt8, self.get_parameter("lights_topic").value, self._on_lights, STATE_QOS
        )
        self.create_subscription(
            UInt8,
            self.get_parameter("camera_light_topic").value,
            self._on_camera_light,
            STATE_QOS,
        )
        self._clip = ClipPlayer(str(self.get_parameter("light_sound").value))
        self.create_subscription(
            String, self.get_parameter("sound_topic").value, self._on_sound, STATE_QOS
        )
        self.create_subscription(
            Bool,
            self.get_parameter("so101_torque_topic").value,
            self._on_so101_torque,
            STATE_QOS,
        )
        self.create_subscription(
            Bool,
            self.get_parameter("gimbal_torque_topic").value,
            self._on_gimbal_torque,
            STATE_QOS,
        )
        self.create_service(Trigger, "~/stop", self._on_stop)
        self.create_service(Trigger, "~/estop", self._on_estop)
        self.create_service(Trigger, "~/clear_estop", self._on_clear_estop)
        self.create_timer(0.05, self._watch_cmd)
        poll = float(self.get_parameter("servo_poll_period").value)
        if poll > 0.0:
            self.create_timer(poll, self._poll_servos)

        name = ROBOTS[main][0]
        self.get_logger().info(
            f"{name} module {module} track {self._track:.3f} m on "
            f"{self.get_parameter('serial_port').value}"
        )

    def _declare(self):
        text = (
            ("serial_port", "/dev/ttyAMA0"),
            ("odom_frame", "odom"),
            ("base_frame", "base_link"),
            ("cmd_vel_topic", "/cmd_vel"),
            ("odom_topic", "/odom"),
            ("imu_topic", "/imu"),
            ("mag_topic", "/imu/mag"),
            ("battery_topic", "/battery"),
            ("joint_states_topic", "/joint_states"),
            ("joint_goals_topic", "/joint_goals"),
            ("lights_topic", "/lights"),
            ("camera_light_topic", "/camera_light"),
            ("sound_topic", "/sound"),
            ("light_sound", "/opt/ugv_sounds/rover_detected.mp3"),
            ("so101_torque_topic", "/so101_torque"),
            ("gimbal_torque_topic", "/gimbal_torque"),
        )
        for name, default in text:
            self.declare_parameter(name, default)
        ints = (
            ("baud", 115200),
            ("main", 2),
            ("module", 2),
            ("feedback_period_ms", 50),
            ("servo_speed", 2000),
            ("servo_acc", 80),
            ("gimbal_speed", 120),
            ("gimbal_acc", 32),
        )
        for name, default in ints:
            self.declare_parameter(name, default)
        floats = (
            ("track", 0.0),
            ("wheel_limit_mps", 2.0),
            ("cmd_vel_timeout", 0.5),
            ("servo_poll_period", 0.2),
            ("accel_lsb_per_g", 8192.0),
            ("gyro_lsb_per_dps", 16.4),
            ("mag_tesla_per_count", 1.5e-7),
        )
        for name, default in floats:
            self.declare_parameter(name, default)
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("release_servos_on_shutdown", False)
        self.declare_parameter("so101_signs", [1, 1, 1, 1, 1, 1])
        self.declare_parameter("so101_offsets_rad", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    def _open_serial(self):
        port = str(self.get_parameter("serial_port").value)
        baud = int(self.get_parameter("baud").value)
        last = None
        for attempt in range(1, 31):
            try:
                self._ser = serial.Serial(port, baud, timeout=0.05)
                self._ser.reset_input_buffer()
                return
            except serial.SerialException as exc:
                last = exc
                self.get_logger().warning(f"opening {port} failed ({exc}), retry {attempt}/30")
                time.sleep(1.0)
        raise RuntimeError(f"could not open {port}: {last}")

    def _bringup(self, period_ms):
        for line in bringup_lines(self._main, self._module, period_ms):
            self._send(line)
        self._wheels_held = True
        self.get_logger().info("bring-up sent: chassis, stream, echo off, ESP-NOW drive off, wheels stopped")

    def _refresh_oled_host(self):
        """Tell the ESP this Pi's IPv4 so the OLED can alternate it with the ESP address."""
        try:
            ip, iface = read_host_ipv4()
        except OSError:
            ip, iface = "", ""
        shown = (ip, iface)
        now = time.monotonic()
        if shown == self._host_shown and now - self._host_sent < 30.0:
            return
        self._send(oled_host_command(ip, iface))
        self._host_sent = now
        if shown != self._host_shown:
            if ip:
                self.get_logger().info(f"OLED Pi address {iface} {ip}")
            else:
                self.get_logger().info("OLED Pi address cleared")
            self._host_shown = shown

    def _send(self, obj):
        payload = (json.dumps(obj, separators=(",", ":")) + "\n").encode("ascii")
        with self._write_lock:
            if self._ser is None or not self._ser.is_open:
                return
            self._ser.write(payload)

    def _read_loop(self):
        while self._running:
            try:
                raw = self._ser.readline()
            except (serial.SerialException, OSError, TypeError) as exc:
                if self._running:
                    self.get_logger().error(f"serial read failed: {exc}")
                    self._reader_failed = True
                return
            if not raw:
                continue
            try:
                msg = json.loads(raw.decode("utf-8", errors="replace"))
            except json.JSONDecodeError:
                continue
            if not isinstance(msg, dict) or "T" not in msg:
                continue
            if self._rx.full():
                try:
                    self._rx.get_nowait()
                except queue.Empty:
                    pass
            try:
                self._rx.put_nowait(msg)
            except queue.Full:
                pass

    def _drain(self):
        if self._reader_failed:
            self.get_logger().fatal("ESP serial port failed; exiting so Docker restarts the bridge")
            os._exit(1)
        while True:
            try:
                msg = self._rx.get_nowait()
            except queue.Empty:
                break
            try:
                self._handle(msg)
            except Exception as exc:
                self.get_logger().warning(f"dropped telemetry {msg.get('T')}: {exc}")
        silent = time.monotonic() - self._last_feedback
        if self._seen_feedback and silent > 2.0:
            self.get_logger().warning(
                "no T:1001 from the ESP for 2 s", throttle_duration_sec=5.0
            )

    def _handle(self, msg):
        kind = int(msg["T"])
        if kind == 1001:
            self._on_base(msg)
        elif kind == 505 and "id" in msg and int(msg.get("ok", 1)) == 1:
            # pos is the encoder step the SO-101 driver reads. deg is the raw
            # servo angle, which is a different frame for the camera servos.
            if "pos" in msg:
                steps = int(msg["pos"])
            elif "deg" in msg:
                steps = so101_degrees_to_steps(msg["deg"])
            else:
                return
            feedback = so101_feedback_radians(
                msg["id"], steps, self._so101_signs, self._so101_offsets
            )
            if feedback is not None:
                name, radians = feedback
                self._joints[name] = radians
                self._publish_joints()

    def _on_base(self, msg):
        now = self.get_clock().now().to_msg()
        self._last_feedback = time.monotonic()
        left = float(msg.get("L", 0.0))
        right = float(msg.get("R", 0.0))
        odl = float(msg["odl"])
        odr = float(msg["odr"])
        if self._prev_wheels is None:
            self._prev_wheels = (odl, odr)
        else:
            dl, dr = wheel_step_m(odl, odr, self._prev_wheels[0], self._prev_wheels[1])
            if abs(dl) > ODOM_JUMP_M or abs(dr) > ODOM_JUMP_M:
                self.get_logger().warning(
                    "wheel travel jumped; keeping the current pose",
                    throttle_duration_sec=2.0,
                )
            else:
                self._x, self._y, self._yaw = integrate(self._x, self._y, self._yaw, dl, dr, self._track)
                self._yaw = wrap_angle(self._yaw)
            self._prev_wheels = (odl, odr)

        linear_x, angular_z = body_twist(left, right, self._track)
        self._publish_odom(now, linear_x, angular_z)
        self._publish_imu(now, msg)
        self._publish_mag(now, msg)
        if "v" in msg:
            self._publish_battery(now, float(msg["v"]) / 100.0)
        self._update_stream_joints(msg)
        if not self._seen_feedback:
            self._seen_feedback = True
            volts = float(msg.get("v", 0.0)) / 100.0
            self.get_logger().info(f"ESP stream up, battery {volts:.2f} V")

    def _publish_odom(self, stamp, linear_x, angular_z):
        qx, qy, qz, qw = yaw_to_quat(self._yaw)
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self._odom_frame
        msg.child_frame_id = self._base_frame
        msg.pose.pose.position.x = self._x
        msg.pose.pose.position.y = self._y
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.pose.covariance[0] = 0.05
        msg.pose.covariance[7] = 0.05
        msg.pose.covariance[14] = 1e6
        msg.pose.covariance[21] = 1e6
        msg.pose.covariance[28] = 1e6
        msg.pose.covariance[35] = 0.1
        msg.twist.twist.linear.x = linear_x
        msg.twist.twist.angular.z = angular_z
        msg.twist.covariance[0] = 0.02
        msg.twist.covariance[35] = 0.05
        self._odom_pub.publish(msg)
        if self._publish_tf:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self._odom_frame
            tf.child_frame_id = self._base_frame
            tf.transform.translation.x = self._x
            tf.transform.translation.y = self._y
            tf.transform.rotation.x = qx
            tf.transform.rotation.y = qy
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self._tf.sendTransform(tf)

    def _publish_imu(self, stamp, msg):
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self._base_frame
        imu.orientation_covariance[0] = -1.0
        imu.angular_velocity.x = gyro_rad_s(float(msg.get("gx", 0.0)), self._gyro_lsb)
        imu.angular_velocity.y = gyro_rad_s(float(msg.get("gy", 0.0)), self._gyro_lsb)
        imu.angular_velocity.z = gyro_rad_s(float(msg.get("gz", 0.0)), self._gyro_lsb)
        if self._module == 1:
            imu.linear_acceleration_covariance[0] = -1.0
        else:
            imu.linear_acceleration.x = accel_mps2(float(msg.get("ax", 0.0)), self._accel_lsb)
            imu.linear_acceleration.y = accel_mps2(float(msg.get("ay", 0.0)), self._accel_lsb)
            imu.linear_acceleration.z = accel_mps2(float(msg.get("az", 0.0)), self._accel_lsb)
        self._imu_pub.publish(imu)

    def _publish_mag(self, stamp, msg):
        mag = MagneticField()
        mag.header.stamp = stamp
        mag.header.frame_id = self._base_frame
        mag.magnetic_field.x = mag_tesla(float(msg.get("mx", 0.0)), self._mag_scale)
        mag.magnetic_field.y = mag_tesla(float(msg.get("my", 0.0)), self._mag_scale)
        mag.magnetic_field.z = mag_tesla(float(msg.get("mz", 0.0)), self._mag_scale)
        self._mag_pub.publish(mag)

    def _publish_battery(self, stamp, voltage):
        bat = BatteryState()
        bat.header.stamp = stamp
        bat.header.frame_id = self._base_frame
        bat.voltage = voltage
        bat.percentage = float("nan")
        bat.present = True
        bat.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
        bat.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_UNKNOWN
        self._bat_pub.publish(bat)

    def _update_stream_joints(self, msg):
        changed = False
        if "pan" in msg and "tilt" in msg:
            self._pan_deg = float(msg["pan"])
            self._tilt_deg = float(msg["tilt"])
            self._joints["camera_pan"] = math.radians(self._pan_deg)
            self._joints["camera_tilt"] = math.radians(self._tilt_deg)
            changed = True
        if "ab" in msg and "as" in msg and "ae" in msg and "at" in msg:
            self._joints["roarm_base"] = float(msg["ab"])
            self._joints["roarm_shoulder"] = float(msg["as"])
            self._joints["roarm_elbow"] = float(msg["ae"])
            self._joints["roarm_hand"] = float(msg["at"])
            changed = True
        if changed:
            self._publish_joints()

    def _publish_joints(self):
        if not self._joints:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._base_frame
        for name in sorted(self._joints):
            msg.name.append(name)
            msg.position.append(self._joints[name])
        self._joint_pub.publish(msg)

    def _on_cmd_vel(self, msg):
        if self._estop:
            self.get_logger().warning(
                "cmd_vel ignored while e-stopped", throttle_duration_sec=2.0
            )
            return
        linear_x, angular_z, limited = limit_twist(
            msg.linear.x, msg.angular.z, self._track, self._wheel_limit
        )
        if limited:
            self.get_logger().warning(
                "cmd_vel scaled to the wheel limit", throttle_duration_sec=2.0
            )
        self._last_twist = (linear_x, angular_z)
        self._send({"T": 13, "X": linear_x, "Z": angular_z})
        now = time.monotonic()
        self._last_cmd = now
        self._last_repeat = now
        self._wheels_held = False

    def _watch_cmd(self):
        if self._estop or self._last_cmd is None:
            return
        age = time.monotonic() - self._last_cmd
        if age >= self._cmd_timeout:
            if not self._wheels_held:
                self._send({"T": 1, "L": 0.0, "R": 0.0})
                self._wheels_held = True
                self.get_logger().info("cmd_vel stale, wheels stopped")
            return
        # T:13 does not refresh the ESP watchdog. About 3 s after the bring-up
        # T:1 the firmware zeros the wheels once. Repeating the last twist
        # puts that setpoint back without waiting for the next cmd_vel.
        now = time.monotonic()
        if not self._wheels_held and now - self._last_repeat >= 0.2:
            self._send({"T": 13, "X": self._last_twist[0], "Z": self._last_twist[1]})
            self._last_repeat = now

    def _on_lights(self, msg):
        """Rover bottom lights, ESP IO4. The camera light on IO5 stays as it was."""
        self._bottom_light = min(255, max(0, int(msg.data)))
        self._send(led_command(self._bottom_light, self._camera_light))

    def _on_camera_light(self, msg):
        """Camera light, ESP IO5. The bottom lights on IO4 stay as they were."""
        self._camera_light = min(255, max(0, int(msg.data)))
        self._send(led_command(self._bottom_light, self._camera_light))

    def _on_sound(self, msg):
        """The light toggle. Brightness steps do not publish this."""
        try:
            played = self._clip.play(msg.data)
        except Exception as exc:
            self.get_logger().warning(
                f"light sound failed: {exc}",
                throttle_duration_sec=10.0,
            )
            return
        if played or str(msg.data) != "rover_detected":
            return
        self.get_logger().warning(
            f"light sound missing: {self._clip.path}",
            throttle_duration_sec=10.0,
        )

    def _on_so101_torque(self, msg):
        """Hold or release the SO-101. A false stays off through later goals."""
        allowed = bool(msg.data)
        if self._estop:
            self._so101_allowed = allowed
            return
        if allowed != self._so101_allowed or allowed != self._so101_torque:
            self.get_logger().info("SO-101 torque on" if allowed else "SO-101 torque off")
        self._so101_allowed = allowed
        self._so101_torque = allowed
        self._send(so101_torque_command(allowed))

    def _on_gimbal_torque(self, msg):
        """Hold or release pan and tilt. A false stays off through later goals."""
        allowed = bool(msg.data)
        if self._estop:
            self._gimbal_allowed = allowed
            return
        if allowed != self._gimbal_allowed or allowed != self._gimbal_torque:
            self.get_logger().info("pan-tilt torque on" if allowed else "pan-tilt torque off")
        self._gimbal_allowed = allowed
        self._gimbal_torque = allowed
        for line in camera_torque_command(allowed):
            self._send(line)

    def _on_joint_goals(self, msg):
        if self._estop:
            return
        if len(msg.name) != len(msg.position):
            self.get_logger().error("joint_goals name and position length differ")
            return
        goals = {name: float(pos) for name, pos in zip(msg.name, msg.position)}
        unknown = [name for name in goals if name not in KNOWN_JOINTS]
        if unknown:
            self.get_logger().warning(f"ignored joint names: {unknown}")
        if self._gimbal_allowed and ("camera_pan" in goals or "camera_tilt" in goals):
            if "camera_pan" in goals:
                self._pan_deg = math.degrees(goals["camera_pan"])
            if "camera_tilt" in goals:
                self._tilt_deg = math.degrees(goals["camera_tilt"])
            pan, tilt, clamped = clamp_gimbal(self._pan_deg, self._tilt_deg)
            self._pan_deg, self._tilt_deg = pan, tilt
            if clamped:
                self.get_logger().warning("gimbal goal clamped to pan [-180, 180] and tilt [-30, 90]")
            if not self._gimbal_torque:
                # Same as the arm: a goal position does not enable torque, and T:0 drops it.
                for line in camera_torque_command():
                    self._send(line)
                self._gimbal_torque = True
                self.get_logger().info("pan-tilt torque on")
            # Steady mode recentres pan on every firmware poll. Drop it before the pose.
            self._send(gimbal_steady_off())
            self._send(gimbal_command(pan, tilt, self._gimbal_speed, self._gimbal_acc))
        so101 = {name: goals[name] for name in goals if name in SO101}
        lines, clamped = so101_commands(
            so101, self._servo_speed, self._servo_acc, self._so101_signs, self._so101_offsets
        )
        if lines and not self._so101_allowed:
            lines = []
            clamped = []
        if clamped:
            self.get_logger().warning(f"SO-101 goal clamped to encoder steps 0..4095: {clamped}")
        if lines and not self._so101_torque:
            # SRAM torque enable comes up at 0, and T:507 does not turn it on.
            # T:0 (e-stop) drops it again. IDs 1..6 only, so the camera stays as it was.
            self._send({"T": 508, "cmd": 1})
            self._so101_torque = True
            self.get_logger().info("SO-101 torque on")
        for line in lines:
            self._send(line)
        roarm = {name: goals[name] for name in goals if name in ROARM}
        for line in roarm_commands(roarm, self._servo_speed, self._servo_acc):
            self._send(line)

    def _poll_servos(self):
        # IDs 1..6 only. Pan and tilt are IDs 7 and 8 and already ride in T:1001
        # when module is 2, in the gimbal frame rather than raw servo degrees.
        if self._estop:
            return
        for servo_id in range(1, 7):
            self._send({"T": 505, "id": servo_id})

    def _on_stop(self, _request, response):
        self._send({"T": 1, "L": 0.0, "R": 0.0})
        self._wheels_held = True
        self._last_cmd = None
        response.success = True
        response.message = "wheels stopped"
        return response

    def _on_estop(self, _request, response):
        self._estop = True
        self._wheels_held = True
        self._so101_torque = False
        self._gimbal_torque = False
        self._last_cmd = None
        self._send({"T": 0})
        response.success = True
        response.message = "e-stop: wheels zero, servo torque off"
        return response

    def _on_clear_estop(self, _request, response):
        self._estop = False
        self._send({"T": 1, "L": 0.0, "R": 0.0})
        self._wheels_held = True
        response.success = True
        response.message = (
            "e-stop cleared; the next joint goal turns torque back on for the joints it names"
        )
        return response

    def shutdown_link(self):
        if self._shut:
            return
        self._shut = True
        self._running = False
        try:
            if self._release or self._estop:
                self._send({"T": 0})
            else:
                self._send({"T": 1, "L": 0.0, "R": 0.0})
        except (serial.SerialException, OSError) as exc:
            self.get_logger().error(f"stop line was not written: {exc}")
        if self._ser is not None:
            try:
                self._ser.close()
            except (serial.SerialException, OSError):
                pass
        if self._thread is not None:
            self._thread.join(timeout=1.0)

    def destroy_node(self):
        self.shutdown_link()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = UgvBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
