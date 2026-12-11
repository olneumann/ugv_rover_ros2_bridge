"""Subscribe to the rover camera and publish /cmd_vel while this container runs."""

import json
import signal
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String, UInt8

from ugv_rover_autonomy.detect import PeopleDetector
from ugv_rover_autonomy.follow import Follower, config_from_env
from ugv_rover_autonomy.sounds import SoundPlayer

RELIABLE = QoSProfile(
    history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE
)
IMAGE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE
)


class FollowNode(Node):
    """Person follow. A stop from Docker publishes a zero twist and exits."""

    def __init__(self):
        super().__init__("ugv_follow")
        self._config = config_from_env()
        self._follower = Follower(self._config)
        self._sounds = SoundPlayer()
        self._detector = PeopleDetector()
        self._lock = threading.Lock()
        self._jpeg = None
        self._boxes = []
        self._size = (0, 0)
        self._seen = 0.0
        self._error = ""
        self._have_frame = False
        self._lit = False
        self._halted = False
        self._state = ""
        self._twist = self.create_publisher(Twist, "/cmd_vel", RELIABLE)
        self._lights = self.create_publisher(UInt8, "/lights", RELIABLE)
        self._camera_light = self.create_publisher(UInt8, "/camera_light", RELIABLE)
        self._marks = self.create_publisher(String, "/track/boxes", RELIABLE)
        self.create_subscription(
            CompressedImage, "/camera/image_raw/compressed", self._on_image, IMAGE_QOS
        )
        self.create_timer(0.2, self._tick)
        threading.Thread(target=self._detect_loop, name="ugv_follow_detect", daemon=True).start()
        self.get_logger().info(
            "follow target "
            f"{self._config.target_m:.2f} m, lock {self._config.follow_period_sec:.0f} s, "
            f"detector {self._detector.backend}, waiting for the camera"
        )

    def _on_image(self, msg):
        with self._lock:
            self._jpeg = bytes(msg.data)

    def _detect_loop(self):
        """Detection can take longer than the wheel timeout, so it stays off the timer."""
        while not self._halted:
            with self._lock:
                jpeg = self._jpeg
                self._jpeg = None
            if not jpeg:
                time.sleep(0.05)
                continue
            frame = _decode(jpeg)
            if frame is None:
                continue
            height, width = frame.shape[:2]
            try:
                boxes = self._detector.detect(frame)
            except Exception as exc:
                with self._lock:
                    self._error = f"{type(exc).__name__}: {exc}"
                time.sleep(0.2)
                continue
            with self._lock:
                self._boxes = boxes
                self._size = (width, height)
                self._seen = time.monotonic()
                self._error = ""

    def _tick(self):
        if self._halted:
            return
        now = time.monotonic()
        with self._lock:
            boxes = list(self._boxes)
            size = self._size
            seen = self._seen
            error = self._error
        if error:
            self.get_logger().warning(
                f"person detector: {error}",
                throttle_duration_sec=5.0,
            )
        if size[0] and not self._have_frame:
            self._have_frame = True
            self.get_logger().info(f"camera {size[0]}x{size[1]}")
        if seen and now - seen > 1.0:
            boxes = []
        result = self._follower.step(boxes, size[0] or 640, size[1] or 480, now)
        try:
            self._sounds.play(result.get("sound"))
        except Exception as exc:
            self.get_logger().warning(
                f"sound {result.get('sound')} failed: {exc}",
                throttle_duration_sec=10.0,
            )
        self._say(result["state"])
        self._publish_twist(result["linear_x"], result["angular_z"])
        if result["lights"] is not None:
            self._publish_lights(result["lights"])
        self._publish_boxes(result, size[0], size[1])

    def _say(self, state):
        if state == self._state:
            return
        self._state = state
        self.get_logger().info(f"follow {state}")

    def _publish_twist(self, linear_x, angular_z):
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        self._twist.publish(msg)

    def _publish_lights(self, level):
        msg = UInt8()
        msg.data = int(level) & 255
        self._lights.publish(msg)
        self._camera_light.publish(msg)
        self._lit = msg.data != 0

    def _publish_boxes(self, result, width, height):
        body = {
            "width": int(width),
            "height": int(height),
            "locked": result["locked"],
            "state": result["state"],
            "persons": result["persons"],
        }
        msg = String()
        msg.data = json.dumps(body)
        self._marks.publish(msg)

    def halt(self):
        """Zero the wheels. The lights go off only if this node was flashing them."""
        if self._halted:
            return
        self._halted = True
        self._publish_twist(0.0, 0.0)
        if self._lit:
            self._publish_lights(0)
        self._publish_boxes(
            {"locked": None, "state": "stopped", "persons": []},
            self._size[0],
            self._size[1],
        )
        self.get_logger().info("follow stopped")


def _decode(payload):
    import numpy as np
    import cv2

    frame = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR)
    if frame is None:
        return None
    return frame


def main(args=None):
    rclpy.init(args=args)
    node = FollowNode()

    def _stop(_signum, _frame):
        if rclpy.ok():
            rclpy.shutdown()

    signal.signal(signal.SIGTERM, _stop)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.halt()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
