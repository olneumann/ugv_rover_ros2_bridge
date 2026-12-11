"""Serve the rover camera on this Pi, with the ugv_rpi overlay.

OpenCV reads the camera, the same way cv_ctrl does. Boxes from the follow
container are drawn on the page. The JPEG on /camera/image_raw/compressed
stays the camera itself, so the follower does not see its own boxes. The page
is http://<rover-ip>:8080/ on the access point.
"""

import json
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from ugv_rover_camera.capture import FrameSlot, capture_rate
from ugv_rover_camera.opencv_cam import encode_jpeg, open_opencv_camera, scale_frame
from ugv_rover_camera.overlay import Overlay, boxes_overlay, composite
from ugv_rover_camera.pace import StreamPace, wifi_signal_dbm
from ugv_rover_camera.page import CameraPage

IMAGE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE
)


class UgvCamera(Node):
    def __init__(self):
        super().__init__("ugv_camera")
        self._declare()
        self._device = str(self.get_parameter("device").value)
        self._width = max(1, int(self.get_parameter("width").value))
        self._height = max(1, int(self.get_parameter("height").value))
        self._rate = capture_rate(self.get_parameter("fps").value)
        self._period = 1.0 / self._rate
        self._quality = max(1, min(100, int(self.get_parameter("jpeg_quality").value)))
        self._pace = StreamPace(self._rate, self._quality, self._width, self._height)
        self._stream = None
        self._signal_at = 0.0
        self._signal_dbm = None
        self._frame_id = str(self.get_parameter("frame_id").value)
        self._topic = str(self.get_parameter("image_topic").value)
        self._publish_image = bool(self.get_parameter("publish_image").value)
        self._running = True
        self._announced = False
        self._cap = None
        self._overlay = Overlay()
        self._boxes_lock = threading.Lock()
        self._boxes = None
        self._frames = FrameSlot()
        self.create_subscription(String, "/track/boxes", self._on_boxes, IMAGE_QOS)
        self._page = None
        self._pub = None
        if self._publish_image:
            self._pub = self.create_publisher(CompressedImage, self._topic, IMAGE_QOS)
            self.create_timer(self._period, self._publish)
        if bool(self.get_parameter("page_enable").value):
            port = int(self.get_parameter("page_port").value)
            if port < 1 or port > 65535:
                raise RuntimeError("page_port must be from 1 to 65535")
            self._page = CameraPage(
                port,
                str(self.get_parameter("page_host").value),
                on_mode=self._on_track_mode,
                pace=self._pace,
            )
            self._page.start(lambda text: self.get_logger().info(text))
        self._thread = threading.Thread(target=self._capture_loop, name="ugv_camera", daemon=False)
        self._thread.start()
        asked = self.get_parameter("fps").value
        if float(asked) != self._rate:
            self.get_logger().info(f"fps {asked} clamped to {self._rate:.0f}")
        self.get_logger().info(
            f"opening {self._device} as {self._width}x{self._height} "
            f"with OpenCV at {self._rate:.0f} Hz"
        )

    def _declare(self):
        self.declare_parameter("device", "/dev/video0")
        self.declare_parameter("frame_id", "camera_optical_frame")
        self.declare_parameter("image_topic", "/camera/image_raw/compressed")
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("fps", 30.0)
        self.declare_parameter("jpeg_quality", 40)
        self.declare_parameter("publish_image", False)
        self.declare_parameter("page_enable", True)
        self.declare_parameter("page_host", "")
        self.declare_parameter("page_port", 8080)

    def _capture_loop(self):
        while self._running:
            if self._cap is None:
                self._cap, reason = open_opencv_camera(
                    self._device, self._width, self._height, self._rate
                )
                if self._cap is None:
                    if self._page is not None:
                        self._page.set_note(reason)
                    self.get_logger().warning(
                        f"{reason}. Retrying.",
                        throttle_duration_sec=10.0,
                    )
                    self._sleep(2.0)
                    continue
                self._announced = False
                self.get_logger().info(
                    f"camera open on {self._device} {self._cap.width}x{self._cap.height}"
                )
            choice = self._choose_stream()
            period = 1.0 / choice[0]
            started = time.monotonic()
            try:
                frame = self._cap.read()
                payload = None
                raw = None
                if frame is not None:
                    with self._boxes_lock:
                        marks = self._boxes
                    shown = composite(frame, self._overlay.get())
                    shown = composite(shown, boxes_overlay(frame.shape, marks))
                    shown = scale_frame(shown, choice[2], choice[3])
                    payload = encode_jpeg(shown, choice[1])
                    clean = scale_frame(frame, choice[2], choice[3])
                    raw = encode_jpeg(clean, choice[1])
            except Exception as exc:
                self.get_logger().warning(
                    f"camera read failed: {exc}",
                    throttle_duration_sec=10.0,
                )
                payload = None
            if payload is None:
                self.get_logger().warning(
                    "camera frame missing. Reopening.",
                    throttle_duration_sec=10.0,
                )
                self._release()
                self._sleep(1.0)
                continue
            if payload:
                if raw:
                    self._frames.store(raw)
                if self._page is not None:
                    self._page.store(payload)
                    self._page.set_note("")
                if not self._publish_image:
                    if not self._announced:
                        self._announced = True
                        where = self._page.url if self._page is not None and self._page.url else "the rover page"
                        self.get_logger().info(f"camera page {where}, {len(payload)} byte jpeg")
                    remaining = period - (time.monotonic() - started)
                    if remaining > 0.0:
                        self._sleep(remaining)
                    continue
                if not self._announced:
                    self._announced = True
                    self.get_logger().info(
                        f"publishing {self._topic} jpeg, {len(payload)} bytes, "
                        f"frame {self._frame_id}"
                    )
            remaining = period - (time.monotonic() - started)
            if remaining > 0.0:
                self._sleep(remaining)

    def _choose_stream(self):
        choice = self._pace.decide(self._signal())
        if self._stream is not None and choice != self._stream:
            self.get_logger().info(
                f"camera stream {choice[2]}x{choice[3]} q{choice[1]} at {choice[0]} fps"
            )
        self._stream = choice
        return choice

    def _signal(self):
        now = time.monotonic()
        if now - self._signal_at < 0.5:
            return self._signal_dbm
        self._signal_at = now
        self._signal_dbm = wifi_signal_dbm()
        return self._signal_dbm

    def _on_track_mode(self, state):
        self.get_logger().info(f"tracking mode {state['label']}: {state['detail']}")

    def _on_boxes(self, msg):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if not isinstance(data, dict):
            return
        with self._boxes_lock:
            self._boxes = data

    def set_overlay(self, image):
        """Replace the boxes drawn on the picture. None clears them.

        Face and object recognition can pass a BGR image of the same size,
        with zeros where the camera should stay visible, as cv_ctrl does.
        """
        self._overlay.set(image)

    def _publish(self):
        if self._pub is None:
            return
        payload = self._frames.take()
        if not payload:
            return
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame_id
        msg.format = "jpeg"
        msg.data = payload
        self._pub.publish(msg)

    def _sleep(self, seconds):
        end = time.monotonic() + seconds
        while self._running and time.monotonic() < end:
            time.sleep(min(0.1, end - time.monotonic()))

    def _release(self):
        cap = self._cap
        self._cap = None
        if cap is not None:
            cap.release()

    def shutdown_camera(self):
        self._running = False
        if self._page is not None:
            self._page.stop()
            self._page = None
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        self._release()

    def destroy_node(self):
        self.shutdown_camera()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = UgvCamera()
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
