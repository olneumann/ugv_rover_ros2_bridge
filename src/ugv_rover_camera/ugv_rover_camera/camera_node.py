"""Publish JPEG frames from the rover camera on the Pi.

The camera is a V4L2 device. Frames stay off the ESP UART. The bridge container
keeps that port. This node runs beside it and publishes one compressed image.
"""

import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

from ugv_rover_camera.capture import FrameSlot, capture_rate, clamp_quality, encode_jpeg, open_capture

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
        self._quality = clamp_quality(self.get_parameter("jpeg_quality").value)
        self._frame_id = str(self.get_parameter("frame_id").value)
        self._topic = str(self.get_parameter("image_topic").value)
        self._running = True
        self._announced = False
        self._cap = None
        self._frames = FrameSlot()
        self._pub = self.create_publisher(CompressedImage, self._topic, IMAGE_QOS)
        self._thread = threading.Thread(target=self._capture_loop, name="ugv_camera", daemon=False)
        self._thread.start()
        self.create_timer(self._period, self._publish)
        asked = self.get_parameter("fps").value
        if float(asked) != self._rate:
            self.get_logger().info(f"fps {asked} clamped to {self._rate:.0f}")
        self.get_logger().info(
            f"opening {self._device} as {self._width}x{self._height} "
            f"jpeg quality {self._quality}, topic {self._topic}"
        )

    def _declare(self):
        self.declare_parameter("device", "/dev/video0")
        self.declare_parameter("frame_id", "camera_optical_frame")
        self.declare_parameter("image_topic", "/camera/image_raw/compressed")
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("jpeg_quality", 70)
        self.declare_parameter("fps", 10.0)

    def _capture_loop(self):
        while self._running:
            if self._cap is None:
                self._cap = open_capture(self._device, self._width, self._height, self._rate)
                if self._cap is None:
                    self.get_logger().warning(
                        f"{self._device} is not open. Retrying.",
                        throttle_duration_sec=10.0,
                    )
                    self._sleep(2.0)
                    continue
                self._announced = False
                self.get_logger().info(f"camera open on {self._device}")
            started = time.monotonic()
            try:
                ok, frame = self._cap.read()
            except Exception as exc:
                self.get_logger().warning(
                    f"camera read failed: {exc}",
                    throttle_duration_sec=10.0,
                )
                ok, frame = False, None
            if not ok or frame is None:
                self.get_logger().warning(
                    "camera frame missing. Reopening.",
                    throttle_duration_sec=10.0,
                )
                self._release()
                self._sleep(1.0)
                continue
            payload = encode_jpeg(frame, self._quality)
            if payload:
                self._frames.store(payload)
                if not self._announced:
                    self._announced = True
                    self.get_logger().info(
                        f"publishing {self._topic} jpeg, {len(payload)} bytes, "
                        f"frame {self._frame_id}"
                    )
            remaining = self._period - (time.monotonic() - started)
            if remaining > 0.0:
                self._sleep(remaining)

    def _publish(self):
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
