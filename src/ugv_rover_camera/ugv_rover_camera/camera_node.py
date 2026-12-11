"""Serve JPEG frames from the rover camera on this Pi.

The camera is a V4L2 device. Frames stay off the ESP UART. The bridge container
keeps that port. This node runs beside it and serves the picture at
http://<rover-ip>:8080/ on the access point. publish_image also puts the JPEG
on the ROS graph.
"""

import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

from ugv_rover_camera.capture import (
    FrameSlot,
    camera_candidates,
    capture_rate,
    open_capture,
)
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
        self._frame_id = str(self.get_parameter("frame_id").value)
        self._topic = str(self.get_parameter("image_topic").value)
        self._publish_image = bool(self.get_parameter("publish_image").value)
        self._running = True
        self._announced = False
        self._cap = None
        self._frames = FrameSlot()
        self._page = None
        self._pub = None
        if self._publish_image:
            self._pub = self.create_publisher(CompressedImage, self._topic, IMAGE_QOS)
            self.create_timer(self._period, self._publish)
        if bool(self.get_parameter("page_enable").value):
            port = int(self.get_parameter("page_port").value)
            if port < 1 or port > 65535:
                raise RuntimeError("page_port must be from 1 to 65535")
            self._page = CameraPage(port, str(self.get_parameter("page_host").value))
            self._page.start(lambda text: self.get_logger().info(text))
        self._thread = threading.Thread(target=self._capture_loop, name="ugv_camera", daemon=False)
        self._thread.start()
        asked = self.get_parameter("fps").value
        if float(asked) != self._rate:
            self.get_logger().info(f"fps {asked} clamped to {self._rate:.0f}")
        self.get_logger().info(
            f"opening {self._device} as {self._width}x{self._height} "
            f"MJPEG at {self._rate:.0f} Hz"
        )

    def _declare(self):
        self.declare_parameter("device", "/dev/video0")
        self.declare_parameter("frame_id", "camera_optical_frame")
        self.declare_parameter("image_topic", "/camera/image_raw/compressed")
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("fps", 10.0)
        self.declare_parameter("publish_image", False)
        self.declare_parameter("page_enable", True)
        self.declare_parameter("page_host", "")
        self.declare_parameter("page_port", 8080)

    def _capture_loop(self):
        while self._running:
            if self._cap is None:
                self._cap = self._open_any()
                if self._cap is None:
                    reason = open_capture.last_error or f"{self._device} is not open"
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
            started = time.monotonic()
            try:
                payload = self._cap.read(self._period)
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
                self._frames.store(payload)
                if self._page is not None:
                    self._page.store(payload)
                    self._page.set_note("")
                if not self._publish_image:
                    if not self._announced:
                        self._announced = True
                        where = self._page.url if self._page is not None and self._page.url else "the rover page"
                        self.get_logger().info(f"camera page {where}, {len(payload)} byte jpeg")
                    remaining = self._period - (time.monotonic() - started)
                    if remaining > 0.0:
                        self._sleep(remaining)
                    continue
                if not self._announced:
                    self._announced = True
                    self.get_logger().info(
                        f"publishing {self._topic} jpeg, {len(payload)} bytes, "
                        f"frame {self._frame_id}"
                    )
            remaining = self._period - (time.monotonic() - started)
            if remaining > 0.0:
                self._sleep(remaining)

    def _open_any(self):
        """A capture node that accepts JPEG. Codec nodes such as /dev/video37 are skipped."""
        candidates = camera_candidates(preferred=self._device)
        jpeg = [
            info
            for info in candidates
            if any(name in (info.get("formats") or []) for name in ("MJPG", "JPEG"))
        ]
        errors = []
        for info in jpeg or candidates:
            cap = open_capture(info["path"], self._width, self._height, self._rate)
            if cap is not None:
                if info["path"] != self._device:
                    self.get_logger().info(f"camera using {info['path']} ({info['card']})")
                self._device = info["path"]
                return cap
            errors.append(f"{info['path']} ({info['card']}): {open_capture.last_error}")
        if errors:
            open_capture.last_error = "; ".join(errors)
        elif candidates:
            shown = ", ".join(
                f"{info['path']} ({info['card']})" for info in candidates
            )
            open_capture.last_error = f"no JPEG camera among {shown}"
        else:
            open_capture.last_error = "no V4L2 camera"
        return None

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
