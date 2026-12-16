import json
import time
from pathlib import Path

import cv2
import rclpy
from rclpy.duration import Duration
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image
from rclpy.qos import QoSProfile, ReliabilityPolicy

DEVICE = "/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920-video-index0"


def main():
    rclpy.init()
    node = rclpy.create_node("capture", namespace="c920")
    path = node.declare_parameter("device", DEVICE).value
    lens = json.loads(
        (Path(__file__).resolve().parents[2] / "models/camera_c920.json").read_text()
    )
    info = CameraInfo(
        width=lens["width"], height=lens["height"], distortion_model="plumb_bob"
    )
    info.k = sum(lens["K"], [])
    info.d = lens["dist"]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    info.p = sum([row + [0.0] for row in lens["K"]], [])
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    images = node.create_publisher(Image, "image_raw", qos)
    intrinsics = node.create_publisher(CameraInfo, "camera_info", qos)
    bridge = CvBridge()
    while rclpy.ok():
        cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
        try:
            for key, value in [
                (6, cv2.VideoWriter_fourcc(*"MJPG")),
                (3, info.width),
                (4, info.height),
                (cv2.CAP_PROP_BUFFERSIZE, 1),
                (cv2.CAP_PROP_AUTOFOCUS, 0),
            ]:
                cap.set(key, value)
            while rclpy.ok():
                ok, frame = cap.read()
                # V4L2 returns monotonic buffer time, not Unix time.
                age = time.monotonic() - cap.get(cv2.CAP_PROP_POS_MSEC) / 1000
                now = node.get_clock().now()
                stamp = (now - Duration(seconds=age) if 0 <= age < 60 else now).to_msg()
                if not ok or frame.shape[:2] != (info.height, info.width):
                    node.get_logger().warning("C920 unavailable or wrong resolution")
                    break
                msg = bridge.cv2_to_imgmsg(frame, "bgr8")
                msg.header.frame_id = "c920_optical"
                msg.header.stamp = stamp
                info.header = msg.header
                intrinsics.publish(info)
                images.publish(msg)
                rclpy.spin_once(node, timeout_sec=0)
        finally:
            cap.release()
        time.sleep(1)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
