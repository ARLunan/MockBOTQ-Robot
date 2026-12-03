#!/usr/bin/env python3
"""
detection_overlay.py - draw the OAK-D detections onto the camera image so you can SEE them.

  sub  /oak/rgb/image_raw               sensor_msgs/Image
  sub  /oak/nn/spatial_detections       vision_msgs/Detection3DArray
  pub  /debug/detections_image          sensor_msgs/Image   (view with rqt_image_view)

Also prints one line per detection: class, score, x/y/z in meters, bearing.
Boxes come from bbox (pixels). If they look shifted or scaled, tell the author: the driver
may report them in the network's input size instead of the image size.
"""
import math
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection3DArray


def draw(img, dets):
    """dets: list of (label, score, cx, cy, w, h, x, y, z). Draws in place and returns img."""
    for label, score, cx, cy, w, h, x, y, z in dets:
        p1 = (int(cx - w / 2), int(cy - h / 2))
        p2 = (int(cx + w / 2), int(cy + h / 2))
        cv2.rectangle(img, p1, p2, (0, 255, 0), 2)
        dist = math.sqrt(x * x + y * y + z * z) if z > 0.05 else None
        text = f"{label} {score:.0%} " + (f"{dist:.2f}m" if dist else "no depth")
        cv2.putText(img, text, (p1[0], max(15, p1[1] - 6)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, text, (p1[0], max(15, p1[1] - 6)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, (0, 255, 0), 1, cv2.LINE_AA)
    return img


class Overlay(Node):
    def __init__(self):
        super().__init__("detection_overlay")
        self.dets = []
        self.create_subscription(Detection3DArray, "/oak/nn/spatial_detections",
                                 self.on_dets, qos_profile_sensor_data)
        self.create_subscription(Image, "/oak/rgb/image_raw", self.on_image,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(Image, "/debug/detections_image", 1)

    def on_dets(self, msg):
        out = []
        for d in msg.detections:
            if not d.results:
                continue
            r = d.results[0]
            pos = r.pose.pose.position
            out.append((r.hypothesis.class_id, r.hypothesis.score,
                        d.bbox.center.position.x, d.bbox.center.position.y,
                        d.bbox.size.x, d.bbox.size.y, pos.x, pos.y, pos.z))
            bearing = math.degrees(math.atan2(pos.x, pos.z)) if pos.z > 0.05 else float("nan")
            self.get_logger().info(
                f"{r.hypothesis.class_id:>12} {r.hypothesis.score:4.0%} "
                f"x={pos.x:+.2f} y={pos.y:+.2f} z={pos.z:.2f} m  bearing={bearing:+.0f} deg",
                throttle_duration_sec=0.5)
        self.dets = out

    def on_image(self, msg):
        ch = {"bgr8": 3, "rgb8": 3, "mono8": 1}.get(msg.encoding)
        if ch is None:
            self.get_logger().warn(f"unsupported encoding {msg.encoding}", throttle_duration_sec=5)
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, ch).copy()
        if ch == 1:
            img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        elif msg.encoding == "rgb8":
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        draw(img, self.dets)
        out = Image(header=msg.header, height=img.shape[0], width=img.shape[1],
                    encoding="bgr8", step=img.shape[1] * 3, data=img.tobytes())
        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(Overlay())


if __name__ == "__main__":
    main()
