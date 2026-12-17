"""Find the red object and the green drop pad from RGB-D, and publish where they are.

Each detection is a PointStamped in base_footprint: the horizontal centre, at the height of
the object's top surface (or of the pad).
"""
import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

BASE = 'base_footprint'
OBJECT_RADIUS = 0.025
# HSV ranges; red wraps around the hue circle
RED = [((0, 130, 50), (8, 255, 255)), ((172, 130, 50), (180, 255, 255))]
GREEN = [((45, 130, 40), (80, 255, 255))]


def colour_mask(hsv, ranges):
    """Largest blob within the colour ranges, as a boolean mask (None if too small)."""
    mask = sum(cv2.inRange(hsv, np.array(lo), np.array(hi)) for lo, hi in ranges)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
    if count < 2:
        return None
    best = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return labels == best if stats[best, cv2.CC_STAT_AREA] >= 25 else None


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def object_centre(points):
    """The camera sees only the near side of the cylinder, so step one radius inwards."""
    near = np.median(points[:, :2], axis=0)
    direction = near / np.linalg.norm(near)
    front = np.percentile(points[:, :2] @ direction, 5)
    centre = direction * (front + OBJECT_RADIUS)
    return [*centre, np.percentile(points[:, 2], 98)]


def pad_centre(points):
    lo, hi = np.percentile(points, 2, axis=0), np.percentile(points, 98, axis=0)
    return (lo + hi) / 2


class Detector(Node):
    def __init__(self):
        super().__init__('detector')
        self.bridge = CvBridge()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.targets = [
            (RED, object_centre, self.create_publisher(PointStamped, 'detections/object', 5)),
            (GREEN, pad_centre, self.create_publisher(PointStamped, 'detections/drop_pad', 5))]
        self.debug = self.create_publisher(Image, 'detections/image', 2)
        subs = [message_filters.Subscriber(self, t, f'camera/{n}') for t, n in
                ((Image, 'image'), (Image, 'depth'), (CameraInfo, 'camera_info'))]
        self.sync = message_filters.ApproximateTimeSynchronizer(subs, 10, 0.05)
        self.sync.registerCallback(self.on_frame)

    def on_frame(self, image, depth, info):
        bgr = self.bridge.imgmsg_to_cv2(image, 'bgr8').copy()
        z = self.bridge.imgmsg_to_cv2(depth, '32FC1')
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        try:
            tf = self.tf.lookup_transform(BASE, 'camera_optical_frame', image.header.stamp,
                                          Duration(seconds=0.2)).transform
        except TransformException as e:
            self.get_logger().warn(f'No camera transform: {e}', throttle_duration_sec=5.0)
            return
        for ranges, locate, publisher in self.targets:
            mask = colour_mask(hsv, ranges)
            if mask is None:
                continue
            v, u = np.nonzero(mask & np.isfinite(z) & (z > 0.05))
            if len(u) < 25:
                continue
            d = z[v, u]
            camera = np.stack([(u - info.k[2]) * d / info.k[0],
                               (v - info.k[5]) * d / info.k[4], d], axis=1)
            t = tf.translation
            points = camera @ rotation(tf.rotation).T + [t.x, t.y, t.z]
            msg = PointStamped()
            msg.header.stamp = image.header.stamp
            msg.header.frame_id = BASE
            msg.point.x, msg.point.y, msg.point.z = map(float, locate(points))
            publisher.publish(msg)
            p0, p1 = (int(u.min()), int(v.min())), (int(u.max()), int(v.max()))
            cv2.rectangle(bgr, p0, p1, (255, 120, 0), 1)
            cv2.putText(bgr, f'{msg.point.x:.2f} {msg.point.y:.2f} {msg.point.z:.2f}',
                        (p0[0], max(p0[1] - 4, 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 120, 0))
        out = self.bridge.cv2_to_imgmsg(bgr, 'bgr8')
        out.header = image.header
        self.debug.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(Detector())
    except KeyboardInterrupt:
        pass
