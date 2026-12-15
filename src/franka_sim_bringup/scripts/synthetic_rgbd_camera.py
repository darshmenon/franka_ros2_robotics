#!/usr/bin/env python3
"""Synthetic overhead RGB-D camera for the mock-hardware sim (no Gazebo needed).

Ray-casts a table plane (z=0) and axis-aligned coloured cubes from a fixed camera pose and
publishes on the same topics the UR3 stack's camera_head uses:
  /camera_head/color/image_raw, /camera_head/depth/image_rect_raw (32FC1, metres),
  /camera_head/camera_info, /camera_head/depth/points
plus a static TF base_link -> camera_head_depth_optical_frame.

objects: list of "colour:x:y:edge" (metres, base_link frame), e.g. "red:0.45:0.05:0.04".
Cubes rest on the table, so the centre z is edge/2.
"""
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from tf2_ros import StaticTransformBroadcaster

COLOURS_BGR = {
    'red': (30, 30, 210), 'green': (40, 190, 40), 'blue': (210, 60, 30),
    'yellow': (30, 220, 230), 'orange': (20, 130, 240),
}
TABLE_BGR = (110, 110, 110)


def rot_to_quat(r):
    w = np.sqrt(max(0.0, 1.0 + r[0, 0] + r[1, 1] + r[2, 2])) / 2.0
    if w < 1e-6:                                   # 180 degree rotations
        x = np.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) / 2.0
        y = np.copysign(np.sqrt(max(0.0, 1.0 - r[0, 0] + r[1, 1] - r[2, 2])) / 2.0, r[0, 1] + r[1, 0])
        z = np.copysign(np.sqrt(max(0.0, 1.0 - r[0, 0] - r[1, 1] + r[2, 2])) / 2.0, r[0, 2] + r[2, 0])
        return x, y, z, 0.0
    return ((r[2, 1] - r[1, 2]) / (4 * w), (r[0, 2] - r[2, 0]) / (4 * w), (r[1, 0] - r[0, 1]) / (4 * w), w)


class SyntheticCamera(Node):
    def __init__(self):
        super().__init__('synthetic_rgbd_camera')
        self.declare_parameter('objects', ['red:0.45:0.05:0.04'])
        self.declare_parameter('camera_xyz', [0.40, 0.0, 0.90])
        self.declare_parameter('rate_hz', 5.0)
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('fx', 525.0)
        self.declare_parameter('cloud_stride', 4)
        self.declare_parameter('frame_id', 'camera_head_depth_optical_frame')

        self.w = int(self.get_parameter('width').value)
        self.h = int(self.get_parameter('height').value)
        self.fx = self.fy = float(self.get_parameter('fx').value)
        self.cx, self.cy = self.w / 2.0, self.h / 2.0
        self.stride = int(self.get_parameter('cloud_stride').value)
        self.frame = self.get_parameter('frame_id').value
        self.origin = np.array(self.get_parameter('camera_xyz').value, dtype=float)

        # Looking straight down: optical z = -Z, x = +Y, y = +X (right-handed).
        self.rot = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
        self.boxes = []
        for spec in self.get_parameter('objects').value:
            colour, x, y, edge = spec.split(':')
            e = float(edge)
            c = np.array([float(x), float(y), e / 2.0])
            self.boxes.append((colour, c - e / 2.0, c + e / 2.0))
            self.get_logger().info(f'cube {colour} centre=({x}, {y}, {e / 2:.3f}) edge={e}')

        u, v = np.meshgrid(np.arange(self.w), np.arange(self.h))
        d_cam = np.stack([(u - self.cx) / self.fx, (v - self.cy) / self.fy, np.ones_like(u, dtype=float)], -1)
        self.dirs = d_cam @ self.rot.T                      # world ray directions, z-depth parametrised
        self.d_cam = d_cam
        self._render()
        self._cloud = None

        self.bridge = CvBridge()
        self.pub_c = self.create_publisher(Image, '/camera_head/color/image_raw', 10)
        self.pub_d = self.create_publisher(Image, '/camera_head/depth/image_rect_raw', 10)
        self.pub_i = self.create_publisher(CameraInfo, '/camera_head/camera_info', 10)
        self.pub_p = self.create_publisher(PointCloud2, '/camera_head/depth/points', 10)
        self._publish_tf()
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self._tick)

    def _render(self):
        o = self.origin
        t = np.full((self.h, self.w), np.inf)
        bgr = np.zeros((self.h, self.w, 3), np.uint8)
        bgr[:] = TABLE_BGR
        dz = self.dirs[..., 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            t_table = np.where(dz < 0, (0.0 - o[2]) / dz, np.inf)
            t = np.where(t_table > 0, t_table, np.inf)
            for colour, lo, hi in self.boxes:
                t1 = (lo - o) / self.dirs
                t2 = (hi - o) / self.dirs
                t_near = np.max(np.minimum(t1, t2), axis=-1)
                t_far = np.min(np.maximum(t1, t2), axis=-1)
                hit = (t_near <= t_far) & (t_far > 0) & (t_near < t)
                t = np.where(hit, t_near, t)
                bgr[hit] = COLOURS_BGR[colour]
        self.depth = t.astype(np.float32)
        self.depth[~np.isfinite(self.depth)] = 0.0
        self.bgr = bgr
        s = self.stride
        pts = self.d_cam[::s, ::s] * self.depth[::s, ::s, None]
        col = self.bgr[::s, ::s]
        valid = self.depth[::s, ::s] > 0
        rgb = (col[..., 2].astype(np.uint32) << 16) | (col[..., 1].astype(np.uint32) << 8) | col[..., 0]
        self.cloud_pts = pts[valid].astype(np.float32)
        self.cloud_rgb = rgb[valid]

    def _publish_tf(self):
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'base_link'
        tf.child_frame_id = self.frame
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, self.origin)
        q = rot_to_quat(self.rot)
        (tf.transform.rotation.x, tf.transform.rotation.y,
         tf.transform.rotation.z, tf.transform.rotation.w) = map(float, q)
        self._tf = StaticTransformBroadcaster(self)
        self._tf.sendTransform(tf)

    def _tick(self):
        stamp = self.get_clock().now().to_msg()
        c = self.bridge.cv2_to_imgmsg(self.bgr, 'bgr8')
        d = self.bridge.cv2_to_imgmsg(self.depth, '32FC1')
        for m in (c, d):
            m.header.stamp, m.header.frame_id = stamp, self.frame
        info = CameraInfo()
        info.header.stamp, info.header.frame_id = stamp, self.frame
        info.width, info.height = self.w, self.h
        info.k = [self.fx, 0.0, self.cx, 0.0, self.fy, self.cy, 0.0, 0.0, 1.0]
        info.p = [self.fx, 0.0, self.cx, 0.0, 0.0, self.fy, self.cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        info.distortion_model = 'plumb_bob'
        info.d = [0.0] * 5
        if self._cloud is None:
            fields = [PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                      PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                      PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
                      PointField(name='rgb', offset=12, datatype=PointField.UINT32, count=1)]
            self._cloud = point_cloud2.create_cloud(
                c.header, fields, [(*map(float, p), int(r)) for p, r in zip(self.cloud_pts, self.cloud_rgb)])
        cloud = self._cloud
        cloud.header.stamp, cloud.header.frame_id = stamp, self.frame
        self.pub_c.publish(c)
        self.pub_d.publish(d)
        self.pub_i.publish(info)
        self.pub_p.publish(cloud)


def main():
    rclpy.init()
    rclpy.spin(SyntheticCamera())


if __name__ == '__main__':
    main()
