#!/usr/bin/env python3
"""
Membuang titik LiDAR yang jatuh DI DALAM badan robot (kabel, penyangga, modul yang
terkena bidang scan). Titik seperti itu membuat collision_monitor mengira robot
"sudah menabrak" -> berhenti/kedut, dan menandai sel lethal di pusat costmap.

  Sub: /scan            Pub: /scan_filtered  (titik di dalam kotak badan -> NaN)

Kotak badan dalam frame base_footprint (+x depan). Posisi lidar dibaca dari TF sekali.
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


class ScanBodyFilter(Node):
    def __init__(self):
        super().__init__('scan_body_filter')
        self.declare_parameter('input_topic', '/scan')
        self.declare_parameter('output_topic', '/scan_filtered')
        self.declare_parameter('base_frame', 'base_footprint')
        # badan robot + margin kecil: depan +0.17, belakang -0.38, lebar +-0.25
        self.declare_parameter('box_min_x', -0.38)
        self.declare_parameter('box_max_x', 0.17)
        self.declare_parameter('box_half_width', 0.25)
        g = lambda n: self.get_parameter(n).value
        self.base_frame = g('base_frame')
        self.box = (g('box_min_x'), g('box_max_x'), g('box_half_width'))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.sensor = None          # (x, y, yaw) lidar di base_frame
        self.cache_key = None
        self.mask = None
        self.removed_log = 0.0
        self.pub = self.create_publisher(LaserScan, g('output_topic'), 10)
        self.create_subscription(LaserScan, g('input_topic'), self.cb, 10)
        self.get_logger().info(f"scan_body_filter: {g('input_topic')} -> {g('output_topic')}, kotak badan {self.box}")

    def sensor_pose(self, frame):
        if self.sensor is None:
            try:
                t = self.tf_buffer.lookup_transform(self.base_frame, frame, rclpy.time.Time())
                q = t.transform.rotation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                self.sensor = (t.transform.translation.x, t.transform.translation.y, yaw)
            except Exception:
                return None
        return self.sensor

    def cb(self, scan: LaserScan):
        s = self.sensor_pose(scan.header.frame_id)
        if s is None:
            return  # belum ada TF: jangan teruskan scan yang belum tersaring
        sx, sy, syaw = s
        mn_x, mx_x, hw = self.box
        out = LaserScan()
        out.header = scan.header
        out.angle_min, out.angle_max = scan.angle_min, scan.angle_max
        out.angle_increment, out.time_increment = scan.angle_increment, scan.time_increment
        out.scan_time, out.range_min, out.range_max = scan.scan_time, scan.range_min, scan.range_max
        out.intensities = scan.intensities
        ranges = list(scan.ranges)
        removed = 0
        for k, r in enumerate(ranges):
            if not (r == r) or math.isinf(r) or r <= scan.range_min or r >= scan.range_max:
                continue  # pembacaan tidak valid dibiarkan apa adanya
            a = syaw + scan.angle_min + k * scan.angle_increment
            x = sx + r * math.cos(a)
            y = sy + r * math.sin(a)
            if mn_x <= x <= mx_x and abs(y) <= hw:
                ranges[k] = float('nan')
                removed += 1
        out.ranges = ranges
        self.pub.publish(out)
        now = self.get_clock().now().nanoseconds * 1e-9
        if removed and now - self.removed_log > 30.0:
            self.removed_log = now
            self.get_logger().info(f'{removed} titik di dalam badan robot dibuang (cek kabel/benda di bidang lidar)')


def main(args=None):
    rclpy.init(args=args)
    node = ScanBodyFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
