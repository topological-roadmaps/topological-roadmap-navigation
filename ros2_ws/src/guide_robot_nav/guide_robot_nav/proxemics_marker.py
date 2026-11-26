#!/usr/bin/env python3
"""
Node visualisasi zona proxemics.

Untuk tiap manusia di topic /people, node ini menggambar 3 lingkaran
(marker CYLINDER pipih) di bawah posisi orang tersebut:
  - merah  : zona intim   (radius 0.45 m)
  - kuning : zona personal (radius 1.20 m)
  - hijau  : zona sosial   (radius 3.60 m)

Buka RViz -> Add -> By topic -> /proxemics_markers -> MarkerArray untuk melihatnya.
Orang yang sedang bergerak: zona memanjang ke ARAH GERAK (elips, makin cepat makin panjang) dan ada
panah arah-kecepatan, mirip social cost asimetris di costmap. Orang diam: lingkaran biasa.
Radius sudah disamakan dengan covariance social cost di Persamaan 2.2 laporan.
"""
import math

import rclpy
from rclpy.node import Node
from people_msgs.msg import People
from visualization_msgs.msg import Marker, MarkerArray

# (radius_meter, r, g, b, alpha, nama_zona)
ZONA = [
    (0.45, 1.0, 0.0, 0.0, 0.55, 'intim'),
    (1.20, 1.0, 1.0, 0.0, 0.35, 'personal'),
    (3.60, 0.0, 1.0, 0.0, 0.15, 'sosial'),
]


class ProxemicsMarker(Node):
    def __init__(self):
        super().__init__('proxemics_marker')
        self.declare_parameter('people_topic', '/people')
        self.declare_parameter('marker_topic', '/proxemics_markers')
        # radius zona intim/personal/sosial (m); default Hall untuk sim
        self.declare_parameter('radii', [0.45, 1.20, 3.60])
        self.declare_parameter('min_speed', 0.10)       # m/s; di bawah ini dianggap diam (tanpa arah)
        self.min_speed = float(self.get_parameter('min_speed').value)
        radii = list(self.get_parameter('radii').value)
        self.zona = [(radii[i],) + z[1:] for i, z in enumerate(ZONA)]

        people_topic = self.get_parameter('people_topic').value
        marker_topic = self.get_parameter('marker_topic').value

        self.sub = self.create_subscription(People, people_topic, self.callback, 10)
        self.pub = self.create_publisher(MarkerArray, marker_topic, 10)
        self.get_logger().info(
            f'proxemics_marker aktif: baca {people_topic}, publish ke {marker_topic}')

    def callback(self, msg: People):
        markers = MarkerArray()
        marker_id = 0
        for person in msg.people:
            vx, vy = person.velocity.x, person.velocity.y
            speed = math.hypot(vx, vy)
            moving = speed >= self.min_speed
            yaw = math.atan2(vy, vx) if moving else 0.0
            k = min(speed / 1.0, 1.0) * 0.8 if moving else 0.0      # pemanjangan ke depan
            qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
            for radius, r, g, b, a, nama in self.zona:
                m = Marker()
                m.header = msg.header
                m.ns = f'proxemics_{nama}'
                m.id = marker_id
                marker_id += 1
                m.type = Marker.CYLINDER
                m.action = Marker.ADD
                geser = radius * k                                   # pusat elips bergeser ke depan
                m.pose.position.x = person.position.x + geser * math.cos(yaw)
                m.pose.position.y = person.position.y + geser * math.sin(yaw)
                m.pose.position.z = 0.01
                m.pose.orientation.z, m.pose.orientation.w = qz, qw
                m.scale.x = radius * 2 * (1.0 + k)
                m.scale.y = radius * 2
                m.scale.z = 0.02
                m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, a
                m.lifetime.sec = 2
                m.lifetime.nanosec = 0
                markers.markers.append(m)
            if moving:
                m = Marker()
                m.header = msg.header
                m.ns, m.id, m.type, m.action = 'proxemics_arah', marker_id, Marker.ARROW, Marker.ADD
                marker_id += 1
                m.pose.position.x, m.pose.position.y, m.pose.position.z = person.position.x, person.position.y, 0.05
                m.pose.orientation.z, m.pose.orientation.w = qz, qw
                m.scale.x, m.scale.y, m.scale.z = 0.5 + 1.0 * min(speed, 1.5), 0.10, 0.10
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 1.0, 1.0, 0.95
                m.lifetime.sec = 2
                markers.markers.append(m)
        if markers.markers:
            self.pub.publish(markers)


def main():
    rclpy.init()
    node = ProxemicsMarker()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
