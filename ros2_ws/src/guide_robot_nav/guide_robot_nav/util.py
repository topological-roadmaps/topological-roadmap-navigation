#!/usr/bin/env python3
"""Fungsi bantu: muat tujuan (lobby/ruang/dosen) & buat PoseStamped."""
import math
import os
import yaml
from geometry_msgs.msg import PoseStamped


def yaw_to_quat(yaw):
    """Konversi sudut yaw (radian) -> quaternion (z, w)."""
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def _config_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('guide_robot_nav')
        cand = os.path.join(share, 'config', 'locations.yaml')
        if os.path.exists(cand):
            return cand
    except Exception:
        pass
    return os.path.join(os.path.dirname(__file__), '..', 'config', 'locations.yaml')


def load_targets():
    """Muat locations.yaml -> dict tujuan datar.
    Tiap tujuan: {x, y, yaw, warna, apriltag_id, label, ruang}.
    Mendukung: lobby, ruang (pakai 'pintu'), dan dosen (pakai 'meja')."""
    with open(_config_path(), 'r') as f:
        data = yaml.safe_load(f) or {}

    targets = {}

    lobby = data.get('lobby')
    if lobby:
        targets['lobby'] = {
            'x': lobby.get('x', 0.0), 'y': lobby.get('y', 0.0),
            'yaw': lobby.get('yaw', 0.0), 'warna': lobby.get('warna', '-'),
            'apriltag_id': lobby.get('apriltag_id', -1),
            'label': lobby.get('nama', 'Lobby'), 'ruang': 'lobby',
        }

    rooms = data.get('rooms', {}) or {}
    for key, r in rooms.items():
        pintu = r.get('pintu', {}) or {}
        targets[key] = {
            'x': pintu.get('x', 0.0), 'y': pintu.get('y', 0.0),
            'yaw': pintu.get('yaw', 0.0), 'warna': r.get('warna', '-'),
            'apriltag_id': r.get('apriltag_id', -1),
            'label': r.get('nama', key), 'ruang': key,
        }

    people = data.get('people', {}) or {}
    for key, p in people.items():
        meja = p.get('meja', {}) or {}
        ruang = p.get('ruang')
        r = rooms.get(ruang, {}) or {}
        targets[key] = {
            'x': meja.get('x', 0.0), 'y': meja.get('y', 0.0),
            'yaw': meja.get('yaw', 0.0), 'warna': r.get('warna', '-'),
            'apriltag_id': r.get('apriltag_id', -1),
            'label': p.get('nama', key), 'ruang': ruang,
        }

    return targets


def make_pose(navigator, x, y, yaw=0.0):
    """Buat PoseStamped pada frame 'map'."""
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = navigator.get_clock().now().to_msg()
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    qz, qw = yaw_to_quat(float(yaw))
    p.pose.orientation.z = qz
    p.pose.orientation.w = qw
    return p
