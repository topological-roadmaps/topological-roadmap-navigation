#!/usr/bin/env python3
"""Simpan satu gambar dari kamera virtual dunia lobby (jalankan lobi.sh dengan kamera:=true).
  python3 scripts/foto.py keluaran.png [atas|serong|dekat]"""
import sys
import time

import numpy as np
import rclpy
from PIL import Image as PI
from rclpy.node import Node
from sensor_msgs.msg import Image

rclpy.init()
n = Node('foto')
got = []
n.create_subscription(Image, f'/cam/{sys.argv[2] if len(sys.argv) > 2 else "atas"}/image_raw', got.append, 1)
t = time.time()
while not got and time.time() - t < 40:
    rclpy.spin_once(n, timeout_sec=0.5)
m = got[-1]
PI.fromarray(np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[:, :, :3]).save(sys.argv[1])
print('ok', m.width, m.height)
