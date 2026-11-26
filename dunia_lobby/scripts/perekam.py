#!/usr/bin/env python3
"""Perekam satu percobaan: Gazebo (kamera virtual) + RViz (layar virtual Xephyr :9) -> mp4 dan tangkapan layar.
  perekam.py <keluaran_dir> <nama>        (jalankan sebelum run_trials --rekam; berhenti sendiri setelah /rekam False)
Merekam SEMUA percobaan (tiap pasangan /rekam True..False = satu segmen u1, u2, ...). Mulai saat /rekam True: simpan bingkai kamera, jalankan ffmpeg x11grab untuk RViz. Tangkapan tengah-jalan pada detik ke-SS (waktu sim).
Keluaran per segmen k: <dir>/<nama>_u<k>_gazebo_atas.mp4, _gazebo_serong.mp4, _rviz.mp4 dan .png (tangkapan tengah jalan)"""
import os
import shutil
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from PIL import Image as PI
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool

SS_DETIK = 30.0          # tangkapan layar tengah jalan (detik sejak mulai)
FPS = 10


class Perekam(Node):
    def __init__(self, out, nama):
        super().__init__('perekam', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.out, self.nama = out, nama
        self.aktif, self.selesai, self.t0, self.ss_ok, self.seg = False, False, None, False, 0
        self.dir = {k: os.path.join(out, f'_bingkai_{nama}_{k}') for k in ('atas', 'serong')}
        self.n = {'atas': 0, 'serong': 0}
        self.last = {}
        self.ff = None
        self.create_subscription(Bool, '/rekam', self.on_rekam, 10)
        for k in ('atas', 'serong'):
            self.create_subscription(Image, f'/cam/rekam_{k}/image_raw', lambda m, k=k: self.on_img(k, m), 5)
        self.create_timer(0.5, self.tik)

    def on_rekam(self, m):
        if m.data and not self.aktif:
            self.seg += 1
            self.ss_ok = False
            for k, d in self.dir.items():
                shutil.rmtree(d, ignore_errors=True)
                os.makedirs(d)
                self.n[k] = 0
            self.aktif, self.t0 = True, self.get_clock().now().nanoseconds * 1e-9
            self.ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'x11grab', '-framerate', str(FPS), '-video_size', '1280x768',
                                        '-i', ':9', '-vf', 'crop=1280:660:0:78', '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '20',
                                        os.path.join(self.out, f'{self.nama}_u{self.seg}_rviz.mp4')], stdin=subprocess.PIPE)
            self.get_logger().info('rekaman dimulai')
        elif not m.data and self.aktif:
            self.aktif, self.selesai = False, True

    def on_img(self, k, m):
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[:, :, :3]
        self.last[k] = a.copy()
        if self.aktif:
            PI.fromarray(a).save(os.path.join(self.dir[k], f'{self.n[k]:05d}.png'))
            self.n[k] += 1

    def rviz_png(self, path):
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'x11grab', '-video_size', '1280x768', '-i', ':9', '-vf', 'crop=1280:660:0:78',
                        '-frames:v', '1', path])

    def tik(self):
        if self.aktif and not self.ss_ok and self.get_clock().now().nanoseconds * 1e-9 - self.t0 >= SS_DETIK:
            self.ss_ok = True
            for k, a in self.last.items():
                PI.fromarray(a).save(os.path.join(self.out, f'{self.nama}_u{self.seg}_gazebo_{k}.png'))
            self.rviz_png(os.path.join(self.out, f'{self.nama}_u{self.seg}_rviz.png'))
        if self.selesai:
            self.selesai = False
            if self.ff is not None:
                self.ff.communicate(b'q')
            for k in ('atas', 'serong'):
                if self.n[k] > 2:
                    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(FPS), '-i', os.path.join(self.dir[k], '%05d.png'),
                                    '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '20', os.path.join(self.out, f'{self.nama}_u{self.seg}_gazebo_{k}.mp4')])
                shutil.rmtree(self.dir[k], ignore_errors=True)
            self.get_logger().info(f'segmen {self.seg} selesai')


def main():
    rclpy.init()
    n = Perekam(sys.argv[1], sys.argv[2])
    rclpy.spin(n)


if __name__ == '__main__':
    main()
