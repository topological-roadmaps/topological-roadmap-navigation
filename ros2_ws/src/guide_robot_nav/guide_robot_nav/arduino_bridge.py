#!/usr/bin/env python3
"""
Node ROS 2 Arduino Serial Bridge untuk Robot Real (Differential Drive & IMU).
Menghubungkan Arduino Mega 2560 dengan ROS 2:
- Subscribes: /cmd_vel (geometry_msgs/Twist) -> Kirim 'C <lin> <ang>' ke Arduino
- Publishes:  /odom (nav_msgs/Odometry) & TF (odom -> base_footprint) dari data 'O ...'
              /imu/data_raw (sensor_msgs/Imu) dari data 'I ...'
- Services:   /reset_odom (std_srvs/Trigger) -> Kirim 'R' ke Arduino
              /calibrate_imu (std_srvs/Trigger) -> Kirim 'K' ke Arduino
              /emergency_stop (std_srvs/Trigger) -> Kirim 'C 0.0 0.0'
"""

import math
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger
from std_msgs.msg import String
from geometry_msgs.msg import Vector3
import tf2_ros

try:
    import serial
except ImportError:
    serial = None


def euler_to_quaternion(roll: float, pitch: float, yaw: float):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qx, qy, qz, qw


class ArduinoBridge(Node):
    def __init__(self):
        super().__init__('arduino_bridge')

        # Deklarasi Parameter
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('linear_scale', 1.0)
        self.declare_parameter('angular_scale', 1.6)
        # Heading odometri dari gyro IMU (z) -> jauh lebih akurat daripada encoder saat roda selip.
        # Jarak tetap dari encoder. Fallback otomatis ke heading encoder bila data IMU berhenti.
        # Pengamatan langsung di robot: perintah angular + (tombol j teleop) membuat robot belok KIRI
        # dengan firmware apa adanya -> heading encoder benar secara fisik, TIDAK perlu dibalik.
        # True hanya jika arah putar firmware ternyata terbalik (balik perintah putar & cerminkan odom).
        self.declare_parameter('invert_angular', False)
        self.declare_parameter('use_gyro_yaw', True)
        # Batas kecepatan roda dalam SATUAN PERINTAH firmware. Jika perintah (v, w) meminta roda lebih
        # cepat dari ini, v dikurangi dan w DIPERTAHANKAN -> belokan tetap terjadi. 0 = nonaktif.
        # Firmware menganggap PWM 255 = 200 rpm (0,84 m/s), padahal motor nyata ~90 rpm (~0,38 m/s):
        # perintah ~0,65 sudah memberi PWM hampir penuh -> kecepatan nyata maksimum di jalan lurus.
        # (0,40 terlalu kecil: PWM hanya ~160 -> robot lebih pelan dari kemampuannya.)
        # Setelah kalibrasi (firmware diff_drive_imu_cal, MAX_RPM 98) satuan perintah = m/s nyata.
        self.declare_parameter('max_wheel_speed', 0.37)   # maks terukur saat jalan terus
        self.declare_parameter('wheel_base', 0.37)      # sama dengan WHEEL_BASE firmware
        self.declare_parameter('log_commands', False)   # diagnosis: catat setiap perintah serial
        # Gyro terbukti berlawanan tanda dgn heading encoder (rasio -1.01) -> -1.0
        # (az pada /imu/data_raw TIDAK bisa dipakai menilai orientasi: firmware mengoffset az ke +1 g)
        self.declare_parameter('gyro_yaw_sign', -1.0)
        self.declare_parameter('gyro_yaw_scale', 1.0)
        self.declare_parameter('imu_timeout', 0.3)       # detik

        self.port = self.get_parameter('port').get_parameter_value().string_value
        self.baudrate = self.get_parameter('baudrate').get_parameter_value().integer_value
        self.publish_tf = self.get_parameter('publish_tf').get_parameter_value().bool_value
        self.odom_frame = self.get_parameter('odom_frame').get_parameter_value().string_value
        self.base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        self.imu_frame = self.get_parameter('imu_frame').get_parameter_value().string_value
        self.linear_scale = float(self.get_parameter('linear_scale').value)
        self.invert_angular = bool(self.get_parameter('invert_angular').value)
        self.use_gyro_yaw = bool(self.get_parameter('use_gyro_yaw').value)
        self.max_wheel_speed = float(self.get_parameter('max_wheel_speed').value)
        self.wheel_base = float(self.get_parameter('wheel_base').value)
        self.gyro_sign = float(self.get_parameter('gyro_yaw_sign').value)
        self.gyro_scale = float(self.get_parameter('gyro_yaw_scale').value)
        self.imu_timeout = float(self.get_parameter('imu_timeout').value)
        # state fusi heading
        self.gyro_theta = 0.0          # heading hasil integrasi gyro (rad, tidak di-wrap)
        self.gyro_bias = 0.0           # bias gz (rad/s), ditaksir saat robot diam
        self.last_imu_t = None         # monotonic
        self.last_gz = 0.0
        self.enc_prev = None           # (x, y, theta_enc) dari O sebelumnya
        self.enc_theta_unwrapped = 0.0
        self.fused = None              # (x, y, theta) hasil fusi
        self.still_since = None
        self.last_check_log = time.monotonic()
        self.check_ref = None
        self.angular_scale = float(self.get_parameter('angular_scale').value)

        self.get_logger().info(f"Menginisialisasi Arduino Bridge pada port: {self.port} ({self.baudrate} baud)")

        # Publisher ROS 2
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 10)
        # Debug firmware (diff_drive_imu_debug): baris 'D ...' -> /arduino/debug,
        # perintah 'D 1' / 'P <pwmR> <pwmL> <ms>' dari /arduino/debug_cmd -> serial
        self.debug_pub = self.create_publisher(String, 'arduino/debug', 50)
        # Diagnosis: x = heading encoder (unwrapped), y = heading gyro (unwrapped), z = selisih (rad)
        self.yaw_cmp_pub = self.create_publisher(Vector3, 'odom_yaw_compare', 10)
        self.create_subscription(String, 'arduino/debug_cmd', self.debug_cmd_callback, 10)

        # TF Broadcaster
        if self.publish_tf:
            self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # Subscriber /cmd_vel
        self.cmd_sub = self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)

        # Services
        self.reset_odom_srv = self.create_service(Trigger, 'reset_odom', self.handle_reset_odom)
        self.calib_imu_srv = self.create_service(Trigger, 'calibrate_imu', self.handle_calibrate_imu)
        self.stop_srv = self.create_service(Trigger, 'emergency_stop', self.handle_emergency_stop)

        # Serial Handle & Locks
        self.serial_conn = None
        self.serial_lock = threading.Lock()
        self.is_running = True

        if serial is None:
            self.get_logger().error("Modul 'pyserial' belum terpasang!")
            return

        # Buka koneksi serial
        self.connect_serial()

        # Thread pembaca data serial dari Arduino
        self.read_thread = threading.Thread(target=self.serial_read_loop, daemon=True)
        self.read_thread.start()

    def connect_serial(self):
        with self.serial_lock:
            try:
                if self.serial_conn and self.serial_conn.is_open:
                    self.serial_conn.close()
                self.serial_conn = serial.Serial(self.port, self.baudrate, timeout=1.0)
                time.sleep(1.0)  # Beri waktu Arduino boot/reset
                self.get_logger().info(f"Berhasil terhubung ke Arduino di {self.port}!")
                return True
            except Exception as e:
                self.get_logger().warn(f"Gagal membuka serial {self.port}: {e}. Akan dicoba lagi...")
                self.serial_conn = None
                return False

    def send_command(self, cmd_str: str):
        with self.serial_lock:
            if self.serial_conn and self.serial_conn.is_open:
                try:
                    if not cmd_str.endswith('\n'):
                        cmd_str += '\n'
                    self.serial_conn.write(cmd_str.encode('utf-8'))
                    if self.get_parameter('log_commands').value:
                        self.get_logger().info(f'[TX] {cmd_str.strip()}')
                    return True
                except Exception as e:
                    self.get_logger().error(f"Gagal mengirim data serial: {e}")
            return False

    def cmd_vel_callback(self, msg: Twist):
        # Format Arduino: C <linear_x> <angular_z>
        # Terapkan scaling kecepatan untuk responsivitas belok dan maju
        lin_x = msg.linear.x * self.linear_scale
        ang_z = msg.angular.z * self.angular_scale
        if self.max_wheel_speed > 0.0:
            lin_x, ang_z = self.limit_wheel_speed(lin_x, ang_z)
        if self.invert_angular:
            ang_z = -ang_z
        cmd = f"C {lin_x:.3f} {ang_z:.3f}"
        self.send_command(cmd)

    def limit_wheel_speed(self, v, w):
        """Batasi |v +- w*L/2| <= max_wheel_speed dengan prioritas pada putaran."""
        vmax = self.max_wheel_speed
        half = abs(w) * self.wheel_base / 2.0
        if half > vmax:                       # putaran saja sudah melebihi -> batasi w, v = 0
            w = math.copysign(2.0 * vmax / self.wheel_base, w)
            return 0.0, w
        allowed = vmax - half
        return max(-allowed, min(allowed, v)), w

    def debug_cmd_callback(self, msg: String):
        cmd = msg.data.strip()
        # Hanya perintah debug/kalibrasi firmware: D (log), P (PWM open-loop), M/S/G (kalibrasi),
        # W (simpan EEPROM), Q (tampilkan kalibrasi). Perintah gerak/reset tetap lewat jalur biasa.
        if cmd[:2] in ('D ', 'P ', 'M ', 'S ', 'G ') or cmd in ('W', 'Q'):
            self.send_command(cmd)
        else:
            self.get_logger().warn(f"debug_cmd ditolak: {cmd}")

    def handle_reset_odom(self, request, response):
        self.get_logger().info("Service /reset_odom dipanggil. Mengirim 'R' ke Arduino...")
        self.last_valid_x = 0.0
        self.last_valid_y = 0.0
        self.reset_fusion()
        ok = self.send_command("R")
        response.success = ok
        response.message = "Odometri di Arduino berhasil di-reset ke 0" if ok else "Gagal mengirim ke Arduino"
        return response

    def reset_fusion(self):
        self.gyro_theta = 0.0
        self.enc_prev = None
        self.enc_theta_unwrapped = 0.0
        self.fused = None
        self.check_ref = None

    def handle_calibrate_imu(self, request, response):
        self.get_logger().info("Service /calibrate_imu dipanggil. Mengirim 'K' ke Arduino...")
        ok = self.send_command("K")
        response.success = ok
        response.message = "Perintah kalibrasi IMU telah dikirim ke Arduino (diamkan robot ~2 detik)" if ok else "Gagal mengirim ke Arduino"
        return response

    def handle_emergency_stop(self, request, response):
        self.get_logger().info("Emergency Stop dipanggil! Menghentikan motor...")
        ok = self.send_command("C 0.000 0.000")
        response.success = ok
        response.message = "Motor robot dihentikan seketika (PWM 0)" if ok else "Gagal mengirim stop ke Arduino"
        return response

    def serial_read_loop(self):
        while self.is_running and rclpy.ok():
            if not self.serial_conn or not self.serial_conn.is_open:
                time.sleep(2.0)
                self.connect_serial()
                continue

            try:
                line = self.serial_conn.readline().decode('utf-8', errors='ignore').strip()
                if not line:
                    continue

                if line.startswith('O '):
                    self.parse_odometry(line)
                elif line.startswith('I '):
                    self.parse_imu(line)
                elif line.startswith('D '):
                    self.debug_pub.publish(String(data=line))
                elif line.startswith('#'):
                    self.get_logger().info(f"[Arduino]: {line}")
            except Exception as e:
                self.get_logger().warn(f"Kesalahan baca serial: {e}")
                time.sleep(1.0)

    def parse_odometry(self, line: str):
        # Format: O <x> <y> <theta> <vel_x> <vel_th> <encL> <encR>
        parts = line.split()
        if len(parts) < 8:
            return

        try:
            x = float(parts[1])
            y = float(parts[2])
            theta = float(parts[3])
            vel_x = float(parts[4])
            vel_th = float(parts[5])
            enc_l = int(parts[6])
            enc_r = int(parts[7])
        except ValueError:
            return

        if self.invert_angular:
            y = -y
            theta = -theta
            vel_th = -vel_th

        # Filter proteksi spike/noise serial UART (misal desimal hilang: 38146 bukan 3.8146)
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(theta)):
            return

        # Deteksi reset Arduino (x=0, y=0)
        if abs(x) < 0.001 and abs(y) < 0.001:
            self.last_valid_x = x
            self.last_valid_y = y
            self.consecutive_rejects = 0

        if hasattr(self, 'last_valid_x') and hasattr(self, 'last_valid_y'):
            dx = abs(x - self.last_valid_x)
            dy = abs(y - self.last_valid_y)
            # Jika lompatan lebih besar dari 0.5m dalam 1 siklus 50ms (~10 m/s)
            if dx > 0.50 or dy > 0.50 or abs(x) > 200.0 or abs(y) > 200.0:
                self.consecutive_rejects = getattr(self, 'consecutive_rejects', 0) + 1
                if self.consecutive_rejects > 5:
                    self.get_logger().info(f"[Odometry Sync] Menyelaraskan odometri baru ke x={x:.3f}, y={y:.3f}")
                    self.last_valid_x = x
                    self.last_valid_y = y
                    self.consecutive_rejects = 0
                else:
                    self.get_logger().warn(
                        f"[ODOMETRY SPIKE DITOLAK] Terdeteksi lonjakan data serial: x={x:.2f}, y={y:.2f} (dx={dx:.2f}, dy={dy:.2f}). Mengabaikan paket korup."
                    )
                    return
            else:
                self.consecutive_rejects = 0

        self.last_valid_x = x
        self.last_valid_y = y

        enc_theta = theta
        x, y, theta = self.fuse_heading(x, y, theta, vel_th)

        now_time = self.get_clock().now()
        # Berikan lead time 20ms (1/2 siklus 20Hz) untuk kestabilan transmisi ROS 2 tanpa distorsi waktu
        tf_time = now_time + Duration(nanoseconds=20_000_000)
        tf_msg = tf_time.to_msg()
        qx, qy, qz, qw = euler_to_quaternion(0.0, 0.0, theta)

        # 1. Publish Odometry
        odom_msg = Odometry()
        odom_msg.header.stamp = tf_msg
        odom_msg.header.frame_id = self.odom_frame
        odom_msg.child_frame_id = self.base_frame

        odom_msg.pose.pose.position.x = x
        odom_msg.pose.pose.position.y = y
        odom_msg.pose.pose.position.z = 0.0
        odom_msg.pose.pose.orientation.x = qx
        odom_msg.pose.pose.orientation.y = qy
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw

        # Covariance sederhana
        odom_msg.pose.covariance[0] = 0.01
        odom_msg.pose.covariance[7] = 0.01
        odom_msg.pose.covariance[35] = 0.05

        odom_msg.twist.twist.linear.x = vel_x
        odom_msg.twist.twist.linear.y = 0.0
        odom_msg.twist.twist.angular.z = vel_th
        odom_msg.twist.covariance[0] = 0.01
        odom_msg.twist.covariance[35] = 0.05

        self.odom_pub.publish(odom_msg)

        # 2. Broadcast TF (odom -> base_footprint)
        if self.publish_tf:
            t = TransformStamped()
            t.header.stamp = tf_msg
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.translation.z = 0.0
            t.transform.rotation.x = qx
            t.transform.rotation.y = qy
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(t)

    @staticmethod
    def _wrap(a):
        return math.atan2(math.sin(a), math.cos(a))

    def fuse_heading(self, x, y, theta_enc, vel_th_enc):
        """Jarak dari encoder, heading dari gyro. Return (x, y, theta) untuk dipublikasikan."""
        # Heading encoder (unwrapped) untuk diagnosis
        if self.enc_prev is not None:
            self.enc_theta_unwrapped += self._wrap(theta_enc - self.enc_prev[2])
        prev = self.enc_prev
        # Reset Arduino (posisi kembali ke 0) -> mulai ulang referensi
        if prev is not None and abs(x) < 1e-3 and abs(y) < 1e-3 and math.hypot(prev[0], prev[1]) > 0.05:
            prev = None
            self.fused = None
        self.enc_prev = (x, y, theta_enc)

        now = time.monotonic()
        gyro_fresh = (self.use_gyro_yaw and self.last_imu_t is not None
                      and (now - self.last_imu_t) < self.imu_timeout)

        if self.fused is None:
            self.fused = (x, y, theta_enc)
            self.gyro_theta = theta_enc
            return self.fused
        if prev is None:
            self.fused = (self.fused[0], self.fused[1], self.fused[2])
            return self.fused

        # jarak maju bertanda dari encoder (proyeksi ke heading encoder tengah langkah)
        d_enc = self._wrap(theta_enc - prev[2])
        th_mid_enc = prev[2] + d_enc / 2.0
        ds = (x - prev[0]) * math.cos(th_mid_enc) + (y - prev[1]) * math.sin(th_mid_enc)

        # Robot diam (encoder tidak berubah > 1 s) -> taksir bias gyro
        if abs(ds) < 1e-4 and abs(d_enc) < 1e-4:
            if self.still_since is None:
                self.still_since = now
            elif now - self.still_since > 1.0 and self.last_imu_t is not None:
                self.gyro_bias += 0.02 * (self.last_gz - self.gyro_bias)
        else:
            self.still_since = None

        # Pengaman arah: jika gyro & encoder berputar berlawanan arah -> matikan gyro
        if self.use_gyro_yaw:
            if self.check_ref is None:
                self.check_ref = (now, self.enc_theta_unwrapped, self.gyro_theta)
            elif now - self.check_ref[0] >= 2.0:
                de = self.enc_theta_unwrapped - self.check_ref[1]
                dg = self.gyro_theta - self.check_ref[2]
                if abs(de) > 0.5 and abs(dg) > 0.5 and de * dg < 0:
                    self.get_logger().error(
                        f'[Heading] ARAH GYRO BERLAWANAN dgn encoder (enc {math.degrees(de):.0f} deg, '
                        f'gyro {math.degrees(dg):.0f} deg). Gyro dimatikan; set gyro_yaw_sign:=-1.0 jika benar.')
                    self.use_gyro_yaw = False
                    gyro_fresh = False
                self.check_ref = (now, self.enc_theta_unwrapped, self.gyro_theta)

        fx, fy, fth = self.fused
        if gyro_fresh:
            new_th = self._wrap(self.gyro_theta)
        else:
            new_th = self._wrap(fth + d_enc)       # fallback: ikuti heading encoder
            self.gyro_theta = new_th
        mid = fth + self._wrap(new_th - fth) / 2.0
        fx += ds * math.cos(mid)
        fy += ds * math.sin(mid)
        self.fused = (fx, fy, new_th)

        # Diagnosis berkala
        self.yaw_cmp_pub.publish(Vector3(x=self.enc_theta_unwrapped, y=self.gyro_theta,
                                         z=self._wrap(self.gyro_theta - self.enc_theta_unwrapped)))
        if now - self.last_check_log > 10.0:
            self.last_check_log = now
            if not gyro_fresh and self.use_gyro_yaw:
                self.get_logger().warn('[Heading] data IMU tidak segar -> memakai heading encoder')
        return self.fused

    def parse_imu(self, line: str):
        # Format: I <ax> <ay> <az> <gx> <gy> <gz>
        parts = line.split()
        if len(parts) < 7:
            return

        try:
            ax = float(parts[1])
            ay = float(parts[2])
            az = float(parts[3])
            gx = float(parts[4])
            gy = float(parts[5])
            gz = float(parts[6])
        except ValueError:
            return

        # Integrasi heading gyro (z). Bias ditaksir saat robot diam (ZUPT).
        tnow = time.monotonic()
        if self.last_imu_t is not None:
            dt_i = min(tnow - self.last_imu_t, 0.2)
            wz = (gz - self.gyro_bias) * self.gyro_sign * self.gyro_scale
            self.gyro_theta += wz * dt_i
        self.last_imu_t = tnow
        self.last_gz = gz

        now = self.get_clock().now().to_msg()
        imu_msg = Imu()
        imu_msg.header.stamp = now
        imu_msg.header.frame_id = self.imu_frame

        # Akselerasi linier (m/s^2)
        imu_msg.linear_acceleration.x = ax
        imu_msg.linear_acceleration.y = ay
        imu_msg.linear_acceleration.z = az
        imu_msg.linear_acceleration_covariance[0] = 0.04
        imu_msg.linear_acceleration_covariance[4] = 0.04
        imu_msg.linear_acceleration_covariance[8] = 0.04

        # Kecepatan sudut (rad/s)
        imu_msg.angular_velocity.x = gx
        imu_msg.angular_velocity.y = gy
        imu_msg.angular_velocity.z = gz
        imu_msg.angular_velocity_covariance[0] = 0.02
        imu_msg.angular_velocity_covariance[4] = 0.02
        imu_msg.angular_velocity_covariance[8] = 0.02

        # Orientasi default (belum fusi filter orientation)
        imu_msg.orientation.w = 1.0
        imu_msg.orientation_covariance[0] = -1.0  # Menandakan belum ada estimasi orientasi mutlak

        self.imu_pub.publish(imu_msg)

    def destroy_node(self):
        self.is_running = False
        if self.serial_conn and self.serial_conn.is_open:
            self.send_command("C 0.0 0.0")
            self.serial_conn.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ArduinoBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
