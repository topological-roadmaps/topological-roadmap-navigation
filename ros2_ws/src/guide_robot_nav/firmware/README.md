# Firmware Arduino Robot Real (Differential Drive & IMU)

Folder ini berisi sketch Arduino Mega 2560 untuk pengujian motor, sensor IMU, dan kontrol differential drive pada robot real.

Setiap sketch ditaruh di folder dengan nama yang sesuai agar kompatibel langsung dengan **Arduino IDE** tanpa perlu memindahkan folder.

---

## 📁 Daftar File & Kegunaan

### 1. `motor_test/motor_test.ino`
* **Tujuan**: Menguji motor driver, arah putaran roda (kanan/kiri), dan pembacaan encoder secara mandiri via Serial Monitor (115200 baud).
* **Karakteristik**: Tanpa ROS, tanpa PID (murni raw PWM).
* **Perintah Serial Monitor**:
  * `w` : Maju (kedua motor)
  * `s` : Mundur (kedua motor)
  * `a` : Putar kiri di tempat (pivot)
  * `d` : Putar kanan di tempat (pivot)
  * `x` : Stop semua motor
  * `R<pwm>` : Uji motor kanan saja (misal `R150` atau `R-150`)
  * `L<pwm>` : Uji motor kiri saja (misal `L150` atau `L-150`)
  * `v<pwm>` : Set kecepatan dasar untuk w/s/a/d (default: 150)
  * `e` : Cetak status encoder & PWM

### 2. `diff_drive_imu/diff_drive_imu.ino`
* **Tujuan**: Firmware utama pengendali robot real yang berkomunikasi dengan ROS 2.
* **Fitur**:
  * PID Speed Controller (Kp=1.5, Ki=0.8, Kd=0.02)
  * Low Pass Filter & Ramp Acceleration untuk gerakan halus (smooth)
  * Polling Quadrature Decoder untuk kedua encoder
  * IMU MPU6050 (I2C) filter & kalibrasi offset
  * Kalkulasi Odometri terintegrasi (posisi x, y, theta & kecepatan vx, vth)
* **Protokol Serial (115200 baud)**:
  * **Input dari ROS 2**:
    * `C <linear> <angular>` : Target kecepatan (m/s dan rad/s)
    * `R` : Reset odometri ke 0
    * `K` : Kalibrasi ulang sensor IMU
  * **Output ke ROS 2**:
    * `O <x> <y> <theta> <vel_x> <vel_th> <enc_L> <enc_R>` : Data odometri (20 Hz)
    * `I <ax> <ay> <az> <gx> <gy> <gz>` : Data IMU m/s² dan rad/s (50 Hz)

### 3. `imu_motor_test/imu_motor_test.ino`
* **Tujuan**: Menguji apakah switching PWM motor menimbulkan noise elektrik / interferensi pada bus I2C IMU MPU6050.
* **Catatan**: Sebaiknya roda diganjal/diangkat saat menjalankan tes ini.

### 4. `imu_test/imu_test.ino`
* **Tujuan**: Isolasi sensor IMU MPU6050 untuk memastikan komunikasi I2C lancar dan melihat data akselerometer & giroskop via Serial Monitor.

---

## 🔌 Konfigurasi Pin Arduino Mega 2560

| Komponen | Pin Arduino Mega | Keterangan |
| :--- | :--- | :--- |
| **Motor Kanan Forward** | Pin 9 (PWM) | Driver Motor |
| **Motor Kanan Backward** | Pin 10 (PWM) | Driver Motor |
| **Motor Kiri Forward** | Pin 5 (PWM) | Driver Motor |
| **Motor Kiri Backward** | Pin 6 (PWM) | Driver Motor |
| **Encoder Kanan A** | Pin 16 | Sensor Hall / Optocoupler |
| **Encoder Kanan B** | Pin 17 | Sensor Hall / Optocoupler |
| **Encoder Kiri A** | Pin 15 | Sensor Hall / Optocoupler |
| **Encoder Kiri B** | Pin 14 | Sensor Hall / Optocoupler |
| **IMU MPU6050 SDA** | Pin 20 | I2C Hardware |
| **IMU MPU6050 SCL** | Pin 21 | I2C Hardware |

---

## ⚙️ Parameter Robot Fisik

* **Radius Roda ($r$)**: `0.04 m` (Diameter 80 mm)
* **Wheel Base ($L$)**: `0.37 m` (Jarak antar roda 37 cm)
* **PPR Encoder**: `538 tick/putaran`
* **Baud Rate**: `115200`

---

## 🛠️ Cara Menggunakan dengan PlatformIO di VS Code

Setiap folder sketch telah dilengkapi file [`platformio.ini`](file:///home/user/explore_ws/src/guide_robot_nav/firmware/motor_test/platformio.ini).

### Di VS Code:
1. Buka folder salah satu sketch di VS Code, misalnya:
   * `File` > `Open Folder...` > `/home/user/explore_ws/src/guide_robot_nav/firmware/motor_test`
   * Atau jalankan di terminal:
     ```bash
     code /home/user/explore_ws/src/guide_robot_nav/firmware/motor_test
     ```
2. Di pojok kiri bawah (status bar VS Code) atau di menu PlatformIO (ikon alien di sidebar):
   * **Build (Centang ✓)** : Mengompilasi kode
   * **Upload (Panah kanan →)** : Upload firmware ke Arduino Mega (otomatis deteksi port USB)
   * **Serial Monitor (Ikon Steker/Plug)** : Membuka monitor serial (otomatis baudrate 115200)

### Lewat Terminal / CLI (pio):
```bash
# Build:
cd /home/user/explore_ws/src/guide_robot_nav/firmware/motor_test
pio run

# Upload ke Arduino Mega:
pio run --target upload

# Buka Serial Monitor:
pio device monitor
```


### `diff_drive_imu_cal/diff_drive_imu_cal.ino` (DISARANKAN untuk robot real)
Sama dengan `diff_drive_imu` + log debug + **kalibrasi motor tersimpan di EEPROM** (tidak perlu
upload ulang tiap mengganti angka). Feedforward: `PWM = STICTION + (255 - STICTION) * rpm / MAX_RPM`.

Perintah serial tambahan (dikirim lewat `ros2 topic pub --once /arduino/debug_cmd std_msgs/msg/String "{data: 'Q'}"`):
`D 1`/`D 0` log, `P <pwmR> <pwmL> <ms>` PWM open-loop, `M <rpm>` MAX_RPM, `S <pwm>` STICTION_PWM,
`G <kp> <ki>` gain PI, `W` simpan ke EEPROM, `Q` tampilkan kalibrasi.

**Langkah kalibrasi**
1. Upload: `cd firmware/diff_drive_imu_cal && pio run -t upload` (matikan semua node ROS dulu).
2. Jalankan HANYA `ros2 launch guide_robot_nav robot_real.launch.py` (Nav2 jangan dijalankan).
3. Robot di lantai, kosong >= 1 m di depan & belakang. `ros2 run guide_robot_nav motor_debug calibrate`
   -> robot maju-mundur dengan PWM naik bertahap -> tampil MAX_RPM & STICTION_PWM -> jawab `y` untuk simpan.
4. Verifikasi: `ros2 run guide_robot_nav motor_debug step 0.25` (roda mulai < 0,3 s, 90% target < 0,6 s).
5. Jalankan robot dengan batas roda hasil kalibrasi:
   `ros2 launch guide_robot_nav robot_real.launch.py max_wheel_speed:=<nilai dari langkah 3>`
