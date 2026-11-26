/*
 * ROS 2 Differential Drive Controller - Arduino Mega 2560
 * MENGGUNAKAN POLLING (Quadrature Decoding)
 * Versi SMOOTH - Low Pass Filter + Ramp Acceleration + PID Tuned
 * + IMU MPU6050 (I2C: SDA=pin20, SCL=pin21)
 */

#include <Arduino.h>
#include <Wire.h>
#include <MPU6050.h>

// ================= PIN CONFIG =================
#define PWM_R_FORWARD 10
#define PWM_R_BACKWARD 9
#define PWM_L_FORWARD 6
#define PWM_L_BACKWARD 5

#define ENC_R_A 16    // swap
#define ENC_R_B 17    // swap
#define ENC_L_A 15    // swap
#define ENC_L_B 14    // swap

// ================= ROBOT PARAMETER =================
const float WHEEL_RADIUS    = 0.04;
const float WHEEL_BASE      = 0.37;
const int   ENCODER_PPR     = 538;
const float MAX_RPM         = 200.0;
const float METER_PER_TICK  = (2.0 * PI * WHEEL_RADIUS) / ENCODER_PPR;

// ================= ENCODER STATE =================
long encoderCountR = 0;
long encoderCountL = 0;

int lastR_A = 0, lastR_B = 0;
int lastL_A = 0, lastL_B = 0;

long lastEncR = 0;
long lastEncL = 0;

// ================= ODOMETRY =================
float pos_x     = 0.0;
float pos_y     = 0.0;
float pos_theta = 0.0;
float vel_x     = 0.0;
float vel_th    = 0.0;

// ================= TARGET KECEPATAN =================
float target_linear  = 0.0;
float target_angular = 0.0;

float target_rpm_R  = 0.0;
float target_rpm_L  = 0.0;
float current_rpm_R = 0.0;
float current_rpm_L = 0.0;

// ================= SMOOTH - LOW PASS FILTER =================
float filtered_rpm_R = 0.0;
float filtered_rpm_L = 0.0;
const float RPM_FILTER_ALPHA = 0.25;

// ================= SMOOTH - RAMP ACCELERATION =================
float ramp_rpm_R = 0.0;
float ramp_rpm_L = 0.0;
// 8.0 RPM per 20ms = ~400 RPM/s (akselerasi responsif & sinkron dengan velocity smoother)
const float MAX_RPM_CHANGE = 8.0;

// ================= FEEDFORWARD + PI CONTROLLER =================
// Menghilangkan Kd karena menurunkan noise pulsa encoder kuantisasi
// Feedforward memikul beban kerja utama PWM, PI hanya koreksi halus
struct PIController {
  float kp, ki;
  float integral;
  float output;
};

PIController pi_R = {0.8, 0.3, 0, 0};
PIController pi_L = {0.8, 0.3, 0, 0};

// ================= TIMING =================
unsigned long last_control_time = 0;
unsigned long last_odom_time    = 0;
unsigned long last_cmd_time     = 0;
unsigned long last_imu_time     = 0;

const unsigned long CONTROL_PERIOD_MS = 20; // 50Hz kontrol motor
const unsigned long ODOM_PERIOD_MS    = 50; // 20Hz Odometri
const unsigned long CMD_TIMEOUT_MS    = 1000; // 1000ms failsafe toleransi komunikasi UART
const unsigned long IMU_PERIOD_MS     = 40; // 25Hz publish IMU (mengurangi beban Serial agar tidak blocking!)

// ================= IMU MPU6050 =================
MPU6050 mpu;

// Raw data
int16_t ax_raw, ay_raw, az_raw;
int16_t gx_raw, gy_raw, gz_raw;

// Konversi ke satuan SI
float ax_ms2, ay_ms2, az_ms2;   // m/s²
float gx_rads, gy_rads, gz_rads; // rad/s

// Kalibrasi offset (isi setelah jalankan kalibrasI)
float ax_offset = 0.0;
float ay_offset = 0.0;
float az_offset = 0.0;
float gx_offset = 0.0;
float gy_offset = 0.0;
float gz_offset = 0.0;

// Low pass filter IMU
float filt_ax = 0.0, filt_ay = 0.0, filt_az = 0.0;
float filt_gx = 0.0, filt_gy = 0.0, filt_gz = 0.0;
const float IMU_FILTER_ALPHA = 0.4; // 0.1=halus, 0.9=responsif

bool imu_ok = false;

String serialBuffer = "";

// ============================================================
//                          SETUP
// ============================================================
void setup() {
  Serial.begin(115200);

  // --- Motor pin ---
  pinMode(PWM_R_FORWARD, OUTPUT);
  pinMode(PWM_R_BACKWARD, OUTPUT);
  pinMode(PWM_L_FORWARD, OUTPUT);
  pinMode(PWM_L_BACKWARD, OUTPUT);

  // --- Encoder pin ---
  pinMode(ENC_R_A, INPUT_PULLUP);
  pinMode(ENC_R_B, INPUT_PULLUP);
  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);

  lastR_A = digitalRead(ENC_R_A);
  lastR_B = digitalRead(ENC_R_B);
  lastL_A = digitalRead(ENC_L_A);
  lastL_B = digitalRead(ENC_L_B);

  // --- Inisialisasi IMU ---
  Wire.begin();
  Wire.setClock(400000); // Fast I2C 400kHz

  mpu.initialize();

  if (mpu.testConnection()) {
    imu_ok = true;

    // Setting range:
    // Accelerometer: ±2g  → sensitivity 16384 LSB/g
    // Gyroscope:     ±250°/s → sensitivity 131 LSB/°/s
    mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
    mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);

    // DLPF (Digital Low Pass Filter) hardware level
    // 3 = 44Hz bandwidth — kurangi noise tanpa delay berlebih
    mpu.setDLPFMode(3);

    // Kalibrasi otomatis offset (robot harus diam saat setup)
    calibrateIMU();

    Serial.println("# IMU MPU6050 OK - Calibrated");
  } else {
    imu_ok = false;
    Serial.println("# IMU MPU6050 GAGAL - Cek wiring SDA(20) SCL(21)");
  }

  stopMotors();
  serialBuffer.reserve(64);

  delay(500);
  Serial.println("# Arduino Mega Ready - ROS2 Diff Drive + IMU");
}

// ============================================================
//                    KALIBRASI IMU
// Rata-rata 200 sampel saat robot diam
// ============================================================
void calibrateIMU() {
  Serial.println("# Kalibrasi IMU... Jangan gerakkan robot");
  long sum_ax = 0, sum_ay = 0, sum_az = 0;
  long sum_gx = 0, sum_gy = 0, sum_gz = 0;
  const int samples = 200;

  for (int i = 0; i < samples; i++) {
    int16_t a1, a2, a3, g1, g2, g3;
    mpu.getMotion6(&a1, &a2, &a3, &g1, &g2, &g3);
    sum_ax += a1; sum_ay += a2; sum_az += a3;
    sum_gx += g1; sum_gy += g2; sum_gz += g3;
    delay(5);
  }

  // Offset accelerometer (az target = +16384 karena gravitasi ke atas)
  ax_offset = (float)sum_ax / samples;
  ay_offset = (float)sum_ay / samples;
  az_offset = (float)sum_az / samples - 16384.0;

  // Offset gyro (target = 0)
  gx_offset = (float)sum_gx / samples;
  gy_offset = (float)sum_gy / samples;
  gz_offset = (float)sum_gz / samples;

  Serial.println("# Kalibrasi IMU selesai");
}

// ============================================================
//                          LOOP
// ============================================================
void loop() {
  unsigned long now = millis();

  readSerialCommand();

  // Failsafe. PAKAI millis() BARU: `now` diambil sebelum readSerialCommand(), sehingga
  // last_cmd_time bisa > now -> (now - last_cmd_time) underflow unsigned -> failsafe salah
  // terpicu dan perintah yang baru diterima langsung dinolkan (robot tersendat/kedut).
  if (millis() - last_cmd_time > CMD_TIMEOUT_MS) {
    target_linear  = 0.0;
    target_angular = 0.0;
  }

  // Update encoder setiap loop
  updateEncoder();

  // Kontrol motor 50Hz
  if (now - last_control_time >= CONTROL_PERIOD_MS) {
    float dt = (now - last_control_time) / 1000.0;
    last_control_time = now;

    computeTargetRPM();
    computeCurrentRPM(dt);
    runPIDControl(dt);
  }

  // Odometry 20Hz
  if (now - last_odom_time >= ODOM_PERIOD_MS) {
    float dt = (now - last_odom_time) / 1000.0;
    last_odom_time = now;

    updateOdometry(dt);
    sendOdometry();
  }

  // IMU 50Hz
  if (imu_ok && (now - last_imu_time >= IMU_PERIOD_MS)) {
    last_imu_time = now;
    readIMU();
    sendIMU();
  }
}

// ============================================================
//                      BACA IMU
// ============================================================
void readIMU() {
  mpu.getMotion6(&ax_raw, &ay_raw, &az_raw,
                 &gx_raw, &gy_raw, &gz_raw);

  // Koreksi offset
  float ax_c = ax_raw - ax_offset;
  float ay_c = ay_raw - ay_offset;
  float az_c = az_raw - az_offset;
  float gx_c = gx_raw - gx_offset;
  float gy_c = gy_raw - gy_offset;
  float gz_c = gz_raw - gz_offset;

  // Konversi ke SI
  // Accelerometer: LSB/g = 16384, g = 9.80665 m/s²
  float raw_ax = (ax_c / 16384.0) * 9.80665;
  float raw_ay = (ay_c / 16384.0) * 9.80665;
  float raw_az = (az_c / 16384.0) * 9.80665;

  // Gyroscope: LSB/°/s = 131, konversi ke rad/s
  float raw_gx = (gx_c / 131.0) * (PI / 180.0);
  float raw_gy = (gy_c / 131.0) * (PI / 180.0);
  float raw_gz = (gz_c / 131.0) * (PI / 180.0);

  // Low pass filter software
  filt_ax = IMU_FILTER_ALPHA * raw_ax + (1.0 - IMU_FILTER_ALPHA) * filt_ax;
  filt_ay = IMU_FILTER_ALPHA * raw_ay + (1.0 - IMU_FILTER_ALPHA) * filt_ay;
  filt_az = IMU_FILTER_ALPHA * raw_az + (1.0 - IMU_FILTER_ALPHA) * filt_az;
  filt_gx = IMU_FILTER_ALPHA * raw_gx + (1.0 - IMU_FILTER_ALPHA) * filt_gx;
  filt_gy = IMU_FILTER_ALPHA * raw_gy + (1.0 - IMU_FILTER_ALPHA) * filt_gy;
  filt_gz = IMU_FILTER_ALPHA * raw_gz + (1.0 - IMU_FILTER_ALPHA) * filt_gz;

  ax_ms2  = filt_ax;
  ay_ms2  = filt_ay;
  az_ms2  = filt_az;
  gx_rads = filt_gx;
  gy_rads = filt_gy;
  gz_rads = filt_gz;
}

// ============================================================
//                  KIRIM IMU KE ROS 2
// Format: I ax ay az gx gy gz
// Satuan: m/s² untuk accel, rad/s untuk gyro
// ============================================================
void sendIMU() {
  Serial.print("I ");
  Serial.print(ax_ms2, 4);  Serial.print(" ");
  Serial.print(ay_ms2, 4);  Serial.print(" ");
  Serial.print(az_ms2, 4);  Serial.print(" ");
  Serial.print(gx_rads, 4); Serial.print(" ");
  Serial.print(gy_rads, 4); Serial.print(" ");
  Serial.println(gz_rads, 4);
}

// ============================================================
//              UPDATE ENCODER (POLLING METHOD)
// ============================================================
void updateEncoder() {
  int currentR_A = digitalRead(ENC_R_A);
  int currentR_B = digitalRead(ENC_R_B);

  if (currentR_A != lastR_A) {
    if (currentR_B != currentR_A) encoderCountR++;
    else encoderCountR--;
  }
  lastR_A = currentR_A;
  lastR_B = currentR_B;

  int currentL_A = digitalRead(ENC_L_A);
  int currentL_B = digitalRead(ENC_L_B);

  if (currentL_A != lastL_A) {
    if (currentL_B != currentL_A) encoderCountL--;
    else encoderCountL++;
  }
  lastL_A = currentL_A;
  lastL_B = currentL_B;
}

// ============================================================
//             KONVERSI cmd_vel -> TARGET RPM RODA
// ============================================================
void computeTargetRPM() {
  float v_R = target_linear + (target_angular * WHEEL_BASE / 2.0);
  float v_L = target_linear - (target_angular * WHEEL_BASE / 2.0);

  target_rpm_R = (v_R / WHEEL_RADIUS) * 60.0 / (2.0 * PI);
  target_rpm_L = (v_L / WHEEL_RADIUS) * 60.0 / (2.0 * PI);

  target_rpm_R = constrain(target_rpm_R, -MAX_RPM, MAX_RPM);
  target_rpm_L = constrain(target_rpm_L, -MAX_RPM, MAX_RPM);
}

// ============================================================
//         HITUNG RPM AKTUAL + LOW PASS FILTER
// ============================================================
void computeCurrentRPM(float dt) {
  long delta_R = encoderCountR - lastEncR;
  long delta_L = encoderCountL - lastEncL;
  lastEncR = encoderCountR;
  lastEncL = encoderCountL;

  float raw_rpm_R = ((float)delta_R / ENCODER_PPR) * (60.0 / dt);
  float raw_rpm_L = ((float)delta_L / ENCODER_PPR) * (60.0 / dt);

  filtered_rpm_R = RPM_FILTER_ALPHA * raw_rpm_R + (1.0 - RPM_FILTER_ALPHA) * filtered_rpm_R;
  filtered_rpm_L = RPM_FILTER_ALPHA * raw_rpm_L + (1.0 - RPM_FILTER_ALPHA) * filtered_rpm_L;

  current_rpm_R = filtered_rpm_R;
  current_rpm_L = filtered_rpm_L;
}

// ============================================================
//                  FEEDFORWARD + PI CONTROLLER
// ============================================================
float piCompute(PIController &pi, float setpoint, float measured, float dt) {
  float error = setpoint - measured;
  pi.integral += error * dt;
  pi.integral = constrain(pi.integral, -35.0, 35.0);
  pi.output = pi.kp * error + pi.ki * pi.integral;
  return pi.output;
}

// ============================================================
//              FEEDFORWARD + PI + RAMP ACCELERATION
// ============================================================
void runPIDControl(float dt) {
  float diff_R = target_rpm_R - ramp_rpm_R;
  float diff_L = target_rpm_L - ramp_rpm_L;

  ramp_rpm_R += constrain(diff_R, -MAX_RPM_CHANGE, MAX_RPM_CHANGE);
  ramp_rpm_L += constrain(diff_L, -MAX_RPM_CHANGE, MAX_RPM_CHANGE);

  // Jika target dan ramp sudah mendekati 0, matikan motor secara bersih
  if (abs(ramp_rpm_R) < 1.0 && abs(ramp_rpm_L) < 1.0 &&
      abs(target_rpm_R) < 1.0 && abs(target_rpm_L) < 1.0) {
    stopMotors();
    pi_R.integral = 0;
    pi_L.integral = 0;
    ramp_rpm_R = 0;
    ramp_rpm_L = 0;
    return;
  }

  // 1. Velocity Feedforward: Estimasi PWM teoritis langsung dari target RPM
  // Formula: PWM_ff = (ramp_rpm / MAX_RPM) * 255.0
  float ff_R = (ramp_rpm_R / MAX_RPM) * 255.0;
  float ff_L = (ramp_rpm_L / MAX_RPM) * 255.0;

  // 2. PI Feedback: Mengoreksi selisih friksi riil antar roda
  float fb_R = piCompute(pi_R, ramp_rpm_R, current_rpm_R, dt);
  float fb_L = piCompute(pi_L, ramp_rpm_L, current_rpm_L, dt);

  float pwm_R = ff_R + fb_R;
  float pwm_L = ff_L + fb_L;

  // 3. Static Friction (Stiction) Offset: Hanya saat motor bergerak (> 1.0 RPM)
  const float STICTION_PWM = 25.0;
  if (ramp_rpm_R > 1.0) {
    pwm_R += STICTION_PWM;
  } else if (ramp_rpm_R < -1.0) {
    pwm_R -= STICTION_PWM;
  }

  if (ramp_rpm_L > 1.0) {
    pwm_L += STICTION_PWM;
  } else if (ramp_rpm_L < -1.0) {
    pwm_L -= STICTION_PWM;
  }

  pwm_R = constrain(pwm_R, -255.0, 255.0);
  pwm_L = constrain(pwm_L, -255.0, 255.0);

  setMotorR((int)pwm_R);
  setMotorL((int)pwm_L);
}

// ============================================================
//                   PERHITUNGAN ODOMETRY
// ============================================================
void updateOdometry(float dt) {
  static long prev_enc_R = 0;
  static long prev_enc_L = 0;

  float d_R = (encoderCountR - prev_enc_R) * METER_PER_TICK;
  float d_L = (encoderCountL - prev_enc_L) * METER_PER_TICK;
  prev_enc_R = encoderCountR;
  prev_enc_L = encoderCountL;

  float d_center = (d_R + d_L) / 2.0;
  float d_theta  = (d_R - d_L) / WHEEL_BASE;

  pos_x     += d_center * cos(pos_theta + d_theta / 2.0);
  pos_y     += d_center * sin(pos_theta + d_theta / 2.0);
  pos_theta += d_theta;

  while (pos_theta >  PI) pos_theta -= 2.0 * PI;
  while (pos_theta < -PI) pos_theta += 2.0 * PI;

  vel_x  = d_center / dt;
  vel_th = d_theta / dt;
}

// ============================================================
//                   KIRIM ODOMETRY KE ROS 2
// ============================================================
void sendOdometry() {
  Serial.print("O ");
  Serial.print(pos_x, 4);      Serial.print(" ");
  Serial.print(pos_y, 4);      Serial.print(" ");
  Serial.print(pos_theta, 4);  Serial.print(" ");
  Serial.print(vel_x, 4);      Serial.print(" ");
  Serial.print(vel_th, 4);     Serial.print(" ");
  Serial.print(encoderCountL); Serial.print(" ");
  Serial.println(encoderCountR);
}

// ============================================================
//                   PARSER PERINTAH SERIAL
// ============================================================
void readSerialCommand() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n') {
      parseCommand(serialBuffer);
      serialBuffer = "";
    } else if (c != '\r') {
      serialBuffer += c;
      if (serialBuffer.length() > 60) serialBuffer = "";
    }
  }
}

void parseCommand(String cmd) {
  cmd.trim();
  if (cmd.length() < 3) return;

  if (cmd.charAt(0) == 'C') {
    int sp1 = cmd.indexOf(' ');
    int sp2 = cmd.indexOf(' ', sp1 + 1);
    if (sp1 < 0 || sp2 < 0) return;

    target_linear  = cmd.substring(sp1 + 1, sp2).toFloat();
    target_angular = cmd.substring(sp2 + 1).toFloat();
    last_cmd_time  = millis();
  }
  else if (cmd.charAt(0) == 'R') {
    pos_x = pos_y = pos_theta = 0.0;
    encoderCountR = encoderCountL = 0;
    ramp_rpm_R = ramp_rpm_L = 0.0;
    pi_R.integral = 0;
    pi_L.integral = 0;
    Serial.println("# Odometry reset");
  }
  else if (cmd.charAt(0) == 'K') {
    // Perintah kalibrasi ulang IMU via Serial
    if (imu_ok) calibrateIMU();
  }
}

// ============================================================
//                     MOTOR CONTROL
// ============================================================
void setMotorR(int speed) {
  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    analogWrite(PWM_R_FORWARD, speed);
    analogWrite(PWM_R_BACKWARD, 0);
  } else if (speed < 0) {
    analogWrite(PWM_R_FORWARD, 0);
    analogWrite(PWM_R_BACKWARD, -speed);
  } else {
    analogWrite(PWM_R_FORWARD, 0);
    analogWrite(PWM_R_BACKWARD, 0);
  }
}

void setMotorL(int speed) {
  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    analogWrite(PWM_L_FORWARD, speed);
    analogWrite(PWM_L_BACKWARD, 0);
  } else if (speed < 0) {
    analogWrite(PWM_L_FORWARD, 0);
    analogWrite(PWM_L_BACKWARD, -speed);
  } else {
    analogWrite(PWM_L_FORWARD, 0);
    analogWrite(PWM_L_BACKWARD, 0);
  }
}

void stopMotors() {
  analogWrite(PWM_R_FORWARD, 0);
  analogWrite(PWM_R_BACKWARD, 0);
  analogWrite(PWM_L_FORWARD, 0);
  analogWrite(PWM_L_BACKWARD, 0);
}
