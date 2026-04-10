/*
 * MPU-6050 Madgwick Filter — with Raw Data Logging Output
 * 
 * Same Madgwick filter as mpu6050_madgwick.ino, but serial output
 * includes BOTH raw accelerometer-derived angles and filtered angles
 * so the Python logger can plot the comparison.
 *
 * Use this firmware when running imu_logger.py.
 * Switch back to mpu6050_madgwick.ino for the 3D visualizer
 * (or just use this one — the visualizer will ignore the extra fields).
 */

#include <Wire.h>
#include <math.h>

const int MPU_ADDR = 0x68;

int16_t axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw;

float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;

// Quaternion state
float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;

float beta = 0.06f;

unsigned long lastTime;
const unsigned long LOOP_INTERVAL_US = 5000;  // 200 Hz

uint8_t loopCount = 0;
const uint8_t SERIAL_DECIMATION = 4;  // 50 Hz output

void writeMPUReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

float invSqrt(float x) {
  float halfx = 0.5f * x;
  float y = x;
  long i = *(long*)&y;
  i = 0x5f3759df - (i >> 1);
  y = *(float*)&i;
  y = y * (1.5f - (halfx * y * y));
  return y;
}

void madgwickUpdate(float gx, float gy, float gz,
                    float ax, float ay, float az,
                    float dt) {
  float recipNorm;
  float s0, s1, s2, s3;
  float qDot1, qDot2, qDot3, qDot4;
  float _2q0, _2q1, _2q2, _2q3;
  float _4q0, _4q1, _4q2;
  float _8q1, _8q2;
  float q0q0, q1q1, q2q2, q3q3;

  qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  qDot2 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
  qDot3 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
  qDot4 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

  if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
    recipNorm = invSqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;

    _2q0 = 2.0f * q0;
    _2q1 = 2.0f * q1;
    _2q2 = 2.0f * q2;
    _2q3 = 2.0f * q3;
    _4q0 = 4.0f * q0;
    _4q1 = 4.0f * q1;
    _4q2 = 4.0f * q2;
    _8q1 = 8.0f * q1;
    _8q2 = 8.0f * q2;
    q0q0 = q0 * q0;
    q1q1 = q1 * q1;
    q2q2 = q2 * q2;
    q3q3 = q3 * q3;

    s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

    recipNorm = invSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    s0 *= recipNorm;
    s1 *= recipNorm;
    s2 *= recipNorm;
    s3 *= recipNorm;

    qDot1 -= beta * s0;
    qDot2 -= beta * s1;
    qDot3 -= beta * s2;
    qDot4 -= beta * s3;
  }

  q0 += qDot1 * dt;
  q1 += qDot2 * dt;
  q2 += qDot3 * dt;
  q3 += qDot4 * dt;

  recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 *= recipNorm;
  q1 *= recipNorm;
  q2 *= recipNorm;
  q3 *= recipNorm;
}

void readSensors() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  axRaw = Wire.read() << 8 | Wire.read();
  ayRaw = Wire.read() << 8 | Wire.read();
  azRaw = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();
  gxRaw = Wire.read() << 8 | Wire.read();
  gyRaw = Wire.read() << 8 | Wire.read();
  gzRaw = Wire.read() << 8 | Wire.read();
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);

  writeMPUReg(0x6B, 0x00);
  delay(100);
  writeMPUReg(0x1A, 0x03);
  writeMPUReg(0x1B, 0x00);
  writeMPUReg(0x1C, 0x00);
  delay(100);

  // Calibrate gyro
  Serial.println("Calibrating gyro... keep sensor still");
  long sumGx = 0, sumGy = 0, sumGz = 0;
  const int CAL_SAMPLES = 1000;
  for (int i = 0; i < CAL_SAMPLES; i++) {
    readSensors();
    sumGx += gxRaw;
    sumGy += gyRaw;
    sumGz += gzRaw;
    delay(2);
  }
  gyroBiasX = (float)sumGx / CAL_SAMPLES;
  gyroBiasY = (float)sumGy / CAL_SAMPLES;
  gyroBiasZ = (float)sumGz / CAL_SAMPLES;

  // Initialize quaternion from accel
  readSensors();
  float ax = (float)axRaw / 16384.0f;
  float ay = (float)ayRaw / 16384.0f;
  float az = (float)azRaw / 16384.0f;
  float initRoll  = atan2(ay, az);
  float initPitch = atan2(-ax, sqrt(ay * ay + az * az));
  float cr = cos(initRoll * 0.5f);
  float sr = sin(initRoll * 0.5f);
  float cp = cos(initPitch * 0.5f);
  float sp = sin(initPitch * 0.5f);
  q0 = cr * cp;
  q1 = sr * cp;
  q2 = cr * sp;
  q3 = -sr * sp;

  lastTime = micros();
  Serial.println("MPU6050 Madgwick ready");
}

void loop() {
  unsigned long now = micros();
  if (now - lastTime < LOOP_INTERVAL_US) return;

  float dt = (now - lastTime) / 1000000.0f;
  lastTime = now;

  readSensors();

  float ax = (float)axRaw / 16384.0f;
  float ay = (float)ayRaw / 16384.0f;
  float az = (float)azRaw / 16384.0f;

  float gx = ((float)gxRaw - gyroBiasX) / 131.0f * (M_PI / 180.0f);
  float gy = ((float)gyRaw - gyroBiasY) / 131.0f * (M_PI / 180.0f);
  float gz = ((float)gzRaw - gyroBiasZ) / 131.0f * (M_PI / 180.0f);

  // Raw accel-only angles (for comparison)
  float rawRoll  = atan2(ay, az) * (180.0f / M_PI);
  float rawPitch = atan2(-ax, sqrt(ay * ay + az * az)) * (180.0f / M_PI);

  // Madgwick update
  madgwickUpdate(gx, gy, gz, ax, ay, az, dt);

  loopCount++;
  if (loopCount >= SERIAL_DECIMATION) {
    loopCount = 0;

    // Quaternion → Euler
    float roll  = atan2(2.0f * (q0 * q1 + q2 * q3),
                        1.0f - 2.0f * (q1 * q1 + q2 * q2)) * (180.0f / M_PI);
    float pitch = asin(constrain(2.0f * (q0 * q2 - q3 * q1), -1.0f, 1.0f)) * (180.0f / M_PI);
    float yaw   = atan2(2.0f * (q0 * q3 + q1 * q2),
                        1.0f - 2.0f * (q2 * q2 + q3 * q3)) * (180.0f / M_PI);

    // Output both raw and filtered
    Serial.print("Roll:"); Serial.print(roll, 2);
    Serial.print("\tPitch:"); Serial.print(pitch, 2);
    Serial.print("\tYaw:"); Serial.print(yaw, 2);
    Serial.print("\tRawRoll:"); Serial.print(rawRoll, 2);
    Serial.print("\tRawPitch:"); Serial.println(rawPitch, 2);
  }
}
