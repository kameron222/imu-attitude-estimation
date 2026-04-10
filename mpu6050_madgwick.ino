/*
 * MPU-6050 Attitude Estimation — Madgwick Filter (Quaternion)
 * 
 * Uses a gradient-descent quaternion filter instead of Euler-based
 * complementary filter. All sensor fusion happens in quaternion space,
 * so there's no gimbal lock. Euler angles are only computed at the
 * end for display.
 *
 * Reference: Sebastian Madgwick, "An efficient orientation filter
 * for inertial and inertial/magnetic sensor arrays" (2010)
 */

#include <Wire.h>
#include <math.h>

const int MPU_ADDR = 0x68;

// Raw sensor data
int16_t axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw;

// Gyro bias
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;

// Quaternion (w, x, y, z)
float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;

// Madgwick filter gain — controls how aggressively accel corrects gyro drift
// Higher = more accel trust (noisier but corrects faster)
// Lower  = more gyro trust (smoother but drifts more)
// 0.04–0.1 is typical for 6-axis IMU
float beta = 0.06f;

// Timing
unsigned long lastTime;
const unsigned long LOOP_INTERVAL_US = 5000;  // 200 Hz (5ms)

// Output decimation — send serial at ~50 Hz to avoid flooding
uint8_t loopCount = 0;
const uint8_t SERIAL_DECIMATION = 4;  // 200/4 = 50 Hz output

void writeMPUReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

float invSqrt(float x) {
  // Fast inverse square root (good enough for embedded)
  float halfx = 0.5f * x;
  float y = x;
  long i = *(long*)&y;
  i = 0x5f3759df - (i >> 1);
  y = *(float*)&i;
  y = y * (1.5f - (halfx * y * y));  // One Newton-Raphson iteration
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

  // Rate of change of quaternion from gyroscope
  qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  qDot2 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
  qDot3 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
  qDot4 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

  // Compute feedback only if accelerometer measurement valid
  // (avoids NaN in normalisation)
  if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {

    // Normalise accelerometer measurement
    recipNorm = invSqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;

    // Auxiliary variables to avoid repeated arithmetic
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

    // Gradient descent corrective step
    s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

    // Normalise step magnitude
    recipNorm = invSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    s0 *= recipNorm;
    s1 *= recipNorm;
    s2 *= recipNorm;
    s3 *= recipNorm;

    // Apply feedback step
    qDot1 -= beta * s0;
    qDot2 -= beta * s1;
    qDot3 -= beta * s2;
    qDot4 -= beta * s3;
  }

  // Integrate rate of change of quaternion
  q0 += qDot1 * dt;
  q1 += qDot2 * dt;
  q2 += qDot3 * dt;
  q3 += qDot4 * dt;

  // Normalise quaternion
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
  Wire.read(); Wire.read();  // Skip temperature
  gxRaw = Wire.read() << 8 | Wire.read();
  gyRaw = Wire.read() << 8 | Wire.read();
  gzRaw = Wire.read() << 8 | Wire.read();
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);

  // Wake up MPU-6050
  writeMPUReg(0x6B, 0x00);
  delay(100);

  // DLPF = mode 3 (~44 Hz bandwidth)
  writeMPUReg(0x1A, 0x03);

  // Gyro ±250°/s
  writeMPUReg(0x1B, 0x00);

  // Accel ±2g
  writeMPUReg(0x1C, 0x00);

  delay(100);

  // Calibrate gyro — KEEP SENSOR STILL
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

  Serial.print("Gyro bias: ");
  Serial.print(gyroBiasX, 1); Serial.print(", ");
  Serial.print(gyroBiasY, 1); Serial.print(", ");
  Serial.println(gyroBiasZ, 1);

  // Initialize quaternion from accelerometer
  readSensors();
  float ax = (float)axRaw / 16384.0f;
  float ay = (float)ayRaw / 16384.0f;
  float az = (float)azRaw / 16384.0f;

  float initRoll  = atan2(ay, az);
  float initPitch = atan2(-ax, sqrt(ay * ay + az * az));

  // Convert initial Euler to quaternion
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

  // Convert to physical units
  // Accel in g's
  float ax = (float)axRaw / 16384.0f;
  float ay = (float)ayRaw / 16384.0f;
  float az = (float)azRaw / 16384.0f;

  // Gyro in rad/s (Madgwick expects radians)
  float gx = ((float)gxRaw - gyroBiasX) / 131.0f * (M_PI / 180.0f);
  float gy = ((float)gyRaw - gyroBiasY) / 131.0f * (M_PI / 180.0f);
  float gz = ((float)gzRaw - gyroBiasZ) / 131.0f * (M_PI / 180.0f);

  // Run Madgwick filter
  madgwickUpdate(gx, gy, gz, ax, ay, az, dt);

  // Decimate serial output
  loopCount++;
  if (loopCount >= SERIAL_DECIMATION) {
    loopCount = 0;

    // Quaternion → Euler angles (for display only)
    float roll  = atan2(2.0f * (q0 * q1 + q2 * q3),
                        1.0f - 2.0f * (q1 * q1 + q2 * q2)) * (180.0f / M_PI);
    float pitch = asin(constrain(2.0f * (q0 * q2 - q3 * q1), -1.0f, 1.0f)) * (180.0f / M_PI);
    float yaw   = atan2(2.0f * (q0 * q3 + q1 * q2),
                        1.0f - 2.0f * (q2 * q2 + q3 * q3)) * (180.0f / M_PI);

    Serial.print("Roll:");
    Serial.print(roll, 2);
    Serial.print("\tPitch:");
    Serial.print(pitch, 2);
    Serial.print("\tYaw:");
    Serial.println(yaw, 2);
  }
}
