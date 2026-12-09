#include <Wire.h>
#include <math.h>

// ===== MPU6050 SETTINGS =====
const int MPU_ADDR = 0x68;
bool mpuAvailable = false;
float gyroZ_offset = 0.0f;
float currentHeading = 0.0f;
float rollAngle = 0.0f;
float pitchAngle = 0.0f;
unsigned long lastHeadingTime = 0;
unsigned long lastHeadingCheckTime = 0;

// MPU6050 GYROSCOPE
// =================================================

float getGyroZ() {
  if (!mpuAvailable) return 0.0f;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);

  if (Wire.endTransmission(false) != 0) {
    mpuAvailable = false;
    return 0.0f;
  }

  if (Wire.requestFrom(MPU_ADDR, 2, true) != 2) {
    mpuAvailable = false;
    return 0.0f;
  }

  int16_t rawGZ = (int16_t)(((uint16_t)Wire.read() << 8) | (uint16_t)Wire.read());
  float gz = (rawGZ / 131.0f) - gyroZ_offset;

  if (fabsf(gz) < 0.6f) return 0.0f;
  return gz;
}

 void updateHeading() {
  if (!mpuAvailable) return;

  unsigned long now = micros();
  float dt = (now - lastHeadingTime) / 1000000.0f;
  lastHeadingTime = now;

  float gz = getGyroZ();
  currentHeading += gz * dt;
}

  // Roll 25   and   Pitch 30 // 

  bool readTiltAngles(float &roll, float &pitch) {
  if (!mpuAvailable) return false;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 6, true) != 6) return false;

  int16_t ax = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t ay = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t az = (int16_t)((Wire.read() << 8) | Wire.read());

  float x = ax / 16384.0f;
  float y = ay / 16384.0f;
  float z = az / 16384.0f;

  roll = atan2f(y, z) * 180.0f / PI;
  pitch = atan2f(-x, sqrtf(y * y + z * z)) * 180.0f / PI;

  return true;
}

// ===== MPU6050 INITIALIZATION & CALIBRATION =====

  void initMPU6050() {
  Wire.begin(21, 22);
  Wire.setTimeOut(20);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);

  if (Wire.endTransmission() == 0) {
    mpuAvailable = true;
    Serial.println("MPU6050 found. Keep robot still for calibration...");

    long sum = 0;
    int samples = 0;

    for (int i = 0; i < 400; i++) {
      Wire.beginTransmission(MPU_ADDR);
      Wire.write(0x47);

      if (Wire.endTransmission(false) == 0 &&
          Wire.requestFrom(MPU_ADDR, 2, true) == 2) {
        int16_t gz = (int16_t)(((uint16_t)Wire.read() << 8) | (uint16_t)Wire.read());
        sum += gz;
        samples++;
      }
      delay(3); 
    }

    if (samples >= 300) {
      gyroZ_offset = (sum / (float)samples) / 131.0f;
      Serial.print("Gyro offset calibrated: ");
      Serial.println(gyroZ_offset);
    } else {
      mpuAvailable = false;
      Serial.println("Gyro calibration failed. Using fallback timings.");
    }
  } else {
    mpuAvailable = false;
    Serial.println("MPU6050 not found. Using timed turns.");
  }

  currentHeading = 0.0f;
  lastHeadingTime = micros();
  lastHeadingCheckTime = millis();
  }
  
