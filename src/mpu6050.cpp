#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "mpu6050.h"

static float gyroOffset = 0.0f;  // Rohwert-Offset der Pitch-Achse

static bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
}

static bool readRaw(int16_t acc[3], int16_t gyr[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);  // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)14, true) != 14) return false;

  for (int i = 0; i < 3; i++) acc[i] = (int16_t)(Wire.read() << 8 | Wire.read());
  Wire.read(); Wire.read();  // Temperatur überspringen
  for (int i = 0; i < 3; i++) gyr[i] = (int16_t)(Wire.read() << 8 | Wire.read());
  return true;
}

bool mpuBegin() {
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  if (!writeReg(0x6B, 0x01)) return false;  // PWR_MGMT_1: aufwecken, PLL mit Gyro-X-Takt
  delay(100);
  // 1 kHz Messrate: der Regler (200 Hz) liest so immer einen frischen Wert
  writeReg(0x19, 0);     // SMPLRT_DIV: 1 kHz / (1+0) = 1 kHz
  writeReg(0x1A, 0x03);  // CONFIG: Tiefpass ~44 Hz
  writeReg(0x1B, 0x08);  // GYRO_CONFIG:  +-500 Grad/s  -> 65,5 LSB/(Grad/s)
  writeReg(0x1C, 0x00);  // ACCEL_CONFIG: +-2 g          -> 16384 LSB/g
  delay(50);
  return true;
}

void mpuCalibrateGyro(int samples) {
  int16_t acc[3], gyr[3];
  long sum = 0;
  int n = 0;
  for (int i = 0; i < samples; i++) {
    if (readRaw(acc, gyr)) {
      sum += gyr[GYRO_PITCH_AXIS];
      n++;
    }
    delay(2);
  }
  gyroOffset = n ? (float)sum / n : 0.0f;
}

bool mpuRead(ImuData &out) {
  int16_t acc[3], gyr[3];
  if (!readRaw(acc, gyr)) return false;

  out.accFwd   = ACC_FWD_SIGN * acc[ACC_FWD_AXIS] / 16384.0f;
  out.accUp    = ACC_UP_SIGN  * acc[ACC_UP_AXIS]  / 16384.0f;
  out.accAngle = atan2f(out.accFwd, out.accUp) * RAD_TO_DEG;
  out.gyroRate = GYRO_SIGN * (gyr[GYRO_PITCH_AXIS] - gyroOffset) / 65.5f;
  return true;
}
