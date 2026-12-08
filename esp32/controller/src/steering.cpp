#include "steering.h"
#include "config.h"
#include <Arduino.h>
#include <Wire.h>

static const uint8_t AS5600_ADDR = 0x36;
static const uint8_t AS5600_STATUS = 0x0B;  // then RAW ANGLE 0x0C (hi, 4 bits) / 0x0D (lo)
static const uint8_t AS5600_MD = 0x20;      // STATUS bit 5: magnet detected
static const uint8_t AS5600_ML = 0x10;      // STATUS bit 4: magnet too weak
static const uint8_t AS5600_MH = 0x08;      // STATUS bit 3: magnet too strong
static const uint8_t AS5600_AGC = 0x1A;     // automatic gain; pinned at 0 or max = magnet at the edge of range
static const uint8_t MPU_ADDR = 0x68;
static const uint8_t MPU_CONFIG = 0x1A, MPU_GYRO_CONFIG = 0x1B, MPU_GYRO_ZOUT_H = 0x47;
static const uint8_t MPU_PWR_MGMT_1 = 0x6B, MPU_WHO_AM_I = 0x75;
static const float MPU_LSB_PER_DPS = 131.0f;  // +-250 deg/s

static uint32_t lastPollMs = 0;

static float wheelDeg = 0.0f;
static bool asStatusOk = false;    // false after AS5600_STATUS_BAD_READS consecutive reads with MD=0, ML or MH
static uint8_t asBadReads = 0;
static uint32_t asLastGoodMs = 0;  // 0 = never
static bool agcAtLimit = false;
static uint32_t agcLimitSinceMs = 0;
static uint32_t i2cErrors = 0;

static bool mpuPresent = false, mpuCal = false, mpuReadOk = false;
static uint8_t mpuFails = 0;
static uint32_t mpuRetryMs = 0;
static float gyroDps = 0.0f, gyroBiasDps = 0.0f;
static uint32_t calStartMs = 0;
static uint16_t calN = 0;
static float calSum = 0.0f, calMin = 0.0f, calMax = 0.0f;

// Bus recovery after any I2C error: release the bus, clock SCL 9x so a slave stuck mid-byte lets go of
// SDA, send a STOP, then re-init the driver. ~0.2 ms. Errors are counted in the log; an error alone is
// not a fault (the AS5600 100 ms timeout / gyro checks decide that).
static void i2cRecover() {
  i2cErrors++;
  Wire.end();
  pinMode(PIN_I2C_SDA, INPUT_PULLUP);
  pinMode(PIN_I2C_SCL, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9; i++) {
    digitalWrite(PIN_I2C_SCL, LOW);
    delayMicroseconds(5);
    digitalWrite(PIN_I2C_SCL, HIGH);
    delayMicroseconds(5);
  }
  pinMode(PIN_I2C_SDA, OUTPUT_OPEN_DRAIN);  // STOP: SDA low -> high while SCL is high
  digitalWrite(PIN_I2C_SDA, LOW);
  delayMicroseconds(5);
  digitalWrite(PIN_I2C_SCL, HIGH);
  delayMicroseconds(5);
  digitalWrite(PIN_I2C_SDA, HIGH);
  delayMicroseconds(5);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
}

static bool i2cWrite8(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  if (Wire.endTransmission() == 0) return true;
  i2cRecover();
  return false;
}

static bool i2cRead(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    i2cRecover();
    return false;
  }
  if (Wire.requestFrom(addr, n) != n) {
    while (Wire.available()) Wire.read();
    i2cRecover();
    return false;
  }
  for (uint8_t i = 0; i < n; i++) buf[i] = (uint8_t)Wire.read();
  return true;
}

static bool mpuInit() {
  uint8_t who = 0;
  if (!i2cRead(MPU_ADDR, MPU_WHO_AM_I, &who, 1)) return false;
  if (!i2cWrite8(MPU_ADDR, MPU_PWR_MGMT_1, 0x00)) return false;  // wake, internal oscillator
  if (!i2cWrite8(MPU_ADDR, MPU_CONFIG, MPU_DLPF_CFG)) return false;  // DLPF_CFG 3: gyro ~42 Hz, 4.8 ms
  if (!i2cWrite8(MPU_ADDR, MPU_GYRO_CONFIG, 0x00)) return false; // +-250 deg/s
  Serial.printf("gyro: MPU6050 found (WHO_AM_I 0x%02X), DLPF_CFG %u, waiting for bias calibration\n", who, MPU_DLPF_CFG);
  return true;
}

void sensorsInit() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);  // a stuck bus must not stall the control loop
  mpuPresent = mpuInit();
  mpuFails = 0;
  if (!mpuPresent) Serial.println("gyro: MPU6050 not found -> open-loop steering mix (not a fault)");
  mpuRetryMs = millis() + 1000;
}

static void pollAs5600(uint32_t now) {
  uint8_t b[3], agc = 0;
  if (!i2cRead(AS5600_ADDR, AS5600_STATUS, b, 3)) return;  // I2C error: not a good read
  // MD=0, ML=1 or MH=1 on 2 consecutive reads (20 ms) -> steerFault(). A single bad read only skips the
  // angle (the last good one is kept; the 100 ms no-good-read timeout still applies).
  bool good = (b[0] & AS5600_MD) && !(b[0] & (AS5600_ML | AS5600_MH));
  if (!good) {
    if (asBadReads < 255) asBadReads++;
    if (asBadReads >= AS5600_STATUS_BAD_READS) asStatusOk = false;
    return;
  }
  asBadReads = 0;
  asStatusOk = true;
  if (!i2cRead(AS5600_ADDR, AS5600_AGC, &agc, 1)) return;
  bool atLimit = agc == 0 || agc >= AS5600_AGC_MAX;
  if (atLimit && !agcAtLimit) agcLimitSinceMs = now;
  agcAtLimit = atLimit;
  int32_t raw = ((int32_t)(b[1] & 0x0F) << 8) | b[2];
  int32_t d = raw - (int32_t)STEER_CENTER_RAW;
  if (d > 2048) d -= 4096;  // wrap to +-180 deg
  else if (d < -2048) d += 4096;
  float deg = STEER_DIR * (float)d * (360.0f / 4096.0f);
  wheelDeg = constrain(deg, -WHEEL_LOCK_DEG, WHEEL_LOCK_DEG);
  asLastGoodMs = now ? now : 1;
}

static void pollGyro(uint32_t now, bool wheelsStopped, bool disarmed) {
  if (!mpuPresent) {
    if ((int32_t)(now - mpuRetryMs) >= 0) {
      mpuRetryMs = now + 1000;
      mpuPresent = mpuInit();  // bias is kept: same chip, same offset
      mpuFails = 0;
      mpuReadOk = false;  // until the next good read
      calN = 0;
    }
    return;
  }
  uint8_t b[2];
  if (!i2cRead(MPU_ADDR, MPU_GYRO_ZOUT_H, b, 2)) {
    mpuReadOk = false;  // this sample: open loop
    calN = 0;
    if (++mpuFails == 1) Serial.println("gyro: MPU6050 read failed -> open-loop steering mix (not a fault)");
    if (mpuFails >= GYRO_MAX_FAILS) {  // gone: re-init once a second
      mpuPresent = false;
      mpuRetryMs = now + 1000;
      Serial.println("gyro: MPU6050 lost, retrying every 1 s");
    }
    return;
  }
  if (mpuFails) Serial.println("gyro: MPU6050 reads OK again");
  mpuFails = 0;
  mpuReadOk = true;
  gyroDps = GYRO_SIGN * (float)(int16_t)((b[0] << 8) | b[1]) / MPU_LSB_PER_DPS;

  // Bias: first time (boot, or after the gyro came back) whenever the wheels are stopped;
  // after that only when stopped AND disarmed. Window restarts if the kart moves or gets bumped.
  bool canCal = wheelsStopped && (disarmed || !mpuCal);
  if (!canCal) {
    calN = 0;
    return;
  }
  if (calN == 0) {
    calStartMs = now;
    calSum = 0.0f;
    calMin = calMax = gyroDps;
  }
  calSum += gyroDps;
  calN++;
  calMin = min(calMin, gyroDps);
  calMax = max(calMax, gyroDps);
  if (calMax - calMin > GYRO_CAL_SPREAD_DPS) {
    calN = 0;  // moving: start over
    return;
  }
  if (now - calStartMs >= GYRO_STILL_MS) {  // both wheels at 0 for the whole 2 s window
    gyroBiasDps = calSum / (float)calN;
    if (!mpuCal) Serial.printf("gyro: bias %.2f deg/s (%u samples), yaw hold on\n", gyroBiasDps, calN);
    mpuCal = true;
    calN = 0;
  }
}

void sensorsPoll(uint32_t now, bool wheelsStopped, bool disarmed) {
  if (now - lastPollMs < I2C_POLL_MS) return;
  lastPollMs = now;
  pollAs5600(now);
  pollGyro(now, wheelsStopped, disarmed);
}

bool steerFault(uint32_t now) {
  bool agcFault = agcAtLimit && now - agcLimitSinceMs > AS5600_AGC_FAULT_MS;
  return !asLastGoodMs || !asStatusOk || agcFault || now - asLastGoodMs > STEER_TIMEOUT_MS;
}

uint32_t i2cErrorCount() { return i2cErrors; }

float steerWheelDeg() { return wheelDeg; }

bool gyroOk() { return mpuPresent && mpuReadOk && mpuCal; }

float gyroZRadS() { return (gyroDps - gyroBiasDps) * DEG_TO_RAD; }
