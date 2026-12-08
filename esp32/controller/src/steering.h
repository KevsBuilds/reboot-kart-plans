#pragma once

#include <stdint.h>

// I2C sensors on J9 (AS5600 steering angle, 0x36) and J14 (MPU6050 gyro, 0x68), GPIO21/22, 100 kHz.
void sensorsInit();
// Call every loop. Reads both sensors every I2C_POLL_MS.
// wheelsStopped: link up, both wheels ~0 km/h and command 0 (allowed to (re)calibrate the gyro bias).
// disarmed: after the first bias, recalibration only happens while disarmed.
void sensorsPoll(uint32_t now, bool wheelsStopped, bool disarmed);

bool steerFault(uint32_t now);  // STATUS MD=0/ML/MH, AGC at a limit > 60 ms, or no good read > STEER_TIMEOUT_MS (or never)
uint32_t i2cErrorCount();       // I2C errors since boot (each one ran a bus recovery)
float steerWheelDeg();          // last good wheel angle, clamped to +-WHEEL_LOCK_DEG
bool gyroOk();                  // MPU6050 answering and bias calibrated
float gyroZRadS();              // yaw rate, bias removed, + = counter-clockwise seen from above
