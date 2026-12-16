#ifndef SENSOR_HUB_H
#define SENSOR_HUB_H

/**
 * ============================================================================
 * SENSOR HUB — runtime auto-detection + operator ON/OFF (protocol 1.2)
 * ============================================================================
 * Replaces the old compile-time ENABLE_ULTRASONIC / ENABLE_TOF / ENABLE_WHEEL_ENCODER flags.
 *
 *  id          kind            detection
 *  us_front    ULTRASONIC      ECHO pin goes HIGH after a TRIG pulse (works even with no object)
 *  tof_front   TOF             I2C address 0x29 (VL53L0X; needs HAVE_VL53L0X_LIB = 1 to read)
 *  enc         WHEEL_ENCODER   cannot be detected while the wheels are still: UNVERIFIED until
 *                              ticks are seen while the motors run (VERIFIED) — needs to be ON
 *  imu_ext     IMU             I2C address 0x68 (MPU6050)
 *
 * Rules:
 *  - Every sensor starts OFF (operator turns it ON from the app; stored in NVS).
 *  - Telemetry carries a sensor's fields ONLY when it is ON and ONLINE with a fresh reading.
 *    An absent or disabled sensor never produces a value (no fake 0, no fake level IMU).
 *  - Status / enable changes set a "caps dirty" flag; the main loop then sends a CAPS line.
 * ============================================================================
 */

#include <Arduino.h>
#include "../config.h"

enum SensorIndex : uint8_t {
    SENSOR_US_FRONT = 0,
    SENSOR_TOF_FRONT,
    SENSOR_ENC,
    SENSOR_IMU_EXT,
    SENSOR_COUNT
};

enum SensorStatus : uint8_t {
    SENSOR_ABSENT = 0,      // not detected
    SENSOR_ONLINE,          // detected and responding
    SENSOR_UNVERIFIED,      // cannot be verified yet (encoder before the wheels moved)
    SENSOR_FAULT,           // detected but misbehaving (e.g. encoder interrupt storm / noise)
    SENSOR_NO_DRIVER        // hardware found but the driver library is not compiled in
};

void sensorHubBegin();
void sensorHubService(unsigned long now, int appliedPwmL, int appliedPwmR);

/** Firmware reflex: a fresh front range below SENSOR_REFLEX_STOP_M → forward motion refused. */
bool sensorHubFrontBlocked(unsigned long now);

/** Appends `,"key":value...` for every ON + ONLINE sensor with a fresh reading. Returns chars written. */
size_t sensorHubAppendTelemetry(char* buf, size_t cap, unsigned long now);

/** Full CAPS line (no trailing newline). Returns chars written. */
size_t sensorHubFormatCaps(char* buf, size_t cap);

void sensorHubRequestCaps();
bool sensorHubTakeCapsDirty();

/** Sets the operator ON/OFF for `id`. Returns false for an unknown id. */
bool sensorHubSetEnabled(const String& id, bool on);

#endif // SENSOR_HUB_H
