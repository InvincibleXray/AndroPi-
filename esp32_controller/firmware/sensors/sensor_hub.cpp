#include "sensor_hub.h"
#include <Wire.h>
#include <Preferences.h>
#include <cmath>

#if HAVE_VL53L0X_LIB
#include <VL53L0X.h>   // Pololu "VL53L0X" library (Arduino Library Manager)
static VL53L0X tofDev;
#endif

// ----------------------------------------------------------------------------
// Registry
// ----------------------------------------------------------------------------
struct SensorSlot {
    const char*  id;
    const char*  kind;
    SensorStatus status;
    bool         enabled;
};

static SensorSlot g_sensors[SENSOR_COUNT] = {
    {"us_front",  "ULTRASONIC",    SENSOR_ABSENT,     false},
    {"tof_front", "TOF",           SENSOR_ABSENT,     false},
    {"enc",       "WHEEL_ENCODER", SENSOR_UNVERIFIED, false},
    {"imu_ext",   "IMU",           SENSOR_ABSENT,     false},
};

static Preferences g_prefs;
static bool g_capsDirty = true;

static const char* statusName(SensorStatus s) {
    switch (s) {
        case SENSOR_ONLINE:     return "ONLINE";
        case SENSOR_UNVERIFIED: return "UNVERIFIED";
        case SENSOR_FAULT:      return "FAULT";
        case SENSOR_NO_DRIVER:  return "NO_DRIVER";
        default:                return "ABSENT";
    }
}

static void setStatus(SensorIndex i, SensorStatus s) {
    if (g_sensors[i].status == s) return;
    g_sensors[i].status = s;
    g_capsDirty = true;
    Serial.printf("[SENSOR] %s -> %s\n", g_sensors[i].id, statusName(s));
}

static bool i2cPresent(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;
}

static bool freshValid(unsigned long lastValidMs, unsigned long now) {
    return lastValidMs != 0 && (now - lastValidMs) <= SENSOR_READING_MAX_AGE_MS;
}

// ----------------------------------------------------------------------------
// Ultrasonic (HC-SR04)
// ----------------------------------------------------------------------------
static float         usLastM = -1.0f;
static unsigned long usLastValidMs = 0;
static unsigned long usLastPollMs = 0;
static uint8_t       usNoResponse = 0;

// 1 = distance measured, 0 = sensor answered but no echo within range, -1 = no answer (absent)
static int usMeasure(float& outM) {
    if (digitalRead(PIN_ULTRASONIC_ECHO) == HIGH) return -1; // stuck HIGH: not a working sensor
    digitalWrite(PIN_ULTRASONIC_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_ULTRASONIC_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_ULTRASONIC_TRIG, LOW);

    unsigned long t0 = micros();
    while (digitalRead(PIN_ULTRASONIC_ECHO) == LOW) {
        if (micros() - t0 > US_START_TIMEOUT_US) return -1;
    }
    unsigned long start = micros();
    while (digitalRead(PIN_ULTRASONIC_ECHO) == HIGH) {
        if (micros() - start > US_MAX_ECHO_US) return 0;
    }
    outM = (micros() - start) * 0.000343f / 2.0f;
    return 1;
}

static void serviceUltrasonic(unsigned long now) {
    SensorSlot& s = g_sensors[SENSOR_US_FRONT];
    bool active = s.enabled && s.status == SENSOR_ONLINE;
    unsigned long period = active ? SENSOR_POLL_MS : SENSOR_PROBE_MS;
    if (now - usLastPollMs < period) return;
    usLastPollMs = now;

    float m = -1.0f;
    int r = usMeasure(m);
    if (r < 0) {
        if (usNoResponse < 255) usNoResponse++;
        if (usNoResponse >= 3) setStatus(SENSOR_US_FRONT, SENSOR_ABSENT);
        return;
    }
    usNoResponse = 0;
    setStatus(SENSOR_US_FRONT, SENSOR_ONLINE);
    if (r == 1 && m >= 0.02f && m <= US_MAX_RANGE_M) {
        usLastM = m;
        usLastValidMs = now;
    }
    // r == 0: nothing within range -> no distance value (honest "unknown beyond range")
}

// ----------------------------------------------------------------------------
// ToF (VL53L0X on the shared I2C bus)
// ----------------------------------------------------------------------------
static float         tofLastM = -1.0f;
static unsigned long tofLastValidMs = 0;
static unsigned long tofLastPollMs = 0;
static bool          tofStarted = false;
static uint8_t       tofMisses = 0;

static void serviceTof(unsigned long now) {
    SensorSlot& s = g_sensors[SENSOR_TOF_FRONT];
    bool active = s.enabled && s.status == SENSOR_ONLINE;
    unsigned long period = active ? SENSOR_POLL_MS : SENSOR_PROBE_MS;
    if (now - tofLastPollMs < period) return;
    tofLastPollMs = now;

    if (!tofStarted) {
        if (!i2cPresent(TOF_I2C_ADDR)) {
            setStatus(SENSOR_TOF_FRONT, SENSOR_ABSENT);
            return;
        }
#if HAVE_VL53L0X_LIB
        tofDev.setTimeout(40);
        if (tofDev.init()) {
            tofDev.startContinuous(50);
            tofStarted = true;
            tofMisses = 0;
            setStatus(SENSOR_TOF_FRONT, SENSOR_ONLINE);
        } else {
            setStatus(SENSOR_TOF_FRONT, SENSOR_FAULT);
        }
#else
        setStatus(SENSOR_TOF_FRONT, SENSOR_NO_DRIVER);
#endif
        return;
    }

#if HAVE_VL53L0X_LIB
    if (!active) {
        // Disabled: only confirm it is still on the bus.
        if (!i2cPresent(TOF_I2C_ADDR)) {
            tofStarted = false;
            setStatus(SENSOR_TOF_FRONT, SENSOR_ABSENT);
        }
        return;
    }
    uint16_t mm = tofDev.readRangeContinuousMillimeters();
    if (tofDev.timeoutOccurred()) {
        if (++tofMisses >= 3) {
            tofStarted = false;
            setStatus(SENSOR_TOF_FRONT, SENSOR_ABSENT);
        }
        return;
    }
    tofMisses = 0;
    if (mm >= 20 && mm < TOF_MAX_VALID_MM) {
        tofLastM = mm / 1000.0f;
        tofLastValidMs = now;
    }
#endif
}

// ----------------------------------------------------------------------------
// Wheel encoders (quadrature, A channel on interrupt)
// ----------------------------------------------------------------------------
static volatile int32_t  encTicksL = 0;
static volatile int32_t  encTicksR = 0;
static volatile uint32_t encIsrCount = 0;
static bool              encAttached = false;
static unsigned long     encLastCheckMs = 0;
static uint32_t          encLastIsrCount = 0;
static int32_t           encWinStartL = 0, encWinStartR = 0;
static unsigned long     encPhaseMs = 0;     // time spent in the current moving / idle phase
static bool              encWasMoving = false;
static bool              encWasIdle = true;

static void IRAM_ATTR encIsrLeft() {
    encIsrCount++;
    if (digitalRead(PIN_ENCODER_LEFT_B)) encTicksL--; else encTicksL++;
}
static void IRAM_ATTR encIsrRight() {
    encIsrCount++;
    if (digitalRead(PIN_ENCODER_RIGHT_B)) encTicksR--; else encTicksR++;
}

static void encRestartWindow() {
    encWinStartL = encTicksL;
    encWinStartR = encTicksR;
    encPhaseMs = 0;
}

static void encAttach() {
    if (encAttached) return;
    // GPIO 34-39 are input-only without internal pull-ups: encoders need their own pull-ups.
    pinMode(PIN_ENCODER_LEFT_A, INPUT);
    pinMode(PIN_ENCODER_LEFT_B, INPUT);
    pinMode(PIN_ENCODER_RIGHT_A, INPUT);
    pinMode(PIN_ENCODER_RIGHT_B, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_LEFT_A), encIsrLeft, RISING);
    attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_RIGHT_A), encIsrRight, RISING);
    encAttached = true;
    encLastIsrCount = encIsrCount;
    encWasMoving = false;
    encWasIdle = true;
    encRestartWindow();
    setStatus(SENSOR_ENC, SENSOR_UNVERIFIED);
}

static void encDetach() {
    if (!encAttached) return;
    detachInterrupt(digitalPinToInterrupt(PIN_ENCODER_LEFT_A));
    detachInterrupt(digitalPinToInterrupt(PIN_ENCODER_RIGHT_A));
    encAttached = false;
}

/**
 * Encoder verification state machine (encoders cannot be detected while the wheels are still):
 *  - motors driven (|PWM| >= ENC_VERIFY_MIN_PWM): both wheels tick >= ENC_VERIFY_MIN_TICKS
 *    -> ONLINE (verified); no tick at all for ENC_ABSENT_AFTER_MOVING_MS -> ABSENT;
 *  - motors driven slower than that: real ticks are expected but too few to verify, so
 *    neither check runs;
 *  - motors idle (PWM 0): ticks counted from 0.5 s after the stop (coasting ignored) until 1.5 s;
 *    more than ENC_IDLE_NOISE_TICKS -> FAULT (electrical noise), interrupts detached;
 *  - interrupt storm (> ENC_MAX_ISR_PER_POLL per poll) -> FAULT, interrupts detached.
 */
static void serviceEncoder(unsigned long now, int pwmL, int pwmR) {
    SensorSlot& s = g_sensors[SENSOR_ENC];
    if (!s.enabled) {
        encDetach();
        if (s.status != SENSOR_FAULT) setStatus(SENSOR_ENC, SENSOR_UNVERIFIED);
        return;
    }
    if (s.status == SENSOR_FAULT) return; // stays detached until turned OFF -> ON
    encAttach();

    if (now - encLastCheckMs < SENSOR_POLL_MS) return;
    unsigned long dt = (encLastCheckMs == 0) ? SENSOR_POLL_MS : (now - encLastCheckMs);
    encLastCheckMs = now;

    uint32_t isr = encIsrCount;
    uint32_t isrDelta = isr - encLastIsrCount;
    encLastIsrCount = isr;
    if (isrDelta > ENC_MAX_ISR_PER_POLL) {
        encDetach();
        setStatus(SENSOR_ENC, SENSOR_FAULT);
        Serial.println("[SENSOR] enc: interrupt storm -> detached (check wiring / pull-ups)");
        return;
    }

    bool moving = abs(pwmL) >= ENC_VERIFY_MIN_PWM || abs(pwmR) >= ENC_VERIFY_MIN_PWM;
    bool idle = pwmL == 0 && pwmR == 0;
    if (moving != encWasMoving || idle != encWasIdle) {
        encWasMoving = moving;
        encWasIdle = idle;
        encRestartWindow();
    }
    encPhaseMs += dt;
    int32_t dL = encTicksL - encWinStartL;
    int32_t dR = encTicksR - encWinStartR;

    if (moving) {
        if (abs(dL) >= ENC_VERIFY_MIN_TICKS && abs(dR) >= ENC_VERIFY_MIN_TICKS) {
            setStatus(SENSOR_ENC, SENSOR_ONLINE);
        } else if (encPhaseMs >= ENC_ABSENT_AFTER_MOVING_MS && dL == 0 && dR == 0 &&
                   s.status != SENSOR_ONLINE) {
            setStatus(SENSOR_ENC, SENSOR_ABSENT);
        }
        if (encPhaseMs >= 2000) encRestartWindow();
    } else if (idle) {
        if (encPhaseMs >= 500 && encPhaseMs - dt < 500) {
            // Coasting is over: start counting noise from here.
            encWinStartL = encTicksL;
            encWinStartR = encTicksR;
        } else if (encPhaseMs >= 1500) {
            if (abs(dL) + abs(dR) > ENC_IDLE_NOISE_TICKS) {
                encDetach();
                setStatus(SENSOR_ENC, SENSOR_FAULT);
                Serial.println("[SENSOR] enc: ticks while motors idle -> noise, detached");
                return;
            }
            encRestartWindow();
            encPhaseMs = 500; // keep checking in 1 s windows
        }
    }
}

// ----------------------------------------------------------------------------
// External IMU (MPU6050)
// ----------------------------------------------------------------------------
static float         imuPitch = 0.0f, imuRoll = 0.0f, imuAx = 0.0f, imuAy = 0.0f, imuAz = 1.0f;
static unsigned long imuLastValidMs = 0;
static unsigned long imuLastPollMs = 0;
static uint8_t       imuFails = 0;

static bool imuWake() {
    Wire.beginTransmission(MPU6050_I2C_ADDR);
    Wire.write(0x6B); // PWR_MGMT_1
    Wire.write(0x00);
    return Wire.endTransmission() == 0;
}

static bool imuRead() {
    Wire.beginTransmission(MPU6050_I2C_ADDR);
    Wire.write(0x3B); // ACCEL_XOUT_H
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint16_t)MPU6050_I2C_ADDR, (uint8_t)6, true) != 6) return false;
    int16_t rawAx = (Wire.read() << 8) | Wire.read();
    int16_t rawAy = (Wire.read() << 8) | Wire.read();
    int16_t rawAz = (Wire.read() << 8) | Wire.read();
    imuAx = rawAx / 16384.0f; // +/-2 g range
    imuAy = rawAy / 16384.0f;
    imuAz = rawAz / 16384.0f;
    imuPitch = atan2f(imuAy, sqrtf(imuAx * imuAx + imuAz * imuAz)) * 180.0f / PI;
    imuRoll  = atan2f(-imuAx, imuAz) * 180.0f / PI;
    return true;
}

static void serviceImu(unsigned long now) {
    SensorSlot& s = g_sensors[SENSOR_IMU_EXT];
    bool online = s.status == SENSOR_ONLINE;
    unsigned long period = online ? IMU_POLL_MS : SENSOR_PROBE_MS;
    if (now - imuLastPollMs < period) return;
    imuLastPollMs = now;

    if (!online) {
        if (i2cPresent(MPU6050_I2C_ADDR) && imuWake()) {
            imuFails = 0;
            setStatus(SENSOR_IMU_EXT, SENSOR_ONLINE);
        } else {
            setStatus(SENSOR_IMU_EXT, SENSOR_ABSENT);
        }
        return;
    }
    if (!s.enabled) {
        if (!i2cPresent(MPU6050_I2C_ADDR)) setStatus(SENSOR_IMU_EXT, SENSOR_ABSENT);
        return;
    }
    if (imuRead()) {
        imuFails = 0;
        imuLastValidMs = now;
    } else if (++imuFails >= 5) {
        setStatus(SENSOR_IMU_EXT, SENSOR_ABSENT);
    }
}

// ----------------------------------------------------------------------------
// Public API
// ----------------------------------------------------------------------------
void sensorHubBegin() {
    pinMode(PIN_ULTRASONIC_TRIG, OUTPUT);
    digitalWrite(PIN_ULTRASONIC_TRIG, LOW);
    pinMode(PIN_ULTRASONIC_ECHO, INPUT_PULLDOWN); // unconnected ECHO reads LOW -> "absent"

    Wire.begin(PIN_MPU6050_SDA, PIN_MPU6050_SCL, 400000);

    g_prefs.begin("sensors", false);
    for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
        g_sensors[i].enabled = g_prefs.getBool(g_sensors[i].id, false);
    }

    // Initial probes (immediate, not waiting for the probe period)
    unsigned long now = millis();
    usLastPollMs = tofLastPollMs = imuLastPollMs = now - SENSOR_PROBE_MS - 1;
    serviceUltrasonic(now);
    serviceTof(now);
    serviceImu(now);
    serviceEncoder(now, 0, 0);

    for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
        Serial.printf("[SENSOR] %s (%s): %s, %s\n", g_sensors[i].id, g_sensors[i].kind,
                      statusName(g_sensors[i].status), g_sensors[i].enabled ? "ON" : "OFF");
    }
#if !HAVE_VL53L0X_LIB
    Serial.println("[SENSOR] ToF driver not compiled (set HAVE_VL53L0X_LIB 1 in config.h after installing Pololu VL53L0X)");
#endif
    g_capsDirty = true;
}

void sensorHubService(unsigned long now, int appliedPwmL, int appliedPwmR) {
    serviceUltrasonic(now);
    serviceTof(now);
    serviceEncoder(now, appliedPwmL, appliedPwmR);
    serviceImu(now);
}

bool sensorHubFrontBlocked(unsigned long now) {
    const SensorSlot& us = g_sensors[SENSOR_US_FRONT];
    const SensorSlot& tf = g_sensors[SENSOR_TOF_FRONT];
    bool usClose = us.enabled && us.status == SENSOR_ONLINE && freshValid(usLastValidMs, now) &&
                   usLastM < SENSOR_REFLEX_STOP_M;
    bool tofClose = tf.enabled && tf.status == SENSOR_ONLINE && freshValid(tofLastValidMs, now) &&
                    tofLastM < SENSOR_REFLEX_STOP_M;
    return usClose || tofClose;
}

size_t sensorHubAppendTelemetry(char* buf, size_t cap, unsigned long now) {
    size_t n = 0;
    auto room = [&]() -> size_t { return (n < cap) ? (cap - n) : 0; };
    const SensorSlot& us = g_sensors[SENSOR_US_FRONT];
    if (us.enabled && us.status == SENSOR_ONLINE && freshValid(usLastValidMs, now)) {
        n += snprintf(buf + n, room(), ",\"ultrasonic_front\":%.2f", usLastM);
    }
    const SensorSlot& tf = g_sensors[SENSOR_TOF_FRONT];
    if (tf.enabled && tf.status == SENSOR_ONLINE && freshValid(tofLastValidMs, now)) {
        n += snprintf(buf + n, room(), ",\"tof_front\":%.3f", tofLastM);
    }
    const SensorSlot& en = g_sensors[SENSOR_ENC];
    if (en.enabled && encAttached && en.status != SENSOR_FAULT && en.status != SENSOR_ABSENT) {
        n += snprintf(buf + n, room(), ",\"enc_l\":%ld,\"enc_r\":%ld,\"enc_ok\":%s",
                      (long)encTicksL, (long)encTicksR, en.status == SENSOR_ONLINE ? "true" : "false");
    }
    const SensorSlot& im = g_sensors[SENSOR_IMU_EXT];
    if (im.enabled && im.status == SENSOR_ONLINE && freshValid(imuLastValidMs, now) &&
        std::isfinite(imuPitch) && std::isfinite(imuRoll)) {
        n += snprintf(buf + n, room(),
                      ",\"imu_pitch\":%.1f,\"imu_roll\":%.1f,\"imu_ax\":%.2f,\"imu_ay\":%.2f,\"imu_az\":%.2f",
                      imuPitch, imuRoll, imuAx, imuAy, imuAz);
    }
    return (n < cap) ? n : (cap > 0 ? cap - 1 : 0);
}

size_t sensorHubFormatCaps(char* buf, size_t cap) {
    size_t n = 0;
    auto room = [&]() -> size_t { return (n < cap) ? (cap - n) : 0; };
    n += snprintf(buf + n, room(), "{\"type\":\"CAPS\",\"fw\":\"%s\",\"proto\":\"%s\",\"reflex_stop_m\":%.2f,\"sensors\":[",
                  FIRMWARE_VERSION, PROTOCOL_VERSION, SENSOR_REFLEX_STOP_M);
    for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
        n += snprintf(buf + n, room(), "%s{\"id\":\"%s\",\"kind\":\"%s\",\"status\":\"%s\",\"enabled\":%s}",
                      i ? "," : "", g_sensors[i].id, g_sensors[i].kind, statusName(g_sensors[i].status),
                      g_sensors[i].enabled ? "true" : "false");
    }
    n += snprintf(buf + n, room(), "]}");
    return (n < cap) ? n : (cap > 0 ? cap - 1 : 0);
}

void sensorHubRequestCaps() { g_capsDirty = true; }

bool sensorHubTakeCapsDirty() {
    bool d = g_capsDirty;
    g_capsDirty = false;
    return d;
}

bool sensorHubSetEnabled(const String& id, bool on) {
    for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
        if (id.equalsIgnoreCase(g_sensors[i].id)) {
            if (g_sensors[i].enabled != on) {
                g_sensors[i].enabled = on;
                g_prefs.putBool(g_sensors[i].id, on);
                if (i == SENSOR_ENC && on && g_sensors[i].status == SENSOR_FAULT) {
                    g_sensors[i].status = SENSOR_UNVERIFIED; // OFF -> ON retries after a fault
                }
                Serial.printf("[SENSOR] %s turned %s\n", g_sensors[i].id, on ? "ON" : "OFF");
            }
            g_capsDirty = true;
            return true;
        }
    }
    return false;
}
