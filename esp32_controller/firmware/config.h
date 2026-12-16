#ifndef ROVER_CONFIG_H
#define ROVER_CONFIG_H

#include <Arduino.h>

/**
 * ============================================================================
 * SIH26007 ROVER BRAIN — ESP32 CONTROLLER CONFIGURATION
 * ============================================================================
 * Centralized hardware configuration, pin mapping, safety parameters,
 * and modular feature enablement flags.
 * ============================================================================
 */

// Firmware Identification
#define FIRMWARE_NAME       "SIH26007-ROVER-ESP32"
#define FIRMWARE_VERSION    "1.2.0"
#define PROTOCOL_VERSION    "1.2"   // 1.1 = DRIVE{v,w,ttl_ms}, CONFIG, E-stop latch; 1.2 = sensor auto-detect (CAPS, GET_CAPS, SENSOR_ENABLE); all 1.0 commands still accepted

// Motor diagnostics: 1 = print [MOTOR_DIAG] lines on USB Serial for every command / PWM write.
// Keep 0 in normal use: those lines interleave with the USB-serial NDJSON telemetry stream and
// slow the loop. Boot / Wi-Fi / watchdog / config status lines are always printed.
#ifndef MOTOR_DEBUG
#define MOTOR_DEBUG 0
#endif

// Serial Communication
constexpr uint32_t SERIAL_BAUD_RATE      = 115200;
constexpr size_t   SERIAL_RX_BUFFER_SIZE = 256;

// Wi-Fi STA Transport (Connects to Phone Hotspot + TCP NDJSON Server)
// Wi-Fi credentials live in secrets.h (gitignored, never committed).
// First time: copy secrets.example.h to secrets.h and put your hotspot SSID / password there.
#if __has_include("secrets.h")
#include "secrets.h"
#else
#include "secrets.example.h"
#warning "secrets.h not found: using placeholder Wi-Fi credentials from secrets.example.h"
#endif
constexpr char     WIFI_SSID[]                    = ROVER_WIFI_SSID;
constexpr char     WIFI_PASSWORD[]                = ROVER_WIFI_PASSWORD;
constexpr uint16_t WIFI_TCP_PORT                  = 8080;
constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS        = 10000; // Max wait during boot before continuing non-blocking retry
constexpr uint32_t WIFI_RECONNECT_INTERVAL_MS     = 5000;  // Non-blocking reconnect attempt interval in loop()
constexpr uint32_t WIFI_STATUS_LOG_INTERVAL_MS    = 10000; // Throttled periodic status log interval on Serial Monitor

// Timing & Safety Failsafe
// Global comm watchdog (any valid frame incl. ping refreshes it). Kept at 1500 ms on purpose:
// legacy app builds re-send an identical MOVE_* / ping only every ~1000-1100 ms, so 1000 ms would
// trip them intermittently. Fast motion cut-off for new apps comes from the per-DRIVE ttl below.
constexpr uint32_t WATCHDOG_TIMEOUT_MS   = 1500;  // Normal stop triggered if comm lost > 1.5s
constexpr uint32_t TELEMETRY_INTERVAL_MS = 100;   // 10 Hz telemetry stream to Android

// ============================================================================
// TB6612FNG DUAL MOTOR DRIVER PIN MAPPING
// ============================================================================
// Left Motor (Channel B)
constexpr int PIN_MOTOR_LEFT_PWM  = 19; // PWMB (PWM speed input)
constexpr int PIN_MOTOR_LEFT_IN1  = 18; // BIN1 (direction control)
constexpr int PIN_MOTOR_LEFT_IN2  = 13; // BIN2 (direction control)

// Right Motor (Channel A)
constexpr int PIN_MOTOR_RIGHT_PWM = 23; // PWMA (PWM speed input)
constexpr int PIN_MOTOR_RIGHT_IN1 = 21; // AIN1 (direction control)
constexpr int PIN_MOTOR_RIGHT_IN2 = 22; // AIN2 (direction control)

// Driver Standby (STBY)
// HIGH = Normal operation, LOW = High-Z standby / total motor disable
constexpr int PIN_MOTOR_STBY      = 25;

// Physical Hardware E-Stop Switch: None (Chassis has no physical E-Stop switch at hardware level)
// constexpr int PIN_HW_ESTOP = 4; // Disabled to prevent floating pin lockouts

// Motor PWM Parameters (ESP32 Core 3.x unified LEDC API)
constexpr uint32_t PWM_FREQ_HZ           = 20000; // 20 kHz ultrasonic (silent operation)
constexpr uint8_t  PWM_RESOLUTION_BITS   = 8;     // 8-bit resolution (0 - 255)
constexpr uint8_t  PWM_MIN_THRESHOLD     = 45;    // Deadband minimum start duty
constexpr uint8_t  PWM_MAX               = 255;   // Maximum full duty cycle
constexpr float    MAX_LINEAR_VELOCITY   = 1.0f;  // 1.0 m/s maps to PWM_MAX
// Default wheel baseline for the (v, w) -> wheel split. With DRIVE the firmware does the split,
// so THIS value (overridable at runtime by the CONFIG command) is the single source of truth.
// NOTE: the physical track width has NOT been measured yet (operator to measure); 0.20 m is a
// placeholder carried over from V1.
constexpr float    ROVER_TRACK_WIDTH_M   = 0.20f;
constexpr float    TRACK_WIDTH_MIN_M     = 0.08f; // CONFIG clamp
constexpr float    TRACK_WIDTH_MAX_M     = 0.60f; // CONFIG clamp
constexpr float    MAX_ANGULAR_VELOCITY  = 2.0f;  // rad/s clamp (matches app validation range)

// DRIVE command expiry: motors stop if no fresh DRIVE arrives within its ttl_ms.
constexpr uint32_t DRIVE_TTL_DEFAULT_MS  = 500;
constexpr uint32_t DRIVE_TTL_MIN_MS      = 100;
constexpr uint32_t DRIVE_TTL_MAX_MS      = 1000;

// Pivot / low-speed floor: for turn-dominated commands (|v| < PIVOT_LINEAR_THRESHOLD_MPS and
// w != 0) a non-zero wheel PWM is raised to at least PIVOT_MIN_PWM (runtime-overridable via
// CONFIG, clamp PWM_MIN_THRESHOLD..PWM_MAX). A 0.8 rad/s pivot on a 0.20 m track is only
// ~0.08 m/s per wheel = PWM ~20 -> deadband 45, which stalls on the ground.
// Straight / arc driving keeps the plain 45 deadband, so manual 64/128/255 is unchanged.
constexpr uint8_t  PIVOT_MIN_PWM_DEFAULT       = 100;
constexpr float    PIVOT_LINEAR_THRESHOLD_MPS  = 0.05f;

// Acceleration (slew) limit: applied |PWM| may grow by at most PWM_SLEW_STEP every
// SLEW_INTERVAL_MS (0 -> 255 in ~220 ms). Braking / magnitude decrease is immediate, a
// direction reversal first goes to 0, and STOP / E-STOP / watchdog / ttl expiry cut instantly.
constexpr uint32_t SLEW_INTERVAL_MS      = 20;
constexpr int      PWM_SLEW_STEP         = 25;

// Direction Polarity Inversion Flags
constexpr bool INVERT_LEFT_MOTOR  = false;
constexpr bool INVERT_RIGHT_MOTOR = false;

// ============================================================================
// SENSOR HUB (protocol 1.2): runtime auto-detection + operator ON/OFF from the app
// ============================================================================
// The old compile-time ENABLE_ULTRASONIC / ENABLE_TOF / ENABLE_WHEEL_ENCODER flags are gone:
// sensors are probed at runtime (sensors/sensor_hub.cpp) and every sensor starts OFF until the
// operator turns it ON in the app (stored in NVS).

// ToF driver: install the Pololu "VL53L0X" library (Arduino Library Manager), then set to 1.
// With 0 the firmware still detects a ToF on I2C 0x29 and reports it as NO_DRIVER.
#define HAVE_VL53L0X_LIB 0

constexpr unsigned long SENSOR_POLL_MS            = 100;   // reading rate of an ON + ONLINE sensor
constexpr unsigned long SENSOR_PROBE_MS           = 2000;  // re-probe rate (hot-plug detection)
constexpr unsigned long IMU_POLL_MS               = 20;    // external IMU read rate (50 Hz)
constexpr unsigned long SENSOR_READING_MAX_AGE_MS = 300;   // older readings are not sent / not used
constexpr float         SENSOR_REFLEX_STOP_M      = 0.15f; // fresh front range below this -> firmware refuses forward motion
constexpr unsigned long US_START_TIMEOUT_US       = 3000;  // HC-SR04 raises ECHO ~0.5 ms after TRIG
constexpr unsigned long US_MAX_ECHO_US            = 25000; // ~4.3 m
constexpr float         US_MAX_RANGE_M            = 4.0f;
constexpr uint8_t       TOF_I2C_ADDR              = 0x29;
constexpr uint16_t      TOF_MAX_VALID_MM          = 2000;  // VL53L0X default mode reliable range
constexpr int           ENC_VERIFY_MIN_PWM        = 80;
constexpr int32_t       ENC_VERIFY_MIN_TICKS      = 5;
constexpr unsigned long ENC_ABSENT_AFTER_MOVING_MS = 1500;
constexpr int32_t       ENC_IDLE_NOISE_TICKS      = 50;
constexpr uint32_t      ENC_MAX_ISR_PER_POLL      = 2000;  // > 20k interrupts/s = storm

// Sensor Pin Allocations
// HC-SR04 Ultrasonic Sensor
constexpr int PIN_ULTRASONIC_TRIG = 27; // Output trigger pulse
constexpr int PIN_ULTRASONIC_ECHO = 26; // Input echo (MUST USE VOLTAGE DIVIDER 5V -> 3.3V)

// MPU6050 6-DOF IMU (I2C) — the ToF (0x29) shares this bus
constexpr int     PIN_MPU6050_SDA  = 32;
constexpr int     PIN_MPU6050_SCL  = 33;
constexpr uint8_t MPU6050_I2C_ADDR = 0x68;

// Camera / Pan-Tilt Servo
constexpr int PIN_SERVO            = 2;

// Optical / Magnetic Wheel Encoders (Quadrature AB)
constexpr int PIN_ENCODER_LEFT_A   = 34; // Input only
constexpr int PIN_ENCODER_LEFT_B   = 35; // Input only
constexpr int PIN_ENCODER_RIGHT_A  = 36; // Input only
constexpr int PIN_ENCODER_RIGHT_B  = 39; // Input only

#endif // ROVER_CONFIG_H

