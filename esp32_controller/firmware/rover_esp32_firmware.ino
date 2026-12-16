/**
 * ============================================================================
 * ANDROPI — ESP32 ROVER FIRMWARE
 * PHYSICAL MOTOR CONTROL + FUTURE SENSOR-READY ARCHITECTURE
 * ============================================================================
 * Hardware:
 *   - Controller: ESP32 Dev Module (WROOM-32)
 *   - Motor Driver: TB6612FNG Dual H-Bridge
 *   - Communication: USB-OTG Serial @ 115200 baud, 8N1 (NDJSON)
 *
 * Optional sensors (firmware 1.2: auto-detected at runtime, operator ON/OFF from the app):
 *   - HC-SR04 Ultrasonic (TRIG=27, ECHO=26 with voltage divider)   id us_front
 *   - VL53L0X ToF (I2C 0x29, shares the MPU6050 bus)               id tof_front
 *   - Quadrature Wheel Encoders (Left=34/35, Right=36/39)           id enc
 *   - MPU6050 external IMU (I2C 0x68)                               id imu_ext
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include "config.h"
#include "sensors/sensor_hub.h"

// Include the sensor hub implementation so it is compiled into the firmware
// (Arduino CLI does not recursively compile subdirectories outside src/)
#include "sensors/sensor_hub.cpp"

// Motor diagnostics go through this macro so they compile out unless MOTOR_DEBUG = 1 (config.h).
// `if (MOTOR_DEBUG)` (not #if) keeps the format arguments type-checked in both builds.
#define MOTOR_DIAG_PRINTF(...) do { if (MOTOR_DEBUG) { Serial.printf(__VA_ARGS__); } } while (0)

// ============================================================================
// STATE MACHINE & OPERATING MODES
// ============================================================================
enum class RoverState {
    IDLE,          // Booted, ready, motors stopped
    RUNNING,       // Active motion command executing
    STOPPED        // Controlled normal stop (motors braked, STBY active)
};

static RoverState roverState = RoverState::IDLE;
static bool estopActive = false; // Always false; hardware has no physical E-stop switch
// Software E-stop latch: set by EMERGENCY_STOP/ESTOP, cleared ONLY by CLEAR_ESTOP/RESUME.
// While latched every motion command (DRIVE, MOVE_*, TURN_*, STEER, ...) is rejected.
// Plain STOP does not latch. Reported as "estop_latched" in telemetry (NOT as "estop", which the
// app treats as a physical E-stop and would block its own CLEAR_ESTOP recovery).
static bool estopLatched = false;

// Runtime drive configuration (CONFIG command; RAM only, defaults restored on reboot)
static float runtimeTrackWidthM = ROVER_TRACK_WIDTH_M;
static int   runtimePivotMinPwm = PIVOT_MIN_PWM_DEFAULT;

// DRIVE expiry (ttl) state
static bool          driveTtlActive = false;
static unsigned long driveLastRefreshMs = 0;
static uint32_t      driveTtlMs = DRIVE_TTL_DEFAULT_MS;

// Slew-limited motor outputs. Signed PWM: + forward, - reverse.
static int targetPwmL = 0;   // requested by applyMotion
static int targetPwmR = 0;
static int appliedPwmL = 0;  // current ramp state
static int appliedPwmR = 0;
static int outputDutyL = 0;  // duty actually written (after deadband), signed, for telemetry
static int outputDutyR = 0;
static unsigned long lastSlewMs = 0;

// Last "seq" of an accepted command (0 = none / legacy frame without seq)
static unsigned long lastAppliedSeq = 0;

// Speed & Motion Parameters
static float currentTargetSpeed = 0.50f; // Default Normal speed (128/255 PWM duty)
static float currentLinearVelocity = 0.0f;
static float currentAngularVelocity = 0.0f;

// Communication & Failsafe Timers
static unsigned long lastCommandTimeMs = 0;
static unsigned long lastSerialCommandTimeMs = 0;
static unsigned long lastTelemetryTimeMs = 0;
static unsigned long lastWatchdogNoticeMs = 0;

// Sensor reflex notice rate limit
static unsigned long lastReflexNoticeMs = 0;

// Serial Line Buffer
static char rxBuffer[SERIAL_RX_BUFFER_SIZE];
static size_t rxIndex = 0;

// Wi-Fi TCP Transport State (STA Client to Phone Hotspot + NDJSON TCP Server)
static WiFiServer wifiServer(WIFI_TCP_PORT);
static WiFiClient wifiClient;
static bool wasWifiClientConnected = false;
static bool wasWifiStaConnected = false;
static wl_status_t lastWifiStatus = WL_DISCONNECTED;
static unsigned long lastWifiReconnectAttemptMs = 0;
static unsigned long lastWifiStatusLogMs = 0;
static char wifiRxBuffer[SERIAL_RX_BUFFER_SIZE];
static size_t wifiRxIndex = 0;

// ============================================================================
// FORWARD DECLARATIONS
// ============================================================================
void stopMotors();
void triggerEmergencyStop(const char* reason);
void clearEmergencyStop();
void setMotorOutputs(int leftPwm, int rightPwm, bool leftFwd, bool rightFwd);
void applyMotion(float linearMps, float angularRadS);
void serviceMotorSlew(unsigned long now);
void checkDriveTtl();
bool processCommand(const char* line);
const char* wifiStatusToString(wl_status_t status);
void printWifiConnectedDiagnostics();
void initWifiSta();
void maintainWifiSta(unsigned long now);
void processWifiTransport(unsigned long now);
void transmitTelemetry();
void checkWatchdog();
void checkHardwareEstop();
void sendCapsLine();

// ============================================================================
// SETUP
// ============================================================================
void setup() {
    // 1. Initialize Serial Communication
    Serial.begin(SERIAL_BAUD_RATE);
    // Allow USB-UART bridge to settle
    delay(200);
    Serial.println();
    Serial.println("[BOOT] AndroPi ESP32 rover firmware starting");

    // 2. TB6612FNG Motor Driver Pin Setup
    pinMode(PIN_MOTOR_LEFT_IN1, OUTPUT);
    pinMode(PIN_MOTOR_LEFT_IN2, OUTPUT);
    pinMode(PIN_MOTOR_RIGHT_IN1, OUTPUT);
    pinMode(PIN_MOTOR_RIGHT_IN2, OUTPUT);
    pinMode(PIN_MOTOR_STBY, OUTPUT);

    // Initial state: Standby LOW (high-Z sleep) and all inputs LOW
    digitalWrite(PIN_MOTOR_LEFT_IN1, LOW);
    digitalWrite(PIN_MOTOR_LEFT_IN2, LOW);
    digitalWrite(PIN_MOTOR_RIGHT_IN1, LOW);
    digitalWrite(PIN_MOTOR_RIGHT_IN2, LOW);
    digitalWrite(PIN_MOTOR_STBY, LOW);

    // 3. Configure PWM channels (ESP32 Core 3.x unified ledcAttach)
    ledcAttach(PIN_MOTOR_LEFT_PWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttach(PIN_MOTOR_RIGHT_PWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcWrite(PIN_MOTOR_LEFT_PWM, 0);
    // 4. Optional sensors: runtime auto-detection, operator ON/OFF loaded from NVS
    sensorHubBegin();

    // 7. Ensure motors are stopped and ready before Wi-Fi association
    digitalWrite(PIN_MOTOR_STBY, HIGH);
    stopMotors();
    roverState = RoverState::IDLE;

    // 8. Initialize Wi-Fi STA (Connect to configured Phone Hotspot) + TCP NDJSON Server
    initWifiSta();

    lastCommandTimeMs = millis();
    lastTelemetryTimeMs = millis();
    lastWifiReconnectAttemptMs = millis();
    lastWifiStatusLogMs = millis();

    // 9. Final Boot Notice
    Serial.println("[BOOT] AndroPi ESP32 rover firmware Ready (Motors STOPPED, USB + Wi-Fi STA Coexistence Active)");
}

// ============================================================================
// MAIN LOOP
// ============================================================================
void loop() {
    unsigned long now = millis();

    // 1. Check communication watchdog timeout and DRIVE command expiry (immediate stop, no ramp)
    checkWatchdog();
    checkDriveTtl();

    // 3. Process incoming serial bytes from USB Serial link
    // Note: USB Serial coexists with Wi-Fi STA and NEVER disables Wi-Fi.
    // Only valid JSON protocol commands update lastSerialCommandTimeMs.
    while (Serial.available() > 0) {
        char ch = (char)Serial.read();
        if (ch == '\n' || ch == '\r') {
            if (rxIndex > 0) {
                rxBuffer[rxIndex] = '\0';
                if (processCommand(rxBuffer)) {
                    lastSerialCommandTimeMs = now;
                }
                rxIndex = 0;
            }
        } else {
            if (rxIndex < sizeof(rxBuffer) - 1) {
                rxBuffer[rxIndex++] = ch;
            } else {
                // Buffer overflow protection: discard line
                rxIndex = 0;
            }
        }
    }

    // 4. Maintain Wi-Fi STA connection & non-blocking auto-reconnect
    maintainWifiSta(now);

    // 5. Process Wi-Fi TCP transport (NDJSON over port 8080)
    processWifiTransport(now);

    // 5b. Advance the acceleration-limited PWM ramp toward the latest target
    serviceMotorSlew(millis());

    // 6. Optional sensors (auto-detect, readings, encoder verification)
    sensorHubService(millis(), appliedPwmL, appliedPwmR);

    // 6b. Firmware reflex: close front range -> refuse forward motion (reverse / turn allowed)
    if (currentLinearVelocity > 0.0f && sensorHubFrontBlocked(millis())) {
        applyMotion(0.0f, currentAngularVelocity);
    }

    // 6c. Report sensor capabilities when they changed / were requested
    if (sensorHubTakeCapsDirty()) {
        sendCapsLine();
    }

    // 7. Transmit 10 Hz telemetry (Wi-Fi TCP Client + active USB Bridge)
    if (now - lastTelemetryTimeMs >= TELEMETRY_INTERVAL_MS) {
        lastTelemetryTimeMs = now;
        transmitTelemetry();
    }
}

// ============================================================================
// TB6612FNG MOTOR CONTROL ENGINE
// ============================================================================
void setMotorOutputs(int leftPwm, int rightPwm, bool leftFwd, bool rightFwd) {
    // Ensure standby is enabled (STBY HIGH = Normal operation)
    digitalWrite(PIN_MOTOR_STBY, HIGH);

    // Apply motor polarity inversion if configured
    if (INVERT_LEFT_MOTOR)  leftFwd = !leftFwd;
    if (INVERT_RIGHT_MOTOR) rightFwd = !rightFwd;

    // Apply deadband compensation: if non-zero speed requested, ensure minimum start torque
    if (leftPwm > 0 && leftPwm < PWM_MIN_THRESHOLD)   leftPwm = PWM_MIN_THRESHOLD;
    if (rightPwm > 0 && rightPwm < PWM_MIN_THRESHOLD) rightPwm = PWM_MIN_THRESHOLD;

    // Clamp PWM to maximum resolution
    leftPwm  = constrain(leftPwm, 0, (int)PWM_MAX);
    rightPwm = constrain(rightPwm, 0, (int)PWM_MAX);

    // Left Motor (Channel B) Direction Logic
    if (leftPwm == 0) {
        // Brake / stop
        digitalWrite(PIN_MOTOR_LEFT_IN1, LOW);
        digitalWrite(PIN_MOTOR_LEFT_IN2, LOW);
    } else if (leftFwd) {
        digitalWrite(PIN_MOTOR_LEFT_IN1, HIGH);
        digitalWrite(PIN_MOTOR_LEFT_IN2, LOW);
    } else {
        digitalWrite(PIN_MOTOR_LEFT_IN1, LOW);
        digitalWrite(PIN_MOTOR_LEFT_IN2, HIGH);
    }

    // Right Motor (Channel A) Direction Logic
    if (rightPwm == 0) {
        // Brake / stop
        digitalWrite(PIN_MOTOR_RIGHT_IN1, LOW);
        digitalWrite(PIN_MOTOR_RIGHT_IN2, LOW);
    } else if (rightFwd) {
        digitalWrite(PIN_MOTOR_RIGHT_IN1, HIGH);
        digitalWrite(PIN_MOTOR_RIGHT_IN2, LOW);
    } else {
        digitalWrite(PIN_MOTOR_RIGHT_IN1, LOW);
        digitalWrite(PIN_MOTOR_RIGHT_IN2, HIGH);
    }

    // Write PWM duty cycles
    ledcWrite(PIN_MOTOR_LEFT_PWM, leftPwm);
    ledcWrite(PIN_MOTOR_RIGHT_PWM, rightPwm);
    // Telemetry reports the logical (pre-inversion) direction, like the app commanded it
    outputDutyL = ((leftFwd != INVERT_LEFT_MOTOR) ? 1 : -1) * leftPwm;
    outputDutyR = ((rightFwd != INVERT_RIGHT_MOTOR) ? 1 : -1) * rightPwm;
    MOTOR_DIAG_PRINTF("[MOTOR_DIAG] gpio_request stby=%d pwm=(%d,%d) dir_fwd=(%d,%d) pins=(L:%d/%d/%d R:%d/%d/%d)\n",
                  digitalRead(PIN_MOTOR_STBY), leftPwm, rightPwm, leftFwd, rightFwd,
                  PIN_MOTOR_LEFT_IN1, PIN_MOTOR_LEFT_IN2, PIN_MOTOR_LEFT_PWM,
                  PIN_MOTOR_RIGHT_IN1, PIN_MOTOR_RIGHT_IN2, PIN_MOTOR_RIGHT_PWM);
}

static inline bool isFiniteF(float x) {
    // NaN fails both comparisons; +/-inf fails the range check. Avoids isnan/isinf header quirks.
    return (x == x) && (x <= 3.0e38f) && (x >= -3.0e38f);
}

/**
 * Sets the motor TARGET from body velocities (v m/s, w rad/s, + = CCW/left).
 * The actual PWM is ramped toward the target by serviceMotorSlew() (acceleration limit only;
 * braking is immediate). Straight drive keeps the verified mapping
 * PWM = roundf(|v| / MAX_LINEAR_VELOCITY * 255) -> manual 64/128/255 unchanged.
 */
void applyMotion(float linearMps, float angularRadS) {
    if (estopLatched || !isFiniteF(linearMps) || !isFiniteF(angularRadS)) {
        // Defense in depth: callers already reject these, never move.
        stopMotors();
        return;
    }

    linearMps = constrain(linearMps, -MAX_LINEAR_VELOCITY, MAX_LINEAR_VELOCITY);
    angularRadS = constrain(angularRadS, -MAX_ANGULAR_VELOCITY, MAX_ANGULAR_VELOCITY);

    // Sensor reflex: never drive forward into a fresh close front range reading.
    if (linearMps > 0.0f && sensorHubFrontBlocked(millis())) {
        linearMps = 0.0f;
        unsigned long nowMs = millis();
        if (nowMs - lastReflexNoticeMs > 2000) {
            lastReflexNoticeMs = nowMs;
            Serial.printf("[REFLEX] Front obstacle < %.2f m: forward motion refused (reverse/turn allowed)\n",
                          SENSOR_REFLEX_STOP_M);
        }
    }
    currentLinearVelocity = linearMps;
    currentAngularVelocity = angularRadS;

    if (fabsf(linearMps) < 0.01f && fabsf(angularRadS) < 0.01f) {
        stopMotors();
        return;
    }

    // Differential Drive Kinematics (track width from CONFIG, default ROVER_TRACK_WIDTH_M):
    // vL = v - (omega * W / 2)
    // vR = v + (omega * W / 2)
    float halfTrack = runtimeTrackWidthM / 2.0f;
    float vL = linearMps - (angularRadS * halfTrack);
    float vR = linearMps + (angularRadS * halfTrack);

    // Desaturate: if a wheel exceeds max speed, scale BOTH wheels to keep the curvature.
    // (Straight drive has vL == vR <= MAX, so it is never scaled.)
    float maxMag = fmaxf(fabsf(vL), fabsf(vR));
    if (maxMag > MAX_LINEAR_VELOCITY) {
        float scale = MAX_LINEAR_VELOCITY / maxMag;
        vL *= scale;
        vR *= scale;
    }

    // Map velocity magnitude to PWM with nearest-integer rounding
    int leftPwm  = (int)roundf((fabsf(vL) / MAX_LINEAR_VELOCITY) * PWM_MAX);
    int rightPwm = (int)roundf((fabsf(vR) / MAX_LINEAR_VELOCITY) * PWM_MAX);
    leftPwm  = constrain(leftPwm, 0, (int)PWM_MAX);
    rightPwm = constrain(rightPwm, 0, (int)PWM_MAX);

    // Pivot / low-speed floor for turn-dominated commands (replaces the 45 deadband there).
    bool pivotTurn = (fabsf(linearMps) < PIVOT_LINEAR_THRESHOLD_MPS) && (fabsf(angularRadS) >= 0.01f);
    if (pivotTurn) {
        if (leftPwm > 0 && leftPwm < runtimePivotMinPwm)   leftPwm = runtimePivotMinPwm;
        if (rightPwm > 0 && rightPwm < runtimePivotMinPwm) rightPwm = runtimePivotMinPwm;
    }

    targetPwmL = (vL >= 0.0f) ? leftPwm : -leftPwm;
    targetPwmR = (vR >= 0.0f) ? rightPwm : -rightPwm;

    MOTOR_DIAG_PRINTF("[MOTOR_DIAG] target v=(%.3f,%.3f)mps pwm_target=(%d,%d) pivot=%d\n",
                      vL, vR, targetPwmL, targetPwmR, pivotTurn ? 1 : 0);
    roverState = RoverState::RUNNING;
}

// One acceleration-limited step from `applied` toward `target` (signed PWM).
static int slewToward(int applied, int target) {
    if (applied == target) return applied;
    // Direction reversal must pass through zero: cut to 0 now, ramp the other way next ticks.
    if ((applied > 0 && target < 0) || (applied < 0 && target > 0)) return 0;
    // Same direction, smaller magnitude (braking / slowing): apply immediately.
    if (abs(target) < abs(applied)) return target;
    // Acceleration: limited step.
    int next = (target > applied) ? (applied + PWM_SLEW_STEP) : (applied - PWM_SLEW_STEP);
    if ((target > applied && next > target) || (target < applied && next < target)) next = target;
    return next;
}

void serviceMotorSlew(unsigned long now) {
    if (roverState != RoverState::RUNNING) return;
    if (now - lastSlewMs < SLEW_INTERVAL_MS) return;
    lastSlewMs = now;

    int nextL = slewToward(appliedPwmL, targetPwmL);
    int nextR = slewToward(appliedPwmR, targetPwmR);
    if (nextL == appliedPwmL && nextR == appliedPwmR) return; // nothing to write
    appliedPwmL = nextL;
    appliedPwmR = nextR;
    setMotorOutputs(abs(nextL), abs(nextR), nextL >= 0, nextR >= 0);
}

void stopMotors() {
    // Immediate stop (no ramp): used by STOP, E-STOP, watchdog, ttl expiry, link loss.
    roverState = RoverState::STOPPED;
    currentLinearVelocity = 0.0f;
    currentAngularVelocity = 0.0f;
    targetPwmL = targetPwmR = 0;
    appliedPwmL = appliedPwmR = 0;
    outputDutyL = outputDutyR = 0;
    driveTtlActive = false;

    // Normal Stop: PWM = 0, H-Bridge inputs LOW (brake)
    ledcWrite(PIN_MOTOR_LEFT_PWM, 0);
    ledcWrite(PIN_MOTOR_RIGHT_PWM, 0);
    digitalWrite(PIN_MOTOR_LEFT_IN1, LOW);
    digitalWrite(PIN_MOTOR_LEFT_IN2, LOW);
    digitalWrite(PIN_MOTOR_RIGHT_IN1, LOW);
    digitalWrite(PIN_MOTOR_RIGHT_IN2, LOW);
    // Keep STBY HIGH during normal stop to maintain brake state
    digitalWrite(PIN_MOTOR_STBY, HIGH);
}

// ============================================================================
// EMERGENCY STOP & RESUME LOGIC (No physical switch on chassis)
// ============================================================================
void triggerEmergencyStop(const char* reason) {
    stopMotors();
    Serial.print("[STOP] Controlled stop engaged. Reason: ");
    Serial.println(reason);
}

void clearEmergencyStop() {
    stopMotors();
    roverState = RoverState::IDLE;
    lastCommandTimeMs = millis();
    Serial.println("[STOP] System Ready (IDLE).");
}

void checkHardwareEstop() {
    // No-op: No physical hardware E-Stop switch on rover chassis
}

// ============================================================================
// WATCHDOG FAILSAFE
// ============================================================================
void checkWatchdog() {
    unsigned long now = millis();
    if (roverState == RoverState::RUNNING) {
        if (now - lastCommandTimeMs > WATCHDOG_TIMEOUT_MS) {
            stopMotors();
            if (now - lastWatchdogNoticeMs > 2000) {
                lastWatchdogNoticeMs = now;
                Serial.printf("[WATCHDOG] Communication timeout (> %lu ms): Motors safely stopped.\n",
                              (unsigned long)WATCHDOG_TIMEOUT_MS);
            }
        }
    }
}

// DRIVE expiry: a DRIVE keeps the motors running only for its ttl_ms unless refreshed.
// PING/HEARTBEAT/CONFIG do NOT refresh it; only a new DRIVE does.
void checkDriveTtl() {
    if (!driveTtlActive) return;
    unsigned long now = millis(); // fresh read: driveLastRefreshMs is always <= now
    if (now - driveLastRefreshMs > driveTtlMs) {
        stopMotors(); // also clears driveTtlActive
        Serial.printf("[WATCHDOG] DRIVE ttl expired (> %lu ms without refresh): Motors safely stopped.\n",
                      (unsigned long)driveTtlMs);
    }
}

// ============================================================================
// COMMAND PARSER (NDJSON PROTOCOL)
// ============================================================================

// Finds `"key"` and parses the number after the following ':' with strtof (handles sign,
// decimals and exponent notation). Returns false if the key is absent or no number follows.
static bool extractJsonFloat(const String& str, const char* key, float& out) {
    String pattern = String("\"") + key + "\"";
    int keyIdx = str.indexOf(pattern);
    if (keyIdx < 0) return false;
    int colonIdx = str.indexOf(':', keyIdx + (int)pattern.length());
    if (colonIdx < 0) return false;
    const char* begin = str.c_str() + colonIdx + 1;
    while (*begin == ' ' || *begin == '\t') begin++;
    char* end = nullptr;
    float value = strtof(begin, &end);
    if (end == begin) return false;
    out = value;
    return true;
}

static bool extractJsonULong(const String& str, const char* key, unsigned long& out) {
    String pattern = String("\"") + key + "\"";
    int keyIdx = str.indexOf(pattern);
    if (keyIdx < 0) return false;
    int colonIdx = str.indexOf(':', keyIdx + (int)pattern.length());
    if (colonIdx < 0) return false;
    const char* begin = str.c_str() + colonIdx + 1;
    while (*begin == ' ' || *begin == '\t') begin++;
    if (*begin == '-') return false;
    char* end = nullptr;
    unsigned long value = strtoul(begin, &end, 10);
    if (end == begin) return false;
    out = value;
    return true;
}

// Motion commands are refused while the E-stop latch is set (motors are kept stopped).
// Returns true if the command was refused.
static bool refuseMotionIfLatched(const String& cmdName) {
    if (!estopLatched) return false;
    stopMotors();
    MOTOR_DIAG_PRINTF("[MOTOR_DIAG] dispatch_reject reason=estop_latched command=%s\n", cmdName.c_str());
    return true;
}

// Finds `"key"` and reads the following quoted string value.
static bool extractJsonString(const String& str, const char* key, String& out) {
    String pattern = String("\"") + key + "\"";
    int keyIdx = str.indexOf(pattern);
    if (keyIdx < 0) return false;
    int colonIdx = str.indexOf(":", keyIdx + pattern.length());
    if (colonIdx < 0) return false;
    int q1 = str.indexOf("\"", colonIdx + 1);
    if (q1 < 0) return false;
    int q2 = str.indexOf("\"", q1 + 1);
    if (q2 <= q1) return false;
    out = str.substring(q1 + 1, q2);
    return true;
}

// Finds `"key"` and reads a JSON boolean (true/false) or number (non-zero = true).
static bool extractJsonBool(const String& str, const char* key, bool& out) {
    String pattern = String("\"") + key + "\"";
    int keyIdx = str.indexOf(pattern);
    if (keyIdx < 0) return false;
    int colonIdx = str.indexOf(":", keyIdx + pattern.length());
    if (colonIdx < 0) return false;
    int i = colonIdx + 1;
    while (i < (int)str.length() && str[i] == ' ') i++;
    if (str.startsWith("true", i)) { out = true; return true; }
    if (str.startsWith("false", i)) { out = false; return true; }
    float f = 0.0f;
    if (extractJsonFloat(str, key, f)) { out = (f != 0.0f); return true; }
    return false;
}

bool processCommand(const char* line) {
    if (!line || strlen(line) == 0) return false;

    // Parse JSON key-values simply without heavy external library
    // Supported keys: "command": "...", "type": "...", "cmd": "...", "value": ..., "val": ...
    // DRIVE: "v", "w", "ttl_ms"; CONFIG: "track_width", "pivot_min_pwm"; optional "seq".
    String str = String(line);
    str.trim();

    // Check for "command", "type", or "cmd" string
    String cmdName = "";
    int cmdIdx = str.indexOf("\"command\"");
    if (cmdIdx < 0) cmdIdx = str.indexOf("\"type\"");
    if (cmdIdx < 0) cmdIdx = str.indexOf("\"cmd\"");

    if (cmdIdx >= 0) {
        int colonIdx = str.indexOf(":", cmdIdx);
        if (colonIdx >= 0) {
            int quoteStart = str.indexOf("\"", colonIdx + 1);
            int quoteEnd = str.indexOf("\"", quoteStart + 1);
            if (quoteStart >= 0 && quoteEnd > quoteStart) {
                cmdName = str.substring(quoteStart + 1, quoteEnd);
                cmdName.toUpperCase();
            }
        }
    }

    // Extract optional "value" or "val" float (strtof: also handles exponent notation,
    // e.g. "1.0E-4" is 0.0001 and no longer mis-read as 1.0)
    float cmdValue = 0.0f;
    if (!extractJsonFloat(str, "value", cmdValue)) {
        if (!extractJsonFloat(str, "val", cmdValue)) cmdValue = 0.0f;
    }
    if (!isFiniteF(cmdValue)) cmdValue = 0.0f;

    unsigned long frameSeq = 0;
    bool hasSeq = extractJsonULong(str, "seq", frameSeq);

    if (cmdName.length() == 0) {
        // Not a standard JSON command, ignore
        MOTOR_DIAG_PRINTF("[MOTOR_DIAG] parse_reject reason=missing_command\n");
        return false;
    }

    MOTOR_DIAG_PRINTF("[MOTOR_DIAG] parse_ok command=%s value=%.3f\n", cmdName.c_str(), cmdValue);

    // Valid command received — refresh watchdog timer
    lastCommandTimeMs = millis();

    // ========================================================================
    // PRIORITY 1: IMMEDIATE STOP & CLEAR
    // ========================================================================
    if (cmdName == "EMERGENCY_STOP" || cmdName == "ESTOP") {
        // Latching E-stop: overrides everything until CLEAR_ESTOP.
        estopLatched = true;
        stopMotors();
        if (hasSeq) lastAppliedSeq = frameSeq;
        MOTOR_DIAG_PRINTF("[MOTOR_DIAG] dispatch=%s target=(0,0) latched=1 stby=%d\n", cmdName.c_str(), digitalRead(PIN_MOTOR_STBY));
        return true;
    }

    if (cmdName == "STOP") {
        // Plain controlled stop: does NOT latch.
        stopMotors();
        if (hasSeq) lastAppliedSeq = frameSeq;
        MOTOR_DIAG_PRINTF("[MOTOR_DIAG] dispatch=STOP target=(0,0) stby=%d\n", digitalRead(PIN_MOTOR_STBY));
        return true;
    }

    if (cmdName == "CLEAR_ESTOP" || cmdName == "RESUME") {
        estopLatched = false;
        roverState = RoverState::IDLE;
        stopMotors();
        if (hasSeq) lastAppliedSeq = frameSeq;
        MOTOR_DIAG_PRINTF("[MOTOR_DIAG] dispatch=RESUME ready=1 latched=0\n");
        return true;
    }


    // ========================================================================
    // PRIORITY 2: CONTINUOUS DRIVE (protocol 1.1)
    // {"command":"DRIVE","v":<m/s>,"w":<rad/s>,"ttl_ms":<100..1000>,"seq":N}
    // ========================================================================
    if (cmdName == "DRIVE") {
        float v = 0.0f;
        float w = 0.0f;
        bool hasV = extractJsonFloat(str, "v", v);
        bool hasW = extractJsonFloat(str, "w", w);
        if ((!hasV && !hasW) || !isFiniteF(v) || !isFiniteF(w)) {
            // Malformed DRIVE: fail safe
            stopMotors();
            MOTOR_DIAG_PRINTF("[MOTOR_DIAG] dispatch_reject reason=invalid_drive_values\n");
            return false;
        }
        if (refuseMotionIfLatched(cmdName)) return true;

        float ttlF = (float)DRIVE_TTL_DEFAULT_MS;
        uint32_t ttl = DRIVE_TTL_DEFAULT_MS;
        if (extractJsonFloat(str, "ttl_ms", ttlF) && isFiniteF(ttlF)) {
            if (ttlF < (float)DRIVE_TTL_MIN_MS) ttlF = (float)DRIVE_TTL_MIN_MS;
            if (ttlF > (float)DRIVE_TTL_MAX_MS) ttlF = (float)DRIVE_TTL_MAX_MS;
            ttl = (uint32_t)ttlF;
        }

        applyMotion(v, w);
        if (roverState == RoverState::RUNNING) {
            driveTtlActive = true;
            driveTtlMs = ttl;
            driveLastRefreshMs = millis();
        }
        if (hasSeq) lastAppliedSeq = frameSeq;
        return true;
    }

    // ========================================================================
    // PRIORITY 2b: RUNTIME CONFIGURATION (protocol 1.1, RAM only)
    // {"command":"CONFIG","track_width":<m>,"pivot_min_pwm":<int>}
    // ========================================================================
    if (cmdName == "CONFIG") {
        float trackWidth = 0.0f;
        if (extractJsonFloat(str, "track_width", trackWidth) && isFiniteF(trackWidth)) {
            runtimeTrackWidthM = constrain(trackWidth, TRACK_WIDTH_MIN_M, TRACK_WIDTH_MAX_M);
        }
        float pivotPwm = 0.0f;
        if (extractJsonFloat(str, "pivot_min_pwm", pivotPwm) && isFiniteF(pivotPwm)) {
            int pwm = (int)roundf(pivotPwm);
            runtimePivotMinPwm = constrain(pwm, (int)PWM_MIN_THRESHOLD, (int)PWM_MAX);
        }
        if (hasSeq) lastAppliedSeq = frameSeq;
        // Rare event (once per connect): always reported so the operator can verify it.
        Serial.printf("[CONFIG] track_width=%.3f m pivot_min_pwm=%d\n", runtimeTrackWidthM, runtimePivotMinPwm);
        return true;
    }


    // ========================================================================
    // PRIORITY 3: SPEED CONFIGURATION & LEGACY TELEOPERATION (protocol 1.0)
    // Legacy motion has no ttl; it relies on the global comm watchdog as before.
    // ========================================================================
    if (cmdName == "SET_SPEED" || cmdName == "SPEED") {
        if (cmdValue > 0.0f) {
            currentTargetSpeed = constrain(cmdValue, 0.05f, MAX_LINEAR_VELOCITY);
        }
        MOTOR_DIAG_PRINTF("[MOTOR_DIAG] dispatch=SET_SPEED target_speed=%.3f\n", currentTargetSpeed);
        return true;
    }

    if (cmdName == "MOVE_FORWARD" || cmdName == "FORWARD") {
        if (refuseMotionIfLatched(cmdName)) return true;
        float spd = (cmdValue > 0.01f) ? cmdValue : currentTargetSpeed;
        driveTtlActive = false;
        applyMotion(spd, 0.0f);
        if (hasSeq) lastAppliedSeq = frameSeq;
        return true;
    }

    if (cmdName == "MOVE_BACKWARD" || cmdName == "BACKWARD" || cmdName == "REVERSE") {
        if (refuseMotionIfLatched(cmdName)) return true;
        float spd = (fabsf(cmdValue) > 0.01f) ? -fabsf(cmdValue) : -currentTargetSpeed;
        driveTtlActive = false;
        applyMotion(spd, 0.0f);
        if (hasSeq) lastAppliedSeq = frameSeq;
        return true;
    }

    if (cmdName == "TURN_LEFT" || cmdName == "LEFT") {
        if (refuseMotionIfLatched(cmdName)) return true;
        // Pivot in place to the left: +angular velocity (pivot PWM floor applies)
        driveTtlActive = false;
        applyMotion(0.0f, 0.8f);
        if (hasSeq) lastAppliedSeq = frameSeq;
        return true;
    }

    if (cmdName == "TURN_RIGHT" || cmdName == "RIGHT") {
        if (refuseMotionIfLatched(cmdName)) return true;
        // Pivot in place to the right: -angular velocity (pivot PWM floor applies)
        driveTtlActive = false;
        applyMotion(0.0f, -0.8f);
        if (hasSeq) lastAppliedSeq = frameSeq;
        return true;
    }

    if (cmdName == "STEER") {
        if (refuseMotionIfLatched(cmdName)) return true;
        // Direct angular steer with existing or zero linear speed
        driveTtlActive = false;
        applyMotion(currentLinearVelocity, cmdValue);
        if (hasSeq) lastAppliedSeq = frameSeq;
        return true;
    }

    // ========================================================================
    // PROTOCOL 1.2: SENSOR CAPABILITIES
    // {"command":"GET_CAPS"} -> CAPS line; {"command":"SENSOR_ENABLE","id":"us_front","on":true}
    // ========================================================================
    if (cmdName == "GET_CAPS") {
        sensorHubRequestCaps();
        return true;
    }

    if (cmdName == "SENSOR_ENABLE") {
        String sensorId;
        bool on = false;
        if (!extractJsonString(str, "id", sensorId) || !extractJsonBool(str, "on", on)) {
            MOTOR_DIAG_PRINTF("[MOTOR_DIAG] dispatch_reject reason=sensor_enable_malformed\n");
            return false;
        }
        if (!sensorHubSetEnabled(sensorId, on)) {
            Serial.printf("[SENSOR] unknown sensor id '%s'\n", sensorId.c_str());
            return false;
        }
        return true;
    }

    if (cmdName == "PING" || cmdName == "HEARTBEAT") {
        // Heartbeat keepalive: already refreshed lastCommandTimeMs (does NOT extend a DRIVE ttl)
        return true;
    }

    MOTOR_DIAG_PRINTF("[MOTOR_DIAG] dispatch_reject reason=unsupported_command command=%s\n", cmdName.c_str());
    return false;
}

// ============================================================================
// WI-FI STA CONNECTION & DIAGNOSTIC LOGGING (Phone Hotspot Client)
// ============================================================================
const char* wifiStatusToString(wl_status_t status) {
    switch (status) {
        case WL_NO_SHIELD:        return "WL_NO_SHIELD (255)";
        case WL_IDLE_STATUS:      return "WL_IDLE_STATUS (0)";
        case WL_NO_SSID_AVAIL:    return "WL_NO_SSID_AVAIL (1 - Hotspot Not Found)";
        case WL_SCAN_COMPLETED:   return "WL_SCAN_COMPLETED (2)";
        case WL_CONNECTED:        return "WL_CONNECTED (3)";
        case WL_CONNECT_FAILED:   return "WL_CONNECT_FAILED (4 - Auth/Handshake Failed)";
        case WL_CONNECTION_LOST:  return "WL_CONNECTION_LOST (5)";
        case WL_DISCONNECTED:     return "WL_DISCONNECTED (6)";
        default:                  return "UNKNOWN_STATUS";
    }
}

void printWifiConnectedDiagnostics() {
    Serial.println("[WIFI] Connected to hotspot");
    Serial.println("[WIFI] Connected");
    Serial.print("[WIFI] Status: ");
    Serial.println(wifiStatusToString(WiFi.status()));
    Serial.print("[WIFI] SSID: ");
    Serial.println(WiFi.SSID());
    Serial.print("[WIFI] IP: ");
    Serial.println(WiFi.localIP());
    Serial.print("[WIFI] RSSI: ");
    Serial.print(WiFi.RSSI());
    Serial.println(" dBm");
    Serial.print("[WIFI] Gateway: ");
    Serial.println(WiFi.gatewayIP());
    Serial.print("[WIFI] MAC: ");
    Serial.println(WiFi.macAddress());
    Serial.print("[WIFI] TCP server: ");
    Serial.println(WIFI_TCP_PORT);
    Serial.print("[WIFI] TCP server listening on port ");
    Serial.println(WIFI_TCP_PORT);
}

void initWifiSta() {
    Serial.println("[WIFI] Mode: STA");
    Serial.print("[WIFI] Target SSID: ");
    Serial.println(WIFI_SSID);
    Serial.println("[WIFI] Connecting to configured hotspot...");

    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.persistent(false);
    WiFi.disconnect(true);
    delay(100);

    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    Serial.print("[WIFI] ");
    unsigned long startMs = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - startMs < WIFI_CONNECT_TIMEOUT_MS)) {
        delay(500);
        Serial.print(".");
    }
    Serial.println();

    // Always start TCP server so it listens on port 8080 whenever STA has an IP
    wifiServer.begin();
    wifiServer.setNoDelay(true);

    wl_status_t status = WiFi.status();
    lastWifiStatus = status;

    if (status == WL_CONNECTED) {
        wasWifiStaConnected = true;
        printWifiConnectedDiagnostics();
    } else {
        wasWifiStaConnected = false;
        Serial.print("[WIFI] Connection failed (Status: ");
        Serial.print(wifiStatusToString(status));
        Serial.println(")");
        Serial.println("[WIFI] Retrying...");
    }
}

void maintainWifiSta(unsigned long now) {
    wl_status_t currentStatus = WiFi.status();

    // 1. Report any WiFi.status() transition in human-readable form
    if (currentStatus != lastWifiStatus) {
        Serial.print("[WIFI] Status change: ");
        Serial.print(wifiStatusToString(lastWifiStatus));
        Serial.print(" -> ");
        Serial.println(wifiStatusToString(currentStatus));
        lastWifiStatus = currentStatus;
    }

    // 2. Detect loss of hotspot connection
    if (wasWifiStaConnected && currentStatus != WL_CONNECTED) {
        wasWifiStaConnected = false;
        Serial.print("[WIFI] Disconnected (Status: ");
        Serial.print(wifiStatusToString(currentStatus));
        Serial.println(")");
        Serial.println("[WIFI] Reconnecting...");

        if (wifiClient && wifiClient.connected()) {
            wifiClient.stop();
        }

        bool usbRecentlyActive = (lastSerialCommandTimeMs > 0) &&
                                 ((now - lastSerialCommandTimeMs) <= WATCHDOG_TIMEOUT_MS);
        if (!usbRecentlyActive) {
            stopMotors();
        }
    }

    // 3. Detect successful association / re-association with hotspot
    if (!wasWifiStaConnected && currentStatus == WL_CONNECTED) {
        wasWifiStaConnected = true;
        Serial.println("[WIFI] Reconnected");
        wifiServer.begin();
        wifiServer.setNoDelay(true);
        printWifiConnectedDiagnostics();
    }

    // 4. Non-blocking retry loop when disconnected
    if (currentStatus != WL_CONNECTED) {
        if (now - lastWifiReconnectAttemptMs >= WIFI_RECONNECT_INTERVAL_MS) {
            lastWifiReconnectAttemptMs = now;
            Serial.print("[WIFI] Connection failed (Status: ");
            Serial.print(wifiStatusToString(currentStatus));
            Serial.println(")");
            Serial.println("[WIFI] Retrying...");
            WiFi.disconnect();
            WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        }
    }
}

// ============================================================================
// WI-FI TCP TRANSPORT HANDLER (NDJSON over Port 8080)
// ============================================================================
void processWifiTransport(unsigned long now) {
    // 1. Accept any incoming TCP client connection on port 8080
    WiFiClient incoming = wifiServer.available();
    if (incoming) {
        if (wifiClient && wifiClient.connected()) {
            Serial.println("[WIFI] Closing previous TCP client to accept new client connection.");
            wifiClient.stop();
        }
        wifiClient = incoming;
        wifiClient.setNoDelay(true);
        wifiRxIndex = 0;
        wasWifiClientConnected = true;
        sensorHubRequestCaps(); // new app connection: tell it which sensors exist
        Serial.print("[WIFI] TCP client connected from ");
        Serial.print(wifiClient.remoteIP());
        Serial.print(":");
        Serial.println(wifiClient.remotePort());
    }

    // 2. Check if USB Serial has received active valid commands within WATCHDOG_TIMEOUT_MS
    bool usbRecentlyActive = (lastSerialCommandTimeMs > 0) &&
                             ((now - lastSerialCommandTimeMs) <= WATCHDOG_TIMEOUT_MS);

    if (wifiClient && wifiClient.connected()) {
        wasWifiClientConnected = true;
        while (wifiClient.available() > 0) {
            char c = (char)wifiClient.read();
            if (c == '\n' || c == '\r') {
                if (wifiRxIndex > 0) {
                    wifiRxBuffer[wifiRxIndex] = '\0';
                    // Fail-safe: always honor EMERGENCY_STOP / ESTOP / STOP even if USB was active
                    String upperLine = String(wifiRxBuffer);
                    upperLine.toUpperCase();
                    bool isSafetyStop = (upperLine.indexOf("EMERGENCY_STOP") >= 0) ||
                                        (upperLine.indexOf("\"ESTOP\"") >= 0) ||
                                        (upperLine.indexOf("\"STOP\"") >= 0);

                    if (!usbRecentlyActive || isSafetyStop) {
                        bool accepted = processCommand(wifiRxBuffer);
                        (void)accepted;
                        MOTOR_DIAG_PRINTF("[MOTOR_DIAG] wifi_frame_result=%s usb_priority=%d\n",
                                          accepted ? "accepted" : "rejected", usbRecentlyActive);
                    } else {
                        MOTOR_DIAG_PRINTF("[MOTOR_DIAG] wifi_frame_reject reason=recent_usb_command_priority\n");
                    }
                    wifiRxIndex = 0;
                }
            } else {
                if (wifiRxIndex < sizeof(wifiRxBuffer) - 1) {
                    wifiRxBuffer[wifiRxIndex++] = c;
                } else {
                    wifiRxIndex = 0;
                }
            }
        }
    } else if (wasWifiClientConnected) {
        // Active Wi-Fi TCP client disconnected
        wasWifiClientConnected = false;
        wifiRxIndex = 0;
        Serial.println("[WIFI] TCP client disconnected");
        if (!usbRecentlyActive) {
            // Immediate fail-safe stop when fallback transport drops and USB is not active
            stopMotors();
        }
    }
}

// ============================================================================
// TELEMETRY TRANSMITTER (10 Hz NDJSON to Android Bridge)
// ============================================================================
void transmitTelemetry() {
    unsigned long uptime = millis();

    // Protocol format compatible with BridgeCodec.parse:
    //   always: uptime_ms, estop, estop_latched, seq, pwm_l, pwm_r
    //   only when the sensor is ON + ONLINE with a fresh reading (sensor hub, protocol 1.2):
    //     ultrasonic_front, tof_front, enc_l/enc_r/enc_ok, imu_pitch/imu_roll/imu_ax/imu_ay/imu_az
    // An absent or disabled sensor sends NOTHING (no fake 0 range, no fake level IMU).
    // "estop" stays the PHYSICAL E-stop bit (no switch on this chassis -> always false).
    char buf[384];
    int n = snprintf(
        buf,
        sizeof(buf),
        "{\"uptime_ms\":%lu,\"estop\":false,\"estop_latched\":%s,\"seq\":%lu,\"pwm_l\":%d,\"pwm_r\":%d",
        uptime,
        estopLatched ? "true" : "false",
        lastAppliedSeq,
        outputDutyL,
        outputDutyR
    );
    if (n < 0 || n >= (int)sizeof(buf) - 2) return;
    n += (int)sensorHubAppendTelemetry(buf + n, sizeof(buf) - n - 2, uptime);
    buf[n++] = '}';
    buf[n] = '\0';

    // Always stream 10 Hz NDJSON telemetry to connected Wi-Fi TCP client
    if (wifiClient && wifiClient.connected()) {
        wifiClient.println(buf);
    }

    // Stream 10 Hz NDJSON telemetry over USB Serial when an Android USB Host has sent commands.
    // When connected only to laptop Serial Monitor (lastSerialCommandTimeMs == 0), suppress
    // 10 Hz raw JSON spam so [BOOT] and [WIFI] diagnostic logs remain clearly readable.
    if (lastSerialCommandTimeMs > 0) {
        Serial.println(buf);
    }
}

void sendCapsLine() {
    char buf[512];
    sensorHubFormatCaps(buf, sizeof(buf));
    if (wifiClient && wifiClient.connected()) {
        wifiClient.println(buf);
    }
    if (lastSerialCommandTimeMs > 0) {
        Serial.println(buf);
    }
}

