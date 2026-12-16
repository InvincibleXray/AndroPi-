# SIH26007 Rover Brain — ESP32 Hardware & Motor Controller

## 1. Overview
This directory contains the production ESP32 firmware for the SIH26007 Autonomous Rover chassis. The ESP32 interfaces directly with an onboard **TB6612FNG dual H-bridge motor driver** to execute arbitrated motion commands dispatched from the Android Rover Brain over Wi-Fi TCP (port 8080) or USB-OTG Serial.

Optional sensors (firmware 1.2): HC-SR04 ultrasonic, VL53L0X ToF, quadrature wheel encoders and an MPU6050 IMU are **auto-detected at runtime** (`sensors/sensor_hub.cpp`). Every sensor starts **OFF**; the operator turns it ON from the app (SENSORS card), and the choice is stored in NVS. An absent or OFF sensor sends no telemetry field (never a fake value).

**Wi-Fi credentials:** copy `firmware/secrets.example.h` to `firmware/secrets.h` (gitignored) and fill in your phone hotspot SSID / password before flashing.

---

## 2. Hardware Architecture & Pin Mapping

### A. TB6612FNG Dual H-Bridge Motor Driver
| Pin | ESP32 GPIO | Direction | Function |
| :--- | :--- | :--- | :--- |
| **PWMB** | GPIO 19 | ESP32 -> TB6612 | Left Motor PWM Speed Control (20 kHz, 8-bit) |
| **BIN1** | GPIO 18 | ESP32 -> TB6612 | Left Motor Direction Input 1 |
| **BIN2** | GPIO 13 | ESP32 -> TB6612 | Left Motor Direction Input 2 |
| **PWMA** | GPIO 23 | ESP32 -> TB6612 | Right Motor PWM Speed Control (20 kHz, 8-bit) |
| **AIN1** | GPIO 21 | ESP32 -> TB6612 | Right Motor Direction Input 1 |
| **AIN2** | GPIO 22 | ESP32 -> TB6612 | Right Motor Direction Input 2 |
| **STBY** | GPIO 25 | ESP32 -> TB6612 | Driver Standby Enable (HIGH=Active, LOW=Total Sleep/Lockout) |
| **VM** | 6V - 12V | Battery -> TB6612 | Motor Power Supply |
| **VCC** | 3.3V / 5V | ESP32 -> TB6612 | Logic Power Supply |
| **GND** | GND | Common GND | System Ground Reference |

### B. Hardware Safety & Emergency Stop
| Component | ESP32 GPIO | Mode | Behavior |
| :--- | :--- | :--- | :--- |
| **E-Stop Switch** | GPIO 4 | `INPUT_PULLUP` | Active LOW: Grounding triggers immediate hardware lockout |

### C. Optional Sensors (auto-detected, operator ON/OFF — protocol 1.2)
| Sensor (id) | Pin / Interface | Detection | Notes |
| :--- | :--- | :--- | :--- |
| **HC-SR04 Ultrasonic** (`us_front`) | TRIG: GPIO 27<br>ECHO: GPIO 26 | ECHO rises after a TRIG pulse | **CRITICAL SAFETY:** HC-SR04 ECHO outputs 5V. Use 1kΩ/2kΩ voltage divider to step down to 3.3V! |
| **VL53L0X ToF** (`tof_front`) | I2C 0x29 (SDA 32 / SCL 33) | I2C probe | Needs Pololu VL53L0X library + `HAVE_VL53L0X_LIB 1`, otherwise `NO_DRIVER` |
| **MPU6050 6-DOF IMU** (`imu_ext`) | SDA: GPIO 32<br>SCL: GPIO 33 | I2C probe (0x68) | Chassis pitch/roll for rollover prevention |
| **Wheel Encoders** (`enc`) | L: GPIO 34/35, R: GPIO 36/39 | `UNVERIFIED` until ticks follow the motors | Input-only pins, **external pull-ups required** |
| **Pan-Tilt Servo** | Signal: GPIO 2 | — | Future perception pan-tilt |

Protocol 1.2 messages: `{"command":"GET_CAPS"}` → `{"type":"CAPS",...}` · `{"command":"SENSOR_ENABLE","id":"us_front","on":true}`. Firmware reflex: an ON front range sensor below 0.15 m refuses forward motion (reverse / turn allowed).

---

## 3. Communication Protocol (NDJSON, protocol 1.1)
- **Links:** Wi-Fi STA TCP server on port **8080** (phone hotspot) and USB-OTG Serial (115200 8N1). Same NDJSON on both.
- **Framing:** one JSON object per line (`\n`).
- **Command name:** read from `"command"` (fallback `"type"`, then `"cmd"`), case-insensitive. The app sends both `"command"` and `"type"`.
- **Numbers:** parsed with `strtof` (plain decimals and exponent notation). The app always writes plain fixed-point (4 decimals) for DRIVE/CONFIG.
- Optional on every frame: `"seq"` (monotonic, echoed back as telemetry `seq`), `"timestamp_ms"` (ignored by firmware).
- **Backward compatible:** every protocol 1.0 command below is still accepted, so older app builds keep working.

### A. Android -> ESP32 Commands
| Command JSON | Action | Since |
| :--- | :--- | :--- |
| `{"command":"EMERGENCY_STOP","type":"EMERGENCY_STOP","value":1.0,"seq":N}` (alias `ESTOP`) | Immediate stop (no ramp) **and latch**: every motion command is rejected until `CLEAR_ESTOP` | 1.0 (latch: 1.1) |
| `{"command":"CLEAR_ESTOP","value":0.0}` (alias `RESUME`) | Clears the latch, brakes motors, state IDLE | 1.0 |
| `{"command":"STOP","value":0.0}` | Immediate controlled stop (PWM 0, brake, STBY HIGH). Does **not** latch | 1.0 |
| `{"command":"DRIVE","type":"DRIVE","v":0.2510,"w":-0.4000,"ttl_ms":500,"seq":N,"timestamp_ms":T}` | **Continuous differential drive.** `v` m/s (clamp ±1.0), `w` rad/s (clamp ±2.0, + = CCW/left). Firmware splits into wheels with its track width. Motors stop if no new DRIVE arrives within `ttl_ms` (clamp 100–1000, default 500). Missing both `v` and `w` or non-finite -> stop + reject | **1.1** |
| `{"command":"CONFIG","type":"CONFIG","track_width":0.2000,"pivot_min_pwm":100}` | Runtime config (RAM only, defaults restored on reboot -> app re-sends after connect). Clamps: `track_width` 0.08–0.60 m, `pivot_min_pwm` 45–255. Prints `[CONFIG] ...` on Serial | **1.1** |
| `{"command":"SET_SPEED","value":0.35}` (alias `SPEED`) | Configures default linear speed (m/s) for legacy MOVE_* | 1.0 |
| `{"command":"MOVE_FORWARD","value":0.35}` | Legacy: both wheels forward (`applyMotion(v, 0)`) | 1.0 |
| `{"command":"MOVE_BACKWARD","value":-0.35}` | Legacy: both wheels reverse | 1.0 |
| `{"command":"TURN_LEFT"}` / `{"command":"TURN_RIGHT"}` | Legacy: pivot at ±0.8 rad/s (pivot PWM floor now applies) | 1.0 |
| `{"command":"STEER","value":0.5}` | Legacy: angular velocity with the last linear velocity | 1.0 |
| `{"command":"ping"}` (alias `HEARTBEAT`) | Keepalive for the global comm watchdog (does **not** extend a DRIVE ttl) | 1.0 |

Legacy motion commands have no ttl; they rely on the global comm watchdog (1500 ms) as before.

### B. Motor mapping (DRIVE and legacy)
```
vL = v - w * track/2,   vR = v + w * track/2        (track = CONFIG track_width, default 0.20 m)
if max(|vL|,|vR|) > 1.0: scale both (keeps curvature)
PWM = roundf(|v_wheel| / 1.0 * 255)                   -> straight manual Slow/Normal/Fast = 64/128/255 (unchanged)
non-zero PWM < 45 -> 45 (deadband)
turn-dominated (|v| < 0.05 and |w| >= 0.01): non-zero PWM < pivot_min_pwm -> pivot_min_pwm (default 100)
```
**Slew limit:** applied |PWM| grows by max 25 every 20 ms (0 -> 255 in ~220 ms). Slowing down is immediate; a direction reversal first goes to 0. STOP / EMERGENCY_STOP / watchdog / ttl expiry / link loss cut to 0 instantly.

**Track width:** the physical value is **not measured yet** (operator to measure). The firmware value (default 0.20 m, overridable by CONFIG) is the single source of truth for the wheel split.

### C. ESP32 -> Android Telemetry (10 Hz)
```json
{"uptime_ms":10450,"estop":false,"estop_latched":false,"seq":812,"pwm_l":64,"pwm_r":64,"imu_pitch":0.5,"imu_roll":-0.2,"imu_ax":0.01,"imu_ay":0.02,"imu_az":1.00}
```
- `estop` = physical E-stop switch bit (no switch on this chassis -> always `false`).
- `estop_latched` (1.1) = software latch from EMERGENCY_STOP. Kept separate on purpose: the app escalates to E-stop on `estop:true`, which would block its own CLEAR_ESTOP recovery.
- `seq` (1.1) = seq of the last accepted command; `pwm_l`/`pwm_r` (1.1) = signed duty actually written (-255..255). These are **commanded outputs, not measured motion** (no encoders).
- Older apps ignore the new keys. Range metrics for disabled sensors are omitted rather than reporting false zeros.

### D. Debug output
`[MOTOR_DIAG]` lines are compiled out unless `#define MOTOR_DEBUG 1` in `config.h` (they interleave with USB-serial NDJSON and slow the loop). Boot / Wi-Fi / `[WATCHDOG]` / `[CONFIG]` status lines are always printed; the app treats non-JSON lines as notices.

---

## 4. Safety Systems & Failsafes

1. **E-STOP vs. STOP Distinction:**
   - **STOP:** Motors brake immediately. STBY stays HIGH. Subsequent motion commands are accepted.
   - **EMERGENCY_STOP:** Motors brake immediately and the firmware **latches**: DRIVE / MOVE_* / TURN_* / STEER are rejected (motors kept stopped) until `CLEAR_ESTOP`. The latch survives Wi-Fi/TCP reconnects; it is cleared only by `CLEAR_ESTOP` or an ESP32 reboot. (The app's navigator sends `CLEAR_ESTOP` only after its own recovery checks pass.)
2. **Watchdogs:**
   - Global comm watchdog: no valid frame (any command or `ping`) within `WATCHDOG_TIMEOUT_MS` (1500 ms) while running -> stop. Kept at 1500 ms for older app builds that refresh only every ~1 s.
   - DRIVE ttl: a DRIVE moves the wheels only for its `ttl_ms` unless refreshed by a new DRIVE (the app refreshes every ~150–200 ms).
3. **Wheels-Off-Ground Safety Rule:**
   - Initial bench testing must always be performed with the chassis elevated and drive wheels off the ground to verify directional rotation, braking, and emergency stop before floor operation.

---

## 5. Compilation & Flashing Instructions

### Using Arduino CLI:
```bash
# Compile firmware
arduino-cli compile --fqbn esp32:esp32:esp32 esp32_controller/firmware/rover_esp32_firmware.ino

# Flash to connected ESP32 (replace COM3 with actual port)
arduino-cli upload -p COM3 --fqbn esp32:esp32:esp32 esp32_controller/firmware/rover_esp32_firmware.ino
```

### Using Arduino IDE:
1. Open `esp32_controller/firmware/rover_esp32_firmware.ino`
2. Select Board: **ESP32 Dev Module**
3. Select Port: Your ESP32 COM port
4. Click **Verify / Compile** and **Upload**

