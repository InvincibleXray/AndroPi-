# ROBO BRAIN — PHASE 3D.1 MANUAL MODE LOW-SPEED ROOT-CAUSE FIX & AUDIT REPORT

**Date:** 2026-10-18  
**Project:** Robo Brain (SIH26007 / Maruti Suzuki Innovation Challenge)  
**Host Controller:** Motorola Edge 70 Fusion (Android 16, Package: `com.minesafety.roboeye.debug`)  
**Firmware Target:** ESP32 Dev Module (WROOM-32) (`esp32_controller/firmware/rover_esp32_firmware.ino`)  
**Motor Driver:** TB6612FNG Dual H-Bridge  
**Status:** **SOFTWARE FIX COMPLETE & VERIFIED — TESTS: 364/364 PASS (0 FAILURES) — BUILDS: SUCCESSFUL**

---

## 1. Root Cause Analysis

### End-to-End Speed Pipeline & Architectural Boundary
In the Robo Eye robotics architecture, motion commands utilize standard SI units:
- Linear velocity: `v` in meters per second ($m/s$), bounded by `[-1.0 .. +1.0]`.
- Angular velocity: $\omega$ in radians per second ($rad/s$), bounded by `[-2.0 .. +2.0]`.

On the ESP32 microcontroller, `applyMotion()` executes differential drive kinematics and converts velocity magnitude to an 8-bit PWM duty cycle ($0 \dots 255$):
$$\text{PWM} = \frac{|v_{\text{wheel}}|}{\text{MAX\_LINEAR\_VELOCITY}} \times \text{PWM\_MAX}$$
where:
- $\text{MAX\_LINEAR\_VELOCITY} = 1.0\text{ m/s}$ ([`config.h:61`](file:///c:/Users/A/Desktop/project%20robo%20Brain/esp32_controller/firmware/config.h#L61))
- $\text{PWM\_MAX} = 255$ ([`config.h:60`](file:///c:/Users/A/Desktop/project%20robo%20Brain/esp32_controller/firmware/config.h#L60))
- $\text{PWM\_MIN\_THRESHOLD} = 45$ ([`config.h:59`](file:///c:/Users/A/Desktop/project%20robo%20Brain/esp32_controller/firmware/config.h#L59))

### Identified Defects

1. **Android Hardcoded Speeds Mismatching Hardware PWM Capacities:**
   - **File/Location:** [`RoverOperatorCards.kt:789-798`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/ui/components/RoverOperatorCards.kt#L789-L798)
   - **Flawed Implementation:**
     ```kotlin
     val linearSpeed = when (speedTier) {
         0 -> 0.15f  // Slow
         2 -> 0.35f  // Fast
         else -> 0.25f // Normal
     }
     ```
   - **Resulting PWM:**
     - **Fast ($0.35\text{ m/s}$):** Produced $\frac{0.35}{1.0} \times 255 = 89$ PWM duty. The motor received only **$34.9\%$ duty cycle**, leaving $65\%$ of motor torque and speed unutilized.
     - **Normal ($0.25\text{ m/s}$):** Produced $\frac{0.25}{1.0} \times 255 = 63$ PWM duty (**$24.7\%$ duty cycle**).
     - **Slow ($0.15\text{ m/s}$):** Produced $\frac{0.15}{1.0} \times 255 = 38$ PWM duty. Because $38 < 45$ (`PWM_MIN_THRESHOLD`), it was clamped to $45$ (**$17.6\%$ duty cycle**), which sits right at the static friction deadband where motor shafts barely turn or stall.

2. **Secondary Scaling Factor on Reverse Button:**
   - **File/Location:** [`RoverOperatorCards.kt:914`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/ui/components/RoverOperatorCards.kt#L914)
   - **Flawed Implementation:** `onClick = { onSendCommand(-linearSpeed * 0.8f, 0.0f) }`
   - **Impact:** Applied an uncoordinated secondary attenuation ($0.8\times$), further reducing reverse PWM to $71$ ($27.8\%$) at Fast and $30 \to 45$ at Slow.

3. **Integer Truncation in ESP32 PWM Mapping:**
   - **File/Location:** [`rover_esp32_firmware.ino:285-286`](file:///c:/Users/A/Desktop/project%20robo%20Brain/esp32_controller/firmware/rover_esp32_firmware.ino#L285-L286)
   - **Flawed Implementation:**
     ```cpp
     int leftPwm  = (int)((leftMagMps / MAX_LINEAR_VELOCITY) * PWM_MAX);
     int rightPwm = (int)((rightMagMps / MAX_LINEAR_VELOCITY) * PWM_MAX);
     ```
   - **Impact:** C++ `(int)` cast performs truncation toward zero. IEEE-754 single-precision float products (e.g. $63.9999\text{f}$ or $127.9999\text{f}$) truncated down to $63$ and $127$, corrupting exact target alignment.

4. **Stale Default Target Speed in Firmware:**
   - **File/Location:** [`rover_esp32_firmware.ino:45`](file:///c:/Users/A/Desktop/project%20robo%20Brain/esp32_controller/firmware/rover_esp32_firmware.ino#L45)
   - **Flawed Implementation:** `static float currentTargetSpeed = 0.35f;`
   - **Impact:** Boot default was stale $0.35\text{ m/s}$ instead of standard Normal ($50\%$ duty / $128\text{ PWM}$).

---

## 2. Existing vs. Corrected Manual Speed Settings

| Manual Setting | Tier | Existing Speed ($m/s$) | Corrected Speed ($m/s$) | Exact Rational Fraction | Relative Target |
|---|:---:|:---:|:---:|:---:|:---:|
| **SLOW** | 0 | $0.15\text{ m/s}$ | **$\approx 0.2510\text{ m/s}$** | $64 / 255$ | **$25\%$** |
| **NORMAL** | 1 | $0.25\text{ m/s}$ | **$\approx 0.5020\text{ m/s}$** | $128 / 255$ | **$50\%$** |
| **FAST** | 2 | $0.35\text{ m/s}$ | **$1.0000\text{ m/s}$** | $255 / 255$ | **$100\%$** |

---

## 3. Actual PWM Targets: Before vs. After

| Manual Setting | Pre-Compensation PWM (Before) | Final Hardware PWM (Before) | Final Hardware PWM (After Fix) | Target Duty Cycle |
|---|:---:|:---:|:---:|:---:|
| **SLOW (Forward)** | $38 / 255$ | $45 / 255$ (Clamped to Deadband) | **$64 / 255$** | **$25.1\%$** |
| **SLOW (Reverse)** | $30 / 255$ | $45 / 255$ (Clamped to Deadband) | **$64 / 255$** | **$25.1\%$** |
| **NORMAL (Forward)** | $63 / 255$ | $63 / 255$ | **$128 / 255$** | **$50.2\%$** |
| **NORMAL (Reverse)** | $51 / 255$ | $51 / 255$ | **$128 / 255$** | **$50.2\%$** |
| **FAST (Forward)** | $89 / 255$ | $89 / 255$ | **$255 / 255$** | **$100.0\%$** |
| **FAST (Reverse)** | $71 / 255$ | $71 / 255$ | **$255 / 255$** | **$100.0\%$** |

---

## 4. Files Modified & Architectural Rationale

### 1. `ROVER Brain APP/app/src/main/java/com/minesafety/roboeye/core/model/ManualSpeedSetting.kt` (New File)
- **Role:** Explicit architectural boundary mapping manual speed tiers to calibrated linear velocities ($64/255$, $128/255$, $1.0\text{ m/s}$) and target PWMs ($64, 128, 255$).
- **Safety Integrity:** Retains standard velocity units in $m/s$ compatible with `MotionCommand.linearVelocityMps`, `SafetyController`, and `RoverCommandSender` without injecting raw PWM integers into velocity fields.

### 2. `ROVER Brain APP/app/src/main/java/com/minesafety/roboeye/ui/components/RoverOperatorCards.kt`
- **Role:** Integrated `ManualSpeedSetting` into `ManualTeleopCard`.
- **Direction Fix:** Updated Reverse button to dispatch `-linearSpeed`, removing the uncalibrated `* 0.8f` factor to ensure symmetric forward/reverse power.

### 3. `esp32_controller/firmware/rover_esp32_firmware.ino`
- **Line 45:** Updated default `currentTargetSpeed = 0.50f` to align firmware boot state with Android default Normal speed ($128/255\text{ PWM}$).
- **Lines 285–286:** Updated `applyMotion()` to use `roundf()`:
  ```cpp
  int leftPwm  = (int)roundf((leftMagMps / MAX_LINEAR_VELOCITY) * PWM_MAX);
  int rightPwm = (int)roundf((rightMagMps / MAX_LINEAR_VELOCITY) * PWM_MAX);
  ```
  Guarantees exact integer rounding for target PWM outputs ($64, 128, 255$) without truncation loss.

### 4. `ROVER Brain APP/app/src/test/java/com/minesafety/roboeye/nav/ManualSpeedMappingTest.kt` (New File)
- **Role:** 11 dedicated automated regression unit tests verifying:
  - Exact target PWM duty cycles and percentages.
  - Serialization of `SET_SPEED` and `MOVE_FORWARD` / `MOVE_BACKWARD` frames through `RoverCommandSender`.
  - Direction preservation and absence of secondary scaling factors.
  - Safe STOP frame emission.
  - Proximity caution speed clamping and arbiter priority overrides.

---

## 5. Build, Compilation, & Test Results

### A. Android Unit Test Suite
- **Command:** `.\gradlew.bat testDebugUnitTest`
- **Result:** **BUILD SUCCESSFUL** (Executed in 1m 32s)
- **Tests Completed:** **364 tests** (including 11 new tests in `ManualSpeedMappingTest`)
- **Failures:** **0**
- **Regressions:** None detected across Perception, Navigation, Safety, or Transport.

### B. Android Debug Application Build
- **Command:** `.\gradlew.bat :app:assembleDebug`
- **Result:** **BUILD SUCCESSFUL** (Executed in 2m 22s)
- **Artifact:** `app-debug.apk` compiled and validated.

### C. ESP32 Firmware Compilation
- **Command:** `"C:\Program Files\Arduino CLI\arduino-cli.exe" compile --fqbn esp32:esp32:esp32 "esp32_controller/firmware/rover_esp32_firmware.ino"`
- **Result:** **BUILD SUCCESSFUL** (Exit code 0)
- **Memory Footprint:**
  - Program Storage: 947,223 bytes ($72\%$ of maximum 1,310,720 bytes)
  - Dynamic Memory: 49,204 bytes ($15\%$ of maximum 327,680 bytes)

---

## 6. Physical Calibration Requirements

1. **Deadband Fine-Tuning Under Payload Load:**
   - With Slow at $64/255$ ($25.1\%$), the motor driver supplies sufficient voltage to exceed the $45/255$ deadband threshold. If the rover chassis carries extra payload (e.g. heavy battery packs, mining sensors) and struggles to initiate movement on high-friction surfaces (carpet, gravel), `PWM_MIN_THRESHOLD` in `config.h` or Slow target PWM can be adjusted upwards (e.g. to $75/255$).
2. **Track Width Baseline Verification:**
   - Wheel track width is configured as $0.20\text{ m}$ in `config.h`. If turning radius during manual teleop deviates, measure the physical center-to-center wheel distance and calibrate `ROVER_TRACK_WIDTH_M`.

---

## 7. Explicit Verification Status

- **Manual Mode Software Fix:** **VERIFIED** via source code audit, mathematical derivation, Android build, ESP32 compile, and 364 automated unit tests.
- **Manual Mode Physical Motor-Speed Verification:** **PENDING OPERATOR TEST** (standalone hardware verified operational; firmware and APK ready for on-rover testing).
- **Autonomous Mode Physical Test:** **NOT PERFORMED / UNVERIFIED** (autonomous navigation loop and velocity kinematics are preserved intact without regression).
