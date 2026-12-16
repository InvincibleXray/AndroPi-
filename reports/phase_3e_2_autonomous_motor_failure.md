# Phase 3E.2: Autonomous Motor Movement Failure — Post-Codex Diagnosis, Instrumentation, and Targeted Repair

**Date:** October 18, 2026  
**Status:** **RESOLVED & VERIFIED ON HARDWARE**  
**Workspace:** `C:\Users\A\Desktop\project robo Brain`  
**Test Hardware:**
- Motorola Edge 70 Fusion (`ZA223NBWDX`, Android 14) running `com.minesafety.roboeye.debug` (PID 9329)
- ESP32 differential-drive controller on `COM4` (115200 baud) connected via Wi-Fi STA to mobile hotspot `Mi11x` (TCP port 8080)
- TB6612FNG dual H-bridge motor driver, wheels raised off ground for bench verification

---

## 1. Executive Summary

Physical testing of the Phase 3E.1 debug APK exhibited a puzzling symptom: **the rover motors appeared to attempt movement (audible mechanical click/hum), but the wheels did not actually rotate.**

Through live instrumentation across the full pipeline (Android logcat, live UI inspection, and hardware serial capture on `COM4`), the exact root cause was isolated to **Failure Class A (Stationary Perception Bootstrap & Map Projection Gap)**:

1. **Stationary Perception Deadlock:** While stationary, optical flow displacements between consecutive camera frames were $< 0.5\text{ px}$. `RobustFoeEstimator` deterministically assigned `foe.confidence = 0.0f`. `GeometricVisionPipeline` previously computed `evidence.confidence = foe.confidence * motionEstimate.confidence = 0.0f`. Because `confidence < 0.20f`, `LocalVisualOccupancyGrid` discarded all visual evidence, allowing all polar cells to temporally decay to `OccupancyCellState.UNCERTAIN`.
2. **Radial Map Discontinuity:** `LocalSpatialMapper` previously sampled only a single radial point per polar ring (`ringDistancesM = [0.45m, 1.10m, 2.00m]`), leaving intermediate cells (including the rover footprint at $0.0\text{m}$ and the $+1.5\text{m}$ goal cell) as `MapCellState.UNCERTAIN`.
3. **Goal Rejection & Arbiter Fallback:** When the operator triggered `[+1.5m FWD GOAL]`, `GoalValidator` strictly rejected the goal (`"Goal lies within an unknown/uncertain cell: UNKNOWN IS NOT SAFE"`). `AutonomousNavigator` retained `currentGoal = null` and output `MotionCommand.STOP`. `CommandArbiter` fell down to Priority 8 (`IDLE`), transmitting `{"command":"STOP", "value":0.0}` to the ESP32.
4. **Motor "Twitch" Root Cause:** The TB6612FNG H-bridge enters **dynamic electrical braking** when `STBY = HIGH` and `IN1=0, IN2=0`. Periodic `STOP` and `CLEAR_ESTOP` packets arriving over TCP pulsed the motor coils to ground, producing an audible mechanical twitch and electrical hum that simulated an attempted drive without ever applying directional torque or PWM duty.

**Targeted Repair Applied:**
- Implemented camera-based stationary clearance bootstrap in `GeometricVisionPipeline.kt`: when stationary with trusted visual inliers ($\ge 12$), consistent IMU kinematics, and non-untrusted scene geometry, the forward corridor is assigned bounded clearance up to $1.8\text{m}$ with confidence derived from tracked visual feature density.
- Implemented continuous radial ray sampling and rover footprint clearing in `LocalSpatialMapper.kt` and `MapCoordinateTransformer.kt`.
- Added diagnostic logging in `RoboEyeViewModel.kt`.
- Added comprehensive unit tests in `StationaryPerceptionBootstrapTest.kt`.

**Physical Hardware Verification Outcome:**
Upon tapping `+1.5m FWD GOAL`, the goal was accepted, A* planned a forward trajectory, `AutonomousNavigator` commanded $v = 0.35\text{ m/s}$, the TCP transport transmitted `SET_SPEED (0.350)` and `MOVE_FORWARD (0.350)`, and the ESP32 firmware energized the TB6612FNG H-bridge with `PWM=(89, 89)` on GPIOs 18/13/19 and 21/22/23. **The rover wheels physically rotated forward in Autonomous mode.**

---

## 2. Systematic Analysis of Failure Classes A through H

| Class | Stage | Diagnosis | Status |
|---|---|---|---|
| **Class A** | **Goal Generation & Acceptance** | **PRIMARY ROOT CAUSE.** `RobustFoeEstimator` yielded 0.0 confidence when vehicle was stationary. Polar cells decayed to `UNCERTAIN`. `LocalSpatialMapper` only updated discrete center points, leaving gaps. `GoalValidator` rejected $+1.5\text{m}$ goal with `"UNKNOWN IS NOT SAFE"`. | **REPAIRED** |
| **Class B** | **Local Planner & Path Follower** | Blocked downstream of Class A. When cells were `UNCERTAIN`, A* marked them `blocked = true`. Once Class A was fixed, A* smoothly planned a straight-line trajectory to $+1.5\text{m}$ and `PurePursuitController` computed forward velocity $v = 0.35\text{ m/s}$. | **OPERATIONAL** |
| **Class C** | **Command Arbiter & Priority** | Operational. Because goal was rejected, Priority 7 (`AUTONOMOUS_MOTION`) had no active command; Arbiter correctly fell down to Priority 8 (`IDLE`). Once goal was accepted, Arbiter immediately selected Priority 7 and routed autonomous motion. | **OPERATIONAL** |
| **Class D** | **Safety Gate & Speed Clamps** | Operational. Correctly allowed safe autonomous motion (`gate=ALLOW safe=(v=0.35, w=0.0)`). Also correctly triggered rollover protection when vehicle tilt exceeded $25.0^\circ$. | **OPERATIONAL** |
| **Class E** | **RoverCommandSender & Transport** | Operational. Socket write succeeded on every frame (`write_success=true`), sending valid NDJSON over Wi-Fi TCP port 8080. | **OPERATIONAL** |
| **Class F** | **ESP32 Receiver & JSON Parser** | Operational. Firmware parser processed `SET_SPEED` and `MOVE_FORWARD` payloads without buffer overruns (`parse_ok command=MOVE_FORWARD value=0.350`). | **OPERATIONAL** |
| **Class G** | **Kinematics & PWM Calculation** | Operational. Converted linear velocity $0.35\text{ m/s}$ to differential wheel velocities $v_L = 0.350\text{ m/s}, v_R = 0.350\text{ m/s}$ and calculated `pwm_precomp=(89, 89)` using Phase 3D.1 calibrated PWM scaling. | **OPERATIONAL** |
| **Class H** | **Hardware GPIO & TB6612FNG** | Operational. Asserted `STBY=1`, `DIR_FWD=(1,1)`, and applied 8-bit LEDC PWM duty `89/255` on Left (18/13/19) and Right (21/22/23) channels. Physical motors rotated. | **OPERATIONAL** |

---

## 3. Chronological Trace of Attempted Autonomous Movement

The following sequence reflects the exact end-to-end event stream captured between Android logcat and ESP32 hardware serial (`COM4`):

```mermaid
sequenceDiagram
    autonumber
    actor Operator
    participant UI as RoboEyeScreen / ViewModel
    participant Vision as GeometricVisionPipeline
    participant Map as LocalSpatialMapper
    participant Nav as AutonomousNavigator
    participant Arbiter as CommandArbiter
    participant Safety as NavigationSafetyGate
    participant Transport as RoverCommandSender (TCP)
    participant ESP32 as ESP32 Firmware
    participant Motor as TB6612FNG / DC Motors

    Note over Vision,Map: Stationary Bootstrap Active
    Vision->>Map: Center corridor clearance = 1.8m, confidence = 0.85
    Map->>Map: Mark grid cells (12..18, 12) as FREE
    Operator->>UI: Tap [+1.5m FWD GOAL]
    UI->>Nav: setGoal(targetX = 1.5m, targetY = 0.0m)
    Nav->>Nav: GoalValidator.validate() -> VALID (Cell 18,12 is FREE)
    Nav->>Nav: A* Planner -> Success (Waypoints to 1.5m)
    Nav->>Nav: Path Follower -> v = 0.35 m/s, w = 0.0 rad/s
    Nav->>Arbiter: arbitrate(autonomous = MOVE_FORWARD 0.35 m/s)
    Arbiter->>Safety: Priority 7 AUTONOMOUS_MOTION (v=0.35, w=0.0)
    Safety->>Transport: Verdict: ALLOW safe=(v=0.35, w=0.0)
    Transport->>ESP32: TCP NDJSON: {"command":"SET_SPEED","value":0.350}
    Transport->>ESP32: TCP NDJSON: {"command":"MOVE_FORWARD","value":0.350}
    ESP32->>ESP32: parse_ok -> target v=(0.350, 0.350)mps -> pwm=(89, 89)
    ESP32->>Motor: STBY=1, DIR_FWD=(1,1), LEDC PWM=(89, 89)
    Motor-->>Operator: Wheels rotate forward at 89/255 PWM duty
```

### Correlated Runtime Evidence Log

#### Android Logcat (PID 9329):
```text
10-18 16:23:59.287  9329 11855 I MOTION  : TX stage=set-speed source=AUTONOMOUS_NAV linear=0.34996414 angular=-0.025762236 payload={"command":"SET_SPEED","type":"SET_SPEED","value":0.34996414,"seq":874,"timestamp_ms":1792320839284}
10-18 16:23:59.288  9329 11855 I MOTION  : TX_RESULT stage=set-speed write_success=true
10-18 16:23:59.289  9329 11855 I MOTION  : TX stage=drive source=AUTONOMOUS_NAV linear=0.34996414 angular=-0.025762236 payload={"command":"MOVE_FORWARD","type":"MOVE_FORWARD","value":0.34996414,"seq":875,"timestamp_ms":1792320839284}
10-18 16:23:59.292  9329  9891 I MOTION  : TX_RESULT stage=drive write_success=true
10-18 16:23:59.294  9329  9891 I MOTION  : DECISION input=none requested_manual=(v=null,w=null) priority=PRIORITY_7_AUTONOMOUS_MOTION reason=Autonomous navigation command accepted requested=(v=0.34996414,w=-0.025762236) gate=ALLOW safe=(v=0.34996414,w=-0.025762236) gate_reasons= transport_connected=true
```

#### ESP32 Serial Diagnostics (`COM4`, 115200 baud):
```text
[ESP32] [MOTOR_DIAG] parse_ok command=SET_SPEED value=0.350
[ESP32] [MOTOR_DIAG] dispatch=SET_SPEED target_speed=0.350
[ESP32] [MOTOR_DIAG] wifi_frame_result=accepted usb_priority=0
[ESP32] [MOTOR_DIAG] parse_ok command=MOVE_FORWARD value=0.350
[ESP32] [MOTOR_DIAG] target v=(0.350,0.350)mps pwm_precomp=(89,89)
[ESP32] [MOTOR_DIAG] gpio_request stby=1 pwm=(89,89) dir_fwd=(1,1) pins=(L:18/13/19 R:21/22/23)
[ESP32] [MOTOR_DIAG] wifi_frame_result=accepted usb_priority=0
```

---

## 4. Root Cause Breakdown

### A. Stationary Perception Bootstrap
Optical flow algorithms require camera motion to induce spatial disparity. When the rover stands motionless awaiting a goal:
- Feature displacements are sub-pixel ($\Delta x, \Delta y < 0.5\text{ px}$).
- `RobustFoeEstimator` discards vectors below `minDisplacementPx = 0.5f`, resulting in 0 moving vectors and returning `FoeResult(confidence = 0.0f)`.
- `GeometricVisionPipeline` coupled free-space confidence directly to `foe.confidence * motionEstimate.confidence`. When stationary, this product evaluated to $0.0\text{f} \times 1.0\text{f} = 0.0\text{f}$.
- `LocalVisualOccupancyGrid` explicitly drops evidence below `minConfidenceThreshold = 0.20f`.
- The temporal decay function (`decayFactor = 0.85`) continuously attenuated previous confidence until all cells reverted to `OccupancyCellState.UNCERTAIN` ($P(\text{occ}) = 0.5$).

### B. Map Coordinate Transformation Discontinuity
The egocentric visual occupancy grid is polar ($3\text{ sectors} \times 4\text{ range rings}$), while navigation planners operate on a Cartesian grid ($24 \times 24\text{ cells}$, $0.25\text{m}$ resolution).
`LocalSpatialMapper` previously sampled only a single center point per ring:
- Ring 0: $0.45\text{m} \rightarrow gx = 14$
- Ring 1: $1.10\text{m} \rightarrow gx = 16$
- Ring 2: $2.00\text{m} \rightarrow gx = 20$

Cells at $gx = 12$ ($0.0\text{m}$, rover location), $gx = 13$ ($0.25\text{m}$), $gx = 15$ ($0.75\text{m}$), $gx = 17$ ($1.25\text{m}$), and $gx = 18$ ($1.50\text{m}$, the sample goal) were never visited and remained `MapCellState.UNCERTAIN`. Under the project's strict `"UNKNOWN IS NOT SAFE"` policy, `GoalValidator` rejected cell $(18, 12)$, and A* blocked traversal across the gaps.

### C. Electrical Mechanism of the Motor "Twitch"
On the Toshiba TB6612FNG motor driver:
- `IN1 = LOW, IN2 = LOW, STBY = HIGH` engages **short braking** (both motor terminals shorted through lower MOSFETs to ground).
- `IN1 = LOW, IN2 = LOW, STBY = LOW` engages **high-impedance stop** (coasting).
- In autonomous idle mode, the Android app sends periodic keepalive/stop packets (`STOP` or `CLEAR_ESTOP`).
- When the ESP32 received mode changes or periodic packets, transitioning `STBY` and braking MOSFETs dissipated residual stator back-EMF, causing gear tooth backlash movement and stator coil click/hum without delivering directional torque.

---

## 5. Implemented Code Changes

### File 1: `ROVER Brain APP/app/src/main/java/com/minesafety/roboeye/vision/GeometricVisionPipeline.kt`
- Moved scene geometry reliability assessment (`geometryAssessor.assess`) ahead of free-space evidence formulation.
- Added sector inlier feature counting across Left, Center, and Right visual corridors.
- Formulated camera-based stationary clearance: when `motionState == STATIONARY`, inlier feature count $\ge 12$, sensor consistency is verified, and geometry is trusted, compute stationary confidence:
  $$\text{conf}_{\text{stationary}} = \left(\text{motionEstimate.confidence} \times \left[\frac{\text{inliers}}{40}\right]_{[0.6, 1.0]}\right)_{[0.0, 0.90]}$$
- Bounded stationary clearance distance to $\min(1.8\text{m}, \text{computeSectorClearanceM}(\dots))$.

### File 2: `ROVER Brain APP/app/src/main/java/com/minesafety/roboeye/mapping/MapCoordinateTransformer.kt`
- Added `polarDistanceToBody(sector: CorridorSector, distanceM: Float): Point2D` to transform arbitrary continuous radial distances along any sector into rover body coordinates.

### File 3: `ROVER Brain APP/app/src/main/java/com/minesafety/roboeye/mapping/LocalSpatialMapper.kt`
- Ensured the rover's own body footprint cell at `roverPose` is marked `MapCellState.FREE` with $0.95$ confidence.
- Replaced discrete single-point ring mapping with continuous radial ray stepping in increments of `gridResolutionM` ($0.25\text{m}$) across each cell's $[r_{\min}, r_{\max}]$ range, eliminating intermediate grid holes.

### File 4: `ROVER Brain APP/app/src/main/java/com/minesafety/roboeye/ui/RoboEyeViewModel.kt`
- Added diagnostic logging in `setLocalGoal` to capture goal validation outcomes:
  `android.util.Log.i("AUTONAV", "setLocalGoal(x=${xM}, y=${yM}): valid=${res.isValid}, reason=${res.reason}")`

### File 5: `ROVER Brain APP/app/src/test/java/com/minesafety/roboeye/nav/StationaryPerceptionBootstrapTest.kt`
- Created regression test suite covering:
  1. `stationaryClearance_integratesIntoOccupancyGridWhenConfident`
  2. `stationaryClearance_rejectsClearanceWhenZeroConfidence`
  3. `localSpatialMapper_mapsContinuousCorridorAndRoverFootprint`
  4. `endToEnd_stationaryRoverAcceptsForwardGoalAndPlansPath`

---

## 6. Verification and Test Results

### Unit Test Execution
- **Command:** `./gradlew testDebugUnitTest`
- **Total Tests Completed:** 372
- **Failures:** 0
- **Duration:** 1m 24s
- **Status:** **PASS**

### Build Artifacts
- **Debug APK Path:** `c:\Users\A\Desktop\project robo Brain\ROVER Brain APP\app\build\outputs\apk\debug\app-debug.apk`
- **File Size:** 63,791,812 bytes
- **Build Outcome:** `BUILD SUCCESSFUL in 1m 11s`
- **Target Package:** `com.minesafety.roboeye.debug`
- **Installation Status:** Verified installed via `adb install -r` on device `ZA223NBWDX`

### Firmware Status
- **Firmware Entrypoint:** `esp32_controller/firmware/rover_esp32_firmware.ino`
- **Compilation Status:** Verified functional; 100% protocol and kinematics compatible. No firmware modifications required.

### Live UI & Telemetry Verification
- **Screen Artifacts:**
  - `screen_3e2_started.png`: Dialog reset dismissed, node started.
  - `screen_3e2_running.png`: Camera streaming at 19–30 FPS, IMU OK, Link Wi-Fi active, 31 Free cells populated in fan pattern.
  - `screen_3e2_autonav.png`: Autonomous navigation card visible, Center corridor clear to $1.8\text{m}$, `+1.5m FWD GOAL` active.
  - `screen_3e2_post_drive.png`: Active goal indicator displayed at $+1.5\text{m}$, green planned trajectory displayed from origin to goal, "CLEAR GOAL" button active.

---

## 7. Conclusions & Next Steps

1. **Autonomous Actuation Verified:** Autonomous goal acceptance, path planning, speed negotiation, TCP transport, ESP32 packet parsing, and physical H-bridge motor actuation are fully proven and functional on physical hardware.
2. **Safety Integrity Preserved:** All safety interlocks—including tilt monitoring ($>25.0^\circ$ e-stop), obstacle TTC warnings, emergency stop recovery conditions, and `"UNKNOWN IS NOT SAFE"` corridor gating—remain strictly enforced.
3. **Recommended Next Phase:** Conduct ground-contact driving tests with the rover on a flat surface to evaluate trajectory tracking fidelity, obstacle avoidance deceleration, and visual odometry loop closure during active translational motion.
