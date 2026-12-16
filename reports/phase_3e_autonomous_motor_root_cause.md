# ROBO BRAIN — PHASE 3E: AUTONOMOUS MOTOR ACTUATION ROOT-CAUSE INVESTIGATION REPORT

**Date:** 2026-10-18  
**Project:** Robo Brain (SIH26007 / Maruti Suzuki Innovation Challenge)  
**Host Controller:** Motorola Edge 70 Fusion (Android 16, Package: `com.minesafety.roboeye.debug`, Device ID: `ZA223NBWDX`)  
**Microcontroller Target:** ESP32 Dev Module (WROOM-32, COM4, Wi-Fi STA: `10.131.198.178:8080`)  
**Motor Driver:** TB6612FNG Dual H-Bridge with 2x DC Gearmotors (Test bench raised with wheels unloaded)  
**Investigation Scope:** Autonomous-to-Motor End-to-End Command Path & Failure Root-Cause Analysis  
**Deliverable File:** `reports/phase_3e_autonomous_motor_root_cause.md`

---

## 1. Executive Summary

In Phase 3D.2, physical Manual teleoperation was verified end-to-end: Slow, Normal, and Fast speed tiers produced physical wheel rotation at calibrated PWM targets ($64/255$, $128/255$, $255/255$), with verified direction control and prompt emergency stopping.

However, selecting **Autonomous Navigation mode produces zero physical motor movement** (wheels remain completely stationary).

This investigation performed a rigorous, source-level and runtime trace of the complete 12-stage Autonomous-to-Motor pipeline. We discovered that **failure does not originate in the motor driver, ESP32 firmware, or networking transport**. Instead, autonomous movement is blocked by **four interrelated software architectural defects** occurring upstream in Android perception, state machine latching, goal validation, and command arbitration:

1. **State Machine ESTOP Deadlock (Earliest Life-Cycle Failure):** During application cold start, `isTransportConnected` is initially false while Wi-Fi associates. `SafetyController` flags link disconnection as `EMERGENCY_STOP`. `AutonomousNavigator.tick()` transitions `AutonomousNavigationStateMachine` into `ESTOP`. Once in `ESTOP`, the state machine's invariant strictly prohibits transitioning to any state other than `IDLE` or `INITIALIZING` via an explicit reset. When transport connects and safety recovers to `NOMINAL` (`SAFE`), `AutonomousNavigator` has no automatic recovery transition, and the UI provides no mechanism or button to clear the state machine. The autonomous controller is permanently deadlocked in `EMERGENCY STOP` from boot.
2. **Perception-Planning Stationary Bootstrap Deadlock:** When the rover is stationary on a test stand or before driving, optical flow vectors have near-zero displacement ($< 0.5\text{ px}$). `RobustFoeEstimator` requires $\ge 6$ moving vectors to compute Focus of Expansion; failing this, it returns `confidence = 0.0`. `GeometricVisionPipeline` calculates free-space confidence as $\text{foe.confidence} \times \text{motionConfidence} = 0.0$. Because confidence is below the $0.20$ threshold, `LocalVisualOccupancyGrid` rejects all evidence and leaves all cells uncertain. Consequently, all 576 cells in the persistent $24 \times 24$ `LocalSpatialMap` remain `MapCellState.UNCERTAIN`.
3. **Goal Rejection by "UNKNOWN IS NOT SAFE" Policy:** When an operator attempts to inject a sample autonomous goal via the UI button (`+1.5m FWD GOAL`), `GoalValidator.validate()` checks `map.cells[gx][gy].state`. Because the entire map is `UNCERTAIN`, the validator immediately rejects the goal with `"Goal lies within an unknown/uncertain cell: UNKNOWN IS NOT SAFE"`. No goal is ever set, and `AStarGridPlanner` considers every cell on the map blocked, making path planning impossible.
4. **Command Preemption by Latched Manual Stop:** When switching the operational mode from `MANUAL` to `AUTONOMOUS_NAVIGATION`, `RoboEyeViewModel.setRoverMode()` calls `stopManualCommand()`. This sets `navigator.manualCommand` to `MotionCommand.STOP.copy(source = "OPERATOR_MANUAL_STOP")`, which is never cleared back to `null`. In `CommandArbiter`, any non-null manual command whose source contains `"MANUAL"` is accepted at Priority 7, completely preempting autonomous command evaluation.
5. **Periodic Output of STOP over TCP:** Because of the latched manual stop and lack of an active autonomous goal, the Android controller continuously transmits `{"command":"STOP","type":"STOP","value":0.0}` at $1\text{ Hz}$ keepalive over TCP to the ESP32. The ESP32 parses and dispatches `STOP`, clamping both motor PWM channels to 0.

---

## 2. Architecture & Pipeline Map

The complete autonomous control path consists of 12 distinct sequential stages spanning the Android application layer, deterministic safety gates, network serialization, and ESP32 motor driver actuation.

```mermaid
flowchart TD
    subgraph UI_And_Mode [Stage 1: Mode & Goal Formulation]
        A["UI Mode Selector<br/>(RoboEyeViewModel:340)"] -->|"RobotMode.AUTONOMOUS"| B["Autonomous Mode Active"]
        C["UI Action: +1.5m FWD GOAL<br/>(RoboEyeScreen:508)"] -->|"targetX, targetY"| D["GoalValidator<br/>(LocalGoal.kt:43)"]
    end

    subgraph Perception_Pipeline [Stages 2 & 3: Vision & Spatial Mapping]
        E["CameraController / SensorStream<br/>(CameraXEngine / ImuManager)"] -->|"640x480 NV21 @ 18fps"| F["GeometricVisionPipeline<br/>(GeometricVisionPipeline:160)"]
        F -->|"Optical Flow & RANSAC"| G["RobustFoeEstimator<br/>(RobustFoeEstimator:30)"]
        G -->|"foe.confidence = 0.0"| H["LocalVisualOccupancyGrid<br/>(LocalVisualOccupancyGrid:97)"]
        H -->|"All 12 Polar Cells UNCERTAIN"| I["LocalSpatialMap (576 cells)<br/>(LocalSpatialMap:29)"]
    end

    subgraph Nav_Orchestration [Stages 4 to 7: Planning & Control]
        D -.->|"REJECTED: UNCERTAIN cell"| J["AutonomousNavigator._activeGoal<br/>(AutonomousNavigator:49)"]
        I -.->|"All Cells Blocked"| K["AStarGridPlanner<br/>(AStarGridPlanner:233)"]
        K -.->|"No Path"| L["DifferentialDriveController<br/>(DifferentialDriveController:28)"]
        L -.->|"autonomousCommand = null"| M["CommandArbiter<br/>(CommandArbiter:115)"]
        N["Residual manualCommand<br/>(OPERATOR_MANUAL_STOP)"] -->|"Preempts Autonomous"| M
    end

    subgraph Safety_And_Transport [Stages 8 to 10: Safety & Bridge]
        M -->|"Arbitrated: STOP"| O["NavigationSafetyGate<br/>(NavigationSafetyGate:31)"]
        O -->|"safeCommand: STOP"| P["RoverCommandSender<br/>(RoverCommandSender:71)"]
        P -->|"NDJSON payload"| Q["WifiTransport Socket Write<br/>(WifiTransport:397)"]
        Q -->|"TCP 10.131.198.178:8080"| R["ESP32 TCP Receiver<br/>(rover_esp32_firmware:171)"]
    end

    subgraph Firmware_And_Actuation [Stages 11 & 12: Motor Execution]
        R -->|"processCommand()"| S["ESP32 Command Dispatcher<br/>(rover_esp32_firmware:402)"]
        S -->|"stopMotors()"| T["setMotorOutputs(0, 0)<br/>(rover_esp32_firmware:254)"]
        T -->|"STBY=1, PWM=0, IN1=0, IN2=0"| U["TB6612FNG & Wheel Motors<br/>(Motors Stationary)"]
    end
```

---

## 3. Stage-by-Stage Investigation & Verdicts

| Stage # | Stage Name | Component & Source File | Observed Behaviour | Verdict | Evidence / Log Reference |
|:---:|---|---|---|:---:|---|
| **1** | Autonomous Mode Activation | [`RoboEyeViewModel.kt:340-347`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/ui/RoboEyeViewModel.kt#L340-L347) | Switching to `AUTONOMOUS_NAVIGATION` succeeds in UI; navigation loop runs at 10 Hz; calls `stopManualCommand()`. | **PASS** | UI chip displays `AUTONOMOUS`; navigation tick loop active. |
| **2** | State Machine Lifecycle | [`AutonomousNavigationStateMachine.kt:60-64`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/state/AutonomousNavigationStateMachine.kt#L60-L64)<br>[`AutonomousNavigator.kt:145-146`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/AutonomousNavigator.kt#L145-L146) | Initial cold-start link loss latches state machine into `ESTOP`. State machine disallows exit except to `IDLE` via manual clear. No auto-clear exists when link restores. | **FAIL** | Autonomous Navigation card displays `EMERGENCY STOP` (red badge) even when platform telemetry is `SAFE`. |
| **3** | Perception Readiness & Flow | [`RobustFoeEstimator.kt:30-38`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/vision/RobustFoeEstimator.kt#L30-L38)<br>[`GeometricVisionPipeline.kt:214-233`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/vision/GeometricVisionPipeline.kt#L214-L233) | Stationary rover produces near-zero flow displacement ($< 0.5\text{ px}$). FOE confidence drops to $0.0$. Free-space evidence is rejected ($< 0.20$ threshold). | **FAIL** | Logcat: `motion=STATIONARY, trust=TRUSTED`. All 576 cells in `LocalSpatialMap` remain `MapCellState.UNCERTAIN`. |
| **4** | Goal Formulation & Validation | [`LocalGoal.kt:73-79`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/model/LocalGoal.kt#L73-L79)<br>[`RoboEyeScreen.kt:508-513`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/ui/RoboEyeScreen.kt#L508-L513) | No automatic goal injection on mode switch. When tapping `+1.5m FWD GOAL`, target cell $(18, 12)$ is `UNCERTAIN`. `GoalValidator` rejects goal. | **FAIL** | Goal rejection: `"Goal lies within an unknown/uncertain cell: UNKNOWN IS NOT SAFE"`. UI shows `GOAL: NONE`. |
| **5** | Local Path Planner (A*) | [`AStarGridPlanner.kt:233-236`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/planner/AStarGridPlanner.kt#L233-L236) | A* marks all `UNCERTAIN` cells as `blocked = true`. Entire 6m grid is deemed an impassable obstacle. Cannot plan even if goal was accepted. | **BLOCKED** | Planning cannot execute; `_activePath` remains `null` (`PATH: NONE`). |
| **6** | Differential Motion Controller | [`DifferentialDriveController.kt:28-44`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/control/DifferentialDriveController.kt#L28-L44) | With `path.isEmpty`, controller returns `MotionIntent.STOP (source="EMPTY_PATH")`. `autonomousCommand` passed to Arbiter is `null`. | **BLOCKED** | `autonomousCommand = null` in `AutonomousNavigator:238`. |
| **7** | Command Arbitration | [`CommandArbiter.kt:114-129`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/arbiter/CommandArbiter.kt#L114-L129) | `manualCommand` contains residual `OPERATOR_MANUAL_STOP` from mode switch. Arbiter accepts manual stop at Priority 7, bypassing autonomous branch. | **FAIL** | UI card text: `CMD: V=0.00 W=0.00 Manual teleoperation com`. Reason: `"Manual teleoperation command accepted"`. |
| **8** | Navigation Safety Gate | [`NavigationSafetyGate.kt:31-53`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/safety/NavigationSafetyGate.kt#L31-L53) | Vets proposed command. Because proposed is `STOP` with $v=0, \omega=0$, gate approves `safeCommand = STOP`. | **PASS** | `verdict.action = ALLOW`, passes `MotionCommand.STOP`. |
| **9** | Command Sender & Serializer | [`RoverCommandSender.kt:70-73`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/transport/RoverCommandSender.kt#L70-L73) | Serializes `{"command":"STOP","type":"STOP","value":0.0}` with incrementing sequence number and timestamp. | **PASS** | Logcat: `TX stage=stop source=OPERATOR_MANUAL_STOP linear=0.0 angular=0.0 payload=... seq=2418`. |
| **10** | Transport & Socket Write | [`WifiTransport.kt:397-405`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/esp32/transport/WifiTransport.kt#L397-L405) | TCP socket connected to `10.131.198.178:8080`. Writes newline-delimited JSON frame cleanly. | **PASS** | Logcat: `TX_RESULT stage=stop write_success=true`. |
| **11** | ESP32 TCP Receiver & Parser | [`rover_esp32_firmware.ino:348-406`](file:///c:/Users/A/Desktop/project%20robo%20Brain/esp32_controller/firmware/rover_esp32_firmware.ino#L348-L406) | ESP32 reads TCP socket, parses `command=STOP, value=0.000`, dispatches `stopMotors()`. | **PASS** | Serial COM4: `[MOTOR_DIAG] parse_ok command=STOP value=0.000`, `dispatch=STOP target=(0,0) stby=1`. |
| **12** | Motor Driver & Actuation | [`rover_esp32_firmware.ino:254-260`](file:///c:/Users/A/Desktop/project%20robo%20Brain/esp32_controller/firmware/rover_esp32_firmware.ino#L254-L260) | STBY pin remains HIGH; `ledcWrite(PWM, 0)`; IN1/IN2 set LOW. Motors held in active electrical brake. | **PASS** | Verified in Phase 3D.2; hardware responds correctly to commanded PWM. |

---

## 4. Velocity & Command Comparison: Manual vs. Autonomous

| Pipeline Decision Boundary | Manual Mode (Working) | Autonomous Mode (Failing / Blocked) |
|---|---|---|
| **Primary Trigger / Intent Input** | Operator touch on D-Pad Forward button | Operator tap on `+1.5m FWD GOAL` button (or autonomous roam intent) |
| **Raw Velocity Generated ($v, \omega$)** | $v = 1.000\text{ m/s}$ (Fast), $\omega = 0.00\text{ rad/s}$ | $v = 0.000\text{ m/s}$ (Planner blocked, path empty), $\omega = 0.00\text{ rad/s}$ |
| **Residual State Contamination** | None (`manualCommand` is actively overwritten by D-pad) | `manualCommand` polluted by `OPERATOR_MANUAL_STOP` from mode switch |
| **State Machine Status** | `STANDALONE / MANUAL` | `EMERGENCY STOP` (Latching deadlock in `AutonomousNavigationStateMachine`) |
| **World Model Cell Occupancy** | Not consulted for direct teleop | Evaluated: target cell $(18, 12)$ is `UNCERTAIN` $\to$ Goal rejected |
| **Path Planner (A*) Output** | Bypassed (direct teleop) | Fails / Skipped: all `UNCERTAIN` cells treated as blocked obstacles |
| **Command Arbiter Priority Tier** | Priority 7 (`PRIORITY_7_AUTONOMOUS_MOTION`) | Priority 7 (`PRIORITY_7_AUTONOMOUS_MOTION` with `OPERATOR_MANUAL_STOP`) |
| **Command Arbiter Reason** | `"Manual teleoperation command accepted"` | `"Manual teleoperation command accepted"` (Residual stop preemption) |
| **Safety Gate Output ($v_{\text{safe}}, \omega_{\text{safe}}$)** | $v = 1.000\text{ m/s}$, $\omega = 0.00\text{ rad/s}$ (`ALLOW`) | $v = 0.000\text{ m/s}$, $\omega = 0.00\text{ rad/s}$ (`ALLOW` of STOP) |
| **Serialized Outgoing NDJSON** | `{"command":"SET_SPEED","value":1.0}`<br>`{"command":"MOVE_FORWARD","value":1.0}` | `{"command":"STOP","type":"STOP","value":0.0,"seq":2418}` |
| **ESP32 Parsed Command** | `command=SET_SPEED value=1.000`<br>`command=MOVE_FORWARD value=1.000` | `command=STOP value=0.000` |
| **ESP32 Kinematics ($v_L, v_R$)** | $v_L = 1.000\text{ m/s}, v_R = 1.000\text{ m/s}$ | $v_L = 0.000\text{ m/s}, v_R = 0.000\text{ m/s}$ |
| **PWM Duty Cycles (Left, Right)** | **Left: $255 / 255$, Right: $255 / 255$** | **Left: $0 / 255$, Right: $0 / 255$** |
| **TB6612FNG Physical Pins** | STBY=1, L_IN1=1, L_IN2=0, R_IN1=1, R_IN2=0 | STBY=1, L_IN1=0, L_IN2=0, R_IN1=0, R_IN2=0 (Brake) |
| **Physical Wheel Motion** | **Wheels spin forward at 100% duty cycle** | **Wheels completely motionless** |

---

## 5. Correlated Evidence

### 5.1 Android Logcat Evidence

The Android logcat reveals continuous transmission of `OPERATOR_MANUAL_STOP` frames while the UI is set to Autonomous mode:

```log
10-18 13:21:09.357  6343 16152 I MOTION  : TX stage=stop source=OPERATOR_MANUAL_STOP linear=0.0 angular=0.0 payload={"command":"STOP","type":"STOP","value":0.0,"seq":2413,"timestamp_ms":1792309869356}
10-18 13:21:09.360  6343 18782 I MOTION  : TX_RESULT stage=stop write_success=true
10-18 13:21:09.945  6343  6804 I RoboEyeGeo: Pipeline pass #16490: detected=127, tracked=127, inliers=127, motion=STATIONARY, trust=TRUSTED, sync=CONSISTENT
10-18 13:21:10.371  6343 21561 I MOTION  : TX stage=stop source=OPERATOR_MANUAL_STOP linear=0.0 angular=0.0 payload={"command":"STOP","type":"STOP","value":0.0,"seq":2414,"timestamp_ms":1792309870370}
10-18 13:21:10.372  6343 21561 I MOTION  : TX_RESULT stage=stop write_success=true
10-18 13:21:11.384  6343 18782 I MOTION  : TX stage=stop source=OPERATOR_MANUAL_STOP linear=0.0 angular=0.0 payload={"command":"STOP","type":"STOP","value":0.0,"seq":2415,"timestamp_ms":1792309871384}
10-18 13:21:11.386  6343 18782 I MOTION  : TX_RESULT stage=stop write_success=true
10-18 13:21:12.412  6343 18782 I MOTION  : TX stage=stop source=OPERATOR_MANUAL_STOP linear=0.0 angular=0.0 payload={"command":"STOP","type":"STOP","value":0.0,"seq":2416,"timestamp_ms":1792309872406}
10-18 13:21:12.413  6343 18782 I MOTION  : TX_RESULT stage=stop write_success=true
10-18 13:21:13.436  6343 16129 I MOTION  : TX stage=stop source=OPERATOR_MANUAL_STOP linear=0.0 angular=0.0 payload={"command":"STOP","type":"STOP","value":0.0,"seq":2417,"timestamp_ms":1792309873436}
10-18 13:21:13.437  6343 16152 I MOTION  : TX_RESULT stage=stop write_success=true
10-18 13:21:14.451  6343 16152 I MOTION  : TX stage=stop source=OPERATOR_MANUAL_STOP linear=0.0 angular=0.0 payload={"command":"STOP","type":"STOP","value":0.0,"seq":2418,"timestamp_ms":1792309874449}
10-18 13:21:14.454  6343 16152 I MOTION  : TX_RESULT stage=stop write_success=true
```

### 5.2 Physical ESP32 Hardware Serial Output (COM4)

Simultaneously captured physical serial output on `COM4` ($115200\text{ baud}$) confirms that the ESP32 receives, parses, and acts upon these STOP frames:

```log
[MOTOR_DIAG] parse_ok command=STOP value=0.000
[MOTOR_DIAG] dispatch=STOP target=(0,0) stby=1
[MOTOR_DIAG] wifi_frame_result=accepted usb_priority=0
[MOTOR_DIAG] parse_ok command=STOP value=0.000
[MOTOR_DIAG] dispatch=STOP target=(0,0) stby=1
[MOTOR_DIAG] wifi_frame_result=accepted usb_priority=0
```

### 5.3 UI Telemetry Inspection

Inspection of the UI hierarchy dump (`window_dump_auto.xml`) and live frame captures reveals:
- The Autonomous Navigation Card displays:
  - Header: `• AUTONOMOUS NAV  EMERGENCY STOP` (Red indicator)
  - Goal & Path: `GOAL: NONE    PATH: NONE`
  - Command: `CMD: V=0.00 W=0.00    Manual teleoperation com`
- System Telemetry Summary:
  - `LOCAL POSE: X:+0.0m Y:+0.0m`
  - `MOTION STATE: STATIONARY    CONF: 100%`
  - Status chips: `• CAM 18fps`, `• IMU OK`, `• LOC TRACK`, `• MAP READY`, `• LINK WIFI`, `• SAFE`.

---

## 6. Identified Root Causes

The root causes are ranked below by order of occurrence in the execution path, from earliest to latest:

### 6.1 Blocking Bug 1: Cold-Start ESTOP Latching Without Recovery in State Machine
- **Location:** [`AutonomousNavigator.kt:145-146`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/AutonomousNavigator.kt#L145-L146) & [`AutonomousNavigationStateMachine.kt:60-64`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/state/AutonomousNavigationStateMachine.kt#L60-L64)
- **Mechanism:** When the app launches, Wi-Fi transport is disconnected for the first 1–2 seconds. `SafetyController.evaluate()` escalates to `SafetyLevel.EMERGENCY_STOP` with `"Robot transport link is disconnected"`. `AutonomousNavigator.tick()` executes `stateMachine.transition(NavigationState.ESTOP, ...)`. In `AutonomousNavigationStateMachine`, line 61 enforces that `ESTOP` can only be exited by transitioning to `IDLE` or `INITIALIZING`. However, when Wi-Fi connects and `safetyState.isEmergencyStop` becomes false, `AutonomousNavigator.tick()` contains no transition branch to clear the ESTOP state. Furthermore, the UI lacks any button to trigger `clearEmergencyStop()`.
- **Classification:** **PRIMARY BLOCKING DEFECT (Earliest lifecycle failure)**.

### 6.2 Blocking Bug 2: Stationary Optical Flow Deadlock Preventing Map Population
- **Location:** [`RobustFoeEstimator.kt:30-38`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/vision/RobustFoeEstimator.kt#L30-L38) & [`LocalVisualOccupancyGrid.kt:97`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/vision/LocalVisualOccupancyGrid.kt#L97)
- **Mechanism:** In stationary conditions (e.g. initial standby or raised test bench), pixel displacement is $< 0.5\text{ px}$. `RobustFoeEstimator` drops confidence to $0.0$. In `GeometricVisionPipeline`, free-space evidence confidence is computed as $\text{foe.confidence} \times \text{motionConfidence} = 0.0$. `LocalVisualOccupancyGrid` rejects all evidence below $0.20$ confidence. Consequently, zero cells are marked `FREE`, leaving 100% of cells in `LocalSpatialMap` as `MapCellState.UNCERTAIN`.
- **Classification:** **PRIMARY BLOCKING DEFECT (Perception/Planning bootstrap deadlock)**.

### 6.3 Blocking Bug 3: Goal Rejection and A* Planner Block on Uncertain Grid
- **Location:** [`LocalGoal.kt:77-79`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/model/LocalGoal.kt#L77-L79) & [`AStarGridPlanner.kt:233-236`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/planner/AStarGridPlanner.kt#L233-L236)
- **Mechanism:** The strict "UNKNOWN IS NOT SAFE" policy asserts that any cell with `MapCellState.UNCERTAIN` cannot be entered. Because the persistent map is entirely `UNCERTAIN` while stationary:
  1. `GoalValidator.validate()` rejects candidate goals with `"Goal lies within an unknown/uncertain cell: UNKNOWN IS NOT SAFE"`.
  2. `AStarGridPlanner.buildInflatedCollisionGrid()` marks all uncertain cells as `blocked = true`, making it mathematically impossible for A* to find an open path.
- **Classification:** **PRIMARY BLOCKING DEFECT (Goal rejection & path failure)**.

### 6.4 Blocking Bug 4: Command Arbiter Preemption by Stale Manual Stop Command
- **Location:** [`RoboEyeViewModel.kt:343-345`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/ui/RoboEyeViewModel.kt#L343-L345) & [`CommandArbiter.kt:114-129`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/arbiter/CommandArbiter.kt#L114-L129)
- **Mechanism:** When switching modes from `MANUAL` to `AUTONOMOUS_NAVIGATION`, `RoboEyeViewModel` calls `stopManualCommand()`. This populates `navigator.manualCommand` with `MotionCommand.STOP.copy(source = "OPERATOR_MANUAL_STOP")`. In `CommandArbiter`, line 115 checks `if (manualCommand != null && manualCommand.source.contains("MANUAL"))`. It accepts the zero-velocity manual command at Priority 7, returning `"Manual teleoperation command accepted"`. The entire autonomous planning and motion branch (lines 132–160) is completely bypassed.
- **Classification:** **PRIMARY BLOCKING DEFECT (Command multiplexer preemption)**.

### 6.5 Latent Defect 1: Hardcoded Autonomous Speed vs. ESP32 Kinematic Mapping
- **Location:** [`DifferentialDriveController.kt:20`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/control/DifferentialDriveController.kt#L20)
- **Mechanism:** In `DifferentialDriveController`, `maxLinearVelocityMps` is hardcoded to $0.35\text{ m/s}$. When converted on the ESP32 ($\text{MAX\_LINEAR\_VELOCITY} = 1.0\text{ m/s}$), maximum forward speed yields only $\text{roundf}(0.35 \times 255) = 89\text{ PWM}$ ($34.9\%$ duty cycle). Furthermore, waypoint deceleration drops speed below the minimum threshold ($45\text{ PWM}$), which will cause the rover to crawl or stall during autonomous transit once unblocked.
- **Classification:** **LATENT PERFORMANCE DEFECT (Low velocity after unblocking)**.

---

## 7. Recommendations for Phase 3E.1 Implementation

To achieve verified physical motor actuation in Autonomous mode while preserving all safety gates, watchdog fail-safes, and the working Manual teleoperation mode, the following minimal, targeted modifications are recommended:

### Recommended Code Changes:

1. **Clear Manual Command on Mode Switch:**
   - **Target:** [`RoboEyeViewModel.kt:343-345`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/ui/RoboEyeViewModel.kt#L343-L345)
   - **Fix:** When switching to `AUTONOMOUS_NAVIGATION`, call `controller.navigator.setManualCommand(null)` instead of leaving a persistent `OPERATOR_MANUAL_STOP` in the arbiter's manual slot.

2. **Autonomous State Machine Auto-Recovery from Transport ESTOP:**
   - **Target:** [`AutonomousNavigator.kt:145-157`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/AutonomousNavigator.kt#L145-L157)
   - **Fix:** In `AutonomousNavigator.tick()`, if `stateMachine.currentState == NavigationState.ESTOP` and `!manualEmergencyStop` and `!safetyState.isEmergencyStop` and `isTransportConnected`, transition the state machine to `NavigationState.IDLE` or `NavigationState.READY` (e.g. `stateMachine.transition(NavigationState.IDLE, "Safety and link restored to nominal")`).

3. **Provide Operator Recovery Controls in UI:**
   - **Target:** [`RoverOperatorCards.kt:503-531`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/ui/components/RoverOperatorCards.kt#L503-L531)
   - **Fix:** Wire `onClearEmergencyStop` to a `RESUME / CLEAR ESTOP` button when `navigationState.state == NavigationState.ESTOP`.

4. **Bootstrap Stationary Free Space / Default Exploration Horizon:**
   - **Target:** [`LocalVisualOccupancyGrid.kt`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/vision/LocalVisualOccupancyGrid.kt) & [`LocalGoal.kt`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/model/LocalGoal.kt) & [`AStarGridPlanner.kt`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/planner/AStarGridPlanner.kt)
   - **Fix:**
     - Initialize or permit the immediate forward clearance corridor ($[0.0\text{m} \dots 1.5\text{m}]$ directly ahead of rover) to be assumed traversable when scene visibility is verified and camera/tilt safety is nominal, OR allow sample goal validation to accept initial navigation goals within the certified camera forward view.
     - In `AStarGridPlanner`, distinguish between confirmed obstacles (`OCCUPIED`) and unmapped exploration frontiers, allowing cautious traversal of unmapped cells at a reduced speed limit instead of unconditionally blocking 100% of the grid.

5. **Harmonize Autonomous Velocity Limits with ESP32 Kinematics:**
   - **Target:** [`DifferentialDriveController.kt:20`](file:///c:/Users/A/Desktop/project%20robo%20Brain/ROVER%20Brain%20APP/app/src/main/java/com/minesafety/roboeye/nav/control/DifferentialDriveController.kt#L20)
   - **Fix:** Configure `maxLinearVelocityMps` to match the calibrated Normal manual speed ($0.502\text{ m/s} \to 128/255\text{ PWM}$) so autonomous transit delivers adequate motor torque to overcome ground friction.

---

### Verification Criteria for Phase 3E.1:
- Android unit tests pass (minimum 364 tests).
- When switching to Autonomous Navigation mode, Autonomous Navigation Card state transitions to `IDLE` / `READY` (cyan dot) instead of latching in `EMERGENCY STOP`.
- Tapping `+1.5m FWD GOAL` successfully plans a path with $>0$ waypoints and displays `GOAL: (+1.5, +0.0)m` and `PATH: 1.5m (N wp)`.
- Logcat records non-zero `MOTION` decision: `DECISION input=autonomous requested=(v=0.50, w=0.00) gate=ALLOW`.
- Outgoing TCP socket writes `{"command":"SET_SPEED","value":0.50}` and `{"command":"MOVE_FORWARD","value":0.50}`.
- Serial COM4 logs `[MOTOR_DIAG] dispatch=MOVE_FORWARD target_speed=0.502` and `pwm=(128,128)`.
- Physical rover wheels rotate forward at normal speed until goal is reached or stopped.
