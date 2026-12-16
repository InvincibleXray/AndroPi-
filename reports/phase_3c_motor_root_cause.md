# Phase 3C — Motor Root-Cause Investigation

**Captured:** 2026-10-17 22:19 +05:30. **Scope:** source audit, live read-only Android/socket check, COM enumeration, focused Android unit tests. No nonzero motor command, firmware reset/flash, serial open, APK install, or source edit was performed.

## Verdict

**The motor failure root cause is not yet proven.** The command path exists in Android and firmware and the current Android-to-ESP32 telemetry session is live. No drive request was issued, so the earliest runtime failure stage cannot be identified. Software source does not establish driver power, actual wiring, GPIO voltage, or shaft movement. A short motor test is currently **blocked** because the physical driver/supply and safe bench/independent stop conditions are unverified. No confirmed software defect explaining the reported failure was found; no patch was made.

## Fresh environment evidence

- Project root resolved to `C:\Users\A\Desktop\project robo Brain`; Android Git repo is `ROVER Brain APP`, branch `main`. Existing user modifications and staged deletions remain intact; no tracked source changed in this investigation. `git diff --stat` showed 26 tracked files changed (2,562 insertions/595 deletions) plus untracked transport/test files; preserve them.
- ADB: `ZA223NBWDX`, Motorola `marvel_gh` / `motorola_edge_70_fusion`; app process PID 20892. The UI hierarchy currently showed `LOC TRACK`, `MAP READY`, `LINK WIFI`, and `SAFE` (live at capture time).
- Fresh `/proc/net/tcp6` contained an ESTABLISHED IPv4-mapped socket owned by UID 10413 from phone `10.131.198.223:49212` to `10.131.198.178:8080`, with receive queue `0x56` bytes. Prior Phase 3B ties UID 10413 to the app and confirms telemetry parsing before Connected. This is connectivity/telemetry evidence, not drive-command evidence.
- COM enumeration: COM4, `Silicon Labs CP210x USB to UART Bridge`, `USB\VID_10C4&PID_EA60\0001`, status OK. No identified serial-monitor process was running. COM4 was not opened: firmware prints boot-time diagnostics and periodic Wi-Fi status, but no regular incoming-motion/parser/target logs. Opening CP210x may toggle reset lines and would interrupt the live session without proving command reception. No serial runtime evidence was captured.
- Focused test: `.\gradlew.bat :app:testDebugUnitTest --tests '*CommandArbitrationAndSafetyTest'` — **BUILD SUCCESSFUL**, 1 task executed, 25 up-to-date. This validates the existing arbitration/safety unit tests only; it does not exercise the live app, socket, firmware, pins, driver, or motors.

## Actual command path

```text
RoverOperatorCards manual D-pad / STOP
  → RoboEyeScreen callbacks
  → RoboEyeViewModel.sendManualCommand / stopManualCommand
  → AutonomousNavigator.setManualCommand / tick
  → CommandArbiter.arbitrate
  → NavigationSafetyGate.evaluate
  → RoverCommandSender.sendCommand
  → RoverTransportManager active transport (USB preferred if connected, otherwise Wi-Fi)
  → WifiTransport NDJSON/TCP writer
  → firmware processWifiTransport newline reader
  → processCommand schema/dispatch
  → applyMotion → setMotorOutputs
  → GPIO direction/PWM + STBY → physical driver/motor
```

Source locations (all under `ROVER Brain APP` unless stated):

- UI control and default speed tiers: `app/src/main/java/com/minesafety/roboeye/ui/components/RoverOperatorCards.kt:846-1000`; callbacks wired in `ui/RoboEyeScreen.kt:500-505`; ViewModel creates `MotionCommand(source="OPERATOR_MANUAL")` at `ui/RoboEyeViewModel.kt:349-360`.
- Navigator stores manual command at `nav/AutonomousNavigator.kt:110-121`, clears it on link loss at `:134-141`, and runs arbitration/gate/sender from `tick()` at `:127+`.
- Arbiter’s E-stop, link, localization and manual-command ordering: `nav/arbiter/CommandArbiter.kt:38-164`. Manual source containing `MANUAL` is accepted after higher-priority stops; there is no explicit READY/armed/mission prerequisite in this branch.
- Safety gate: `nav/safety/NavigationSafetyGate.kt:31-127`; rejects disconnected, E-stop, LOST localization, `GeometryTrustLevel.UNTRUSTED`, and stale world model; CAUTION clamps speed. Green `SAFE`/`MAP READY` labels do not expose each gate predicate, so the live runtime gate result is unknown.
- Sender: `nav/transport/RoverCommandSender.kt:36-105`. A nonzero forward command serializes `SET_SPEED` then `MOVE_FORWARD` as separate NDJSON lines. At the UI’s SLOW tier this is value `0.15`. `BridgeCodec.encodeCommand` adds `command`, `type`, `value`, `seq`, `timestamp_ms`; `WifiTransport.sendRaw` appends newline and writes to the connected socket (`esp32/transport/WifiTransport.kt:372-402`). Sender checks the final direction-line write but ignores the preceding `SET_SPEED` write result; this is a confirmed observability/reliability weakness, but not proven to cause this failure because `MOVE_FORWARD` itself carries the speed value.
- Manager chooses USB over Wi-Fi if USB is connected (`robot/transport/RoverTransportManager.kt:141-183`) and routes to only its active transport (`:198-210`). UI/ADB evidence suggests Wi-Fi; actual manager selection was not surfaced in the live UI evidence.
- Firmware TCP line receive: `esp32_controller/firmware/rover_esp32_firmware.ino:659-718`; parser accepts `command`/`type`/`cmd` and `value`/`val` (`:398-435`). It accepts `SET_SPEED`, `MOVE_FORWARD`, `MOVE_BACKWARD`, turns, STOP, E-stop, heartbeat (`:449-518`). `MOVE_FORWARD` calls `applyMotion` at `:483-486`; then outputs at `:279-310`, `:220-277`.
- Firmware config (`esp32_controller/firmware/config.h:20-66`) labels a TB6612FNG: left PWM GPIO19, direction GPIO18/13; right PWM GPIO23, direction GPIO21/22; STBY GPIO25; 20 kHz, 8-bit PWM, min duty 45. These are source configuration, not proof of the physical driver, wiring, or pin voltages. Setup attaches PWM and raises STBY at `.ino:107-161`; E-stop lowers STBY at `:336-352`; normal STOP sets PWM/direction zero and leaves STBY high (`:313-331`). `applyMotion` deadbands both velocities below 0.01 (`:279-310`).
- Watchdog is 1500 ms (`config.h:33`; `.ino:382-393`), acts only while firmware state is RUNNING, then stops and sets STOPPED. Android sender heartbeat comment incorrectly says “5s” (`RoverCommandSender.kt:16,95`), while actual interval is 1 s and firmware is 1.5 s. This comment mismatch is confirmed; it does not establish the motor failure cause.

## Evidence by stage

| Stage | Evidence | Result |
|---|---|---|
| Android UI event | Manual D-pad and STOP callbacks exist in source; no button was pressed | NOT TESTED |
| Safety / arbiter | Source allows manual after stop priorities; live gate verdict not exposed/captured | NOT TESTED |
| Command construction | Source builds speed + direction envelopes; no runtime command | NOT TESTED |
| TCP transmission | App-owned TCP socket/telemetry live; no motor frame captured | NOT TESTED |
| Firmware reception | Existing socket reaches configured TCP endpoint; no incoming command log | NOT TESTED |
| JSON parsing | Parser source accepts emitted field names, but no frame was observed at firmware | NOT TESTED |
| Firmware dispatch | Source dispatches MOVE_FORWARD to applyMotion | NOT TESTED |
| Motor target update | No target values in captured telemetry/log | NOT TESTED |
| GPIO/PWM/enable | Pin/PWM code configured in source; no live electrical observation | NOT TESTED |
| Driver power/output | Physical driver identity, supplies, wiring and outputs unmeasured | BLOCKED |
| Physical motor rotation | No drive command sent; shaft not observed under power | NOT TESTED |

### Earliest failing stage and root cause

There is no confirmed failing stage yet: the first runtime stage, UI event → accepted command, has not been exercised. Thus no root cause can honestly be assigned. Existing code has a valid manual route and a firmware-compatible forward command schema. The highest-value next software observation is the live arbiter/gate verdict plus exact serialized command and transport result for one intentional low-speed request. Firmware currently lacks normal Wi-Fi command/parser/target acknowledgements, so a successful socket write alone would not close the gap.

## Hardware gate and next diagnostic

Do not energize yet. Repository README (`esp32_controller/README.md:12-23`) documents TB6612FNG, VM 6–12 V, VCC 3.3/5 V and the same pin map, but neither the installed driver nor supply/wiring is physically verified. The wheels are reportedly removed, but shaft clearance, chassis stability, driver supply, common ground, STBY/E-stop circuit and independent stop were not observable in this session. No safe low-output value, expected electrical behavior, or physical result should be inferred from the source alone.

The single most informative physical evidence needed before actuation is a clear photo of the installed motor-driver board/labels and its supply/wiring, plus measured driver VM and logic VCC with a meter (reference black lead to the board’s ground). Also confirm shafts/couplings are clear and an independent stop/E-stop can be reached. Those facts determine whether the documented TB6612 path is actually present and whether a brief test is safe. Then the shortest useful sequence is: capture app safety verdict and command frame; observe firmware receipt/target (with an approved serial diagnostic method or narrowly scoped firmware logging); measure STBY/PWM/direction at the driver inputs; only then issue a single brief supported low-speed command and verify stop. No autonomous movement or safety bypass.

## Changes and reproducibility

- No project source/firmware changes, build, APK install, flash, network change, serial open, motor command, or physical movement occurred. Existing user diffs were preserved.
- Reproduce fresh checks: `& 'C:\Users\A\AppData\Local\Android\Sdk\platform-tools\adb.exe' devices -l`; `& $adb shell pidof com.minesafety.roboeye.debug`; `& $adb shell cat /proc/net/tcp6`; `Get-CimInstance Win32_SerialPort | Select DeviceID,Name,PNPDeviceID,Status`; and from `ROVER Brain APP`, `.&\gradlew.bat :app:testDebugUnitTest --tests '*CommandArbitrationAndSafetyTest'` (PowerShell actual invocation: `& .\gradlew.bat :app:testDebugUnitTest --tests '*CommandArbitrationAndSafetyTest'`). No command here sends motor traffic.

## Phase 3D addendum — executed diagnostics (2026-10-17)

### New source and contract evidence

- Manual UI is conditional on selecting `RobotMode.MANUAL` in `RoverModeSelectorCard` (`ROVER Brain APP/app/src/main/java/com/minesafety/roboeye/ui/RoboEyeScreen.kt:493-506`). The SLOW tier is 0.15 m/s (`ui/components/RoverOperatorCards.kt:850-860`); forward is a click callback at `:959`, STOP is a separate click at `:980`. It is not hold-to-run: the navigator retains the manual command until STOP, link loss, or another state transition. The UI mode must be MANUAL to expose the card. Source does not require READY, arming, dead-man, or an autonomous goal for manual input. The arbiter still gives E-stop, link loss, localization LOST and higher safety conditions precedence (`nav/arbiter/CommandArbiter.kt:38-164`); the gate also requires connected transport, non-LOST localization, trusted geometry and a fresh world model (`nav/safety/NavigationSafetyGate.kt:31-127`).
- Added a sender contract test in `app/src/test/java/com/minesafety/roboeye/nav/TransportAndProtocolTest.kt:124-160`. It runs the real `RoverCommandSender` and `BridgeCodec` with a recording transport and asserts these exact JSON lines for SLOW forward, including sequence and timestamp:

  ```json
  {"command":"SET_SPEED","type":"SET_SPEED","value":0.15,"seq":1,"timestamp_ms":1726612800000}
  {"command":"MOVE_FORWARD","type":"MOVE_FORWARD","value":0.15,"seq":2,"timestamp_ms":1726612800000}
  ```

  `WifiTransport.sendRaw()` adds `\n` and flushes (`esp32/transport/WifiTransport.kt:394-407`). The firmware parser at `.ino:398-435` accepts `command`/`type` and `value`; dispatch at `:483-486` calls `applyMotion()` for `MOVE_FORWARD`. This is executable app serialization evidence plus source-level firmware contract comparison; it is **not** live ESP32 parsing evidence.
- Added app diagnostics: `RoverCommandSender.kt:118-129` records each payload and write result through a callback; `RoboEyeController.kt:1018-1039` records pending manual input, selected arbiter priority/reason, safety-gate action/reasons, safe output and transport state under logbook tag `MOTION`. `AutonomousNavigator.kt:63` exposes the pending manual input read-only. Diagnostic callback failures are contained and cannot interrupt navigation.
- Added serial-only firmware markers in `esp32_controller/firmware/rover_esp32_firmware.ino`: parse/missing-field/unsupported command and E-stop rejection around `:446-530`; Wi-Fi dispatch/suppression around `:704-716`; target velocity/PWM around `:318+`; final software GPIO/PWM request and STBY readback around `:220-282`. These report software write requests and the STBY pin readback, **not** electrical PWM waveform, driver output voltage, or motor rotation. Existing command names, output calculations, watchdog and safety logic were left unchanged. This diagnostic firmware was built but **not flashed**.

### COM4 and live environment after app update

- Current Windows enumeration remains COM4 / Silicon Labs CP210x / VID `10C4`, PID `EA60`. `openfiles /query` could not establish owner state: local handle tracking is disabled and the query returned Access denied; no serial-monitor process was evident.
- A receive-only `115200 8N1` capture was deliberately opened with DTR=false, RTS=false, no writes, for 3 seconds. It opened and returned no bytes. The app TCP socket was still present at the immediately following check, so no reset was observed; exact board DTR/RTS-to-EN wiring remains unverified. Firmware source prints boot/Wi-Fi transition lines, but before the diagnostic patch it did not log normal Wi-Fi command reception, parser result, motor target or output requests. Serial telemetry is only emitted after a USB serial command (`.ino:758-762`).
- Installed the diagnostic Android APK (`adb install -r` succeeded) and launched the package. At capture, the phone displayed its lock screen (ADB screenshot at `C:\Users\A\AppData\Local\Temp\robo-brain-3d-screen.png`), so manual controls were not available. The app process was present, but it did **not** reconnect to the prior endpoint: `/proc/net/tcp6` showed an app-owned SYN_SENT attempt to `10.131.198.178:8080`, not ESTABLISHED. `dumpsys tethering` still listed a tether client at `.178` with MAC `f4:65:0b:56:40:b8`; neighbor state was STALE. This is a newly observed post-install connection failure and means there is no current live app path for a manual test. No attempt was made to unlock/bypass the phone lock.
- Repository-wide hardware-document search found only `esp32_controller/README.md`, `firmware/config.h`, and firmware source for the motor stage; no schematic, BOM, wiring diagram/photo, or measured configuration is present. Project documentation specifies the intended TB6612FNG, VM 6–12 V, VCC 3.3/5 V, common ground, and the GPIO map above. Those values do not prove the installed hardware matches.

### Verification and changes

- Focused exact-frame/diagnostic test: `:app:testDebugUnitTest --tests '*TransportAndProtocolTest.manualForwardCommand_ProducesFirmwareCompatibleSpeedAndDirectionFrames'` — **BUILD SUCCESSFUL**.
- Full Android suite: `testDebugUnitTest` — **350 tests, 0 failures, 0 errors**, `BUILD SUCCESSFUL`. During instrumentation, an initial test run caught a diagnostic-only null-logbook exception in an `Unsafe`-allocated test controller; logger access was guarded, the affected safety test passed individually, and the subsequent full suite passed. No safety behavior was changed.
- Android APK: `:app:assembleDebug` — **BUILD SUCCESSFUL**.
- Firmware baseline and diagnostic build: `arduino-cli compile --fqbn esp32:esp32:esp32 --build-path C:\Users\A\AppData\Local\Temp\robo-brain-esp32-build --warnings all esp32_controller\firmware` — **exit 0**. Diagnostic build size 947,171 bytes flash (72% of 1,310,720) and 48,884 bytes static RAM (14% of 327,680). Only warning: existing deprecated `wifiServer.available()` API, renamed `accept()` in ESP32 core 3.3.11. No firmware upload occurred.
- No nonzero command or STOP was deliberately issued by this investigation; no shaft rotation/stop was observed. Existing idle app behavior may emit zero STOP frames, but no manual action was taken.

### Current diagnosis and remaining gate

- For the reported motor symptom, the earliest **unverified** runtime stage remains the UI request: controls were not tapped. Serialization is now verified by an exact-frame unit test; Android-to-firmware receipt, parser/dispatch on the running firmware, target values, GPIO/PWM electrical output, driver output and rotation remain unobserved.
- A separate current blocker is confirmed after reinstall: the app has not completed TCP connection to the tethered `.178` client (`SYN_SENT`). This must be resolved before any manual request can reach the ESP32; the phone also needs to be unlocked for UI access.
- Physical actuation remains blocked by the one missing hardware verification: the installed motor power stage has not been confirmed against the documented TB6612FNG setup and its VM-to-GND voltage has not been measured. Before any nonzero command, verify the chip marking and VM reading against the documented 6–12 V range, plus clear shaft/chassis and reachable independent stop. Do not infer GPIO or motor operation from compile/test results.
- With the final diagnostic build installed and the phone unlocked, the next evidence capture can use the `MOTION` app-log filter for gate/arbiter and write results, while the matching flashed diagnostic firmware would expose `[MOTOR_DIAG]` parse, dispatch, target and output-request stages. Flashing remains a separate explicit authorization step; this diagnostic source has only been compiled.

Final device state after the verified final build: `adb install -r` succeeded for the latest debug APK. The handset remains on its lock screen; `pidof com.minesafety.roboeye.debug`, resumed-activity inspection, and the endpoint-filtered TCP table returned no running app/session after the final reinstall. No manual control was activated. Unlocking and launching the app is required before its new `MOTION` diagnostics can be observed live.

