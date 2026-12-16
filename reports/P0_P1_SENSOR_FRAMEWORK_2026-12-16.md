# P0 (core hygiene) + P1 (sensor framework) — Report

**Date:** 2026-12-16 · **By:** Claude Code · **Branch:** `v1-fixes` (changes abhi **uncommitted**)
**Pichhli review:** [`ENGINE_CORE_REVIEW_2026-12-16.md`](ENGINE_CORE_REVIEW_2026-12-16.md) (C1–C9 isi report se)

---

## 0. Seedhi baat (pehle padho)

| Cheez | Haal |
|---|---|
| App unit tests | ✅ **481 pass / 0 fail** (`./gradlew testDebugUnitTest assembleDebug`) — pehle 462 the, 19 naye tests jude |
| Debug APK | ✅ `releases/p0-p1-sensors-1/app-debug.apk` (≈63 MB, gitignored) |
| Firmware compile | ❌ **Nahi hua** — is laptop par `arduino-cli` / ESP32 compiler nahi hai. Code dhyan se haath se review kiya, par compile error ho sakta hai. **Arduino IDE se compile karna padega.** |
| Physical test | ❌ Koi nahi. Koi bhi sensor asli hardware par test nahi hua. |
| Firmware version | 1.1.0 → **1.2.0**, protocol 1.1 → **1.2** (purane saare commands chalte rahenge) |

> Naya app **purane firmware 1.1** ke saath bhi chalega (SENSORS card bas "firmware older than 1.2" dikhayega). Naya firmware purane app ke saath bhi chalega — **lekin** purana app heartbeat-only telemetry reject karta tha, isliye **naya firmware + purana app = telemetry stale = E-stop**. Dono saath update karo.

---

## 1. P0 — Core hygiene (review ki C1, C2, C3, C6, C7, C9)

| # | Problem (review se) | Kya kiya | Files | Test |
|---|---|---|---|---|
| **C1** | World model ka `timestampMs = now` tha → "map stale" check kabhi trigger nahi hota tha | Vision result ka apna time (`latestGeoResultAtMs`) world model par lagta hai. Vision ruka to 1 s baad gate STOP | `core/RoboEyeController.kt` | AutonomousNavigationSafetyTest, RoverTransportUnificationTest (fresh time set karte hain) |
| **C2** | Nav tick crash ho to last DRIVE chalta rehta (ttl 500 ms tak) | Tick fail → turant `STOP` (source `NAV_TICK_FAILED`, force) | `core/RoboEyeController.kt` | — (code path; unit test nahi) |
| **C3** | Firmware MPU6050 ke bina bhi `imu_pitch: 0` bhejta tha → app sochta "chassis level hai" aur phone ka tilt check override ho jaata | Firmware ab IMU fields **sirf tab** bhejta hai jab external IMU detect + ON + fresh ho. App heartbeat-only line (`uptime_ms` wali) accept karta hai | firmware `sensor_hub.cpp`, `.ino`; `bridge/BridgeCodec.kt` | `heartbeatOnlyTelemetry_isAccepted_withNoFakeSensorValues` |
| **C6** | Saamne 0.5 m se kam par **EMERGENCY_STOP** → reverse bhi block → deewar ke saamne deadlock | **Directional:** front range (ultrasonic/ToF) < 0.5 m → sirf **forward block**; reverse aur ghoomna allowed. Side < 0.5 m → forward max 0.15 m/s. Ab E-stop latch nahi | `SafetyState.kt` (`forwardBlocked`, `limitForward`), `SafetyController.kt`, `CommandArbiter.kt`, `NavigationSafetyGate.kt` | SafetyControllerTest (5 tests), AutonomousNavigationSafetyTest, RoverTransportUnificationTest |
| **C7** | Camera thread map likhta tha jab nav loop us par plan kar raha tha (koi lock nahi) | Map updates `synchronized`; nav loop har tick ek **deep copy (snapshot)** par plan karta hai | `LocalSpatialMap.kt` (`snapshot()`), `LocalSpatialMapper.kt`, `RoboEyeViewModel.kt` | `MapSnapshotTest` (2) |
| **C9** | Dead code | 6 files hataayi jinka main **aur** test mein 0 reference tha: `NavigationEngine`, `ModeManager`, `MotionController`, `RoadBlockageAnalyzer`, `PhoneSensorManager`, `FreeSpaceEstimator` | `git rm` (baseline se wapas aa sakti hain) | build green |

**Tests jo badle (delete nahi, intent ke saath update):**
- `SafetyControllerTest.criticalObstacleProximity_triggersEmergencyStop` → `criticalFrontObstacle_blocksForwardOnly_notEmergencyStop`
- `SafetyControllerTest.activeEStop_overridesProposedMotionToEStop` → `criticalFrontObstacle_dispatchZeroesForward_notEStop` (+ naya: reverse allowed)
- `AutonomousNavigationSafetyTest.criticalObstacleProximity…` aur `RoverTransportUnificationTest` (Wi-Fi obstacle) → ab expect: gate `STOP`, `v ≤ 0`, **koi EMERGENCY_STOP nahi**
- Har jagah test mein comment hai "C6: …" kyon badla.

**Integration mein mila (choti fix):** arbiter forward ko pehle hi 0 kar deta tha, to gate ka verdict "SLOW" dikhta tha jabki forward band tha. Ab `forwardBlocked && v == 0` → verdict `STOP` (turn-in-place allowed, jaise YOLO wala STOP).

**Jaan-boojhkar nahi kiya (P2/P3 ke liye):** C4 single world model / fusion engine (`SensorFusionEngine` abhi bhi test se referenced hai, isliye rakha), C5 bada/scrolling map, C8 monocular limits, controller ko todna.

---

## 2. P1 — Sensor framework (auto-detect + ON/OFF)

### 2.1 Firmware (`esp32_controller/firmware/`)

Naya module: `sensors/sensor_hub.h/.cpp`. Purane stubs (`ultrasonic_sensor`, `tof_sensor`, `wheel_encoder`) aur compile-time flags `ENABLE_ULTRASONIC/TOF/WHEEL_ENCODER` **hata diye**.

| id | Sensor | Detect kaise | Pins |
|---|---|---|---|
| `us_front` | HC-SR04 ultrasonic | TRIG pulse ke baad ECHO HIGH hota hai? (ECHO par `INPUT_PULLDOWN`, to bina sensor LOW = ABSENT). Object na ho tab bhi sensor ECHO uthata hai → ONLINE | TRIG 27, ECHO 26 (**5V→3.3V divider zaroori**) |
| `tof_front` | VL53L0X ToF | I2C address `0x29` | MPU wali I2C bus (SDA 32, SCL 33) |
| `enc` | Quadrature wheel encoders | Ruke pahiyon par detect **nahi** ho sakta → `UNVERIFIED`. Motor chale aur dono pahiyon par ≥5 ticks aayein → `ONLINE`. Motor 1.5 s chale aur 0 ticks → `ABSENT`. Ruke motor par >50 ticks/s ya interrupt storm → `FAULT` (interrupts detach) | L 34/35, R 36/39 (input-only, **external pull-ups chahiye**) |
| `imu_ext` | MPU6050 | I2C address `0x68` | SDA 32, SCL 33 |

**Rules:**
- Har sensor **default OFF**. User app se ON karega; choice ESP32 ke **NVS** (`Preferences`, namespace `sensors`) mein save hoti hai, reboot ke baad bhi rehti hai.
- Har 2 s re-probe (hot-plug). ON + ONLINE sensor 10 Hz (IMU 50 Hz).
- Telemetry mein field **sirf** tab jab sensor ON + ONLINE + reading 300 ms se nayi ho. Absent/OFF sensor = field hi nahi (kabhi fake 0 nahi).
- **Firmware reflex:** ON front sensor (ultrasonic/ToF) ki fresh reading < **0.15 m** → firmware khud forward refuse karta hai (reverse/turn allowed). App ke bina bhi kaam karta hai.
- ToF padhne ke liye Pololu `VL53L0X` library install karke `config.h` mein `HAVE_VL53L0X_LIB 1` karo. Warna ToF mile to status `NO_DRIVER`.

**Protocol 1.2 (naye messages):**
```
App → ESP32:  {"command":"GET_CAPS","type":"GET_CAPS"}
App → ESP32:  {"command":"SENSOR_ENABLE","type":"SENSOR_ENABLE","id":"us_front","on":true}
ESP32 → App:  {"type":"CAPS","fw":"1.2.0","proto":"1.2","reflex_stop_m":0.15,"sensors":[
                {"id":"us_front","kind":"ULTRASONIC","status":"ONLINE","enabled":true}, ...]}
Telemetry (naye optional fields): "tof_front", "enc_l", "enc_r", "enc_ok"
```
CAPS kab aata hai: Wi-Fi client connect par, `GET_CAPS` par, aur kisi bhi status/ON-OFF change par.

### 2.2 App

| Part | File | Kaam |
|---|---|---|
| Parser | `bridge/BridgeCodec.kt` | `parseCaps()`, `encodeGetCaps()`, `encodeSensorEnable()`; telemetry mein `tof_front`, `enc_l/enc_r/enc_ok`; heartbeat-only line accept |
| Ek hi mapping | `BridgeTelemetry.toSensorState()` | USB, Wi-Fi aur controller teeno ek function use karte hain (pehle 3 copies thi; controller wali copy `estop_latched` bhool rahi thi) |
| Registry | `robot/sensors/SensorRegistry.kt` | Status: ONLINE / DISABLED / ABSENT / FAULT / STALE / UNVERIFIED / NO_DRIVER / UNKNOWN. ON/OFF "pending" jab tak firmware CAPS se confirm na kare. Phone IMU row hamesha |
| Commands | `nav/transport/RoverCommandSender.kt` | `requestCapabilities()`, `sendSensorEnable()` (id `[a-z0-9_]` validate; motion state nahi chhoote) |
| Controller | `core/RoboEyeController.kt` | Connect par `GET_CAPS`; CAPS → registry + log; telemetry/phone IMU → registry; disconnect → rover sensors clear |
| UI | `ui/components/RoverSensorsCard.kt` | **"Sensors & Bridge" tab ke upar SENSORS card**: har sensor ka status dot, live value, ON/OFF switch, hint (e.g. "Drive briefly to verify"), **Re-scan** button |

**Design decision (meri taraf se):** Phone IMU ka switch **nahi** diya — wo tilt safety ka default source hai. Use OFF karne se (jab external IMU na ho) tilt check hi khatam ho jaata. Agar chahiye to baad mein "external IMU ON ho tabhi phone IMU OFF ho sakta hai" wala rule bana sakte hain.

**Safety par asar:** front ultrasonic/ToF ON karte hi uski reading `SafetyController` mein jaati hai (front < 0.5 m → forward block, < 1.5 m → 0.35 m/s cap). ToF bhi ab `minObstacleM` mein gina jaata hai.

### 2.3 Naye tests (19)
- `robot/SensorFrameworkTest` (14): CAPS parse, CAPS = Notice, garbage ignore, heartbeat accept + koi fake value nahi, tof/enc parse + mapping, command encoding, registry (no rover, health mapping, range "no echo", IMU stale, pending ON/OFF, disconnect, old firmware), sender (GET_CAPS, SENSOR_ENABLE, bad id reject, motion untouched).
- `mapping/MapSnapshotTest` (2), `SafetyControllerTest` (+3: side limit, ToF block, reverse allowed).

---

## 3. Imaandari se — kya pata nahi / risks

1. **Firmware compile nahi hua.** Sabse pehla risk yahi hai. Arduino IDE mein compile karke error aaye to log mujhe do.
2. **HC-SR04 detect** ka "ECHO uthta hai" wala logic theory par hai. Kuch clone modules alag behave karte hain → galat ABSENT/ONLINE ho sakta hai.
3. Ultrasonic reading loop ko ~25 ms tak block karti hai (har 100 ms, sirf jab ON). Motor slew/watchdog par asar nahi hona chahiye (ttl 500 ms), par bench par dekhna.
4. Encoder: thresholds (5 ticks verify, 50 ticks noise) andaaze se hain — asli encoder ke PPR par tune karne padenge. Abhi encoder ticks **sirf dikhte** hain; odometry/navigation mein use nahi hote (P2 ka kaam).
5. External IMU ON karne par ESP32 tilt phone tilt se **pehle** use hota hai (purana `SafetyController` logic). Mount calibration nahi hai → galat lagaya to galat tilt alarm.
6. Encoder pins 34–39 par internal pull-up nahi hota; bina external pull-up floating inputs → `FAULT` (ye intended guard hai).

---

## 4. User ke liye agla kaam (physical)

**G6 (naya gate) — Sensor framework bench test, pahiye hawa mein:**
1. Arduino IDE: `esp32_controller/firmware/` compile + flash. Serial Monitor (115200) par `[SENSOR] us_front (ULTRASONIC): ABSENT, OFF` jaisi 4 lines dikhni chahiye.
2. Naya APK install → "Sensors & Bridge" tab → SENSORS card. Sirf phone IMU + 4 rover rows (sab OFF) dikhne chahiye.
3. Koi sensor na laga ho to sab `ABSENT` (encoder `UNVERIFIED`). **Ye pehle check karo.**
4. HC-SR04 lagao (divider ke saath) → Re-scan → `DISABLED` (detected, OFF) → ON karo → live distance. Haath 10 cm par → manual forward dabao → pahiye **nahi** ghoomne chahiye, reverse ghoomna chahiye.
5. Reboot ESP32 → ON/OFF yaad rehna chahiye.
6. Logs export karke do.

---

## 5. Changed files (summary)

- **App main:** BridgeCodec, SafetyController, SafetyState, CommandArbiter, NavigationSafetyGate, RoverCommandSender, RoboEyeController, LocalSpatialMap, LocalSpatialMapper, Usb/WifiTransport, RoboEyeViewModel, RoboEyeScreen · **Naye:** `robot/sensors/SensorRegistry.kt`, `ui/components/RoverSensorsCard.kt` · **Hataaye:** 6 dead files
- **App tests:** SafetyControllerTest, AutonomousNavigationSafetyTest, RoverTransportUnificationTest · **Naye:** SensorFrameworkTest, MapSnapshotTest
- **Firmware:** `rover_esp32_firmware.ino`, `config.h`, `config.cpp` · **Naya:** `sensors/sensor_hub.h/.cpp` · **Hataaye:** 3 purane sensor stubs (6 files)
