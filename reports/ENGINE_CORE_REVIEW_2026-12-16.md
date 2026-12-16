# Robo Brain V1 — Engine Core Architecture Review + Sensor Plug-in Design (2026-12-16)

> **Sawaal:** jo engine sab kuch process karke decision leta hai, uska core kaisa hai? Kya wo sahi decision le raha hai? Aur aage sensors (ultrasonic, ToF, wheel encoder, external IMU) jodne ke liye app kaisa hona chahiye?
> **Tareeka:** sirf code padha (V1 + 2026-12-15 fixes, branch `v1-fixes`). Kuch bhi run ya physically test nahi kiya. Har claim ke saath file ka naam diya hai.

---

## 1. Seedha jawab

**Abhi ka core "safe side" par galti karta hai, lekin "smart" decision nahi le sakta.**

- 2026-12-15 ke fixes ke baad engine zyaadatar **ruk jaata hai**, galat tarah se chalta nahi. Ye accha hai.
- Lekin robot ko **aage badhne layak jaankari hi nahi milti**, isliye autonomous mode mein wo baar-baar `WAITING_FOR_PERCEPTION` ya `ODOMETRY_STALLED` par atak jaayega.
- Asli dikkat kisi ek bug mein nahi, **design** mein hai:
  1. **Duniya ka ek single model (world model) nahi hai.** Vision, YOLO aur ESP32 sensors teen alag raaston se aate hain aur kabhi ek jagah judte nahi.
  2. **Map bahut patla hai.** Har sector sirf ek line (ray) hai, aur map 6 × 6 m par fixed hai.
  3. **Rukne ka faisla 5 jagah hota hai,** har jagah alag threshold ke saath. Kaun kab roka, ye samajhna mushkil hai.
  4. **Sensor fusion ka code likha hua hai par kahin se juda hi nahi** (dead code). Sensor lagaoge to bhi map ko unka koi fayda nahi milega.

Tumhara socha hua plan sahi hai: sensors aane par robot behtar chalega. **Lekin uske liye pehle core ko "sensor-ready" banana padega.** Abhi ke core mein sensor sirf ek global "min distance" banta hai, jo pura robot E-stop kar deta hai.

---

## 2. Engine ka abhi ka data flow

```
Camera frame ──► GeometricVisionPipeline (camera thread)
                   ├─ optical flow → 3 sector TTC → 12-cell polar grid
                   ├─ ground-plane odometry → localizer pose
                   └─ LocalSpatialMapper → 24×24 map (0.25 m)          ┐
Camera frame ──► YOLO → ByteTracker → _trackedObjects                 │ alag-alag
ESP32 telemetry ─► Esp32SensorState (ultrasonic/IMU/estop)            ┘ raaste

Nav loop (10 Hz, RoboEyeController.startNavigationLoop)
   worldModel = { pose, map, geo result, semanticObjects(YOLO) }
   safetyState = SafetyController.evaluate(esp32, phone IMU, visibility)
   AutonomousNavigator.tick:
        state machine → A* planner (sirf FREE cells) → LocalObstacleAvoidance (TTC)
        → DifferentialDriveController (pure pursuit) → CommandArbiter
        → NavigationSafetyGate (YOLO corridor) → RoverCommandSender → DRIVE → ESP32
ESP32: ttl / watchdog / E-stop latch / slew → motors
```

---

## 3. Core mein kya theek hai ✅

- **Safety ka order sahi hai:** E-stop sabse upar, link lost hone par motion band, ESP32 ka ttl aur watchdog, aur unknown jagah FREE nahi maani jaati.
- **Layers ka idea sahi hai:** perception → map → plan → control → arbiter → safety gate → transport. Ye industry jaisa pattern hai.
- **Manual commands bhi safety gate se guzarte hain.** Ye bahut zaroori tha.
- **Ab koi fake data nahi:** odometry, clearance aur speed sab ya to naape jaate hain ya "unknown" rehte hain.
- **Firmware mein do layer ki safety hai:** app crash ho jaaye to bhi rover 0.5 s mein ruk jaata hai.

---

## 4. Core ki kamiyan (severity ke order mein)

### 🔴 C1 — Stale data check kabhi kaam nahi karta
- `RoboEyeController.startNavigationLoop` world model ko `timestampMs = now` deta hai, yaani **har tick ka abhi ka time**.
- `GeometricVisionResult` mein frame ka timestamp hai hi nahi (`vision/VisionModels.kt`).
- Nateeja: camera atak jaaye ya pipeline ruk jaaye, to bhi `NavigationSafetyGate` ka "perception stale (>1000 ms)" check kabhi trigger nahi hota. Robot **purane frame ke decision** par chalta reh sakta hai, jab tak map decay na ho.
- **Fix:** geo result mein frame timestamp daalo, aur world model ka timestamp wahi rakho.

### 🔴 C2 — Nav tick fail hone par STOP nahi jaata
- `startNavigationLoop` mein `navigator.tick` exception de, to sirf log hota hai (`onFailure`). Koi STOP nahi bheja jaata.
- Abhi firmware ka 500 ms ttl bacha leta hai, par app ki apni taraf se explicit STOP hona chahiye.

### 🔴 C3 — ESP32 IMU na lagi ho to bhi "0°" bhejta hai
- Firmware `transmitTelemetry()` hamesha `imu_pitch` aur `imu_roll` bhejta hai, MPU6050 na lagi ho tab bhi (value 0.0).
- `SafetyController` (step 5) **ESP32 ki tilt ko phone IMU se pehle use karta hai.**
- Nateeja: rover sach mein palat raha ho to bhi safety ko "0° tilt" dikhega. **Rollover protection band ho jaati hai.** Ye "never fake data" rule ka ulanghan hai.
- **Fix:** firmware `mpuPresent == false` hone par IMU fields bheje hi nahi.

### 🟠 C4 — Ek single world model nahi hai
- **YOLO objects map mein nahi jaate.** Sirf safety gate unhe dekhta hai. Planner insaan ke beech se raasta bana sakta hai, aur phir gate rok deta hai, to robot atak jaata hai.
- **Ultrasonic/ToF map mein nahi jaate.** `SafetyController` sirf `minObstacleM` dekhta hai (front, left aur right ka minimum, bina direction ke).
- **Wheel encoder** ka field (`wheelTicksLeft/Right`) bana hai, par localizer use nahi karta.
- `fusion/SensorFusionEngine.kt`, `RangeVisionCrossCheck`, `SensorValidator`, `VisionMotionCompensator` ye 250+ lines ka fusion code **kahin se call nahi hota.** `MappingEngine.updateMap(FusedWorldState)` sirf ek stub hai.

### 🟠 C5 — Map bahut patla aur chhota hai
- `MapCoordinateTransformer.polarDistanceToBody`: har sector (left, center, right) sirf uske **beech wali ek line** par cells mark karta hai. Poore cone par nahi. Isliye map mein zyaadatar cells UNCERTAIN rehte hain, aur robot ki chaudai (footprint inflation) ke saath planner ko raasta milna mushkil hai.
- Map 24 × 24 × 0.25 m = **6 × 6 m, startup origin par fixed** hai. Robot 3 m se door gaya to map ke bahar ho jaata hai. Map scroll nahi hota.
- Evidence ka hisaab ad-hoc hai (`updateCell` mein confidence ±0.25). Ye standard log-odds nahi hai, isliye alag-alag sensors ka data sahi weight ke saath nahi jud sakta.
- **Do grid hain:** 12-cell polar grid (vision) aur 24×24 map. Dono ki decay aur confidence alag-alag chalti hai.

### 🟠 C6 — Rukne ka faisla 5 jagah, alag rules se
1. `SafetyController`: obstacle < 0.5 m → **EMERGENCY_STOP**. CAUTION speed limit 0.35 m/s hai, jo pehle se max speed hai, yaani kuch nahi karta.
2. `LocalObstacleAvoidance`: TTC 1.2 / 2.5 s.
3. `AutonomousNavigator`: stall guard, frontier wait.
4. `NavigationSafetyGate`: YOLO corridor ke liye d_stop.
5. Firmware: ttl, watchdog, latch.

**Deadlock ka khatra (sensor lagte hi):** left ya right ultrasonic deewar se 0.5 m ke andar ho → pura robot **E-stop**. E-stop mein reverse bhi band hota hai, to robot deewar se peeche hat hi nahi sakta. "Paas mein cheez hai" ek **directional STOP** hona chahiye (sirf us taraf ki motion band), E-stop nahi. E-stop fault ke liye hai (link toota, tilt, manual).

### 🟡 C7 — Thread safety
- Map ko camera thread likhta hai (`GeometricVisionPipeline` → `LocalSpatialMapper`), aur nav loop alag coroutine mein usi waqt padhta hai (A* planner).
- `LocalSpatialMap` mein koi lock nahi hai. Planner aadha-update hua map padh sakta hai, aur keyframe list par `ConcurrentModificationException` ka chance hai.

### 🟡 C8 — Perception ki buniyaadi seema (monocular camera)
- Optical flow sirf **chalte waqt** TTC deta hai. Ruka robot kuch nahi "dekh" sakta (isliye creep zone hai).
- Saadi deewar (bina texture) par features nahi milte, to deewar "dikhti" hi nahi. Ab wo UNCERTAIN rehti hai, isliye safe hai, par robot aage bhi nahi jaata.
- Ground odometry ke liye `RansacFlowFilter` ek hi 2D translation maanta hai. Aage chalte waqt floor ke points ka flow y ke saath badalta hai, isliye kai floor points outlier ban sakte hain. Odometry kam measurement de sakti hai, aur stall guard trip hoga.
- **Yahi jagah hai jahan sensors sabse zyada madad karenge:** ultrasonic/ToF se ruke hue robot ko bhi asli distance milegi, aur encoders se asli speed aur scale.

### 🟡 C9 — God object aur dead code
- `RoboEyeController.kt` 1242 lines ka hai. Camera, YOLO, transport, settings, nav loop, backend aur UI status sab ek class mein hain. Iska test nahi ho sakta.
- **Dead code** (kahin use nahi hota): `navigation/NavigationEngine`, `robot/mode/ModeManager`, `control/motion/MotionController`, `perception/RoadBlockageAnalyzer`, `sensors/PhoneSensorManager`, `fusion/SensorFusionEngine` (+ helpers), `vision/FreeSpaceEstimator`, `fusion/SensorGeometry`. Ye naye developer ya agent ko confuse karte hain ki asli raasta kaunsa hai.

---

## 5. Sensor plug-in architecture (tumhari requirement)

**Requirement:** jaise-jaise sensor lagaoge, ESP32 khud batayega ki kaunsa sensor laga hai. App mein dikhega, aur wahan se ON/OFF kar sakoge. Ultrasonic, ToF (radar jaisa), wheel encoder, aur external IMU. Phone IMU default rahega.

### 5.1 Firmware: auto-detect + CAPS

| Sensor | Kaise detect hoga | Status |
|---|---|---|
| **ToF** (VL53L0X / VL53L1X) | Boot par I2C scan, address `0x29` | ONLINE / ABSENT |
| **External IMU** (MPU6050) | I2C `0x68` (ye pehle se hota hai: `mpuPresent`) | ONLINE / ABSENT |
| **Ultrasonic** (HC-SR04) | TRIG pulse ke baad ECHO pin **HIGH hua ya nahi**. HIGH hona = sensor laga hai, chahe saamne kuch na ho. Kabhi HIGH nahi hua = laga nahi hai | ONLINE / ABSENT |
| **Wheel encoder** | Bina pahiya ghoome pata nahi chalta. Motor chalne par ticks aaye → VERIFIED; motor chala par ticks nahi aaye → FAULT | UNVERIFIED / VERIFIED / FAULT |

- Har sensor ka ek `id` hoga: `us_front`, `us_left`, `us_right`, `tof_front`, `enc`, `imu_ext`.
- Connect hone par (aur `GET_CAPS` maangne par) firmware ek message bhejega:
  ```json
  {"type":"CAPS","fw":"1.2","sensors":[
    {"id":"us_front","kind":"ULTRASONIC","status":"ONLINE","enabled":true,"max_m":4.0,"fov_deg":15},
    {"id":"tof_front","kind":"TOF","status":"ABSENT","enabled":false},
    {"id":"enc","kind":"WHEEL_ENCODER","status":"UNVERIFIED","enabled":true,"ticks_per_m":0},
    {"id":"imu_ext","kind":"IMU","status":"ONLINE","enabled":false}]}
  ```
- Naya command `{"command":"SENSOR_ENABLE","id":"us_front","on":true}` aayega. Setting ESP32 ke NVS mein save hogi, taaki reboot ke baad bhi yaad rahe.
- **Telemetry mein sirf ONLINE + enabled sensors ke fields jaayenge.** Har reading ke saath valid flag hoga. **Absent sensor ka 0 kabhi nahi jaayega** (C3 wali galti dobara nahi).
- Compile-time `ENABLE_*` flags hat jaayenge. Pins `config.h` mein rahenge.

### 5.2 App: Sensor Registry + Settings card

- **`SensorRegistry`**: CAPS se list banegi. Har sensor ke saath ye hoga:
  - status (ONLINE / ABSENT / DISABLED / FAULT / STALE)
  - user ka ON/OFF
  - **mount position** (x, y, yaw robot par). Isi se pata chalega ki "left ultrasonic" kis direction mein dekh raha hai.
  - last value aur uska age
- **UI: "SENSORS" card.** Har detected sensor ki ek row: naam, status ki rangeen bindi, live value (jaise `0.82 m`), ON/OFF switch, aur mount edit. Absent sensors dhundhle (greyed) dikhenge. Phone IMU hamesha dikhega; external IMU sirf tab jab laga ho.
- Sensor OFF karne ka matlab hai ki uska data navigation aur safety mein **use nahi hoga**. Phir bhi agar wo "obstacle bahut paas" dikhaye, to log mein warning aayegi.

### 5.3 Fusion core: sensors ko asli fayda kahan milega

Ye wahi C4 aur C5 ka fix hai:

```
Har sensor ──► typed Observation (timestamp + frame + uncertainty)
   RangeObservation(sensorId, mountPose, fovDeg, maxRangeM, distanceM?)   ← ultrasonic / ToF
   OdometryObservation(dLeftM, dRightM)                                    ← encoder
   ImuObservation(...)                                                     ← phone / external IMU
   VisualObservation(sectors TTC, ground odometry)                         ← camera
   SemanticObservation(YOLO objects)                                       ← AI
              │
              ▼
   WorldModel (ek hi, thread-safe, rolling map jo robot ke saath scroll ho, log-odds)
     • Range sensor: cone ke andar hit se pehle tak FREE, hit par OCCUPIED (asli depth;
       ruke robot ko bhi raasta milega)
     • YOLO: object OCCUPIED + bada inflation (person) → planner usse bachkar plan karega
     • Vision: TTC × measured speed (jaisa abhi hai)
   Pose estimator
     • Encoder available → distance/scale encoder se; IMU yaw; vision se slip check
     • Encoder nahi → abhi jaisa (vision ground odometry)
              │
              ▼
   Planner (A*) → Controller → Arbiter → EK safety gate (sab rules ek jagah,
                                          directional STOP vs fault E-stop alag)
```

- **Firmware reflex (direct):** front range < 0.15 m → firmware khud **forward** motion rok dega (reverse allowed), bina app ka intezaar kiye. Ye app hang hone par bhi bachata hai.

---

## 6. Suggested order (phases)

| Phase | Kya | Kyun pehle | Size |
|---|---|---|---|
| **P0 — Core hygiene** | C1 (frame timestamp), C2 (tick fail → STOP), C3 (firmware IMU fake 0), C6 deadlock (proximity = directional STOP, E-stop nahi), C7 (map lock), dead code hatao | Chhote fixes, bade safety fayde. Sensors aane se **pehle** zaroori hain | Chhota (1 session) |
| **P1 — Sensor framework** | Firmware CAPS + auto-detect + SENSOR_ENABLE + NVS; app SensorRegistry + "SENSORS" UI card + telemetry parse. Mock sensors ke tests | Tumhari requirement. Bina hardware ke bhi test ho sakta hai | Medium |
| **P2 — Fusion core** | Ek WorldModel: rolling log-odds map, range cone raycast, YOLO map mein, encoder odometry, ek hi safety rule-book | Yahan se robot sach mein **behtar decision** lega | Bada (2–3 sessions) |
| **P3 — Controller split** | `RoboEyeController` ko PerceptionHost, NavHost, TransportHost mein todna | P2 ke baad aasaan hoga; integration test ke saath | Medium |

**Physical gates ka order:** P0 ke baad wahi G1–G5 (V1 fix report). P1 ke baad: ek HC-SR04 lagao → app mein "ONLINE" dikhe → ON/OFF switch kaam kare → haath saamne rakho to value badle.

---

## 7. Imaandari wala note

- Ye review sirf code padhkar kiya gaya hai. Kuch bhi run ya physically test nahi hua.
- C1, C2, C3, C6 aur C7 ka code mein saboot hai (file aur function upar diye hain).
- C8 (RANSAC aur floor points) ek **anumaan** hai. Isko G4 ke exported logs se confirm karna hoga.
