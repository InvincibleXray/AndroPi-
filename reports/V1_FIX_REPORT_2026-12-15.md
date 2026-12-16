# Robo Brain V1 — Fix Report (2026-12-15)

> **Scope:** V1 mein jo logical aur architecture-level issues mile the (analysis report `ROBO_BRAIN_ANALYSIS_AND_IMPROVEMENT_PLAN.md`), unko fix karna. Saath mein integration ke dauraan 5 naye bugs mile; wo bhi fix kiye.
> **Kisne:** Claude Code. Kaam teen parallel agents mein baanta gaya (perception, settings/safety, motion/firmware). Unke kaam ko jodna, review karna, tests chalana aur APK banana lead ne kiya.

---

## 1. TL;DR

| Cheez | Result |
|---|---|
| Unit tests (baseline V1) | **368 pass, 0 fail** (git tag `v1-baseline`; result gradle cache se aaya) |
| Unit tests (fixes ke baad) | **462 pass, 0 fail** (`./gradlew testDebugUnitTest`) |
| Debug APK | ✅ `assembleDebug` successful → **`releases/v1-fixes-1/app-debug.apk`** (64 MB) |
| ESP32 firmware | ⚠️ **Compile NAHI hua.** Laptop par `arduino-cli` / C++ compiler nahi hai. Sirf code padhkar review kiya gaya; saare naye constants aur variables declared hain |
| Physical test | ❌ **Kuch bhi nahi.** Phone ya rover par kuch nahi chala. Section 5 ke gates tumhe karne hain |
| Git | Changes abhi **commit nahi** kiye (working tree mein hain). Baseline `v1-baseline` tag safe hai |

> ⚠️ **Sabse important:** naya APK lagane se **pehle** naya firmware flash karna zaroori hai. Purana firmware naye `DRIVE` command ko "unsupported" maan kar reject karega. Rover hilega nahi; STOP aur watchdog phir bhi kaam karenge, to ye unsafe nahi hai, bas kaam nahi karega.

---

## 2. Kya fix hua (issue → fix → test)

### Perception / Localization

| # | Problem (pehle) | Fix (ab) | Tests |
|---|---|---|---|
| **F1** | **Safety hole:** robot ruka ho aur kisi sector mein ≥4 features hon, to sector 1.8 m tak FREE maana jaata tha. Saamne 0.4 m par texture wali deewar bhi FREE ho jaati. Chalte waqt clearance fixed 3.8 m tha, aur `ttc × 0.5` maanta tha ki speed 0.5 m/s hai | Ruke hue robot ke liye sirf **0.5 m creep zone** (grid ka ring 0). Chalte waqt clearance = **TTC × measured speed** (max 4 m). Speed naapi na gayi ho to aage kuch FREE nahi. Hazard (OCCUPIED) marking kamzor nahi ki. Policy alag `SectorClearancePolicy` mein hai | `SectorClearancePolicyTest` (naya), `StationaryPerceptionBootstrapTest` (textured wall test naya; purani expectation comment ke saath badli) |
| **F2** | **ZUPT bug:** accel ≈ 0 aur gyro ≈ 0 ko "ruka hua" maana jaata tha. Constant speed par seedha chalte waqt bhi pose ruk jaata tha | ZUPT sirf tab lagta hai jab **aakhri command STOP ho (≥300 ms pehle)** aur vision ya IMU bhi kahe ki robot ruka hai. Command pata na ho to kabhi zero nahi hota. Landscape mount ke liye az bhi gina | `PoseComplementaryFilterTest`: constant-speed driving mein pose badhta rahe; stop + no flow par pose fixed rahe |
| **F10** | **Odometry andaze par thi:** ground distance 1.8 m maan li jaati thi, 0.20 m/s ki fake "crawl", aur turn karte waqt nakli `deltaX` | **Ground-plane odometry:** floor points se Z = h / tan(declination), aur forward step = median(Z_prev − Z_curr), MAD se outlier hataake. Naap na ho sake to translation = 0 aur confidence = 0. Koi fake motion nahi | `VisualMotionEstimatorTest`: h = 0.15 m par 3 cm step 15% ke andar; no ground points → 0 aur conf 0; turning mein fake step nahi |

### Settings / Safety / UI

| # | Problem | Fix | Tests |
|---|---|---|---|
| **F3** | Camera height 0.95 m, HFOV 68° aur VFOV 52° hardcoded the (mine-site values). Chhote rover par distance 4× se zyada galat | Settings mein naye fields: `cameraHeightM` (default 0.20), mount pitch, HFOV/VFOV override (0 = auto, Camera2 se), track width, pivot PWM, performance profile. Naya card **"ROVER GEOMETRY & CAMERA MOUNT"**. Height save na ho tab tak **"⚠ CAMERA HEIGHT NOT CALIBRATED"** warning dikhti hai. `DistanceEstimator` ab ground-plane estimate ko priority deta hai | `DistanceEstimatorGeometryTest`, `NodeSettingsGeometryTest` |
| **F6** | YOLO detections sirf UI tak jaate the; safety/nav unhe nahi dekhte the | `NavigationSafetyGate` (jo manual commands bhi check karta hai) ab rover ke aage ke corridor mein YOLO objects dekhta hai. `d_stop = 0.30 + v·0.5 + v²/(2·0.5)`, aur person ho to +0.30 m. `d_stop` ke andar forward STOP; `2·d_stop` ke andar SLOW. Reverse aur jagah par ghoomna allowed. Speed kabhi badhti nahi, aur E-stop sabse upar rehta hai | `SemanticSafetyGateTest` (15 tests) |
| **F7** | Mi 11X ka ADB kharab hai, isliye logs nikaalne ka koi raasta nahi tha | **Logs tab → "EXPORT / SHARE LOGS"** button. File banta hai aur Android share sheet khulti hai (WhatsApp, Drive, email). Header mein app version, device, settings aur geometry hote hain; **password/token nahi**. Logbook 300 → 2000 entries | `LogExportTest` |
| **F11** | `PerformanceProfile` (Lite/Power) bana hua tha par use nahi hota tha | Settings mein Lite/Balanced/Power chips. AI rate: Lite 2 Hz, Balanced 4 Hz (pehle jaisa), Power 10 Hz | `NodeSettingsGeometryTest` |

### Motion / Transport / Firmware

| # | Problem | Fix | Tests |
|---|---|---|---|
| **F5** | (v, ω) ko alag-alag commands mein toda jaata tha: arc ka ω gir jaata tha (zig-zag), aur TURN ka value ignore hota tha. Pivot par PWM ~20 tha, jo deadband 45 se neeche hai, isliye zameen par atak jaata tha | **Naya `DRIVE{v, w, ttl_ms, seq}`** command; poori motion ek frame mein jaati hai. Motion ho to har 150 ms par refresh. Firmware mein: **ttl expiry** (refresh na aaye to stop), **pivot min PWM** (default 100, CONFIG se tune), **slew limit** (start/accelerate dheere, STOP/ESTOP turant), aur **`CONFIG`** command (track width, pivot PWM). Manual **64/128/255 PWM pehle jaisa** hai. Saare legacy commands chalte rahenge | `DriveProtocolAndSenderTest` (naya), `ManualSpeedMappingTest`, `TransportAndProtocolTest` |
| **F4** | Track width app mein 0.35 aur firmware mein 0.20 tha | Ab firmware hi source of truth hai (wheel split wahan hota hai). App settings se value CONFIG ke through har connect par jaati hai. **Asli naap abhi bhi tumse chahiye** (default 0.20) | `MotionControlAndKinematicsTest` |
| **F8** | Camera frame ko analysis ke time ka timestamp milta tha, exposure ka nahi | Ab `imageInfo.timestamp`, agar wo `elapsedRealtimeNanos` ke 1 s ke andar ho; warna purana tareeka | `CameraFrameTimestampTest` (naya) |
| **F9** | Har command par `[MOTOR_DIAG]` print USB ke NDJSON stream ko gandha karta tha | `#define MOTOR_DEBUG 0`. Boot, Wi-Fi, WATCHDOG aur CONFIG lines rakhi hain | (firmware, compile nahi hua) |
| **N1** | Odometry ruk jaaye to rover goal ki taraf hamesha chalta reh sakta tha | **Stall guard:** autonomous forward >2.5 s aur pose <5 cm hila → STOP, goal clear, `ODOMETRY_STALLED`. Manual par koi asar nahi | `OdometryStallAndFrontierTest` |
| **N2** | Goal ke beech UNCERTAIN cells hon to path fail ho jaata | **Frontier creep:** goal tak jaane wale raaste ke sabse door reachable FREE cell tak 0.12 m/s par jaata hai aur har tick re-plan karta hai. UNCERTAIN cell kabhi traversable nahi. Aage progress na ho to `WAITING_FOR_PERCEPTION` | `OdometryStallAndFrontierTest`, `GoalAndPlanningTest` |

### Integration ke dauraan mile 5 naye bugs (fixed)

| # | Bug | Fix |
|---|---|---|
| **E1** | **Pure-pursuit bug (V1 mein pehle se tha):** lookahead waypoint path ke shuru se dhoondha jaata tha. Rover 0.3 m se aage nikal jaaye aur path re-plan na ho, to **peeche wala start point** target ban jaata aur rover jagah par ulta ghoomne lagta tha. Ye autonomous mode ke "ajeeb ghoomne" ki wajah ho sakti hai | `DifferentialDriveController`: pose ko path par project karke sirf aage ke waypoints. 2 regression tests |
| **E2** | Camera pitch do baar jud sakta tha (mount pitch + uncalibrated IMU pitch) odometry mein, kyunki DistanceEstimator alag rule use karta tha | Odometry ab DistanceEstimator ka hi rule use karti hai (`effectiveCameraPitchDeg`) |
| **E3** | Grid: hazard ke saamne wale cells FREE mark ho jaate the, chahe hazard ki range sirf andaza ho | Naya flag `hazardRangeMeasured`. Range measured ho tabhi saamne FREE. Naya test |
| **E4** | **Firmware mein E-stop latch tha hi nahi** (README mein likha tha ki hai). EMERGENCY_STOP ke baad agla MOVE command motor chala deta tha | Ab EMERGENCY_STOP latch karta hai. CLEAR_ESTOP tak saari motion reject hoti hai. App restart ke baad latch dikhe to app khud E-stop state mein aa jaata hai (edge-triggered, taaki clear ke baad dobara trigger na ho) |
| **E5** | Purana firmware parser `5.0E-4` ko `5.0` padh leta tha (chhoti value 10,000× badi) | App ab fixed-point (`0.0005`) bhejta hai; firmware `strtof` use karta hai |

---

## 3. Tumhe kya alag dikhega (behaviour changes)

1. **Ruka hua robot ab door ka goal accept nahi karega.** Sirf ~0.5–0.7 m tak ka "creep zone" FREE hota hai. Ye jaan-boojhkar kiya hai ("UNKNOWN IS NOT SAFE"). Aage jaane ke liye robot ko dheere chalkar speed naapni padegi.
2. **Camera height calibrate kiye bina** measured speed aur clearance **nahi** milenge, to autonomous mode bahut restrictive rahega. Settings mein phone ki floor se height (camera lens tak) daalo aur Save karo.
3. **Pivot turn ab tez hoga.** Pivot ka min PWM 100 hai, pehle ~20–45 tha aur atak jaata tha. Agar bahut tez ghoome ya overshoot kare, to Settings mein **Pivot min PWM** 70–90 karke dekho.
4. **Start smooth hoga** (slew ramp ~0.2 s mein 0 se 255). STOP abhi bhi turant hai.
5. **E-stop ab latch hota hai.** ESTOP ke baad "CLEAR E-STOP" dabana padega, tabhi rover chalega.
6. Phone >0.5 s ke liye atak jaaye (Wi-Fi lag ya app freeze) to rover **khud ruk jaayega** (DRIVE ttl). Ye sahi behaviour hai.

---

## 4. Flash + install order

1. **Firmware pehle:** Arduino IDE se `Robo Brain Restored/esp32_controller/firmware/firmware.ino` kholo, ESP32 board select karo, aur Upload karo.
   - Code `ledcWrite(pin, duty)` use karta hai, jo arduino-esp32 **core 3.x** ka API hai, aur purane code mein bhi yahi tha.
   - Compile error aaye to poora error text mujhe bhejo.
2. Serial Monitor (115200) par `[CONFIG] ...` line dikhni chahiye jab app connect ho. `[MOTOR_DIAG]` lines ab nahi aayengi.
3. Phir APK install karo: `releases/v1-fixes-1/app-debug.apk`.
   - Wi-Fi/USB ADB nahi hai, to APK phone par copy karke file manager se install karo.
   - Debug package `com.minesafety.roboeye.debug` hai; purana debug app update ho jaayega.
4. App → Settings → **ROVER GEOMETRY & CAMERA MOUNT** mein ye bharo: camera height (m), tilt (neeche = +), track width (pahiye ke center se center). Phir Save.

---

## 5. Physical test checklist (sirf tum karoge — maine kuch bhi "passed" nahi maana)

| Gate | Test | Pass kab |
|---|---|---|
| **G1** (bench, **pahiye hawa mein**) | Manual Slow/Normal/Fast | PWM 64/128/255 pehle jaisa (ya speed pehle jaisi lage) |
| | Arc left/right | Dono pahiye alag speed par, zig-zag nahi |
| | Pivot left/right | Ghoome, ruke nahi. Bahut tez ho to Pivot PWM kam karo |
| | ESTOP | Turant ruke; CLEAR ke bina na chale |
| | Phone hotspot band karo | ≤1.5 s mein ruke |
| **G2** | Height/tilt daalo; ek cheez 1 m aur 2 m par rakho | App ki estimated distance ±20% ke andar |
| **G3** (motor band / pahiye hawa mein) | 0.4 m aage deewar | Autonomous 1.5 m goal **reject** ho |
| **G4** (zameen, sabse dheemi speed, haath ESTOP par) | +1 m goal | Kitna chala, kahan ruka (tape se naapo). Ajeeb ghoomna (E1) band hona chahiye |
| **G5** | Insaan raaste mein | Rover dheema ho ya ruke |

Har test ke baad **Logs → EXPORT / SHARE LOGS** se file mujhe bhejo. Usse main asli data dekh paunga.

---

## 6. Kya NAHI kiya (aur kyun)

| Item | Wajah |
|---|---|
| `RoboEyeController` (1200+ lines, god object) ka refactor | Integration tests nahi hain. Bina physical test ke itna bada refactor risky hai. Physical gates pass hone ke baad karenge |
| UNCERTAIN **goal** cell accept karna | Safety rule ("unknown is not safe") ka faisla hai, **tumhe decide karna hai**. Abhi goal cell FREE hona chahiye; beech ke UNCERTAIN cells ke liye frontier creep (N2) hai |
| Uncalibrated height par safety gate mein extra margin | Abhi sirf UI warning hai. Agar phone 0.20 m se neeche laga hai to YOLO distances zyada aayengi, yaani kam safe. **Pehle height calibrate karo.** Chaho to agle round mein uncalibrated hone par speed cap laga dunga |
| CONFIG ko ESP32 NVS mein save karna | Abhi sirf RAM mein. App har connect par dobara bhejta hai, to zaroorat nahi padi |
| `WifiTransport.sendCommand` / `UsbTransport.sendCommand` ko DRIVE par laana | Main path `RoverCommandSender` hai aur wo DRIVE use karta hai. Ye do purane helper rarely use hote hain |
| RANSAC model ko floor flow ke liye sudhaarna | Agar real scenes mein ≥6 floor points nahi milte to odometry kam chalegi. Iska pata **G4 logs** se chalega |

---

## 7. Badli hui files

**App main:**
- `bridge/BridgeCodec.kt`
- `core/{RoboEyeController, SettingsStore, Logbook, config/RoverBrainConfig, model/SensorStates, model/CameraGeometry (naya)}.kt`
- `esp32/transport/{Usb,Wifi}Transport.kt`
- `fusion/VisualFreeSpaceEvidence.kt`
- `localization/{PoseComplementaryFilter, VisualInertialLocalizer, VisualMotionEstimator}.kt`
- `nav/{AutonomousNavigator, control/DifferentialDriveController, model/WorldObject, planner/AStarGridPlanner, safety/NavigationSafetyGate, transport/RoverCommandSender}.kt`
- `perception/DistanceEstimator.kt`
- `sensors/CameraController.kt`
- `ui/{RoboEyeScreen, RoboEyeViewModel}.kt`
- `vision/{GeometricVisionPipeline, LocalVisualOccupancyGrid}.kt`
- `AndroidManifest.xml`
- `res/xml/file_paths.xml` (naya)

**Firmware:** `esp32_controller/firmware/{rover_esp32_firmware.ino, config.h}`, `esp32_controller/README.md` (protocol 1.1 spec)

**Naye tests:** `DriveProtocolAndSenderTest`, `OdometryStallAndFrontierTest`, `SemanticSafetyGateTest`, `SectorClearancePolicyTest`, `DistanceEstimatorGeometryTest`, `NodeSettingsGeometryTest`, `LogExportTest`, `CameraFrameTimestampTest`, aur purani test files mein naye cases.

Total diff (line endings ignore karke): ~+3300 / −540 lines.
