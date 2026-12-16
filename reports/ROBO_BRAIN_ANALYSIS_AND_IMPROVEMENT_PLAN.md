# Robo Brain — Poora System Analysis aur Improvement Plan

**Date:** 13 December 2026
**Analyse kiya gaya:** `Robo Brain Restored/` (main app + `esp32_controller/firmware`), context ke liye `ROVER Brain APP/`, `reports/`, `ROBO_BRAIN_MASTER_CONTEXT.md`
**Primary test device:** Mi 11X (Snapdragon 870)

> Note: Ye report sirf code padhkar banayi gayi hai. Maine app build nahi kiya aur phone par run nahi kiya. Jahan bhi speed/FPS ke numbers diye hain, wo **target** hain — Mi 11X par naape nahi gaye. Unhe app mein pehle se maujood `DeviceBenchmarkSession` se naapna hoga.

---

## 1. Abhi system kaise kaam karta hai (short mein)

```
Camera (Y-plane) → Shi-Tomasi features → Lucas-Kanade optical flow → RANSAC → IMU rotation compensation
  → FOE + TTC (takrane ka time) → 3 sector × 4 ring occupancy grid → 24×24 local map (0.25 m)
  → A* planner → pure-pursuit controller → Arbiter → Safety Gate → RoverCommandSender → Wi-Fi TCP → ESP32 → TB6612FNG

YOLO26n (TFLite, ~4 Hz) → ByteTracker → distance ka andaza → sirf UI / telemetry  ← (navigation tak nahi pahunchta!)
```

Architecture ka structure accha hai (saaf layers, Arbiter, Safety Gate, "UNKNOWN IS NOT SAFE", 372 unit tests). Problem structure mein nahi hai — problem ye hai ki **robot ko asal mein distance (depth) pata hi nahi chalti, aur AI vision navigation se juda hi nahi hai.**

---

## 2. "Theek se kaam nahi kar raha" — asli wajah (seriousness ke order mein)

### 🔴 2.1 YOLO se detect hue objects navigation mein use hi nahi hote
- `RoboEyeController.kt:955-975` mein YOLO tracks ko `semanticObjects` banakar `NavigationWorldModel` mein daala jaata hai.
- Lekin `AStarGridPlanner`, `LocalObstacleAvoidance`, `PathValidator`, `NavigationSafetyGate` — **koi bhi `semanticObjects` nahi padhta** (grep karke confirm kiya). Ye sirf UI aur backend telemetry (`TelemetryAssembler`) mein jaate hain.
- **Result:** Saamne insaan, kursi ya dabba YOLO ko dikh bhi jaaye, tab bhi robot uske liye na rukega na mudega. "AI vision se chalna" abhi sirf optical flow ke bharose hai.

### 🔴 2.2 Optical flow se ruki hui cheezon ki distance nahi milti + ek safety hole
- TTC/FOE sirf tab kaam karta hai jab robot **chal raha ho**. Rukne par flow ≈ 0 hota hai, isliye distance ka koi andaza nahi.
- Isko fix karne ke liye Phase 3E.2 mein "stationary bootstrap" add kiya gaya (`GeometricVisionPipeline.kt:220-257`): agar robot ruka hai aur kisi sector mein ≥4 features dikh rahe hain, to us sector ko **1.8 m tak FREE** maan liya jaata hai (kyunki TTC null hai → risk SAFE).
- **Ye khatarnak hai:** Agar 40 cm aage texture wali deewar ya dabba hai, to us par bhi features milenge → sector "1.8 m tak saaf" mark hoga → planner goal accept karega → robot seedha takrayega. Features dikhne ka matlab "raasta saaf hai" nahi hota.
- Saath hi `computeSectorClearanceM` (line 207-212) mein distance asal mein naapi nahi jaati, balki risk level se fixed numbers (3.8 / 1.8 / 0.8 m) diye jaate hain.

### 🔴 2.3 Pose (robot kahan hai) ka scale andaze par hai + ZUPT bug
- `VisualMotionEstimator.kt`: aage badhne ki distance `nominalGroundDistanceM = 1.80f` maankar nikaali jaati hai, aur kuch na mile to **`0.20f` m/s "nominal crawl"** maan liya jaata hai. Matlab ye measurement nahi, guess hai. Monocular camera se asli scale milta hi nahi.
- **ZUPT bug** (`PoseComplementaryFilter.kt:40-43` aur `80-83`): agar gyro < 2°/s hai aur linear accel (ax, ay) < 0.15 m/s² hai, to robot ko "ruka hua" maankar **translation ko zero kar diya jaata hai**.
  - Accelerometer **constant speed** nahi pakad sakta, sirf speed ka badalna pakadta hai. Flat floor par robot ek jaisi speed se seedha chale to accel ≈ 0 aur gyro ≈ 0 → ZUPT lagta hai → **pose aage badhna band ho jaata hai** → robot ko lagta hai goal tak nahi pahuncha → chalta hi rehta hai / overshoot karta hai.
  - Landscape mount mein robot ka "aage" phone ka **Z** axis hai, lekin ZUPT sirf ax, ay dekhta hai.
  - Motor ke vibration se accel kabhi 0.15 ke upar, kabhi neeche jaata hai → pose ka behaviour random lagta hai.

### 🔴 2.4 Arc (mudte hue aage chalna) command ESP32 tak pahunchte-pahunchte toot jaati hai
- `DifferentialDriveController` sahi (v, ω) nikaalta hai — ARC_LEFT / ARC_RIGHT.
- Lekin `RoverCommandSender.kt:76-85` isko sirf 4 discrete commands mein badal deta hai:
  - |ω| ≤ 0.2 → `MOVE_FORWARD` (ω phenk diya)
  - |ω| > 0.2 → `TURN_LEFT/RIGHT` (v phenk diya)
- Firmware (`rover_esp32_firmware.ino:439-449`) `TURN_LEFT/RIGHT` par value ignore karke **hamesha jagah par 0.8 rad/s pivot** karta hai.
- Pivot par wheel speed = 0.8 × 0.10 = 0.08 m/s → PWM ≈ 20 → deadband ki wajah se **PWM 45**. Zameen par skid-steer pivot ke liye ye aksar kam hota hai → **motor gungunati hai, robot ghoomta nahi** (bench par wheels hawa mein the tab theek dikha tha).
- Result: raasta smooth nahi hota, zig-zag hota hai: aage → rukkar ghoomo → aage.
- Firmware mein `STEER` command pehle se hai, lekin app usko kabhi bhejta nahi.

### 🟠 2.5 Robot ke geometry parameters aapas mein match nahi karte
| Parameter | App | Firmware / Asal |
|---|---|---|
| Track width | `0.35 m` (`DifferentialDriveController`, `NavigationWorldModel.roverWidthM`) | `0.20 m` (`config.h ROVER_TRACK_WIDTH_M`) |
| Camera height | **`0.95 m` hardcoded** (`RoboEyeController.kt:377`, `DistanceEstimator` default) | Chhote robot par phone shayad 0.10-0.25 m par hai |
| HFOV/VFOV | `68° / 52°` hardcoded (`RoboEyeController.kt:375-376`) | `HardwareCapabilityManager.calculateHfovDeg()` asli FOV nikaalta hai, par use nahi hota |
| Max speed | App 0.35 m/s | Firmware `1.0 m/s = PWM 255` (bina calibration ke maan liya gaya) |

- Camera height 0.95 m hone se YOLO object ki ground-plane distance **kai guna zyada** aati hai.
- `DistanceEstimator` ke size priors mine-site ke liye hain (insaan 1.7 m, gaadi 2.4 m). Ghar/lab robot ke liye kursi, bottle, darwaza, joota jaisi cheezon ke priors chahiye.
- Master context mein likhe motor pins (`PWMA=18…`) aur `config.h` ke pins (`LEFT_PWM=19, RIGHT_PWM=23…`) alag hain — document purana hai, `config.h` ko hi sahi maanein.

### 🟠 2.6 Motors open-loop hain, koi feedback nahi
- `ENABLE_WHEEL_ENCODER = false` (`config.cpp:15`). PWM bheja jaata hai, lekin wheel asal mein kitna ghooma, ye pata nahi.
- Battery voltage girne, floor badalne ya dono motors alag hone par robot seedha nahi chalega, aur software ko pata bhi nahi chalega.

### 🟡 2.7 Lite / Power mode sirf kaagaz par hai
- `core/config/RoverBrainConfig.kt` mein `PerformanceProfile` (LOW_END / BALANCED / HIGH_PERFORMANCE) bana hai, lekin **kahin use nahi hota** — `RoverBrainConfig()` default `LOW_END` ke saath sirf `SafetyController` mein banta hai.
- YOLO hamesha 640 input par chalta hai aur perception ~4 Hz par capped hai (`CameraController.maxPerceptionHz = 4.0f`). Mi 11X ki power use nahi ho rahi, aur kamzor phone ke liye 640 bhaari hai.

### 🟡 2.8 Chhoti lekin asar wali baatein
- **Timestamp:** `CameraController` mein frame ka timestamp `elapsedRealtimeNanos()` se analysis ke time liya jaata hai, sensor ke exposure timestamp (`image.imageInfo.timestamp`) se nahi. Isse IMU-camera sync mein 20-60 ms ki galti aa sakti hai, jo rotation compensation bigaadti hai.
- **Perception ke liye har baar `image.toBitmap()`** → har frame par nayi allocation aur GC ka pressure.
- **Firmware mein har command par `Serial.printf("[MOTOR_DIAG] …")`** → USB-Serial transport par ye lines NDJSON stream mein mil jaati hain (`linesRejected` badhta hai) aur loop slow hota hai. Inhe debug flag ke peeche rakhein.
- Geometric pipeline camera analyzer thread par synchronously chalta hai. Bhaari hone par frames drop honge — depth model add karte waqt isko alag thread par le jaana hoga.

---

## 3. Target: "Vision se chalne wala" robot kaisa hona chahiye

Robot ko teen sawaalon ke jawab chahiye:
1. **Saamne kya hai?** → Object detection (YOLO) ✅ pehle se hai
2. **Wo kitni door hai / floor kahan tak saaf hai?** → **Depth** ❌ ye missing hai — sabse bada gap
3. **Main kahan hoon aur kitna chala?** → **Metric odometry / SLAM** ❌ abhi andaze par hai

### 3.1 Suggested architecture

```
                    ┌────────────── Phone (Mi 11X) ──────────────┐
Camera 30fps ──┬──► Optical flow + IMU (har frame, halka)  ──► TTC emergency brake (rakhein)
               ├──► Depth model (5-10 Hz) ──► Ground-plane se metric scale ──► "Virtual laser scan"
               │                                                              │
               ├──► YOLO26n (10-15 Hz) ──► ByteTracker ──► bbox ka neeche wala  │
               │                         edge + depth se distance ──► class-wise inflation ┤
               │                                                              ▼
IMU (gyro) ────┼──────────────────────────────────────────►  Occupancy Grid (log-odds, rolling)
               │                                                              │
ESP32 encoders ┴──► Wheel odometry + gyro yaw (EKF) ──► Pose ─────────────────┤
                    (ARCore VIO agar supported ho)                              ▼
                                                         A* (global) + DWA/pure-pursuit (local)
                                                                              │
                                                          DRIVE{v, ω} ──► ESP32 PID ──► Motor
                    └─────────────────────────────────────────────┘
```

### 3.2 Depth — sabse zaroori upgrade
- **Model:** Depth Anything V2-Small ya **Depth Anything 3 Small**. Inke LiteRT/TFLite versions community ne banaye hain (litert-community, Qualcomm AI Hub). Dhyan rahe: Depth Anything 3 Small 896×504 input par Pixel 8a GPU par ~1.8 s per frame report hua hai — **real-time ke liye bahut slow.** Isliye chhota input (256-308 px) lein, Snapdragon 870 par GPU ya Qualcomm QNN/NNAPI delegate ke saath benchmark karein. Lite mode ke liye MiDaS-small (256) ya koi halka zero-shot depth model (jaise ZipDepth paper wala) dekhein.
- **Relative se metric depth (aasaan trick):** Monocular depth models relative depth dete hain. Aapko camera height (h) aur pitch (IMU se) pata hai → frame ke neeche wale hisse mein floor ke pixels ki asli distance geometry se nikalti hai (`d = h / tan(declination)`) → usse depth map ka scale/shift fit karein (least squares, har frame). Isse bina LiDAR ke metric depth mil jaati hai.
- **Virtual laser scan:** Depth map ke har column mein floor se upar (jaise 3 cm se robot ki height tak) sabse paas wala pixel = us bearing par obstacle ki distance. Ye 2D LiDAR jaisa scan banta hai → seedha occupancy grid mein ray-casting (raaste ke cells FREE, aakhri cell OCCUPIED). Isse abhi ka 12-cell polar grid bahut behtar ho jaayega.
- **Stationary bootstrap ki zaroorat khatam ho jaayegi**, kyunki depth ruke hue robot par bhi kaam karti hai.

### 3.3 YOLO ko navigation se jodein
- Har track ki distance: bbox ke neeche wale edge ke pixel ki metric depth (ya sahi camera height ke saath ground-plane formula).
- Map mein class-wise inflation: `person` = dynamic, bada margin (0.5 m), map mein permanent nahi (decay tez); static cheezein = chhota margin.
- `NavigationSafetyGate` mein rule: raaste ke corridor mein X m ke andar `person` ho → speed kam karo ya ruko.

### 3.4 Localization — teen options (suggested order)
1. **Wheel encoders + gyro (sabse bharosemand, sabse sasta)** — ground robot ke liye yahi standard hai. Encoder wali N20/TT motor (~₹300-600) lagayein. Firmware mein scaffolding pehle se hai (`sensors/wheel_encoder.*`, pins 34/35/36/39). Distance encoder se, yaw gyro se → EKF. Isse asli metric pose milega.
2. **ARCore Motion Tracking (agar Mi 11X supported hai)** — Google ka VIO, metric 6DoF pose aur Depth API deta hai. Mujhe Mi 11X / Poco F3 ARCore list mein confirm nahi mila — **check karne ka tareeka:** Play Store mein "Google Play Services for AR" install hota hai ya nahi. Dhyan rahe: ARCore haath mein pakde phone ke liye bana hai, kam texture wale floor aur neeche jhuke camera par tracking kho sakta hai.
3. **ORB-SLAM3 ("SLAM 3")** — Lynx ne iska Android/Qualcomm version open-source kiya hai (C++/NDK). Ye bhaari hai, monocular mode mein scale ki wahi problem hai, aur integration mein kaafi mehnat lagegi. **Sirf Power mode mein, Phase 4 ke baad** loop closure / bade map ke liye sochein. Pehle encoders lagayein — SLAM bhi unke saath bahut better chalta hai.

### 3.5 Needle 3 kahan fit hota hai
- Cactus Compute ka Needle (v3, ~8-29 MB) ek **tool-calling** model hai — text/awaaz ko function call mein badalta hai. Ye **vision ya navigation nahi karta.**
- Sahi use: voice/text command layer — "1 meter aage jao" → `setGoal(1.0, 0)`, "ruk jao" → `triggerEmergencyStop()`, "left mudo" → `turn(90)`. Isko Arbiter + Safety Gate ke peeche hi rakhein, taaki LLM kabhi safety bypass na kar sake.
- Offline, chhota, phone par chalta hai — Power aur Lite dono modes mein chal sakta hai. Priority kam hai (Phase 5).

---

## 4. Lite mode vs Power mode (suggested settings)

`PerformanceProfile` ko asal mein lagu karein: app start hone par `HardwareCapabilityManager` se device tier pehchaanein, Settings mein manual override dein.

| Cheez | Lite mode (Redmi 6A jaise) | Power mode (Mi 11X / SD870) |
|---|---|---|
| Camera analysis | 640×360 @ 10-15 fps | 1280×720 capture, 640×360 analysis @ 30 fps |
| Optical flow + TTC | ✅ (emergency brake) | ✅ |
| YOLO26n | 320 input, CPU XNNPACK, 2-3 Hz | 640 (ya 480) input, GPU/NNAPI, 10-15 Hz |
| Depth model | Band, ya MiDaS-small 256 @ 1-2 Hz | DA-V2/DA3-Small ~256-308 input, GPU/QNN, 5-10 Hz |
| Odometry | Encoder + gyro | Encoder + gyro (+ ARCore agar supported) |
| Map | 6 m × 6 m, 0.25 m cell | 12 m × 12 m rolling, 0.10 m cell |
| Local planner | Pure-pursuit | DWA (kai v,ω trajectories ko score karein) |
| Needle voice | Optional | ✅ |

Saare numbers **target** hain — har change ke baad `DeviceBenchmarkSession` se latency (p50/p95), FPS aur phone ka temperature naapein. SD870 lambe run par throttle karta hai, isliye 10 minute ka sustained test zaroor karein.

---

## 5. Roadmap (priority ke hisaab se)

### Phase 0 — Turant fix karne wale bugs (1-3 din, bina naye hardware ke)
1. **ZUPT fix karein** (`PoseComplementaryFilter.kt`): "accel ≈ 0" ko "ruka hua" na maanein. Ruka hua tabhi maanein jab **aakhri bheji gayi motor command STOP ho** aur visual flow bhi ≈ 0 ho (baad mein encoder = 0).
2. **`DRIVE {v, ω}` command add karein:** `RoverCommandSender` ek hi command mein v aur ω bheje. Firmware mein `applyMotion(v, ω)` pehle se hai — bas naya command case add karna hai. Saath mein:
   - pivot ke liye alag minimum PWM (jaise 90-110, zameen par test karke tay karein)
   - firmware mein `ROVER_TRACK_WIDTH_M` aur app mein `trackWidthM` ek hi asli value par (robot naapein)
3. **Stationary bootstrap ko safe karein:** Bina asli depth ke kisi sector ko 1.8 m tak FREE na maanein. Zyada se zyada 0.5 m ka "creep zone" dein, aur creep speed bahut kam rakhein.
4. **Camera parameters Settings mein le jaayein:** `cameraHeightM`, mount pitch, aur FOV `HardwareCapabilityManager` se. `RoboEyeController.kt:375-377` ki hardcoded values hatayein.
5. **YOLO → Safety Gate:** Koi track robot ke corridor (±track width/2 + margin) mein X m ke andar ho → slow/stop. Isse pehli baar AI vision robot ki chaal par asar daalega.
6. **Camera ka sensor timestamp** (`image.imageInfo.timestamp`) use karein.
7. Firmware debug prints ko `#define MOTOR_DEBUG` ke peeche rakhein.
8. Har fix ke saath unit test add karein (khaaskar: "constant speed par pose badhta rahe", "deewar 0.4 m par ho to bootstrap FREE na de").

### Phase 1 — Wheel encoders + closed-loop motor (hardware: encoder motor)
- Firmware: encoder ISR, har wheel par PID speed control (target m/s → PWM), telemetry mein `encL, encR, vL, vR` bhejein.
- App: `WheelOdometry` + gyro yaw → EKF → `LocalPose`. Visual motion ko sirf correction/sanity check ke liye rakhein.
- **Ground test:** 2 m seedha (tape se naapein), 90°/180° turn, 1 m × 1 m square mein chalakar wapas aana — starting point se error naapein.

### Phase 2 — Depth perception
- Depth model integrate karein (alag thread, mailbox pattern — `PerceptionMailbox` jaisa).
- Ground-plane se scale fitting → virtual laser scan → log-odds occupancy grid.
- YOLO tracks ki distance depth se nikaalein.
- Test: 0.3 / 0.6 / 1.0 / 2.0 m par dabba rakhein — estimated vs asli distance ki table banayein.

### Phase 3 — Lite / Power mode
- `PerformanceProfile` ko camera, YOLO input size, depth on/off, map size, planner se jodein.
- Auto-detect + Settings mein override, thermal throttling par Power → Lite apne aap gire.

### Phase 4 — Better navigation aur mapping
- DWA local planner, rolling bada map, frontier exploration ("khud raasta dhoondho" mode).
- ARCore (agar supported ho) ya ORB-SLAM3 (Power mode) se loop closure.

### Phase 5 — Needle 3 voice/text commands
- Limited function set (`go_forward(m)`, `turn(deg)`, `go_to(label)`, `stop()`), confidence gating, hamesha Arbiter ke through.

---

## 6. Optional lekin strong suggestion: ek sasta "safety net" sensor

Aapka goal "sirf vision" hai, aur upar ka plan usi ke hisaab se hai. Phir bhi, aage ek **VL53L1X ToF** (~₹300-500) ya HC-SR04 lagana sasta insurance hai: ye camera ke andhere, kaanch, safed deewar ya bahut paas wale (<20 cm) blind spot mein bhi kaam karta hai, aur ESP32 par seedha hard-stop kar sakta hai, phone hang ho jaaye tab bhi. Firmware mein `tof_sensor.*` aur `ultrasonic_sensor.*` ka scaffolding pehle se hai. Isko navigation ka hissa nahi, sirf aakhri safety layer maanein.

---

## 7. Sources (bahari)
- Depth Anything 3 Small LiteRT — https://huggingface.co/litert-community/Depth-Anything-3-Small , https://huggingface.co/mlboydaisuke/Depth-Anything-3-Small-LiteRT
- Qualcomm AI Hub Depth Anything V3 — https://aihub.qualcomm.com/mobile/models/depth_anything_v3
- ZipDepth (halka zero-shot depth) — https://arxiv.org/pdf/2607.08771
- Cactus Needle — https://raw.githubusercontent.com/cactus-compute/needle/master/README.md
- Lynx ORB-SLAM3 Android — https://hackaday.com/2025/08/27/lynx-r1-headset-makers-release-6dof-slam-solution-as-open-source
- ARCore supported devices — https://developers.google.com/ar/devices
