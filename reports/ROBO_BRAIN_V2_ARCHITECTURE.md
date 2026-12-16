# Robo Brain v2 — Agar Main Banata To Kaise Banata

> **Status: PARKED (2026-12-14).** User decision: abhi V1 ko hi incremental fixes se sudhaarna hai (dekho `CONTEXT.md` section 2 aur `HANDOFF.md`). Ye doc sirf future direction ke liye reference hai — abhi implement mat karo.

**Date:** 13 December 2026
**Constraint (aapki shart):** Koi naya hardware nahi. Sirf **phone (Mi 11X) ka camera + phone ka IMU + ESP32 + 2 motor**. Ultrasonic / ToF / encoder baad mein sirf accuracy badhane ke liye aayenge — system unke bina poora chalna chahiye.

> Note: Is doc mein jo FPS/latency likhe hain wo **target** hain, Mi 11X par naape nahi gaye. Research papers aur models ke claims maine unke abstracts/model cards se liye hain, khud verify nahi kiye.

---

## 0. Pehle ek sach: DJI asal mein kaise kaam karta hai

Aapki baat sahi hai ki DJI camera-based navigation ka best example hai. Lekin ek important detail:

- DJI drones **ek camera se nahi**, balki **stereo camera pairs** (do camera, insaan ki do aankhon jaise) se depth nikaalte hain. Saath mein **IMU** hota hai, aur kai models mein neeche ultrasonic/ToF bhi.
- Stereo se depth **geometry se seedha** milti hai — koi andaza nahi.
- **ActiveTrack** (follow karna) = object detection + tracking + ML, aur saath mein obstacle avoidance chalta rehta hai.

**Hamare paas ek hi camera hai (monocular).** Isliye hum DJI ko copy nahi kar sakte, lekin 2026 mein teen cheezein hain jo 2016 ke DJI ke paas nahi thi, aur jo ek camera ki kami poori kar sakti hain:

1. **Phone ka IMU + camera = Visual-Inertial Odometry (VIO).** Accelerometer se **asli scale (meter)** milta hai. ARCore aur ARKit yahi karte hain — ek camera se metric tracking.
2. **AI depth models** (Depth Anything V2/V3, distilled chhote models jaise ZipDepth) — ek photo se depth map.
3. **Ground robot ki khaas baat:** robot hamesha floor par hai, camera ki height fixed hai, aur gravity IMU se pata hai. Ye "ground-plane constraint" monocular ki scale problem ko bahut had tak solve kar deta hai. Drone ke paas ye advantage nahi hai — hamare paas hai.

Yani: **ek camera se bhi kaam ho sakta hai, agar in teeno ko sahi se combine karein.** Abhi ka code inme se kisi ko poori tarah use nahi karta.

---

## 1. Abhi ke structure mein basic problems (kyun "kharab" feel ho raha hai)

Aapka feel sahi hai. Problem individual bugs nahi, **design approach** hai:

| Problem | Kya hai abhi | Kyun dikkat hai |
|---|---|---|
| **Ye robot ka nahi, mine-safety app ka structure hai** | Package `com.minesafety.roboeye`, backend login, video upload, radar packets, FastAPI uplink, mine-site distance priors | Aadha code robot ke kaam ka hi nahi, aur jo zaroori hai wo isme dab gaya |
| **God object** | `RoboEyeController.kt` (1100 lines) sab kuch karta hai: camera, backend, YOLO, nav loop, transport | Kuch bhi badlo to sab kuch toot sakta hai |
| **Hand-written computer vision Kotlin mein** | Shi-Tomasi, Lucas-Kanade, RANSAC, FOE sab khud likhe Kotlin mein | Slow, bug-prone, aur OpenCV/ARCore jaise tested tools se kahin kamzor |
| **Depth ka koi source nahi** | Sirf optical flow TTC | Ruke robot ko kuch nahi dikhta, distance guess hoti hai |
| **Scale ka koi source nahi** | "1.8 m maan lo", "0.20 m/s maan lo" | Robot ko pata hi nahi wo kitna chala |
| **Patch par patch** | Bug aaya → special case (jaise "stationary bootstrap") | Har patch naya bug laata hai |
| **Data record/replay nahi** | Har test ke liye robot chalana padta hai | Debug karna bahut slow aur andaaze se |
| **Motor protocol** | `MOVE_FORWARD` / `TURN_LEFT` jaise discrete commands | Smooth control possible hi nahi |

**Kya bachane laayak hai:** ESP32 firmware ka base + `WifiTransport`, `Yolo26Detector` + `ByteTracker`, Arbiter/Safety Gate ka concept ("UNKNOWN IS NOT SAFE"), aur unit test ki aadat. Baaki ko main naye structure mein dobara banata.

---

## 2. Design principles (main inhi rules par banata)

1. **Phone = dimaag, ESP32 = sirf muscles.** ESP32 sirf `DRIVE{v, ω}` le, motors chalaaye, watchdog rakhe. Koi decision ESP32 par nahi.
2. **Pehiya dobara mat banao.** Heavy CV ke liye OpenCV (C++/NDK), tracking ke liye ARCore/open-source VIO, AI ke liye LiteRT (TFLite) GPU/Qualcomm delegate. Hand-written Kotlin CV nahi.
3. **Har cheez timestamped message hai.** Camera frame, IMU sample, depth map, pose, command — sab par sensor ka timestamp. Modules ek "bus" par messages bhejte hain (ROS jaisa concept, bina ROS ke).
4. **Flight recorder sabse pehle.** Har run ka camera + IMU + commands + outputs record ho. Laptop par replay karke algorithm tune karo — robot chalaye bina. (Tesla, Skydio, DJI sab data-driven hain.)
5. **Software se calibration.** Camera height, tilt, FOV, motor ki speed — sab app khud naape (calibration wizard), hardcode nahi.
6. **Safety alag aur simple.** Ek chhota, independent safety loop jo sirf "saamne kuch paas hai? → ruko" dekhe. Baaki sara smart system fail ho jaaye tab bhi ye chale.
7. **Capabilities step-by-step.** Pehle "takraye bina ghoomna", phir "follow karna", phir "map aur goal". Har step khud mein useful ho.

---

## 3. Naya architecture

```
┌──────────────────────────────── PHONE (Mi 11X) ────────────────────────────────┐
│                                                                                 │
│  SENSORS (HAL)            Camera 30 fps (ultrawide agar mile) │ IMU 200 Hz      │
│        │                                 │                          │           │
│        ▼                                 ▼                          ▼           │
│  ┌─────────── FAST BRAIN (har frame, 30 Hz) ───────────┐                        │
│  │ VIO: camera + IMU → metric pose (x, y, yaw)         │◄── Motor model prior   │
│  │  (ARCore → ya OpenVINS/XRSLAM NDK → ya fallback)    │    (bheje gaye v,ω)    │
│  │ Ground-plane: gravity + camera height → scale check │                        │
│  └──────────────────────────┬──────────────────────────┘                        │
│                             │ pose                                              │
│  ┌──────── PERCEPTION (async, 5-15 Hz, GPU/NPU) ───────┐                        │
│  │ Depth model → metric align (floor + VIO points)     │                        │
│  │ Floor/drivable segmentation                         │                        │
│  │ YOLO26n + ByteTracker (people, objects)             │                        │
│  └──────────────────────────┬──────────────────────────┘                        │
│                             ▼                                                   │
│  ┌──────────────── WORLD MODEL ────────────────────────┐                        │
│  │ Virtual laser scan → Occupancy grid (log-odds)      │                        │
│  │ Semantic layer (person, chair, door… map par)       │                        │
│  │ Topological graph (keyframes → "ghar wapas jao")    │                        │
│  └──────────────────────────┬──────────────────────────┘                        │
│                             ▼                                                   │
│  ┌──────────────── BEHAVIOURS (Behaviour Tree) ────────┐   ┌── SLOW BRAIN ──┐   │
│  │ Wander-Avoid │ Follow-Me │ GoTo │ Explore │ Home    │◄──│ Needle 3 (voice │   │
│  │ Global: A*   Local: DWA/MPPI (motor model ke saath) │   │ → function)     │   │
│  └──────────────────────────┬──────────────────────────┘   │ Small VLM 0.5Hz │   │
│                             ▼                              │ (Power mode)    │   │
│  ┌──────── SAFETY LOOP (independent, 30 Hz) ───────────┐   └─────────────────┘   │
│  │ Depth/flow mein X cm ke andar kuch? → STOP          │                        │
│  │ Tilt, stale data, link lost → STOP                  │                        │
│  └──────────────────────────┬──────────────────────────┘                        │
│        FLIGHT RECORDER ◄────┴──── (sab kuch record)                             │
└─────────────────────────────┼───────────────────────────────────────────────────┘
                              │ DRIVE{v, ω, seq} @ 20 Hz  (Wi-Fi TCP / USB)
                              ▼
                  ESP32: v,ω → left/right PWM (calibrated table) + 300 ms watchdog
```

### 3.1 Fast brain — "Main kahan hoon?" (bina encoder ke)

Encoder ki jagah teen software sources:

1. **VIO (camera + phone IMU):** Accelerometer se metric scale milta hai — monocular ki sabse badi kami yahin poori hoti hai.
   - **Option A — ARCore:** Best quality, Google ka tested. Pehle check karein Mi 11X support karta hai ya nahi ("Google Play Services for AR" Play Store se install hota hai ya nahi). Dikkat: ARCore haath ke phone ke liye bana hai — low-texture floor par aur sirf sapaat chalne par kabhi tracking kho sakta hai.
   - **Option B — Open-source monocular VIO via NDK:** XRSLAM (OpenXRLab) Android support claim karta hai; VINS-Mono/OpenVINS ko port kiya ja sakta hai. Zyada mehnat, lekin poora control.
   - **Option C — Abhi wala custom estimator, theek karke:** sirf fallback / Lite mode ke liye.
2. **Ground-plane constraint:** Camera height + gravity direction pata hai → floor ke points ki asli distance geometry se nikalti hai. Ye VIO ke scale ko check aur correct karta hai. Ground robot ke liye bahut powerful hai.
3. **Motor model = prediction prior (measurement nahi):** Calibration mein naapa jaaye ki kis PWM par kitni speed aur kitna turn hota hai (shuru mein tape se, baad mein VIO se). Phir har bheji gayi `DRIVE{v, ω}` se "expected motion" pata hota hai → EKF mein sirf **prediction** ki tarah, badi uncertainty ke saath. Ise kabhi measured displacement nahi maana jaayega. Camera andha ho (white wall) to pose ka confidence girta jaayega, aur kuch hi second baad safety supervisor robot rok dega.

> Ground robot ka ek known issue: sirf seedha constant speed chalne par monocular VIO ka scale weak ho jaata hai. Ground-plane + motor model dono isi problem ke liye hain.

### 3.2 Perception — "Saamne kya hai aur kitni door?"

1. **Depth model** (5-15 Hz, GPU/NPU): Depth Anything V2-Small ya koi distilled chhota model (jaise ZipDepth, ~6M params). Bade input wale Depth Anything 3 phone par slow hain (Pixel 8a par ~1.8 s report hua), isliye chhota input aur benchmark zaroori.
2. **Relative → metric depth:** AI depth ka scale galat hota hai. Use teen cheezon se fix karo: floor pixels ki geometric distance, VIO ke sparse 3D points, aur pichle frame ki consistency. (Ye "heavy model kabhi-kabhi, halka model har frame" wala idea AsyncMDE jaisi research mein bhi hai.)
3. **Floor / drivable area:** Depth + gravity se pata chalta hai kaunse pixels flat floor hain. Floor ki boundary = obstacle ki shuruaat. Indoor robot ke liye ye sabse robust signal hai — bina object ka naam jaane kaam karta hai.
4. **Virtual laser scan:** Har image column mein floor ke upar sabse paas wali cheez = us direction mein obstacle. Ye ek 2D LiDAR jaisa scan ban jaata hai — robotics ke saare standard tools (occupancy grid, DWA) isi par chalte hain.
5. **YOLO26n + ByteTracker:** Insaan, kursi, darwaza, etc. Har object ki distance depth map se. Insaan ko map mein "moving obstacle" ki tarah bade margin ke saath daalo.

### 3.3 World model

- **Occupancy grid (log-odds, rolling):** Virtual scan se ray-casting. Jo cheez camera ke FOV se bahar chali gayi (jaise robot ke bilkul aage neeche), wo map mein yaad rehti hai — ek camera ka blind spot isi se handle hota hai.
- **Semantic layer:** "Laal kursi yahan hai", "darwaza yahan hai".
- **Topological graph:** Har kuch meter par ek keyframe (photo + pose). "Ghar wapas jao" ke liye in photos ko pehchaan kar raasta (ViNT/NoMaD isi idea par based hain).

### 3.4 Behaviours (Behaviour Tree)

Ek bada state machine nahi, chhote-chhote skills:

| Skill | Kya karta hai | Kya chahiye |
|---|---|---|
| **Wander-Avoid** | Takraye bina ghoomta rahe | Sirf depth + floor (pose bhi nahi chahiye!) |
| **Follow-Me** (DJI ActiveTrack jaisa) | Insaan ko 1 m door rehkar follow kare | YOLO + tracker + depth + avoid |
| **GoTo(x, y)** | "2 m aage jao" | VIO pose + map + planner |
| **Explore** | Khud naye raaste dhoondhe (frontier exploration) | Map |
| **ReturnHome** | Start point par wapas | Topological graph |
| **GoToObject** | "Kursi ke paas jao" | YOLO + map, baad mein VLM |

- **Global planner:** A* (abhi wala reuse ho sakta hai, naye map par).
- **Local planner:** DWA ya MPPI — kai (v, ω) try karke dekhe kaunsa safe aur goal ki taraf hai. Motor model se pata hai robot asal mein kaise move karega.

### 3.5 Slow brain — AI jo "sochta" hai (Power mode)

- **Needle 3:** Voice/text → function call (`go_to("kitchen")`, `follow_me()`, `stop()`). Chhota (~8-29 MB), offline. Ye motors ko direct control nahi karega — sirf behaviour choose karega.
- **Chhota VLM (0.2-1 Hz):** "Is photo mein darwaza kahan hai?", "kya ye raasta band hai?" jaise semantic sawaal. Control loop mein nahi — sirf goals dene ke liye.
- **Experimental "AI driver" — NoMaD / ViNT (GNM family):** Ye Berkeley ke open-source navigation models hain jo **sirf monocular RGB camera** se navigation aur exploration seekhe hain (8 robots ke 100+ ghante ke data par). NoMaD chhota hai, TFLite mein export karke Power mode mein try kar sakte hain. Inke output ko Safety loop veto kar sake. Dhyan rahe: ye doosre robots/camera height par train hue hain, hamare robot par kitna accha chalega ye test karke hi pata chalega. 2026 mein inke naye successors (UniNav, OmniVLA etc.) bhi aa rahe hain, lekin OmniVLA 7B size ka hai — phone ke liye bahut bada.

### 3.6 Safety loop (sabse simple, sabse important)

- Depth/floor se: center corridor mein X cm ke andar obstacle → STOP.
- Optical flow TTC (abhi wala) bhi yahan reuse — bahut tez cheez paas aaye to brake.
- Data stale (camera/IMU 300 ms se purana), tilt > 25°, link lost → STOP.
- ESP32 watchdog: 300 ms tak `DRIVE` na aaye → motors band.
- **"Unknown is not safe" rule rakho** — lekin unknown ko "free" maanne wale shortcuts (stationary bootstrap) hata do.

### 3.7 ESP32 firmware (simple aur dumb)

- Sirf ek motion command: `{"cmd":"DRIVE","v":0.20,"w":-0.5,"seq":123}`.
- v, ω → left/right wheel speed → **calibration table** se PWM (har motor ki alag, kyunki dono motor same nahi hote). Pivot ke liye alag minimum PWM.
- 300 ms watchdog, `ESTOP`, 20 Hz telemetry (battery voltage, last seq, PWM). Debug prints sirf debug flag par.
- Baad mein encoder/ToF lagenge to bas telemetry mein naye fields aayenge — phone ka architecture wahi rahega (EKF mein ek aur input).

---

## 4. Phone ki ek "free" hardware advantage: Ultrawide camera

Mi 11X mein ultrawide camera (~119°) hai. Navigation ke liye wide FOV bahut kaam ka hai — robot ke paas ka floor aur side ke obstacles dikhte hain. **Check karna padega** ki Xiaomi ye camera Camera2 API se third-party apps ko deta hai ya nahi (physical camera ID). Agar deta hai, to navigation ultrawide se aur YOLO main camera crop se. Ye naya hardware nahi, phone mein pehle se hai.

Camera ko thoda neeche tilt (10-20°) karna bhi software-level calibration se handle ho jaata hai — isse paas ka floor dikhta hai.

---

## 5. Code structure (Gradle multi-module)

```
robo-brain/
├── core/          messages (Pose, DepthFrame, Scan, DriveCmd…), time, math, config
├── hal/           camera (Camera2), imu, robot-link (Wi-Fi/USB, DRIVE protocol)
├── native/        C++ (NDK): OpenCV, VIO, depth post-processing, virtual scan
├── perception/    depth model, floor seg, YOLO26 + ByteTracker (LiteRT, GPU/QNN)
├── estimation/    VIO wrapper (ARCore / native), motor model, EKF, calibration
├── mapping/       occupancy grid, semantic layer, topological graph
├── planning/      behaviour tree, A*, DWA/MPPI, skills
├── safety/        independent safety loop
├── recorder/      record + replay (phone par record, laptop/unit test mein replay)
├── ai/            Needle 3, VLM, NoMaD (sab optional, Power mode)
├── app/           patla UI: live view, map, mode select, calibration wizard
└── firmware/      ESP32
```

Threading:
- Camera thread → VIO (har frame) → bus
- Perception worker (GPU) → latest frame lo, purane drop karo (mailbox — ye pattern abhi ke code mein accha hai)
- Control loop 20 Hz → behaviour → local planner → safety → DRIVE
- Safety loop 30 Hz, alag thread
- Recorder background thread, disk par

Backend/video upload/login jaisi mine-safety cheezein ek optional `telemetry-uplink` module mein — robot unke bina poora chale.

---

## 6. Lite mode vs Power mode (naye structure mein)

| Layer | Lite (kamzor phone) | Power (Mi 11X, SD870) |
|---|---|---|
| Camera | 640×480 @ 15 fps | 640×480 analysis @ 30 fps (ultrawide agar mile) |
| Pose | Custom VO + IMU + motor model | ARCore ya native VIO + motor model |
| Depth | Chhota distilled model 1-3 Hz, ya sirf floor-geometry | Depth model 8-15 Hz (GPU/QNN) |
| YOLO | 320 input, 2-3 Hz | 640 input, 10-15 Hz |
| Map | 6×6 m, 10 cm | 15×15 m rolling + topological graph |
| Planner | Pure-pursuit + simple avoid | DWA/MPPI |
| AI | Needle 3 (optional) | Needle 3 + VLM + NoMaD experiment |
| Safety | Same (kabhi kam nahi) | Same |

App start par device detect kare, Settings mein override ho, aur phone garam ho (thermal throttle) to Power → Lite apne aap.

---

## 7. Milestones (sirf software, koi naya hardware nahi)

Har milestone ke end par robot kuch **naya aur dikhne laayak** kare:

| # | Milestone | Done tab jab… |
|---|---|---|
| **M1** | **Foundation:** naya module structure, `DRIVE{v,ω}` protocol + firmware, flight recorder, calibration wizard (camera height/tilt/FOV + motor table) | Phone se smooth joystick drive, har run record hoke laptop par replay ho |
| **M2** | **Wander-Avoid:** depth + floor → virtual scan → local avoid | Robot kamre mein 5 minute ghoome bina takraye (pose ki zaroorat nahi) |
| **M3** | **Follow-Me:** YOLO person + tracker + depth | Robot 1 m door rehkar insaan ke peeche chale, beech mein obstacle aaye to bache |
| **M4** | **Metric pose:** VIO + ground-plane + motor model EKF | "2 m aage jao, wapas aao" — 10% ke andar error |
| **M5** | **Map + Explore + Home:** occupancy + topological graph | Robot kamra explore kare aur start point par wapas aaye |
| **M6** | **Smart goals:** Needle 3 voice + VLM + YOLO semantic | "Kursi ke paas jao" / "mere peeche aao" bolne par kare |

**Kyun ye order:** M2 aur M3 ko localization ki zaroorat hi nahi — robot jaldi "khud se chalne" lagega. DJI ka ActiveTrack bhi isi tarah ka reactive system hai. Mapping (sabse mushkil) baad mein.

---

## 8. Honest limits — ek camera kahan fail karega

Ye software se kam ho sakte hain, khatam nahi:
- **Kaanch, mirror, plain safed deewar, andhera** — camera ko kuch dikhta hi nahi. Mitigation: slow speed, map memory, "unknown = not safe".
- **Bahut paas (<15-20 cm) aur camera ke FOV se bahar** wali cheezein — map memory + camera tilt + ultrawide.
- **Patle objects** (kursi ke paaye, taar) — depth models inhe aksar miss karte hain.
- **AI models ke claims** (NoMaD, depth models) doosre robots/datasets par hain — hamare robot par record/replay data se khud naapna padega.

Inhi jagahon par baad mein ToF/ultrasonic/encoder accuracy badhayenge — architecture mein unki jagah pehle se hai (EKF input + safety loop input).

---

## 9. Sources
- DJI — Inside a Drone: Computer Vision — https://dji.com/altitude/inside-a-drone-computer-vision
- DJI OSDK Advanced Sensing (stereo) — https://developer.dji.com/onboard-sdk/documentation/guides/component-guide-advanced-sensing-stereo-camera.html
- GNM / ViNT / NoMaD code — https://github.com/robodhruv/visualnav-transformer
- UniNav (2026) — https://arxiv.org/pdf/2608.03244
- OmniVLA (navigation) — https://arxiv.org/abs/2509.19480
- NavDP — https://arxiv.org/html/2505.08712v3
- Monocular-depth teacher-student navigation — https://arxiv.org/pdf/2603.01999
- VINS-Mono — https://arxiv.org/pdf/1708.03852
- XRSLAM (mobile VIO, secondary source) — https://www.allpcb.com/allelectrohub/building-mobile-ar-applications-with-xrslam
- Learned depth priors in VI initialization (Pixel phone par real-time) — https://arxiv.org/pdf/2204.09171
- ZipDepth — https://arxiv.org/abs/2607.08771
- AsyncMDE — https://arxiv.org/html/2603.10438v1
- Depth Anything 3 Small LiteRT — https://huggingface.co/litert-community/Depth-Anything-3-Small
- Cactus Needle — https://raw.githubusercontent.com/cactus-compute/needle/master/README.md
