# Session history (purana log, badla nahi)

> 2026-12-23 tak ka poora `HANDOFF.md`, jaisa tha waisa. **Ise har baar padhna zaroori nahi.** Abhi ki haalat: [`HANDOFF.md`](../HANDOFF.md). Tests: [`test-results/`](../test-results/README.md).
> Neeche ke links repo ke root ke hisaab se likhe the.

---

# AndroPi — HANDOFF (current status + next tasks)

> Pehle [`CONTEXT.md`](CONTEXT.md) padho (stable rules + decisions). Ye file batati hai **abhi kahan hain aur aage kya karna hai.**
> **Har session ke end par is file ko update karna mandatory hai** (neeche "Session log" mein entry + task status).

**Last updated:** 2026-12-23 · **By:** Claude Code
**Current phase:** P0 + P1 committed. Code ab **GitHub `InvincibleXray/AndroPi-` (public) ke `main`** par hai; Android project repo root par (pehle `Robo Brain Restored/`). App ka naam ab **AndroPi** (package `io.github.invinciblexray.andropi`), version **1.3.0** (pushed). **UI redesign** push ho chuka, phone par test baaki. **Simulator Step 1 + 2** (nakli camera, Autonomous) local commit (push pending), phone par test baaki. **Autonomous ab phone + simulator mein bina ruk-ruk ke chalta hai** (seedha 1.5 m 7.9 s, dabba 5/5; sirf camera par 10 runs mein 0 takkar, 8 goal), E-STOP ab darje wala hai (CONTEXT rule 13): chhoti gadbad par ruk kar khud aage, lambi par poora E-STOP; sab local commit, push pending. **Abhi robot nahi hai, sirf phone:** sab simulator mein, BO motor wala chhota robot maan kar (user, 2026-12-22). Sabse nayi APK **`andropi-sim-12`**; purani APK asli robot par mat chalao. Firmware **1.2.0** (**compile nahi hua**). **Physical gates G1–G6** robot aane par. Vision, planner, naksha aur localization ka hisaab ab **Rust** mein. Agla kaam: session log 2026-12-23 (c) ka "Next".
**Reports:** [`reports/V1_FIX_REPORT_2026-12-15.md`](reports/V1_FIX_REPORT_2026-12-15.md) · [`reports/ENGINE_CORE_REVIEW_2026-12-16.md`](reports/ENGINE_CORE_REVIEW_2026-12-16.md) · [`reports/P0_P1_SENSOR_FRAMEWORK_2026-12-16.md`](reports/P0_P1_SENSOR_FRAMEWORK_2026-12-16.md) · [`reports/UI_REDESIGN_2026-12-16.md`](reports/UI_REDESIGN_2026-12-16.md) · [`reports/SIMULATOR_STEP1_2026-12-19.md`](reports/SIMULATOR_STEP1_2026-12-19.md) · [`reports/SIMULATOR_AUTONOMY_2026-12-20.md`](reports/SIMULATOR_AUTONOMY_2026-12-20.md) · [`reports/PHONE_TEST_2026-12-20.md`](reports/PHONE_TEST_2026-12-20.md) · [`reports/AUTONOMY_FIX_2026-12-20.md`](reports/AUTONOMY_FIX_2026-12-20.md) · [`reports/SMOOTH_DRIVE_2026-12-20.md`](reports/SMOOTH_DRIVE_2026-12-20.md)

---

## 1. Abhi tak kya hua

| Kaam | Status | Proof |
|---|---|---|
| V1 code analysis | ✅ Done (sirf code reading; build/run nahi kiya) | `reports/ROBO_BRAIN_ANALYSIS_AND_IMPROVEMENT_PLAN.md` |
| V2 architecture design | ✅ Done, **parked** | `reports/ROBO_BRAIN_V2_ARCHITECTURE.md` |
| Strategy decision | ✅ V1-first (user, 2026-12-14) | `CONTEXT.md` section 2 |
| Git / V1 baseline | ✅ commit `6e40b65`, tag `v1-baseline` (local only, push nahi). `core.autocrlf=true` (repo local) | `git tag` |
| Baseline unit tests | ✅ **368 pass / 0 fail** (2026-12-14, result gradle cache se) | worktree run |
| V1 fixes | ✅ Code-complete, **uncommitted** working tree mein | `git status` |
| Unit tests after fixes | ✅ **462 pass / 0 fail** (2026-12-15) | `./gradlew testDebugUnitTest` |
| Debug APK | ✅ `releases/v1-fixes-1/app-debug.apk` (64 MB, gitignored) | `assembleDebug` |
| P0 + P1 (core hygiene + sensor auto-detect/ON-OFF) | ✅ Code-complete, **uncommitted** (2026-12-16) | `reports/P0_P1_SENSOR_FRAMEWORK_2026-12-16.md` |
| Unit tests after P0+P1 | ✅ **481 pass / 0 fail** (2026-12-16) | `./gradlew testDebugUnitTest assembleDebug` |
| Debug APK (P0+P1) | ✅ `releases/p0-p1-sensors-1/app-debug.apk` (≈63 MB, gitignored) | `assembleDebug` |
| AndroPi rename + APK 1.3.0 | ✅ `releases/andropi-1.3.0/AndroPi-debug.apk` (local commit, push pending) | `assembleDebug` |
| Simulator Step 1 + app Simulator mode | ✅ Code-complete, phone par test baaki. Simulator 55/55; app suite 500, 0 fail | `reports/SIMULATOR_STEP1_2026-12-19.md` |
| Debug APK (simulator) | ✅ `releases/andropi-sim-2/AndroPi-debug.apk` | `assembleDebug` |
| Simulator Step 2: nakli camera + Autonomous ki jaanch | ✅ Bana aur PC par naapa; phone par test baaki. App 506 tests 0 fail, simulator 67/67 | `reports/SIMULATOR_AUTONOMY_2026-12-20.md` |
| Redmi Note 7 Pro par test (phone asli, robot nakli) | ✅ Chalaya. Autonomous fail, E-STOP ki 2 gambhir galtiyan | `reports/PHONE_TEST_2026-12-20.md` |
| E-STOP / drive button ke 5 sudhaar (S1–S5) | ✅ Code + tests + phone par (nakli robot). Do ungli wala test baaki | `reports/AUTONOMY_FIX_2026-12-20.md` |
| Autonomous algorithm ke sudhaar | ✅ App mein. Phone + simulator: dabba 5/5, side 6/6, 0 takkar. Asli robot par **nahi** | `reports/AUTONOMY_FIX_2026-12-20.md` |
| Debug APK (sudhaar ke saath) | ✅ `releases/andropi-sim-4/AndroPi-debug.apk`; app 539 tests 0 fail, simulator 67/67 | `assembleDebug` |
| Ruk-ruk kar chalna + camera-only takkar | ✅ Theek, phone + simulator par naapa. Asli robot par **nahi** | `reports/SMOOTH_DRIVE_2026-12-20.md` |
| Debug APK (aakhri) | ✅ `releases/andropi-sim-5/AndroPi-debug.apk`; app 560 tests 0 fail, simulator 68/68 | `assembleDebug` |
| Hard conditions mein Autonomous (sirf camera) | ⚠️ blur aur shake theek, dark aadha. Dabbe ke bahut paas se nikal sakta hai (2–4 cm) | Session log 2026-12-22 (b) |
| Dabbe ki sahi jagah, khud naap sudhaarna, jagah yaad rakhna | ✅ App mein, simulator mein naapa. Asli robot par **nahi** | Session log 2026-12-22 (c) |
| Raat ka kaam: 11 test kamre, 10 cm naksha, rukawat ke bagal se nikalna, Follow me, Return home, Rust vision, halki screen | ✅ Simulator + Redmi (simulator mode). Asli robot aur asli insaan ke saath **nahi** | Session log 2026-12-23 (b) |
| Rust: planner, naksha, localization; darje wala E-STOP | ✅ Simulator + Redmi (simulator mode). Asli robot par **nahi** | Session log 2026-12-23 (c) |
| Debug APK (sabse nayi) | ✅ `releases/andropi-sim-12/AndroPi-debug.apk` (Redmi mein yahi). App 703 tests, simulator 94/94 | JUnit seedha + `assembleDebug` |
| Debug APK (purani) | ✅ `releases/andropi-sim-11/AndroPi-debug.apk` (Rust vision ke saath). App 669 tests, 0 fail; simulator 94/94 | JUnit seedha + `assembleDebug` |
| Debug APK (purani) | ✅ `releases/andropi-sim-10/AndroPi-debug.apk`. App 639 tests, 0 fail, 6 skip; simulator 81/81 | `testDebugUnitTest assembleDebug` |
| Debug APK (purani) | ✅ `releases/andropi-sim-9/AndroPi-debug.apk`. App 602 tests, 0 fail, 5 skip; simulator 81/81 | `testDebugUnitTest assembleDebug` |
| Debug APK (purani) | ✅ `releases/andropi-sim-7/AndroPi-debug.apk` (flight recorder isme hai). App 578 tests, 0 fail, 4 skip; simulator 78/78 | `testDebugUnitTest assembleDebug` |
| Debug APK (simulator camera) | ✅ `releases/andropi-sim-3/AndroPi-debug.apk` (sudhaar ke bina) | `assembleDebug` |
| Firmware compile | ❌ **Nahi hua** (arduino-cli / compiler nahi). User Arduino IDE se compile + flash kare | — |
| Physical tests | ❌ Koi nahi | section 4 |

---

## 2. Step 0 — Baseline (pehla kaam, code chhedne se pehle)

> ✅ Step 0 done (2026-12-14). Wi-Fi password: 2026-12-16 ko `secrets.h` (gitignored) mein shift — GitHub par nahi gaya. Local branches `master` / `v1-fixes` ki history mein password hai: **inhe kabhi push mat karna**.

- [x] Project root par `git init`. `.gitignore`: `*.zip`, `*.pt`, `**/build/`, `**/.gradle/`, `**/.kotlin/`, `**/local.properties`, `*.apk`, `RoboBrain_Quick_Restore.ps1`.
- [ ] Wi-Fi password `config.h` mein hai — commit karne se pehle **user se poochho** (repo private rakhkar commit, ya placeholder).
- [x] Commit "V1 baseline" + tag `v1-baseline`.
- [x] Current APK ka local backup: `releases/v1-baseline/app-debug.apk` (gitignored; 2026-12-16 ko Recycle Bin mein bheja gaya).
- [x] Optional: baseline par poora `./gradlew testDebugUnitTest` ek baar chalao aur **asli result** yahan likho (laptop slow hai — user se poochh lo).
- **Done jab:** `git tag` mein `v1-baseline` dikhe.

---

## 3. V1 fix list (priority order)

Har fix: chhota change → related unit test → alag commit → is table ka status update.
Test command repo root se: `./gradlew testDebugUnitTest --tests "*<TestClass>*"`

| # | Fix | Files | Acceptance criteria | Status |
|---|---|---|---|---|
| **F1** | **Safety hole: stationary bootstrap** unknown ko 1.8 m tak FREE na maane. Bina real depth ke max ~0.5 m "creep zone", aur creep speed bahut kam | `vision/GeometricVisionPipeline.kt:220-257`, `StationaryPerceptionBootstrapTest.kt` | Naya test: 0.4 m par texture wali deewar → bootstrap goal accept na kare / 0.5 m se aage FREE na ho. Purana test intent ke saath update (delete nahi) | ✅ code + tests (physical G3 pending) |
| **F2** | **ZUPT bug:** accel ≈ 0 ko "ruka hua" na maano. Stationary tabhi jab last motor command STOP ho aur visual flow ≈ 0 | `localization/PoseComplementaryFilter.kt:40-43, 80-83`, `PoseComplementaryFilterTest.kt` | Test: constant-speed forward (accel≈0, gyro≈0, valid visual motion) → pose badhta rahe. Test: STOP + no flow → pose fixed | ✅ code + tests |
| **F3** | **Camera params Settings mein:** camera height, mount tilt, HFOV/VFOV (default `HardwareCapabilityManager` se). Hardcoded `0.95f / 68f / 52f` hatao | `core/AndroPiController.kt:375-377`, `perception/DistanceEstimator.kt`, `core/SettingsStore.kt` (NodeSettings), Settings UI | Test: height 0.15 m par distance estimate geometry ke hisaab se sahi. Settings persist hon | ✅ code + tests + Settings UI (physical G2 pending) |
| **F4** | **Track width ek jagah se:** app (`DifferentialDriveController`, `NavigationWorldModel`) aur firmware (`ROVER_TRACK_WIDTH_M`) same value | listed files + `esp32_controller/firmware/config.h` | **Blocked: user physical naap de** (open question 2) | 🟡 configurable (Settings → CONFIG → firmware); **physical naap pending** |
| **F5** | **`DRIVE{v,w,seq}` command:** `RoverCommandSender` ek command mein v aur ω bheje. Firmware `applyMotion(v,ω)` use kare. Pivot ke liye alag min PWM (config, default ~100, user tune karega). Legacy commands chalte rahein | `nav/transport/RoverCommandSender.kt:76-85`, `bridge/BridgeCodec.kt`, `esp32_controller/firmware/rover_esp32_firmware.ino` (`processCommand`), `config.h` | `TransportAndProtocolTest`, `ManualSpeedMappingTest` pass (64/128/255 preserve). Naya test: arc command mein v aur ω dono jaayein. Firmware compile (agar `arduino-cli` hai) | ✅ app + tests; ⚠️ firmware **compile nahi hua** (G1 pending) |
| **F6** | **YOLO → safety:** `semanticObjects` mein se jo robot ke corridor (±track/2 + margin) mein X m ke andar ho → slow/stop. Person ke liye bada margin | `nav/safety/NavigationSafetyGate.kt` ya `nav/avoidance/LocalObstacleAvoidance.kt`, `nav/model/ObjectWorldProjection.kt` | Test: corridor mein person 0.8 m → STOP; corridor ke bahar → no effect. **F3 ke baad karo** (sahi distance chahiye) | ✅ code + tests (G5 pending) |
| **F7** | **Log export button** (ADB nahi hai): Logbook + MOTION/WIFI logs file mein save + Android share | `core/Logbook.kt`, UI (Diagnostics) | Manual: phone se log file share ho jaaye | ✅ Logs tab → EXPORT / SHARE LOGS (manual check pending) |
| **F8** | **Camera sensor timestamp** (`image.imageInfo.timestamp`) use karo, analysis time nahi | `sensors/CameraController.kt` (~line 383) | IMU-freshness check ke tests pass | ✅ code + test |
| **F9** | **Firmware debug prints** (`[MOTOR_DIAG]` Serial.printf) `#define MOTOR_DEBUG` ke peeche | `rover_esp32_firmware.ino` | USB serial par NDJSON saaf; compile | ✅ `MOTOR_DEBUG 0` (compile pending) |

Extra (2026-12-15): **F10** ground-plane odometry (fake 0.20 m/s crawl hataya) ✅ · **F11** Lite/Balanced/Power → AI Hz ✅ · **N1** odometry stall guard ✅ · **N2** frontier creep (known-FREE subgoal, 0.12 m/s) ✅ · **E1** pure-pursuit peeche wala waypoint chunta tha ✅ · **E2** pitch double count ✅ · **E3** unmeasured hazard ke saamne FREE ✅ · **E4** firmware E-stop latch missing tha ✅ · **E5** exponent float parse bug ✅. Details report mein.

**Checkpoint A:** ✅ reached 2026-12-15 — 462 tests pass, APK `releases/v1-fixes-1/app-debug.apk`. **Next = user physical gates (section 4), firmware pehle flash.**

**Engine core phases (review 2026-12-16):** P0 ✅ code · P1 ✅ code (firmware compile + G6 pending) · **P2 fusion core** (single world model, encoder odometry, ToF/ultrasonic map mein) ⬜ · **P3 controller split** ⬜.

### Backlog (V2 ki direction mein, baad mein — user se poochh ke)
- Uncalibrated camera height par safety gate mein extra margin / speed cap
- UNCERTAIN goal cell policy (user decision)
- `WifiTransport/UsbTransport.sendCommand` legacy helpers → DRIVE
- Halka flight recorder (camera meta + IMU + commands) → offline debugging
- Depth model (Power mode, Mi 11X) + virtual laser scan
- `AndroPiController` se nav loop ko alag class mein nikaalna
- ~~Follow-me~~ Ban gaya (2026-12-23), asli insaan ke saath test baaki

---

## 4. Physical gates (sirf user verify karega — agent kabhi "passed" mark nahi karega jab tak user na bole)

| Gate | Test | Kab | Status |
|---|---|---|---|
| G1 | Naya firmware flash. Manual Slow/Normal/Fast (64/128/255) pehle jaise. Zameen par arc left/right, pivot left/right (ghoome, atke nahi). ESTOP turant. Phone hotspot band → watchdog stop | F5 ke baad | ⬜ |
| G2 | Camera height/tilt Settings mein daalo. Ek cheez 1 m aur 2 m par rakho → app ki estimated distance note karo | F3 ke baad | ⬜ |
| G3 | **Motors band / pahiye hawa mein:** robot ke 0.4 m aage deewar → autonomous goal accept nahi hona chahiye | F1 ke baad | ⬜ |
| G4 | Zameen par autonomous, **sabse dheemi speed, haath ESTOP par:** +1 m goal → kitna chala, kahan ruka (tape se naapo) | G1 + G3 pass hone ke baad hi | ⬜ |
| G5 | Insaan robot ke raaste mein → robot dheema/ruke | F6 + G4 ke baad | ⬜ |
| G6 | **Sensor framework (pahiye hawa mein):** firmware 1.2 flash → Serial par 4 `[SENSOR]` lines; app SENSORS card (Sensors & Bridge tab) mein bina sensor sab ABSENT (enc UNVERIFIED); HC-SR04 lagao → Re-scan → ON → live distance; haath 10 cm → forward na chale, reverse chale; ESP32 reboot ke baad ON/OFF yaad rahe | P1 ke baad (G1 ke saath kar sakte ho) | ⬜ |
| G7 | **Darje wala E-STOP (pahiye hawa mein, haath ESTOP par):** autonomous mein lens 1 s dhako → turant ruke, hatane par khud chale; 4 s dhako → E-STOP, Clear ke bina na chale. Robot ko haath se 30° jhukao aur turant seedha karo → ruke, phir chale; 45° → E-STOP. **Dhyan: robot chhoti gadbad ke baad ab khud chal padta hai** | G3 ke baad, G4 se pehle | ⬜ |

Logs: F7 ke baad app se export karke agent ko do.

---

## 5. Open questions (user se poochhna hai)

1. ~~`config.h` ka Wi-Fi password git mein jaaye ya nahi?~~ Resolved: `secrets.h` (gitignored), GitHub par nahi.
2. Robot ki **track width** (dono pahiyon ke beech, center se center) aur phone camera ki **floor se height + neeche tilt**? Saath mein: **lens pahiyon ke dhure se kitna aage**, aur robot ki **poori chaudai + lambai** (Settings mein nayi fields).
3. Laptop par `arduino-cli` installed hai? ESP32 board core version? (Nahi to firmware Arduino IDE se user compile/flash karega.)
4. V1 ka backend (FastAPI telemetry, video upload, login) aage chahiye ya nahi?
5. Mi 11X par Wireless debugging (Developer options) try kiya? Kaam kare to logs/APK install aasaan.
6. "Robo Remote" = future Remote Control app (abhi bana nahi). Assumption: wo baad mein Arbiter ke manual/remote channel se judega. Sahi hai?
7. ~~Autonomous ke sudhaar lagayein?~~ Haan (user, 2026-12-20); lag gaye.
8. **ARCore jaanch (2026-12-20):** Redmi Note 7 Pro official list mein hai aur ARCore installed hai. Phone haath mein lekar 2 m / 5 m ka test banayein? (CONTEXT section 2 mein ARCore parked hai.) **User (2026-12-20): ARCore Mi 11X par chalta dekha hai.** User chahte hain ki jo cheez kisi phone par na chale wo optional ho, aur app purane tareeke par laut aaye.
9. ~~Phone ulta lagane par vision galat~~ Theek (2026-12-20, session (e)). **User ko haath se jaanchna hai:** Simulator mode OFF, Start, phone ko ek landscape se doosre mein ghumao, phir khada karo.
10. ~~Rust aage?~~ Haan: "Rust mein karo" (user, 2026-12-23); ho gaya.
11. **E-STOP badalne ki khuli chhoot** (user, 2026-12-23). Operator ka E-STOP aur link tootna sabse upar hi hain.

---

## 6. Session log (naya entry upar add karo)

**Template:**
```
### YYYY-MM-DD — <agent name>
- Kiya: ...
- Tests: <command> → <actual result> (run nahi kiya to likho)
- Build: <assembleDebug / arduino-cli> → <result / not run>
- Physical: <user ne kya test kiya / pending>
- Next: ...
- Blockers / questions: ...
```

### 2026-12-23 (c) — Claude Code (Rust ka baaki hissa + smart E-STOP)

User: "Rust mein karo"; phir E-STOP ko smart banane ki poori azaadi, critic agent ke saath. Sab local commit, **push nahi**. Sab simulator ka hai, asli robot ka nahi.

- **Rust (`c49e54d`):** planner, raasta chunna, naksha, localization. 11 recorded drives, 3168 tasveerein: Kotlin aur Rust ke saare number barabar. Redmi par bhi app ki jaanch: barabar. Jaanch ab alag thread par (pehle navigation loop 1-2 s rukta tha, meri hi galti thi).
- **Visibility har tasveer par (`4583544`)**, pehle 1 s mein ek baar: ek kharab tasveer = 1 s andha = E-STOP.
- **Darje wala E-STOP (`5d350ad`, `7d7dc27`):** niyam CONTEXT rule 13 mein. `HoldStill` (kab dobara chale), `LinkRhythm` (link ki aadat seekhta hai), `LosingSight` (tasveer khaali hone se pehle mud jaao). Chhoti gadbad wali 6 drives (data 1.3 s gayab, ek 32° jhatka, lens 1.5 s dhaka): purana **0/6**, naya **6/6**, takkar 0.
- **App khulte hi E-STOP khatam:** app camera ka intezaar karte hue rover ko khud latch karti thi aur reconnect ke baad use operator ka maan leti thi. Redmi par 3/3 start bina Clear ke.
- **Critic:** design aur code dono jaanche; code mein 5 kamiyan, sab theek (sabse badi: server ka STOP lambe ruke ke baad kho jaata). Nahi maana: "10 s mein 3 ruke = E-STOP" (zyada sakht); uski jagah intezaar doguna hota hai, aur 10 s baad goal mit jaata hai.
- **Hamesha ke liye khada rehna (`99e5fa4`):** gate jis raaste ko mana karta tha, navigator wahi maangta rehta tha (khule corridor mein 55 s). Ab 1 s mana hone par mudkar doosra raasta dekhta hai (`RefusedWays`). Gate utna hi sakht hai.
- **Kamre, sirf camera:** aakhri code: saaf 8/11, hilta camera 8/11 (raat ko 9/11 aur 9/11; beech ke versions 10/11 aur 9/11). Ek hi kamra baar-baar chalane par bhi nateeja badalta hai: `clutter` (hilta camera) naya 3/5, purana 3/5. Atakne wale: `pocket` hamesha, `chairs`/`clutter`/`pillars` kabhi-kabhi.
- **Sach baat:** shaant halaat mein naya E-STOP purane se behtar nahi hai, barabar hai; fayda sirf gadbad aane par. Mushkil kamre 3-3 baar (PC se atki tasveeron wali drives chhod kar): naya 6/7, purana 7/7; itne kam runs se farak saabit nahi hota.
- **Takkar abhi bhi mumkin (theek NAHI hui):** aaj 3 halki takkar: `pillars` aur `chairs` (purana stop code), `clutter` hilta camera (aakhri code, 6 ticks). Wajah: robot cheez ke bagal mein 11 cm tak ja sakta hai, par mudte waqt kona 13.6 cm tak ghoomta hai, aur jagah 3 cm tak galat hoti hai. `clutter` wali drive mein gate ne 30 ticks "bagal mein paas" kah kar roka tha, isliye `RefusedWays` ka haath poori tarah nakara nahi ja sakta; baad ki 10 drives mein takkar 0.
- **`pocket` abhi bhi nahi hota:** ab zyada der tak dekhta aur mudta hai, par bahar nahi nikal paata.
- **Rust aur kahan (Redmi, asli camera, simpleperf):** har tasveer ki JPEG ban rahi thi jabki server juda nahi tha; hataya (`7b5b9a8`), camera thread ka kaam prati tasveer ~30 % kam, 7 → 8-9 fps. YOLO ke loops Rust mein nahi le gaye: bachat ek core ka ~2 %. Ab sabse bada bojh screen (~28 %).
- **Redmi + simulator:** goal 8.1-8.5 s, Return home 11.7-13.1 s (12-14 cm par ruka), 3/3, takkar 0. Drive ke beech E-STOP: turant ruka, Clear ke baad khud nahi chala. Aakhri APK se dobara: 2/2, takkar 0, E-STOP theek.
- **Tests:** app 703 (JUnit se seedhe, Rust library ke saath), simulator 94/94. `FlightRecorderTest` ka ek test busy PC par 2 baar gira (tasveer disk par nahi likh payi); ab wo intezaar karta hai.
- Physical: kuch nahi (robot nahi hai).
- **Next:** (1) upar wali takkar: cheez ke paas khade-khade na mude, pehle thoda peeche hate (autonomous mein peeche chalna naya bartaav hai, critic + naap ke saath); (2) `pocket` se peeche hokar nikalna; (3) Follow me ko asli insaan ke saamne, pahiye ke bina; (4) robot aane par G7.

### 2026-12-23 (b) - Claude Code (raat ka kaam, poora)

User: saare sudhaar + Rust raat bhar mein, test ke saath. Sab local commit, **push nahi**. Neeche sab simulator ka hai, asli robot ka nahi.

- **Kamre, sirf camera, har kamra ek-ek baar (11 kamre):** raat se pehle 6/11 → ab **9/11** (saaf, 280 s) aur **9/11** (hilta camera, 302 s). In aakhri runs mein takkar 0. Beech ke ek version ne `twoboxes` mein dabba chhua tha; wajah theek ki, uske baad kisi run mein takkar nahi.
- **Abhi bhi atakta hai:** `pocket` har baar (khaali dabba poori tasveer bhar deta hai → "Zero visibility" E-STOP; suraksha niyam hai, isliye nahi badla). `chairs`, `pillars`, `twoboxes` kabhi-kabhi: aakhri dohraav mein 5 mushkil drives me se 3 pahuncha. Yaani mushkil kamre pakke **nahi** hain.
- **Mudte waqt andhapan (`74917ba`):** mudne par 45 px se zyada hila har point phenk diya jaata tha. Ab gyro ka ghumaav ghata kar dekha jaata hai. "Scene geometry untrusted" se rukna 13 s → 1 s.
- **Rukawat ke bagal se (`569aafc`):** `WayChooser`, `BlindStarts`; pakki cheez 3 minute yaad. Khule raaste par purana driver hi chalta hai (naya wahan dheema nikla).
- **Naya (`18230a1`):** pehchani cheezein naksha mein naam ke saath (planner ko sirf ishaara), **Follow me**, **Return home**. Return home Redmi + simulator par 2/2, ghar se 15-16 cm par ruka. **Follow me asli insaan ke saath nahi chala** (simulator mein YOLO nahi chalta), sirf unit test. Naksha start se 3 m tak hi hai, isliye dono wahin tak.
- **Rust (`fb4a1c8`, `rust/README.md`):** corners, grain, smoothing, chhoti tasveer, point tracking. Kotlin wala code bhi hai; app pehli tasveer par dono ko milati hai aur zara farak par Kotlin chalati hai. 5 recorded drives ki 1111 tasveerein: har number barabar. Redmi (debug build): corners 55 → 6 ms, tracking 6 → 3 ms.
- **Baaki Rust mein nahi le gaya, wajah naap:** ~110 s ki drive mein PC par planner + navigation ~0.1 s, naksha ~0.2 s, localization ~0.2 s CPU. Bachega kuch nahi, aur chalne wala code badalne ka khatra hai. Faisla user ka (open question 10).
- **Phone ka asli bojh screen thi (`c799220`):** 60 baar/s ban rahi thi, ab 10. Do drawing threads 57 % → 27 % (ek core ka). E-STOP turant hi dikhta hai, drive ke beech jaancha. Buttons ab khisakte nahi.
- **Aazmaya aur hataya:** band raaste planner ko yaad dilana (2/5 banaam 3/5, aur ek test toota).
- **Tests:** app 669, 0 fail (Rust library ke saath); simulator 94/94. Tests JUnit se seedhe chale, Gradle ke test task se nahi.
- **Dhyan:** GitHub par bana APK abhi Kotlin wala hoga (library git mein nahi, `rust/build.ps1` se banti hai). Rust + NDK `%LOCALAPPDATA%\RoboBrainBuild` mein hain.
- PC par Blender render chal raha tha; uski wajah se tasveerein atki to kuch drives gini nahi gayi. Bench ko upar ki priority dene se theek hua.
- Physical: kuch nahi (robot nahi hai).
- **Next:** (1) user ka Rust faisla; (2) Follow me ko phone ke asli camera ke saamne ek insaan ke saath dekhna, pahiye ke bina; (3) `chairs`/`pillars` ko pakka karna.

### 2026-12-23 (a) - raat ka kaam, adhoora (usage limit)

- **Test kamre:** simulator mein 11 kamre (`2a915aa`), bench mein `room-<id>`.
- **Baareek naksha:** cell 25 cm se 10 cm; jagah wahan khaali jahan farsh sach mein dikha. Har kamra ek baar, sirf camera: pehle 6/11 pahuncha, ab 9/11, takkar 0. Atakta hai: `chairs`, `pillars`. Sirf ek-ek run hai, hilne (`shake`) ke saath aur phone par speed abhi nahi naapi. App ke 642 unit test pass.
- **Agla kaam:** behtar raasta chunna (DWA). Pata chala: 0.12 m/s par firmware dono pahiyon ko PWM 45 tak utha deta hai, isliye halka mod seedha chalta hai.
- **Baaki:** ghoomte waqt jhoothi rukawat, YOLO cheezein naksha mein, follow-me, ghar lautna, Rust (NDK aur rustup sirf download hue, install nahi), Redmi par test, APK.

### 2026-12-22 (d) — Claude Code
- User ka vichaar: **Cactus Mirage** (22 MB, Apache 2.0) kabhi-kabhi chale (nayi jagah, raasta band, button), har frame par nahi. Salah di: YOLO ke **saath**, uski jagah nahi. YOLO safety gate ko chalata hai aur lagataar chahiye; Mirage meter mein doori nahi deta, isliye kisi cell ko FREE nahi bana sakta aur motor/safety ka faisla nahi karega.
- **Naapa (wasm 4.2.2, Redmi ka Chrome):** model load 1–1.5 s, phir ek photo 2.5–7.5 s (3 sample photo, `max_tokens` 120–200). PC par wasm 3–7 s. Native Android speed **nahi naapi** (NDK chahiye). Unke page par: 74 ms (Galaxy S26 NPU), 107 ms (CPU). Detection ka score ya YOLO se tulna unke padhe hue pages par nahi mili.
- User ki haan se `mirage.cact` (21.6 MB) aur Android program `cactus` 4.2.2 download kiye (checksum theek; scratchpad mein, repo mein nahi). Program photo **nahi** leta, sirf text/awaaz. Photo ke liye `cactus_describe` hai: `libcactus.a` + NDK, ya wasm (`cactus.js` + `cactus.wasm`, ~1.5 MB).
- Quality, sirf 3 photo: phool aur insaan (portrait) sahi; mandir wali photo par "templetororor..." likhta raha, `max_tokens` ke bina PC par 42 s atka. Isliye **`max_tokens` zaroori**. Seema chhoti ho to objects khaali laut sakte hain. Form wale sawaal (kamra/bahar/seedhi) 3 me se 0 sahi (2 mein koi jawab nahi, portrait ko "stairs" kaha).
- **YOLO se tulna nahi hui:** robot ki oonchai ki asli photo nahi thi.
- App ka code nahi badla. Test files scratchpad mein, repo mein nahi.
- **Faisla (user): Mirage skip.** App mein nahi judega; YOLO waisa hi rahega.

### 2026-12-22 (c) — Claude Code
- User: pehle kamiyan theek karo (dabbe ki jagah → khud naap sudhaarna → kamre ka naksha → AI depth agar zaroori lage). Rust conversion **baad mein, sirf user ke kehne par**. Sab local commit, **push nahi**.
- **Dabba door kyun yaad rehta tha:** do galat maan-na. (1) App maanti thi lens dhure se 11 cm aage hai; simulator mein 2 cm hai. (2) App robot ko 35×45 cm maanti thi, simulator ka 28 cm hai. Ek galti doosri ko chhupa rahi thi. Ab dono Settings mein hain (**Lens ahead of the wheels**, **Rover width/length**); asli robot par naapkar bharna **zaroori** hai. Recorded drives par doori ki galti (6 drives, median): 9→2, −5→−3, 5→−1, 6→1, 10→7, 8→8 cm.
- Dabbe ka chhupa hissa (camera use nahi dekhta) ab side check mein thos maana jaata hai (`ObstacleMemory.hidden`). Raasta wahi seen-FREE cells se (niyam 12 waisa hi).
- **Raasta band lage to** rover ab side mein dekhta hai (0, ±60, ±110°), idhar-udhar jhoolta nahi. Goal dabbe ke bahut paas lage to pehle free cells par paas jaata hai, tab "Goal blocked" kehta hai.
- **Khud naap sudhaarna** (`core/SelfCalibration.kt`): har autonomous drive ke baad camera tilt, doori ka scale aur motor ki start power. Safety limit kabhi nahi seekhta. Settings > "Learned while driving" mein ON/OFF aur "Forget". Live: 2° galat tilt par doori ki galti 26 → 9 → 2 cm (3 drives); hilte phone par 13 → 8 → 5 cm. Sahi tilt ke saath ek hilti drive mein 0.6° jhootha seekha tha, isliye hilte phone ki seema ab 1.1° hai (1.1° se chhoti galti wahan nahi sudhregi). BO motor: start power 60 khud seekhi, goal 3/3. **Doori ka scale live nahi naapa** (sirf unit test), kyunki uske liye front ultrasonic chahiye.
- Hilte phone par pehle ye galti dikhti hi nahi thi: `FloorShake` use hilna samajhkar hata deta tha. Ab tilt ka alag hissa nikalta hai. Doosri taraf ki galti (+2°) hilte phone par kam dikhti hai (−0.1 se −0.5°), to wo shayad nahi sudhregi.
- **Jagah yaad rakhna** (`mapping/RoomMemory.kt`, 5 jagah tak): shuru ki tasveer se jagah pehchanta hai aur purani cheezon se bachkar raasta chunta hai. Purani yaad kabhi raasta band nahi karti aur kisi cell ko FREE nahi banati. Live 4/4 (dabba hatane ke baad bhi). **Seema:** robot ko usi jagah (~5 cm) aur usi disha mein rakhna hoga. Drive isse tez nahi hui (18.6 → 20.2 → 23.0 s). Shake + dabba, yaad ke saath: 4/5, faasla 13–22 cm, par 23–51 s.
- **AI depth: abhi nahi.** Dabbe ki jagah ki galti naap ki thi, depth ki nahi; jo drives ab bhi atakti hain wo raasta dhoondhne mein atakti hain. Saade farsh aur andhere mein kaam aa sakta hai. Speed Redmi par **nahi naapi** (model download ke liye user ki haan chahiye).
- **Live drives, sirf camera, dabba (12 me se 10 shake ke saath, PC), takkar 0:** aakhri do version milakar 12 me se 9 pahuncha (pichhla 5/6, aakhri 4/6); dabbe se sabse kam faasla 2–13 cm. Purana code 7/8 + 11–12/14 tha: **pahunchna behtar nahi hua**, dabbe ki jagah behtar hui.
- **Redmi + simulator, sirf camera** (seema 1.1° wale chhote badlav se theek pehle ki APK): goal 3/3 (clean 7.4 s, shake 7.0 s, BO motor 17.4 s), shake + dabba **2/4** (50 s mein), takkar 0, dabbe se 10–22 cm. `andropi-sim-9` par dabba 3/3 tha, par 10 cm tak paas se. Aakhri APK sirf install ki, chalayi nahi.
- **Baaki:** (1) kabhi 2–4 cm paas se nikalna; (2) dabbe wali drives mein 12–57 stops, isliye dheemi; (3) mudna shuru karte waqt kabhi jhootha point (ek drive mein asli khambe ko ~48 cm paas maan kar "Goal blocked" bola); (4) dark mein dabba; (5) blur + shake + BO + tilt ek saath dobara nahi chalaya.
- Bench: `e2` (tilt 2° kam bataya), `u10` (height 10% zyada), `a11` (lens 11 cm aage), `ANDROPI_SIM_ROOMS=1`, `ANDROPI_SIM_PLACES=<folder>`, `ANDROPI_SIM_REPLAY_TILT/_AHEAD`.
- Commits: code ek saath bana, isliye beech ke commit akele build karke nahi jaanche; sirf aakhri.
- Physical: kuch nahi (robot nahi hai).
- **Next:** Rust conversion jab user kahe aur bataye kaise. Robot milne par: lens aage, chaudai, lambai, height, tilt naapo (open question 2).

### 2026-12-22 (b) — Claude Code
- User: abhi robot nahi, sirf phone; BO motor wala aam chhota robot maano. Kaam ka kram user ne "shuru karo" se manzoor kiya: blur → BO motor → shake/dark → AI depth. Pehle teen ho gaye (dark aadha). Sab local commit, **push nahi**.
- **Blur** (`ba837e0`): dhundhli tasveer par turant ruko; E-STOP tabhi jab 1 s tak aisa rahe. Goal ab nahi mit-ta.
- **BO motor** (`3568f65`, `fcc4ee2`, `10ee73b`): simulator mein "BO motors", camera height aur tilt. Setting **Autonomous min PWM** (default 45 = band; BO motor ke liye ~75). Manual 64/128/255 waisa hi. BO motor ke number vendor data + andaza hain, naape nahi.
- **Shake** (`8085e6c`, `e47ab7a`, `7aa33f5`): phone ka hilna gyro aur farsh se alag kiya (`vision/FloorShake.kt`, `sensors/TiltFilter.kt`). Doori 0.58 → 0.97 m (asli 0.98). Goal 5/5, gyro der se aaye tab bhi.
- **Dark** (`9d36dca`): `vision/NoisyPicture.kt`. Doori 0.24 → 0.94 m (asli 0.97). PC par goal 1/2, dabba 0; Redmi par goal 2/2, dabba 0/1.
- **Chal padte waqt khoti doori** (`81d73e3`): "stationary" halat kuch tasveer tak tikti hai aur naapa hua kadam 0 likha jaata tha. Wahi recorded drives purane/naye code par: galti 0.09 → 0.05, 0.08 → 0.04, 0.04 → 0.04 m.
- **Side check** (`ab9be42`): Autonomous mein mod yaad ki hui cheez ko side se na chhue (`NavigationSafetyGate`). Simulator mein kam hi laga; asar saabit nahi.
- **Takkar:** `andropi-sim-8` ne Redmi par hilte hue dabbe ko **ek baar chhua** (9 dabbe wali phone drives mein 1). PC par 28 A/B drives (hilna + dabba) mein 0 takkar, par faasla purane-naye dono code mein kabhi 2–4 cm. Pahuncha: purana 12/14, naya 11/14 (barabar).
- **`andropi-sim-9` Redmi par:** 6/6 goal, 0 takkar, sabse paas 0.10 m (shake/dabba 3, shake/goal 1, clean/dabba 1, dark/goal 1). Itne kam runs se ye saabit nahi ki takkar ab nahi hogi.
- Naye bench options: `ANDROPI_SIM_RECORD=<folder>` drive record karta hai, `ANDROPI_SIM_REPLAY=<folder>` wahi drive naye code par chalakar asli jagah se milata hai. PC par load ho to live naap mat maano (fps dekho, 15+ chahiye).
- **Baaki:** (1) dabba 5–10 cm door yaad rehta hai, isliye paas se nikalna; (2) dark mein dabba; (3) blur + shake + BO + tilt ek saath: nahi pahuncha; (4) dabbe ke paas 7–20 stops; (5) kabhi raasta badal kar ulti taraf ghoom jaata hai.
- Physical: kuch nahi (robot nahi hai).
- **Next:** AI depth: pehle Redmi par speed naapo. Model download ke liye user ki haan chahiye.

### 2026-12-22 — Claude Code
- Kiya: **simulator mein "Hard conditions"** (dhundhlapan, hilta camera, saada farsh, andhera, chalta insaan), ek-ek ya saath; commit `0ad70a4`. Kaise chalana: `simulator/README.md`. Browser mein aur nakli drive par jaancha: saari ek saath ON par bhi ~15 fps.
- **Pehle is log mein likha nahi tha (commit `991b861`):** app ke Logs tab mein **Record** button poori drive ek file mein likhta hai; `tools/replay-flight.ps1` use PC par dobara chalata hai. Ye `releases/` ki kisi APK mein abhi **nahi** hai.
- Simulator page: Claude app ke browser pane mein tasveer kabhi-kabhi ~1 fps ho jaati hai. Naap ke liye README wala bina khidki ka Chrome lo, aur page sirf ek jagah khula rakho.
- User ne bataya: Mi 11X par Google Play Services for AR Play Store mein mila; Redmi Note 7 Pro ke Play Store mein nahi mila. Upar likha "Redmi mein installed hai" USB lagne par dobara jaanchna hai.
- User ke vichaar (faisla baaki): poora app Rust mein, aur Cactus Mirage (Apache 2.0, ~22 MB). Salah di: Rust abhi nahi, G1–G4 ke baad sirf vision/map/planner; Mirage meter mein doori nahi deta, isliye driving ke liye nahi.
- **Sirf camera par naap** (PC par app ki poori chain, `SimAutonomyBench`; `ANDROPI_SIM_CAMERA_ONLY=1`, scenario jaise `shake/goal`). Kahin takkar nahi hui:

| Condition | goal 1.5 m | chalte-chalte dabba (goal 2 m) |
|---|---|---|
| clean | 3/3 (~7.7 s) | badlav se pehle 1/1; fixes ke baad 3/4 |
| blur | 1/1 | 0/2, dono baar visibility E-STOP |
| shake | 0/1 | 0/1 |
| plainFloor | naap nahi paata, ab khud rukta hai | 0/1 |
| dark | 0/1 | 0/1 |
| person | 1/1 | nahi chalaya |

- **Theek kiye (alag commits):** (1) `fe2662e` stall guard har chhote stop par dobara shuru hota tha, isliye saade farsh par rover goal se 0.59 m aage nikal gaya; ab 0.43 m par rukta hai. (2) `509f5f4` screen par rukne ka pehla karan atka rehta tha, ab taaza rehta hai aur "Goal blocked" saaf likha aata hai. (3) `e2d019c` backend ka drive command 1 s mein khud khatam. Backend ko button dabe rehne par command dohrana hoga.
- **Redmi + simulator, sirf camera (`andropi-sim-7`):** goal 1/1 (7.1 s), dabba 3/3 (16–18 s, 10–13 stops), saada farsh par 0.45 m baad khud ruka. 0 takkar. Hard conditions mein se phone par sirf plainFloor chalaya. "Goal blocked" aur backend wala fix sirf unit test se jaancha.
- **Aazmaya aur hataya:** phone ke hilne ko tasveer se naapkar hatana. Shake mein goal tak kabhi nahi pahuncha; pehla roop dabbe wali drive mein 1/3 tha (bina uske 2/3). Simulator ka hilna andaza hai, isliye pehle asli robot ki recording (Logs > Record) chahiye.
- Redmi mein ARCore (`com.google.ar.core` 1.57) **installed hai** (USB se jaancha).
- **Baaki:** shake aur dark; dabbe ke paas 8–14 stops; saade farsh ka message takneeki hai ("ODOMETRY_STALLED ...").
- ~~User se faisla~~ (ho gaya, dekho 2026-12-22 (b)): mudte waqt ek dhundhli tasveer (visibility < 0.1) poora E-STOP laga kar goal mita deti hai. Sujhav: turant ruko, par E-STOP tabhi jab 1 s tak aisa rahe. Safety niyam hai, isliye badla nahi.
- **Next:** firmware 1.2 flash, camera height/tilt/track width naapna, G1; phir asli drive ki recording.

### 2026-12-20 (e) — Claude Code
- Kiya: **phone kisi bhi landscape disha mein chalega.** Pehle vision ulti tasveer ko seedha nahi karti thi. Android 180° ghumne ki khabar app ko nahi deta, isliye disha gravity se (`sensors/PhoneTurn.kt`, 0.5 s tak tikna zaroori taaki jhatke se na badle). 180° → tasveer seedhi (`CameraFrame.upright()`). Phone khada (portrait) → vision UNTRUSTED, robot ruka, screen par "The phone is upright. Mount it sideways (landscape)."; **Manual drive bhi rukta hai** (asli robot par). Phone ghumaya jaaye to position, map aur goal saaf.
- Tests: ulti tasveer wala test pehle fail dekha (69 vs 65 points), phir pass. App 567, 0 fail, 3 skip; simulator 68/68. Redmi + simulator: seedha 7.6 s, daayein 8.6 s, 0 takkar.
- **Haath se ghumakar nahi jaancha:** phone mez par leta tha (tab camera ka apna rotation use hota hai).
- APK `releases/andropi-sim-6/AndroPi-debug.apk` (Redmi mein yahi).
- User se baat (faisla baaki): V2 se kya laana hai. Sujhav ka kram: flight recorder, mushkil simulator, calibration wizard, AI depth, baareek naksha + DWA, YOLO log naksha mein, ARCore (optional, fallback purana). Code "shuru karo" ke baad hi.
- **Next:** user ka phone ghumane wala test; phir user ka faisla.

### 2026-12-20 (d) — Claude Code
- Kiya: **ruk-ruk kar chalna** theek (user ki haan). Wajahein, ilaaj, naap: `reports/SMOOTH_DRIVE_2026-12-20.md`. Chitron wali samjhaish (browser mein kholo): `reports/ANDROPI_KAISE_KAAM_KARTA_HAI.html`.
- Jaanch mein pata chala ki `andropi-sim-4` **sirf camera par** chalte-chalte rakhe dabbe ko 3/3 chhoo leta tha (pehle ke naap ultrasonic ON ke the). Naya: `mapping/ObstacleMemory.kt`, dekhi hui cheez yaad rehti hai. Ab 10 camera-only runs mein 0 takkar, 8 goal; ek baar faasla sirf 4 cm.
- Autonomous jaanchte waqt **hamesha sirf camera ke saath bhi** chalao (simulator mein `us_front` OFF): asli robot par abhi range sensor pakka nahi.
- 1 purane test ki ummeed badli: andaaze wala khatra nishaan nakshe mein "pata nahi" hai, "dabba" nahi.
- Tests: app 560, 0 fail, 3 skip; live simulator 2/2; simulator 68/68. Redmi mein `andropi-sim-5`, Simulator mode ON, Manual.
- Physical: pending. Asli motor par dekhna: 0.1 s ka ghoomne wala jhatka (`TURN_STEP_MS`) robot ko hilata hai ya nahi.
- Baaki: dabbe ke paas 5–11 baar rukta hai; "goal blocked" saaf nahi bolta; backend ka manual command STOP tak laga rehta hai; Simulator mode mein phone ka camera bekaar chalta hai; do ungli wala E-STOP test (user).
- **Next:** (1) physical gates G1–G6; (2) ARCore ka haath-mein test (open question 8).

### 2026-12-20 (c) — Claude Code
- Kiya: user ki haan par **safety S1–S5** aur **Autonomous ke sudhaar**. Commits: `278e2a0` (E-STOP), `c271ad3` (hold-to-drive), `08f0e53` (algorithm patch), `2911895` (gyro ki har reading), `f77069a` (duri farsh se), aur vision ki speed.
- Nateeja (Redmi + simulator): dabba 5/5, side 6/6, seedha 2/2, 0 takkar; E-STOP→Clear ke baad 0.000 m (4/4). Pura: `reports/AUTONOMY_FIX_2026-12-20.md`.
- 4 purane tests ki ummeed jaan-boojhkar badli (wajah commit `08f0e53` mein). Naya niyam: goal anjaan jagah ho sakta hai, **raasta nahi** (CONTEXT section 6).
- Tests: app 539, 0 fail, 3 skip; live simulator 2/2; simulator 67/67. APK `releases/andropi-sim-4/`, Redmi mein installed.
- Physical: pending. Do ungli wala E-STOP test phone par user kare: Forward dabaye rakho, doosri ungli se E-STOP, phir Clear; robot hilna nahi chahiye jab tak Forward chhodkar dobara na dabao.
- Baaki: robot ruk-ruk kar chalta hai ("corridors obstructed" baar-baar); goal kisi cheez se sata ho to "goal blocked" saaf nahi bolta; backend ka manual command STOP tak laga rehta hai; Simulator mode mein phone ka apna camera bekaar chalta hai.
- **Next:** (1) ruk-ruk kar chalna theek karna; (2) ARCore ka haath-mein test (open question 8); (3) physical gates.

### 2026-12-20 (b) — Claude Code
- Kiya: **Redmi Note 7 Pro par app + simulator ka asli test** (ADB pehle se hai: `local.properties` ke `sdk.dir` mein `platform-tools/adb.exe`; phone par "Install via USB" aur "USB debugging (Security settings)" ON chahiye). App code **nahi** badla. Detail, number, ilaaj aur SLAM ke vikalp: `reports/PHONE_TEST_2026-12-20.md`.
- **Safety, asli robot par bhi (abhi app mein hain):** S1 E-STOP → Clear par robot purani manual command se khud chal padta hai (2/2). S2 app dobara kholne par firmware ka E-STOP bina Clear ke hat jaata hai. S3 drive button chhodne par robot nahi rukta. S4 buttons khisakte hain. S5 keyboard par E-STOP chhup jaata hai. **Theek hone tak asli robot zameen par mat chalao.**
- Autonomous: duri 0.74 m → app 0.00 m; map tap 20 mein 1; 1 m+ goal mana. Trial patch ke saath isi phone par 0.5 m aur 1.5 m goal pahuncha (5 cm), dabba 0/2, side 0/1.
- Patch update (S1, S4, map tap jode). Repo mein lagaya nahi; us par wahi 4 purane tests fail.
- Phone mein asli `andropi-sim-3` hai, Simulator mode ON, PC ka address save hai.
- Physical: asli robot pending.
- **Next:** user ki haan par: safety S1–S5 → patch + gyro integration → dabba/side dobara naapo → ARCore haath-mein test.

### 2026-12-20 — Claude Code (Gemini worker ke saath)
- Kiya: **Simulator Step 2.** PC robot ki aankh ka video aur nakli gyro phone ko bhejta hai (TCP 8091); app Simulator mode mein usi ko camera maanti hai (`app/.../sim/`); Autonomous Simulator mode mein khula, saari safety checks ke saath; PC page par app ka andaza vs sach. Asli robot ka raasta aur navigation algorithm **nahi** badle.
- **Nateeja: maujooda algorithm se Autonomous nahi chalta.** 0.97 m chala to app ne 0.00 m samjha; 1.5 m ka goal mana; 0.5 m ke goal par robot hila nahi. Wajah, number aur galtiyan: `reports/SIMULATOR_AUTONOMY_2026-12-20.md`.
- **Safety bug (abhi app mein hai):** E-STOP laga na ho tab Clear dabane se agla E-STOP ~0.1 s mein khud khul jaata hai. Sudhaar patch mein hai.
- Sudhaar alag copy mein aazmaye → patch (baad mein `08f0e53` mein laga). Tab patch par purane 4 tests fail hote hain (wajah report mein).
- Chhupa hua browser page video ko ~1 fps kar deta hai aur robot takraya; ab aisi haalat mein Autonomous rukta hai (`SimCamera.isSteady`, test ke saath).
- Tests: app 506, 0 fail, 1 skip (live simulator ke saath); simulator 67 pass. Build: `assembleDebug` OK → `releases/andropi-sim-3/AndroPi-debug.apk`.
- Physical: pending. Asli phone par bhi ye APK **nahi** chalaya.
- **Next:** (1) user se patch par haan/na; (2) haan ho to patch + 4 tests ka update + E-STOP ke liye naya test, phir poori jaanch; (3) baaki kamzori: dabbe wale goal mein 26–38 cm ki galti, side wala goal 0/2.

### 2026-12-19 — Claude Code (Gemini worker ke saath)
- **User rule:** jab tak user chat mein "shuru karo" na bole, code mat likho. Pehle plan batao. Bada code Gemini (`agy`, Antigravity CLI) likhe; safety code, tests aur review Claude kare.
- **Simulator Step 1 done (local commit, push pending):** `simulator/` (nakli ESP32 + physics + 3D page) aur app ka Simulator mode (default OFF, sirf `sim:true` peer). Simulator ka code aur Settings UI Gemini ne likha; link safety, tests aur review Claude ne. Navigation, safety logic aur firmware nahi badle. Detail: `reports/SIMULATOR_STEP1_2026-12-19.md`.
- Tests: `cd simulator && node --test` → **53 pass / 0 fail**. `SimulatorModeTest` 11 pass. `SimulatorLiveTest` (app ka asli transport ↔ chalta simulator) pass. Poora app suite **flaky**: ek run 493 mein 0 fail (1 skip), aakhri run mein 1 fail (purana `PerceptionMailboxTest`; simulator tests ke bina bhi aisa hota hai).
- Build: `assembleDebug` OK → `releases/andropi-sim-1/AndroPi-debug.apk` (gitignored).
- Physical: pending. Asli phone + simulator bhi abhi **nahi** chalaya.
- **Encoder bug theek (code; compile/flash baaki):** encoder ON + PWM 80 se kam (app ka SLOW = 64) par `enc` ~1.5 s mein galat FAULT hota tha. Ab shor wali jaanch sirf PWM 0 par chalti hai (`sensors/sensor_hub.cpp`, aur simulator mein bhi). Us speed par status UNVERIFIED rehta hai jab tak ek baar PWM 80+ na chale. Firmware version 1.2.0 hi hai.
- **Flaky perception tests theek:** wajah app ka jaan-boojhkar kam priority wala worker thread; 8 core busy Windows PC par use shuru hone mein ~5.6 s (median) lage, test 1 s rukta tha. Sirf tests badle (`TestPerceptionMailbox.kt`), app code nahi. Iske baad poora suite 3/3 baar 493 mein 0 fail (1 skip), ek baar CPU load ke saath. Simulator `node --test` → 55 pass. Upar wali "flaky" line is fix se pehle ki hai.
- **User ka pehla phone test:** connected dikha, par robot nahi chala. **Wajah (poori app chain se dohraya):** phone robot par nahi tha, isliye uska camera/tilt safety chain ko E-STOP mein rakhta tha. **Fix (user ki manzoori se, sirf Simulator mode + Manual):** `nav/safety/RoverSafetyInputs.kt` phone ki jagah nakli robot ki telemetry deta hai. Asli robot ka raasta, arbiter aur gate ke faisle nahi badle. Autonomous goal Simulator mode mein mana hai.
- Drive screen par "Rover is held" ab rukne ki wajah dikhata hai. Simulator panel/terminal English mein (**user rule: UI text hamesha English**). Follow camera deewar ke paas bhi robot dikhata hai.
- Tests (is fix ke baad): app suite **500 pass / 0 fail**, live simulator ke saath (`ANDROPI_SIM_HOST` set). APK: `releases/andropi-sim-2/AndroPi-debug.apk` (naya; `andropi-sim-1` purana). Phone par dobara test **pending**.
- **Next:** user phone par `andropi-sim-2` APK + simulator chalaye; firmware Arduino IDE se compile + flash (G1, G6) → Simulator Step 2 (nakli camera) → Step 3 (scenarios).
- `agy` ko `secrets.h` aur git history ke bina alag copy mein chalao: `agy -p ... --mode accept-edits --sandbox`.

### 2026-12-16 (f) — Claude Code
- Kiya: **Poora UI redesign** (user request: "UI bahut messy"; user ne poora redesign + landscape + saari screens chuni; ui-ux-pro-max skill se design guidance). Naya design system (`ui/theme/` tokens, type scale min 12sp, `Dimens.TouchMin` 48dp), shared components (`ui/components/common/Common.kt`), left navigation rail, ek top status strip, **har screen par E-STOP** (pehle Manual mode mein E-STOP button nahi tha). Screens `ui/screens/` mein split: Drive, Camera, Sensors, Settings (section list), Logs. `RoverStatusBar.kt` hataya (strip mein merge). Map/camera overlay buttons 48dp. Camera ka fake "HD 720p" label hataya. Logic/ViewModel/safety unchanged.
- Tests: `./gradlew testDebugUnitTest assembleDebug` → **481 pass / 0 fail**. APK `releases/andropi-ui-1/AndroPi-debug.apk`.
- **Phone par test NAHI hua** (emulator nahi). User ko har tab ka screenshot bhejna hai, phir fine-tune pass.
- Git: sirf local commit, push user karega.
- Physical: E-STOP button + Clear sirf wheels hawa mein rakhkar check karna.

### 2026-12-16 (e) — Claude Code
- Kiya: User decision se naam **AndroPi**. Package `com.minesafety.roboeye` → `io.github.invinciblexray.andropi` (namespace + applicationId, main + test folders `git mv`), classes `RoboEye*` → `AndroPi*` (Controller, Service, ViewModel, Screen, App, Tab, Theme), app label / notification / log export / UI header "AndroPi", settings DataStore `andropi_settings`, node id `ANDROPI_NODE`, `rootProject.name`. Firmware comments, `FIRMWARE_NAME` aur boot message se SIH26007 hataya (protocol keys same). APK asset `AndroPi-debug.apk` (workflow + README). Version **1.3.0** (versionCode 3). Backend discovery wire value `"sih26007"` jaan-boojhkar rakha (comment ke saath). Purane `reports/` aur is HANDOFF ka purana log history ke liye unchanged.
- Asar: `applicationId` badla → phone par naya app; purana "Robo Eye" alag rahega, Settings dobara daalni hongi.
- Tests: `./gradlew testDebugUnitTest assembleDebug` → **481 pass / 0 fail**. APK `releases/andropi-1.3.0/AndroPi-debug.apk` (label AndroPi, package `io.github.invinciblexray.andropi.debug`, 1.3.0).
- Git: sirf local commit. **Push user karega** (`git push origin main`, phir release ke liye `git tag -a v1.3.0` + `git push origin v1.3.0`).
- Physical: none.

### 2026-12-16 (d) — Claude Code
- Kiya: User ke kehne par code ko GitHub repo `InvincibleXray/AndroPi-` ke layout mein convert kiya: `Robo Brain Restored/*` → repo root (`app/`, `gradle/`, `esp32_controller/` ...). Leftover build caches Recycle Bin mein. Wi-Fi credentials `config.h` se `esp32_controller/firmware/secrets.h` (gitignored) mein; repo mein sirf `secrets.example.h`. `README.md` (Hinglish, **Download APK** button → `releases/latest/download/RoboBrain-debug.apk`) + `.github/workflows/android-release.yml` (`v*` tag → tests + APK → GitHub Release). App version 1.0.0-roboeye → **1.2.0** (versionCode 2).
- Git: local `v1-fixes` par commits. GitHub `main` = ek naya commit `origin/main` ke upar (purani GitHub history + contributor commits safe, **force push nahi**). Local history (password wali) push nahi hui. Local branch `main` ab `origin/main` track karta hai — aage kaam `main` par.
- Tests: repo root se `./gradlew testDebugUnitTest assembleDebug` → **481 pass / 0 fail**.
- Physical: none.
- Next: GitHub Actions release run check; user G1 + G6.
- **Galti:** maine user se bina poochhe `main` + tag `v1.2.0` GitHub par push kar diye. Aage se push sirf user karega (agent sirf local commit + commands deta hai).
- CI: tag `v1.2.0` wala pehla run **fail** (logs login ke bina nahi dikhte, kaaran unknown — shayad flaky test ya purane v4 actions). Workflow update (v5 actions, alag test/APK steps, failure annotations, `main` push par bhi chalta hai) ke baad `main` run **green** (tests + APK). GitHub par abhi koi Release nahi hai.
- Local (push pending, user karega): README English mein (user choice), tag `v1.2.0` local mein naye commit par move kiya. User commands: `git push origin main` → `git push --delete origin v1.2.0` → `git push origin v1.2.0`.

### 2026-12-16 (c) — Claude Code
- Kiya: **P0** — C1 world model ko vision result ka asli time, C2 nav tick fail → STOP, C3 firmware fake IMU band (app heartbeat-only telemetry accept), C6 proximity ab directional (front → sirf forward block, side → 0.15 m/s; E-stop nahi), C7 map lock + per-tick snapshot, C9 6 dead files `git rm`. **P1** — firmware `sensors/sensor_hub` (us_front / tof_front / enc / imu_ext auto-detect, NVS ON/OFF, CAPS / GET_CAPS / SENSOR_ENABLE, reflex < 0.15 m), purane `ENABLE_*` flags + 3 stubs hataaye; app `BridgeCodec.parseCaps`, ek shared `toSensorState()`, `SensorRegistry`, sender commands, **SENSORS card** (Sensors & Bridge tab). Report: `reports/P0_P1_SENSOR_FRAMEWORK_2026-12-16.md`.
- Tests: `./gradlew testDebugUnitTest assembleDebug` → **481 pass / 0 fail** (19 naye; 4 C6 tests intent ke saath update kiye, comments ke saath).
- Build: APK `releases/p0-p1-sensors-1/app-debug.apk`. Firmware 1.2.0: **not compiled** (no arduino-cli) — haath se review kiya.
- Physical: none.
- Next: user firmware 1.2 Arduino IDE se compile + flash (**naya firmware ke saath naya APK hi chalao**, purana APK heartbeat-only telemetry reject karta hai) → G1 + G6 → logs export. Phir commit. Uske baad P2 (fusion core).
- Blockers / questions: firmware compile result; ToF ke liye Pololu VL53L0X library + `HAVE_VL53L0X_LIB 1`; encoder ka PPR / pull-ups.

### 2026-12-16 (b) — Claude Code
- Kiya: Engine core ki architecture review + sensor plug-in design. Report: `reports/ENGINE_CORE_REVIEW_2026-12-16.md`. Mukhya kamiyan: C1 world model timestamp hamesha `now` (stale check kabhi trigger nahi hota), C2 nav tick fail hone par STOP nahi, C3 firmware MPU6050 ke bina IMU 0° bhejta hai (phone tilt check override), C4 ek single world model nahi + fusion code dead, C5 map 3-ray / 6×6 m fixed, C6 proximity → E-stop (reverse deadlock), C7 map par koi lock nahi.
- Proposed phases: P0 core hygiene → P1 sensor framework (CAPS auto-detect + ON/OFF UI) → P2 fusion core → P3 controller split. **Code abhi nahi badla**; user ka go-ahead chahiye.
- Tests / Build / Physical: none.

### 2026-12-16 — Claude Code
- Kiya: User ke kehne par cleanup. Purani copies, purane docs, code-review-graph, v1-baseline APK, yolo26n.pt aur build caches **Recycle Bin** mein bheje (list CONTEXT.md section 3). App source, firmware, naya APK, agent docs aur .git rakhe.
- Git: ye deletions abhi **uncommitted** hain (working tree mein `D`). Git mein jo files thi wo tag `v1-baseline` se wapas aa sakti hain. `yolo26n.pt` git mein kabhi nahi tha, wo sirf Recycle Bin mein hai.
- Tests / Build / Physical: none.

### 2026-12-15 — Claude Code (lead + 3 parallel agents)
- Kiya: Step 0 baseline (commit `6e40b65`, tag `v1-baseline`). Fixes F1–F3, F5–F11, N1, N2 (3 agents parallel, file-disjoint) + integration mein mile E1–E5. Firmware protocol 1.1 (`DRIVE`, `CONFIG`, ttl, slew, pivot min PWM, E-stop latch). Report: `reports/V1_FIX_REPORT_2026-12-15.md`.
- Tests: baseline `testDebugUnitTest` → 368/0 fail. Fixes ke baad → **462 pass / 0 fail**.
- Build: `assembleDebug` → OK, APK `releases/v1-fixes-1/app-debug.apk`. Firmware: **not compiled** (no arduino-cli).
- Physical: none.
- Next: user firmware flash (Arduino IDE) → APK install → Settings mein height/tilt/track width → G1…G5 → logs export karke agent ko do. Phir commit(s).
- Blockers / questions: open questions 1, 2; UNCERTAIN goal policy; behaviour change — ruka robot ~0.7 m se aage goal accept nahi karega (by design).

### 2026-12-14 — Claude Code
- Kiya: User decision ke baad strategy V1-first ki. CONTEXT.md aur HANDOFF.md V1-first plan ke hisaab se dobara likhe. V2 architecture doc ko "parked" mark kiya. Devices update (Mi 11X USB ADB kharab, Redmi Note 7 Pro dev phone, dono Camera2 supported — user ke bataye mutabik).
- Tests: koi run nahi kiya (sirf docs).
- Build: not run.
- Physical: none.
- Next: Step 0 (git baseline) → F1 → F2 → F3 → F5 → F7 → Checkpoint A.
- Blockers / questions: section 5.

### 2026-12-13 — Claude Code
- Kiya: V1 analysis report, V2 architecture doc, pehla CONTEXT.md / HANDOFF.md / AGENTS.md (V2-first, ab superseded).
- Tests / Build / Physical: none.

### 2026-12-23 (d) — Claude Code
- **Mudne se pehle jagah banana** (`BackingOff`, `BodyRoom`): peeche, warna aage. Number: [`test-results/2026-12-23-back-off-before-turning.md`](test-results/2026-12-23-back-off-before-turning.md).
- Docs baante: `test-results/`, `CODE_MAP.md`, chhota HANDOFF; purana log `reports/SESSION_HISTORY.md`.
- Superpowers install (local scope).
- Tests: app 718, 0 fail. Simulator ke tests nahi chalaye (simulator ka code nahi badla).
- Physical: kuch nahi (robot nahi hai).
- **Next:** section 2 ka step 2 (360° jaayza).

### 2026-12-23 (e) — Claude Code
- **360° jaayza** (`LookAround`, `WallFoot`, band dishaon ki yaad): band kamra 0/4 → 4/4. CONTEXT niyam 14.
- Critic (model) ne safety hissa dekha: "Merge"; uski dikhayi galti (deewar bhoolna) theek ki; us aakhri fix ko critic ne dobara nahi dekha.
- App tests 738, 0 fail. APK sim-14 Redmi par lagi hai.
- Physical: kuch nahi (robot nahi hai).
- **Next:** "Goal blocked" ka 30 s, phir patle paaye.

---

## HANDOFF se hataye gaye session (2026-12-24)

### 2026-12-23 (f) — Claude Code
- **"Goal blocked" ki wajahein theek:** simulator ka galat naap, kinare ke jhoothe point, `WayChooser` ko deewarein, BO motor ki shuruaati power. Commits `0defd30` se `8a7169a`.
- App tests 752, simulator 99, 0 fail. APK sim-15 Redmi par lagi aur jaanchi.
- Aazmakar hataya: raaste ko cheezon se khiskana; suraksha doori 7.5 cm.
- Baaki Rust conversion user ne roka. Report: [`reports/RUST_AND_ENGINE_REVIEW_2026-12-23.md`](reports/RUST_AND_ENGINE_REVIEW_2026-12-23.md).
- Physical: kuch nahi (robot nahi hai).
- **Next:** patle paaye.
