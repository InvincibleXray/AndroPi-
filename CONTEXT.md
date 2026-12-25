# AndroPi — Project Context (sabhi AI agents ke liye)

> **Naam (2026-12-16, user decision):** project / app ka naam **AndroPi** (Android + Raspberry Pi). Package `io.github.invinciblexray.andropi`. Purane naam "Robo Eye" / "Robo Brain" / `com.minesafety.roboeye` / SIH26007 hata diye (sirf purani `reports/` mein history ke taur par hain). Backend discovery ka wire value `"sih26007"` jaan-boojhkar rakha hai (backend se compatibility).

> Ye file **stable context** hai: project kya hai, kya decide ho chuka hai, kaunse rules kabhi nahi tootenge.
> Abhi kya chal raha hai aur agla kaam kya hai → [`HANDOFF.md`](HANDOFF.md) padho.
> Ye file Claude Code, Antigravity, Codex — sabke liye hai. Kaam shuru karne se pehle dono files poori padho.

**Last updated:** 2026-12-25 (Claude Code) — **Decision: V1-first. V2 parked.**

---

## 1. Project kya hai

Ek **vision-based autonomous ground robot**:
- **Dimaag:** Android phone. Camera + phone IMU + AI models phone par chalte hain.
- **Muscles:** ESP32 + TB6612FNG motor driver + 2 DC motor (differential drive).
- **Goal:** Robot sirf phone ke camera + IMU se khud chale — obstacle se bache, goal tak jaaye, aage chalke follow kare aur map banaye.
- **Hardware rule:** Abhi koi naya sensor nahi (no ultrasonic, ToF, encoder, LiDAR). System inke **bina** kaam kare. Ye baad mein sirf accuracy badhane ke liye aayenge — dependency mat banao.

## 2. Strategy: V1-first (2026-12-14 ka user decision)

- **V1 hi active codebase hai.** Ye hardware par test ho chuka hai (manual drive zameen par, Wi-Fi link, ESP32 motor control). Isko **incremental fixes** se sudhaarna hai — big rewrite nahi.
- **V2 parked hai.** `reports/ROBO_BRAIN_V2_ARCHITECTURE.md` future direction ke liye reference hai, abhi implement nahi karna. Wajah: V2 ke kai hisse (ARCore, ultrawide, QNN) user ke available devices par verify nahi ho sakte.
- **Har V1 fix V2 ki direction mein ho**, taaki kaam do baar na karna pade. Example: `DRIVE{v,ω}` protocol, camera params Settings mein, log export.
- **Backward compatibility:** Firmware naye aur purane dono commands samjhe, taaki jo abhi chal raha hai wo na toote.

## 3. Folder map

**GitHub (2026-12-16 se):** repo `InvincibleXray/AndroPi-` (**public**), remote `origin`, branch **`main`** GitHub ko track karta hai. Android project ab repo root par hai (pehle `Robo Brain Restored/` subfolder tha). **Local branches `master` aur `v1-fixes` kabhi push mat karna** — unki history mein Wi-Fi password hai. Wi-Fi credentials sirf `esp32_controller/firmware/secrets.h` (gitignored) mein. Naya APK release: `vX.Y.Z` tag push → GitHub Actions.

| Path | Kya hai | Status |
|---|---|---|
| `app/` + root Gradle files | **AndroPi Android app** (Kotlin, Compose, package `io.github.invinciblexray.andropi`) | **ACTIVE — yahi code badalna hai** |
| `rust/` | Vision, planner, naksha, localization, cheezon ki yaad aur faisla-engine ka hisaab Rust mein (`rust/README.md`); Kotlin wale barabar ke versions app mein hain. Safety gate, arbiter aur E-STOP ka faisla Kotlin hi karta hai; Rust doosri raay hai jo faisla sirf aur sakht kar sakti hai | ACTIVE |
| `esp32_controller/firmware/` | **V1 ESP32 firmware** (Wi-Fi password `secrets.h` mein, gitignored) | **ACTIVE — firmware changes yahan** |
| `simulator/` | PC par nakli ESP32 + 3D kamra (Node + Three.js); chalana: `simulator/README.md` | ACTIVE — firmware ka behaviour badlo to yahan bhi badlo |
| `README.md`, `.github/workflows/android-release.yml` | GitHub README + `v*` tag par APK release banane wala workflow | GitHub |
| `releases/v1-fixes-1/app-debug.apk` | V1 fixes ka APK (2026-12-15, gitignored) | Purana |
| `releases/p0-p1-sensors-1/app-debug.apk` | P0 + P1 APK, purana naam "Robo Eye" (2026-12-16, gitignored) | Purana |
| `releases/andropi-1.3.0/AndroPi-debug.apk` | AndroPi 1.3.0 APK (gitignored) | Purana |
| `releases/andropi-sim-2/AndroPi-debug.apk` | Simulator mode, sirf Manual (gitignored) | Purana |
| `releases/andropi-sim-13/AndroPi-debug.apk` | **Latest APK**: Simulator mode, Autonomous, flight recorder (gitignored) — firmware 1.2 ya simulator ke saath | Install ke liye |
| `reports/ROBO_BRAIN_ANALYSIS_AND_IMPROVEMENT_PLAN.md` | V1 ka bug/design analysis (file:line ke saath) | **V1 fixes ka source** |
| `reports/V1_FIX_REPORT_2026-12-15.md` | V1 fixes ki report | V1 fixes detail |
| `reports/ENGINE_CORE_REVIEW_2026-12-16.md` | Engine core architecture review (C1–C9) + sensor design | Design |
| `reports/P0_P1_SENSOR_FRAMEWORK_2026-12-16.md` | P0 core fixes + P1 sensor auto-detect report | Latest status |
| `reports/ROBO_BRAIN_V2_ARCHITECTURE.md` | V2 design | Parked — sirf reference |
| `reports/phase_3*.md` | V1 ke purane diagnostic reports | History |
| `test-results/` | Har test ka nateeja, ek test ek file | ACTIVE |
| `CODE_MAP.md` | Har source file ek line mein (`node tools/code-map.mjs` se banta hai) | ACTIVE |
| `reports/SESSION_HISTORY.md` | 2026-12-23 tak ka purana HANDOFF | History |

**Cleanup (2026-12-16, user ke kehne par):** purani copies aur docs Recycle Bin mein bheje gaye: root `esp32_controller/` (firmware backup), `ROVER Brain APP/`, `AndroPi--main/`, `.code-review-graph/`, `releases/v1-baseline/` APK, `ROBO_BRAIN_MASTER_CONTEXT.md`, `RECOVERY_MANIFEST.md`, `ROBO_BRAIN_CHAT_HISTORY.md`, `ROBO_BRAIN_FILE_AUDIT.txt`, aur `Robo Brain Restored/` ke `prompt.txt`, `phase6e1_prompt.txt`, `yolo26n.pt` + build caches. Inme se jo git mein the wo commit `6e40b65` (tag `v1-baseline`) mein abhi bhi hain. Wapas chahiye to `git checkout v1-baseline -- "<path>"` chalao, ya Recycle Bin se restore karo.

## 4. Hardware aur devices

**ESP32 firmware (`config.h` — ye sahi source hai):**
- Left motor: PWM=GPIO19, IN1=18, IN2=13 · Right motor: PWM=GPIO23, IN1=21, IN2=22 · STBY=GPIO25
- PWM: 20 kHz, 8-bit (0–255), deadband min 45
- Wi-Fi: ESP32 **STA mode**, phone hotspot SSID `Mi11x` se judta hai; TCP NDJSON server port **8080**. USB serial 115200 baud bhi supported.
- Watchdog: 1500 ms. Telemetry 10 Hz.
- Physically verified (Phase 3D.2): manual PWM Slow 64 / Normal 128 / Fast 255, forward/reverse/stop sahi.
- Physically verified (Phase 3E.2): autonomous command se wheels ghoome (PWM 89) — **sirf bench par, pahiye hawa mein. Zameen par autonomous drive kabhi test nahi hua.**
- Optional sensors (firmware 1.2, protocol 1.2): **runtime auto-detect + app se ON/OFF** (`sensors/sensor_hub.cpp`, NVS mein save, default OFF). HC-SR04 TRIG 27 / ECHO 26 (divider), VL53L0X ToF I2C 0x29, MPU6050 I2C 0x68 (SDA 32 / SCL 33), encoders 34/35/36/39 (external pull-ups). Absent/OFF sensor telemetry mein field nahi bhejta (no fake values). Purane `ENABLE_*` compile flags hata diye (2026-12-16).

**Phones:**
| Device | Role | Notes |
|---|---|---|
| **Mi 11X** (Snapdragon 870) | Robot par final runs | **USB ADB kaam nahi karta.** APK file copy karke install hota hai. Wireless debugging (Android 11+) try nahi hua. Camera2 supported (user ne bataya). |
| **Redmi Note 7 Pro** (Snapdragon 675) | Daily dev/testing | Kamzor processor. Camera2 supported (user ne bataya). ADB chalta hai. ARCore: Google ki official list mein hai aur installed hai, par Depth API nahi (2026-12-20). |
| Redmi 6A | Low-end reference | V1 pehle isi par validate hua tha |

**Physically naapna baaki (unknown):**
- Track width: firmware 0.20 m vs app 0.35 m — kaunsa sahi, unknown.
- Phone camera ki floor se height aur tilt (V1 mein galat 0.95 m hardcoded).
- Phone ka **lens pahiyon ke dhure (wheel axle) se kitna aage** hai (cm). Setting: "Lens ahead of the wheels", default 0.11 m. 9 cm galat ho to dabba 5–10 cm galat jagah yaad rehta hai (simulator mein naapa).
- Robot ki **poori chaudai aur lambai** (pahiye + phone ke saath). Setting: "Rover width / length", default 0.35 × 0.45 m (bada maana hua, surakshit). Asli se kam kabhi mat likho: saari dooriyan isi se banti hain.
- PWM → asli speed mapping.

**Dev laptop:** Intel i3 3rd gen — **bahut slow.** Full Gradle build kam se kam karo.

## 5. V1 ki known problems (fix list HANDOFF mein)

Detail: `reports/ROBO_BRAIN_ANALYSIS_AND_IMPROVEMENT_PLAN.md`.
- Stationary bootstrap unknown space ko 1.8 m tak FREE maan leta hai (**safety hole**).
- ZUPT bug: constant speed par seedha chalte hue pose rukta hai.
- Camera height 0.95 m / FOV 68° hardcoded; track width mismatch.
- (v, ω) → discrete MOVE_FORWARD / TURN_LEFT mein toot jaata hai; pivot PWM 45 zameen par kam.
- YOLO detections navigation/safety tak nahi pahunchte.
- Koi metric depth nahi (TTC sirf chalte waqt kaam karta hai).
- `AndroPiController.kt` god object (refactor sirf zaroorat par, chhote steps mein).

## 6. Non-negotiable safety rules (kabhi mat todna)

1. **Emergency STOP sab kuch override karta hai** — phone par bhi, ESP32 par bhi.
2. **Unknown space = not safe.** Koi shortcut jo unknown ko FREE maane, forbidden.
3. **Predicted motion ≠ measured motion.** Bheji gayi motor command ko kabhi measured displacement mat maano.
4. **AI kabhi safety gate bypass nahi karega.** Har motion command Arbiter + `NavigationSafetyGate` se guzarti hai.
5. **Stale data, tracking loss, invalid perception, link failure → STOP.** Turant, hamesha. Poora E-STOP kab, rule 13 mein.
6. **ESP32 watchdog hamesha ON.** Valid command na aaye to motors stop.
7. **Autonomous ground runs tabhi jab HANDOFF ke physical gates pass ho.** Tab tak autonomous sirf bench par (pahiye hawa mein) ya bahut dheemi speed par haath ready rakhkar.
8. **Manual PWM mapping 64/128/255 (Phase 3D.1) preserve karo** jab tak user na bole.
9. **Simulator kabhi chupke se nahi judega:** Simulator mode default OFF; ON mein sirf `sim:true` peer aur USB band, OFF mein `sim:true` peer reject. Asli firmware `sim` kabhi na bheje. Simulator mein pass hona physical gate ka pass **nahi** hai.
   - **Ek chhoot (user, 2026-12-19):** sirf Simulator mode + Manual mein phone ka camera/tilt nahi dekha jaata (phone robot par nahi hota); uski jagah nakli robot ki telemetry. E-STOP, link, stale telemetry, range aur rover tilt waise hi rokte hain. Asli robot par ye chhoot **kabhi nahi** (`nav/safety/RoverSafetyInputs.kt`).
   - **Simulator mode + Autonomous (2026-12-20):** koi chhoot nahi. Saari camera/tracking checks chalti hain, par simulator ke camera aur gyro par (TCP 8091, sirf `sim:true`). Video 5 fps se kam ya picture 0.5 s se purani ho to STOP.
10. **E-STOP sirf operator kholta hai** (2026-12-20): app restart, reconnect ya koi purana command use kabhi nahi kholta, aur Clear ke baad robot tabhi chalega jab naya command diya jaye. App sirf wahi latch khud khol sakti hai jo usne khud, taaza telemetry dekh kar lagaya; reconnect ke baad mila har latch operator ka maana jaata hai.
11. **Manual drive = dabaye rakho** (2026-12-20): button chhodte hi STOP; command 600 ms mein khud khatam ho jaata hai.
12. **Goal anjaan jagah ho sakta hai, raasta kabhi nahi** (user, 2026-12-20): planner sirf dekhi hui FREE cells se jaata hai. Sirf paas ka hissa saaf dikhe to raftaar 0.12 m/s. **Apne aap peeche** (2026-12-23) sirf dekhi hui FREE cells par, ya us farsh par jahan robot khud pichhle 30 s mein khada tha (user, 2026-12-25; yahi chhoot isi khisakne mein aage bhi): 0.12 m/s, kul 12 cm tak, tabhi jab mudne par kona kisi cheez se lagta ho. Peeche jagah na ho to usi tarah aage, 30 cm tak.
13. **Darje wala E-STOP** (user ne E-STOP badalne ki khuli chhoot di, 2026-12-23; pehle: dhundhli tasveer 1 s par E-STOP, baaki turant E-STOP):
    - **Turant ruko, goal rahe** (mudna aur peeche bhi nahi): dhundhli tasveer (< 0.10), rover ka data der se (is link ki aadat ke hisaab se 0.4–1.0 s, kabhi 1.0 s se zyada nahi), jhukav > 25°.
    - **E-STOP** (goal mit jaata hai): wahi gadbad 3 s chale, ya 1 s mein 3 alag jhuki readings, ya jhukav > 40°, ya link toota, ya operator. Gadbad aati-jaati rahe (3 s kabhi poore na hon) to 10 s baad goal mit jaata hai.
    - **Dobara chalna** tabhi jab kam se kam 0.3 s tak naya data + nayi tasveerein + position theek hon; gadbad baar-baar aaye to intezaar doguna (2.4 s tak). 1 s se lambe ruke ke baad dabaya hua button chhod kar dobara dabana padta hai.
    - Seekhi hui koi cheez E-STOP khol nahi sakti aur 1.0 s / 3 s ki seema badha nahi sakti.
14. **Bina dekhe sirf jagah par ghoomna** (2026-12-23; pehle bilkul mana tha): camera ke saamne sirf saadi deewar ho aur follow karne ko kuch na ho, tab robot raasta dhoondhne ke liye **jagah par mud sakta hai, aage-peeche kabhi nahi**. Shartein sab ek saath: gyro sach mein naap raha ho, tasveer andheri na ho, hold/E-STOP na ho, kono ko jagah ho, kul 5 s tak (phir 0.5 s lagatar dekhne ke baad hi dobara).
    - Deewar ka pair (`WallFoot`) sirf raasta **band** kar sakta hai ya mudna rok sakta hai. Wo kabhi raasta khol nahi sakta.
    - Dikhi hui deewar tabhi bhoolti hai jab camera usi disha mein uske **aage ka farsh** dekh le. Tasveer ka chup rehna ("kuch pata nahi") saboot nahi hai.
    - **Khula sawaal:** jo saadi deewar kabhi dikhi hi nahi, uska pata mudte waqt bhi nahi chalta (kona 13.6 cm tak jaata hai). Pakka ilaaj doori sensor hai.

## 7. Working rules for agents

- **Kabhi fabricated result mat likho.** Test run nahi kiya to likho "run nahi kiya". "Unit-tested", "build-tested", "physically tested" alag-alag likho. Hardware ya model performance bina naape claim mat karo.
- **Badlaav se pehle git baseline** (HANDOFF Step 0). Har fix alag commit mein.
- **Chhote, focused changes.** Ek fix = ek concern. Big refactor ya naye modules bina user ki permission ke nahi.
- **Laptop slow hai:**
  - Sirf related test class chalao (repo root se): `./gradlew testDebugUnitTest --tests "*PoseComplementaryFilterTest*"`
  - Poora `testDebugUnitTest` aur `assembleDebug` sirf checkpoint par.
  - Robolectric, emulator, instrumented tests avoid karo.
- **Existing tests delete mat karo.** Behaviour jaan-boojhkar badla ho (jaise safety fix) to test ki expectation update karo aur commit message mein wajah likho.
- **Autonomous ka har badlaav sirf camera ke saath bhi jaancho** (simulator mein range sensors OFF), sirf ultrasonic ke saath nahi. Ultrasonic ne ek baar camera-only takkar chhupa di thi (2026-12-20).
- **Firmware backward compatible rakho** — V1 ke purane commands chalte rahein.
- **Language:** docs aur user ko replies **Hinglish (Roman script)** mein. Code, identifiers, commit messages aur **screen par dikhne wala har text (app, simulator, terminal)** English mein.
- **Har session ke end par `HANDOFF.md` update karo** (chhota rakho), aur har test ka nateeja `test-results/` mein alag file.
- **GitHub:** jaancha hua kaam commit karke `main` par push karo (user, 2026-12-23). Tag, release aur force push sirf user ke kehne par. Branches `master` / `v1-fixes` kabhi push nahi (purani history mein Wi-Fi password).
- **Secrets:** Wi-Fi password `esp32_controller/firmware/secrets.h` (gitignored) mein hai — docs, logs, commit messages ya GitHub par kabhi copy mat karo.
- **Bade files commit mat karo:** `RoboBrain_Migration_Package.zip`, `*.pt`, `build/`, `.gradle/`, `.kotlin/`, APKs.
- Section 2 ya 6 se takraane wala change → pehle user se poochho.
