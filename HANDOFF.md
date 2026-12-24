# AndroPi — HANDOFF (abhi ki haalat + agla kaam)

> Pehle [`CONTEXT.md`](CONTEXT.md) (niyam), phir ye file. **Bas ye do.** Baaki tabhi kholo jab kaam uska ho:
> tests aur number → [`test-results/`](test-results/README.md) · kaunsi file kya karti hai → [`CODE_MAP.md`](CODE_MAP.md) (usme khojo, poora mat padho) · purana log → [`reports/SESSION_HISTORY.md`](reports/SESSION_HISTORY.md)
>
> **Is file ko ~150 line se bada mat hone do.** Session ke ant mein section 1, 2 aur 6 badlo. Test ka nateeja yahan nahi, `test-results/` ki nayi file mein.

**Last updated:** 2026-12-24 · **By:** Claude Code

---

## 1. Abhi kahan hain

- **Robot abhi nahi hai, sirf phone** (Redmi Note 7 Pro, USB). Sab simulator mein, BO motor wala chhota robot maan kar (user, 2026-12-22).
- **Sabse nayi APK:** `releases/andropi-sim-17/AndroPi-debug.apk` (local, GitHub release nahi). Subah ke 10 sudhaar is mein **nahi** hain: naya APK banana aur Redmi par jaanchna baaki. Purani APK asli robot par mat chalao.
- **Firmware 1.2 abhi compile/flash nahi hua** (user Arduino IDE se karega). Physical gate ek bhi pass nahi.

| Hissa | Haalat |
|---|---|
| Khula raasta, ek dabba (sirf camera) | ✅ simulator + Redmi |
| 11 kamre (sirf camera) | ✅ 20/20 simulator; jagah kabhi sirf 4 cm |
| Cheez ke bagal mein mudna | ✅ simulator |
| BO motor | ⚠️ 11 kamre: 9–11/11, 0 takkar; `chairs`, `clutter` mein kabhi atakta hai |
| Band jagah (`pocket`) | ✅ 4/4 simulator, Redmi 27 s |
| Patle paaye (4 cm) | ⚠️ `chairs` 0/6 takkar; `twoboxes`, `pocket` mein kabhi 1–3 mm chhuna |
| Bada ghar (10 × 8 m, naksha 20 × 20 m) | ✅ simulator: 48 m, 20/20 stop |
| Jaani jagah + loop closure (Rust) | ✅ simulator |
| Seekhna: jhukav, doori, motor start, mudna, gyro | ✅ simulator; asli gyro par nahi |
| ARCore Off/On | ⚠️ Redmi par chalta hai, tulna baaki |
| Darje wala E-STOP | ✅ simulator + Redmi |
| Return home | ✅ simulator + Redmi |
| Follow me | ⚠️ sirf unit test, asli insaan ke saath nahi |
| Rust: vision, planner, naksha, position | ✅ baaki dimaag Kotlin mein |

---

## 2. Agla kaam (user ne manzoor kiya, 2026-12-23)

1. ~~Mudne se pehle jagah banana~~ ✅ Ho gaya: [`test-results/`](test-results/2026-12-23-back-off-before-turning.md).
2. ~~360° jaayza~~ ✅, ~~"Goal blocked"~~ ✅ [`test-results/`](test-results/2026-12-23-goal-blocked.md). Tang jagah mein atakna ✅ [`test-results/`](test-results/2026-12-24-stuck-in-tight-places.md).
3. **ARCore tulna haath mein phone lekar** (user ke saath, 5 minute). ARCore behtar nikle tabhi Auto.
4. **Tang jagah mein doori aur waqt:** BO motor se `chairs`/`clutter` kabhi 80 s mein bhi nahi pahunchta (jad nahi dhoondhi). BO motor ke saath cheezon se kabhi 1–4 cm hi bachta hai aur `pillars` mein 33–61 s lagte hain. Doori badhana. Dabbe/deewar ka door wala kinara camera ko nahi dikhta, wahin halka chhuna hota hai; kinare ki pehchan ek baar aazmayi, kaam ki nahi thi. ORB-SLAM3 GPLv3 hai, app mein mat daalo. Bade Rust crates ka `CARGO_TARGET_DIR` `%LOCALAPPDATA%\RoboBrainBuild` mein mat rakho (os error 32).
5. **Baaki dimaag Rust mein: CODE LIKHA, CHALAYA NAHI** (branch `rust-rest`, sirf local): farsh/cheez alag karna, yaad, faisla-engine, safety gate + E-STOP ki doosri raay, mudne ke kadam, idhar-udhar dekhna. User ke "start" ke baad: Rust + Kotlin compile, saare test (6 Native milaan bhi), recorded drives par barabari, naya APK `andropi-sim-18` + Redmi, `pocket` aur bada ghar ek baar, report, tab `main` mein merge + push. Us se pehle `rust-rest` push/merge **mat karo**.
   Code jaanch aur khule sawaal: [`CODE_REVIEW_2026-12-24`](reports/CODE_REVIEW_2026-12-24.md).
6. Screen Kotlin mein hi. Poori Rust screen baad mein alag se aazma sakte hain.

Aage ka sapna: zyada sensor, 4 pahiye, steering, self-driving jaisa system.

---

## 3. User ke faisle jo yaad rakhne hain

- **GitHub par push karte raho** (2026-12-23): har poora hua, jaancha hua badlav commit + `git push origin main`. Tag aur release ab bhi sirf user ke kehne par. Local branches `master` aur `v1-fixes` **kabhi push mat karo** (history mein Wi-Fi password).
- **Har test ki apni file** `test-results/` mein: kya dikkat mili, kya nahi, asli number.
- **Aazmao, "fayda nahi" kah kar mat roko;** web aur GitHub par bhi dhoondho. Quality nahi giregi. Rust barabar ho tab bhi chalega.
- E-STOP badalne ki khuli chhoot. Operator ka STOP aur link tootna sabse upar.
- **Repo public, Apache 2.0**: copy karna theek, credit chahiye (`NOTICE`, `CITATION.cff`). GPL ya bina-licence code repo mein kabhi nahi.
- Skill `android-profiler` (Google, Apache-2.0) `.claude/skills/` mein laga hai, git se bahar. Redmi par Perfetto service band hai: `simpleperf` (`run-as`) chalta hai.
- Mirage model nahi. ARCore optional ho, na chale to purana tareeka.
- `code-review-graph` bade badlav ka asar dekhne ke liye; chhoti khoj grep se. Graphify nahi.
- Superpowers is project mein laga hai (local). Kaam na aaye to: `claude plugin uninstall superpowers@claude-plugins-official --scope local`.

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

## 5. Open questions (user se)

1. Robot milne par naapna hai: pahiyon ke beech ki doori, camera ki height + tilt, lens pahiyon se kitna aage, poori chaudai + lambai.
2. V1 ka backend (telemetry, video upload, login) aage chahiye ya nahi?
3. Mi 11X par Wireless debugging try kiya?
4. "Robo Remote" baad mein Arbiter ke manual channel se judega: sahi hai?
5. User ko haath se jaanchna hai: Simulator mode OFF, Start, phone ko ek landscape se doosre mein ghumao. Do ungli wala test: Forward dabaye rakho, doosri ungli se E-STOP, Clear; robot na hile.
6. Peeche hatte waqt robot us farsh par ja sakta hai jahan wo khud abhi khada tha, bhale naksha use FREE na kahe? Abhi code haan kehta hai, CONTEXT niyam 12 nahi.

---

## 6. Pichhla session

### 2026-12-24 (din) — Claude Code + 5 agent, sirf code
- Teeno Rust hisse `rust-rest` mein jode, aaj ke niyam unme bhi laaye. Phir poori code jaanch aur theek karna: [`CODE_REVIEW_2026-12-24`](reports/CODE_REVIEW_2026-12-24.md).
- **Kuch compile/test/simulate nahi hua.** User ke "start" se pehle gradle, cargo, simulator, adb **mat chalao**.
- Physical: kuch nahi.

### 2026-12-24 (subah) — Claude Code + 2 agent + Helium
- **Tang jagah mein atakna theek:** 10 jad mili, har ek ka apna commit. Number, tareeka aur kya baaki: [`stuck-in-tight-places`](test-results/2026-12-24-stuck-in-tight-places.md).
- App tests 860, Rust 15, 0 fail.
- Simulator ka Chrome GTX 1650 par: `--force_high_performance_gpu`. Do simulator saath mat chalao, CPU 100 % aur tasveerein atakti hain.
- User ne simulation band karwaya (PC par kaam tha). Dobara tabhi jab user bole.
- **Rust ke teen hisse** agent alag worktree mein likh rahe hain; compile, Kotlin se milaan aur merge baaki.
- Dekhne ke liye `http://127.0.0.1:8090/?watch`: ye page robot ko tasveer nahi bhejta.
- Physical: kuch nahi. **Next:** naya APK + Redmi, Rust ke hisse milana, `pocket` aur bada ghar ek baar, phir user ke saath ARCore tulna.

### 2026-12-24 (raat) — Claude Code + Helium (Antigravity)
- **User ki raat wali list:** ghar jitna naksha, jaani jagah ki pehchan, loop closure (dono Rust), bada ghar simulator mein, ARCore Off/On, seekhna: mudne ka kadam aur gyro. Sab `main` par.
- Ek-ek test: [`known-places`](test-results/2026-12-24-known-places.md), [`legs-and-corners`](test-results/2026-12-24-legs-and-corners.md), [`turn-steps`](test-results/2026-12-24-turn-steps.md), [`gyro-learning`](test-results/2026-12-24-gyro-learning.md), [`arcore-off-on`](test-results/2026-12-24-arcore-off-on.md).
- App tests 835, Rust 15, simulator ke kamre 16, 0 fail.
- Aazmakar hataya: kinare dhoondhna (`EdgeFinder`: 138 sahi, 396 chhoote, 81 galat), naksha ki aadhi copy.
- **ARCore Auto nahi bana:** pehle tulna chahiye, uske liye user ka haath aur roshni.
- Physical: kuch nahi (robot nahi hai).
- **Next:** user ke saath ARCore tulna (tareeka `arcore-off-on` mein), phir section 2.
