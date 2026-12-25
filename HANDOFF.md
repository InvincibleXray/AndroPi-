# AndroPi — HANDOFF (abhi ki haalat + agla kaam)

> Pehle [`CONTEXT.md`](CONTEXT.md) (niyam), phir ye file. **Bas ye do.** Baaki tabhi kholo jab kaam uska ho:
> tests aur number → [`test-results/`](test-results/README.md) · kaunsi file kya karti hai → [`CODE_MAP.md`](CODE_MAP.md) (usme khojo, poora mat padho) · purana log → [`reports/SESSION_HISTORY.md`](reports/SESSION_HISTORY.md)
>
> **Is file ko ~150 line se bada mat hone do.** Session ke ant mein section 1, 2 aur 6 badlo. Test ka nateeja yahan nahi, `test-results/` ki nayi file mein.

**Last updated:** 2026-12-25 · **By:** Claude Code

---

## 1. Abhi kahan hain

- **Robot abhi nahi hai, sirf phone** (Redmi Note 7 Pro, USB). Sab simulator mein, BO motor wala chhota robot maan kar (user, 2026-12-22).
- **Sabse nayi APK:** `releases/andropi-sim-19/AndroPi-debug.apk` (local, GitHub release nahi). Redmi par chhoti drive aur Return home **screen band karke** jaanche; E-STOP `sim-18` par. Purani APK asli robot par mat chalao.
- **Firmware 1.2 abhi compile/flash nahi hua** (user Arduino IDE se karega). Physical gate ek bhi pass nahi.

| Hissa | Haalat |
|---|---|
| Khula raasta, ek dabba (sirf camera) | ✅ simulator + Redmi |
| 11 kamre (sirf camera) | ✅ 20/20 simulator; jagah kabhi sirf 4 cm |
| Cheez ke bagal mein mudna | ✅ simulator |
| BO motor | ✅ simulator: 4 tang kamre 14/14, 0 takkar; ⚠️ cheez se kabhi 1–4 cm hi bachta hai |
| Band jagah (`pocket`) | ✅ simulator (BO 5/5, 36–73 s), Redmi 27 s |
| Patle paaye (4 cm) | ⚠️ `chairs` 0/6 takkar; `twoboxes`, `pocket` mein kabhi 1–3 mm chhuna |
| Bada ghar (10 × 8 m, naksha 20 × 20 m) | ✅ simulator: 48 m, 20/20 stop |
| Jaani jagah + loop closure (Rust) | ✅ simulator |
| Seekhna: jhukav, doori, motor start, mudna, gyro | ✅ simulator; asli gyro par nahi |
| ARCore Off/On | ⚠️ Redmi par chalta hai, tulna baaki |
| Darje wala E-STOP | ✅ simulator + Redmi |
| Return home | ✅ simulator + Redmi |
| Follow me | ⚠️ sirf unit test, asli insaan ke saath nahi |
| Rust: poora dimaag | ✅ Kotlin jaisa hi. Safety gate/E-STOP ka faisla Kotlin ka, Rust sirf aur sakht kar sakta hai |

---

## 2. Agla kaam (user ne manzoor kiya, 2026-12-23)

1. ~~Mudne se pehle jagah banana~~ ✅ Ho gaya: [`test-results/`](test-results/2026-12-23-back-off-before-turning.md).
2. ~~360° jaayza~~ ✅, ~~"Goal blocked"~~ ✅ [`test-results/`](test-results/2026-12-23-goal-blocked.md). Tang jagah mein atakna ✅ [`test-results/`](test-results/2026-12-24-stuck-in-tight-places.md).
3. **ARCore tulna haath mein phone lekar** (user ke saath, 5 minute). ARCore behtar nikle tabhi Auto.
4. **Cheezon se doori badhana:** BO motor ke saath kabhi 1–4 cm hi bachta hai. Dabbe/deewar ka door wala kinara camera ko nahi dikhta; kinare ki pehchan ek baar aazmayi, kaam ki nahi thi. ORB-SLAM3 GPLv3 hai, app mein mat daalo. Bade Rust crates ka `CARGO_TARGET_DIR` `%LOCALAPPDATA%\RoboBrainBuild` mein mat rakho (os error 32).
5. ~~Baaki dimaag Rust mein~~ ✅ [`rust-brain-and-curves`](test-results/2026-12-25-rust-brain-and-curves.md). Lambi drive Redmi par (garmi, battery, Rust ke der wale jawab) nahi naapi. Drives dobara chalane ke liye `tools/bench/`.
6. Screen Kotlin mein hi. Rover wala phone screen band karke chalta hai: [`screen-off`](test-results/2026-12-25-screen-off.md). Remote app banne tak zameen par screen **chalu** rakho (E-STOP).
7. **Remote app** (doosra phone): [plan](reports/REMOTE_APP_PLAN_2026-12-25.md), code nahi likha. User tay kare: autonomous mein remote ka link toote to ruke ya chalta rahe.
8. ARCore simulator mein seedha nahi chalta; recording + playback se tulna ho sakti hai (section 2 ka 3).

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

---

## 6. Pichhla session

### 2026-12-25 — Claude Code + Helium
- **Baaki dimaag Rust mein, jaancha aur `main` mein mila.** App tests 902, Rust 75, 0 fail.
- **Purani kami mili aur theek hui:** dheeme modh mein robot lagbhag seedha chalta tha (`CurveKeeper`). Saath mein 6 aur atakne ki wajah: [`rust-brain-and-curves`](test-results/2026-12-25-rust-brain-and-curves.md).
- Bada ghar 9/10 → 10/10: paas ke goal ke liye poora ghar ghoomna band (`FarWay`).
- Do simulator saath mat chalao, drive ke dauran compile mat karo: number kharab hote hain. Dekhne ke liye `http://127.0.0.1:8090/?watch`.
- Peeche hatne ka niyam 12 user ke "haan" se code jaisa hua. Screen band drive jaanchi, bekaar UI kaam hataya.
- Physical: kuch nahi (robot nahi hai). **Next:** remote app (user ke jawab ke baad), ARCore tulna, section 2 ka 4.

### 2026-12-24 (raat) — Claude Code + Helium (Antigravity)
- **User ki raat wali list:** ghar jitna naksha, jaani jagah ki pehchan, loop closure (dono Rust), bada ghar simulator mein, ARCore Off/On, seekhna: mudne ka kadam aur gyro. Sab `main` par.
- Ek-ek test: [`known-places`](test-results/2026-12-24-known-places.md), [`legs-and-corners`](test-results/2026-12-24-legs-and-corners.md), [`turn-steps`](test-results/2026-12-24-turn-steps.md), [`gyro-learning`](test-results/2026-12-24-gyro-learning.md), [`arcore-off-on`](test-results/2026-12-24-arcore-off-on.md).
- App tests 835, Rust 15, simulator ke kamre 16, 0 fail.
- Aazmakar hataya: kinare dhoondhna (`EdgeFinder`: 138 sahi, 396 chhoote, 81 galat), naksha ki aadhi copy.
- **ARCore Auto nahi bana:** pehle tulna chahiye, uske liye user ka haath aur roshni.
- Physical: kuch nahi (robot nahi hai).
- **Next:** user ke saath ARCore tulna (tareeka `arcore-off-on` mein), phir section 2.
