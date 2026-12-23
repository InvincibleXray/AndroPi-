# AndroPi — HANDOFF (abhi ki haalat + agla kaam)

> Pehle [`CONTEXT.md`](CONTEXT.md) (niyam), phir ye file. **Bas ye do.** Baaki tabhi kholo jab kaam uska ho:
> tests aur number → [`test-results/`](test-results/README.md) · kaunsi file kya karti hai → [`CODE_MAP.md`](CODE_MAP.md) (usme khojo, poora mat padho) · purana log → [`reports/SESSION_HISTORY.md`](reports/SESSION_HISTORY.md)
>
> **Is file ko ~150 line se bada mat hone do.** Session ke ant mein section 1, 2 aur 6 badlo. Test ka nateeja yahan nahi, `test-results/` ki nayi file mein.

**Last updated:** 2026-12-23 · **By:** Claude Code

---

## 1. Abhi kahan hain

- **Robot abhi nahi hai, sirf phone** (Redmi Note 7 Pro, USB). Sab simulator mein, BO motor wala chhota robot maan kar (user, 2026-12-22).
- **Sabse nayi APK:** `releases/andropi-sim-15/AndroPi-debug.apk`. Purani APK asli robot par mat chalao.
- **Firmware 1.2 abhi compile/flash nahi hua** (user Arduino IDE se karega). Physical gate ek bhi pass nahi.

| Hissa | Haalat |
|---|---|
| Khula raasta, ek dabba (sirf camera) | ✅ simulator + Redmi |
| 11 kamre (sirf camera) | ✅ 20/20 simulator; jagah kabhi sirf 4 cm |
| Cheez ke bagal mein mudna | ✅ simulator |
| BO motor | ⚠️ 6/7 thande start se, `pocket` mein kabhi atakta hai |
| Band jagah (`pocket`) | ✅ 4/4 simulator, Redmi 27 s |
| Patle paaye (4 cm) | ❌ camera ko nahi dikhte, ek takkar |
| Darje wala E-STOP | ✅ simulator + Redmi |
| Return home | ✅ simulator + Redmi |
| Follow me | ⚠️ sirf unit test, asli insaan ke saath nahi |
| Rust: vision, planner, naksha, position | ✅ baaki dimaag Kotlin mein |

---

## 2. Agla kaam (user ne manzoor kiya, 2026-12-23)

1. ~~Mudne se pehle jagah banana~~ ✅ Ho gaya: [`test-results/`](test-results/2026-12-23-back-off-before-turning.md).
2. ~~360° jaayza~~ ✅, ~~"Goal blocked"~~ ✅ [`test-results/`](test-results/2026-12-23-goal-blocked.md). **Baaki:** BO motor `pocket` mein kabhi ek jagah mudta rehta hai.
3. **Patle paaye:** kinaron se pehchan (arXiv 1708.04006).
4. **Rust SLAM:** loop closure aur 3 m se bada naksha. `apex-solver` aazmao; ARCore sirf tulna ke liye. ORB-SLAM3 GPLv3 hai, app mein mat daalo. Kornia SLAM aazmaya, ek camera par nahi chala ([`github-repos`](test-results/2026-12-23-github-repos.md)); loop closure apni odometry ke upar khud likhna hai. Bade Rust crates ka `CARGO_TARGET_DIR` `%LOCALAPPDATA%\RoboBrainBuild` mein mat rakho (os error 32), aur `dlltool` NDK ke `llvm-dlltool` se.
5. **Baaki dimaag Rust mein: ROKA GAYA** (user, 2026-12-23). Kharcha zyada, fayda kam (faisla-engine app CPU ka 1.9 %). User ke kahe bina shuru mat karo. Adhoora kaam local branches `worktree-agent-aef3041b9d6f06ffe` aur `worktree-agent-af252df8df9f3a7ce` mein, push nahi. "Gaadi ka prakaar" alag rakhna hai.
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

---

## 6. Pichhla session

### 2026-12-23 (f) — Claude Code
- **"Goal blocked" ki wajahein theek:** simulator ka galat naap, kinare ke jhoothe point, `WayChooser` ko deewarein, BO motor ki shuruaati power. Commits `0defd30` se `8a7169a`.
- App tests 752, simulator 99, 0 fail. APK sim-15 Redmi par lagi aur jaanchi.
- Aazmakar hataya: raaste ko cheezon se khiskana; suraksha doori 7.5 cm.
- Baaki Rust conversion user ne roka. Report: [`reports/RUST_AND_ENGINE_REVIEW_2026-12-23.md`](reports/RUST_AND_ENGINE_REVIEW_2026-12-23.md).
- Physical: kuch nahi (robot nahi hai).
- **Next:** patle paaye.
