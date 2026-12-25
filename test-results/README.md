# Test results

Har test ki ek file: **kya jaancha, kya dikkat mili, kya nahi, aur asli number.** Fail hue test bhi yahin hain; app inhi galtiyon se bani hai.

> **Abhi tak sab simulator mein ya phone + simulator par.** Asli robot par ek bhi test nahi hua. Physical gates: [`HANDOFF.md`](../HANDOFF.md).

| Tareekh | Test | Nateeja |
|---|---|---|
| 2026-12-25 | [ZipDepth ke saath drive](2026-12-25-zipdepth-drives.md) | ❌ 40 drives: nishaan 312 sahi / 1 galat, par chalna behtar nahi (19.5 → 18.6 cm); app mein nahi rakha |
| 2026-12-25 | [ZipDepth: kai tasveerein sahmat hon tab](2026-12-25-zipdepth-agreement.md) | ✅ 1 m tak ki asli cheezein pata: 49–54 → 71–83 %; galat nishaan 5–11 %, sabse bura 25 cm; ⚠️ patle paaye kam dikhte hain; app mein nahi joda |
| 2026-12-25 | [Remote se simulator ka rover chalana](2026-12-25-remote-drives-simulator.md) | ✅ chalana, E-STOP 3/3 (0.3 s, 8 cm), link tootne par ruka; 3 kamiyan theek; ⚠️ ek hi phone par, asli Wi-Fi nahi |
| 2026-12-25 | [Remote app](2026-12-25-remote-app.md) | ✅ 936 + 56 + 40 test; Redmi par judna, tasveer, E-STOP; ⚠️ rover ko asli mein chalaya nahi |
| 2026-12-25 | [Raasta cheezon se door](2026-12-25-keep-off-things.md) | ✅ BO tang kamre 12/12; sabse kam doori 3 → 8 cm, beech ka number 6.5 → 17.5 cm; Rust = Kotlin; ⚠️ phone par nahi chala |
| 2026-12-25 | [ZipDepth: Redmi par raftaar aur doori](2026-12-25-zipdepth-speed.md) | ⚠️ 57–93 ms, kaafi tez; 0.4–1 m par doori theek, par 12 % jhootha khatra; app mein nahi joda |
| 2026-12-25 | [Rover ka phone screen band karke](2026-12-25-screen-off.md) | ✅ 3/3 drive, doze mein bhi; main thread 25 → 12 %; ⚠️ lambi drive aur battery nahi naapi |
| 2026-12-25 | [Baaki dimaag Rust mein + modh theek](2026-12-25-rust-brain-and-curves.md) | ✅ BO motor tang kamre 10/12 → 14/14, 48.6 → 36.3 s; bada ghar 10/10; Rust = Kotlin; cheez se kabhi 1 cm hi bachta hai |
| 2026-12-24 | [Tang jagah mein atakna](2026-12-24-stuck-in-tight-places.md) | ⚠️ 10 jad theek; `pillars` 3/3; BO motor `chairs`/`clutter` kabhi ab bhi atakte hain |
| 2026-12-24 | [Gyro ki galti khud seekhna](2026-12-24-gyro-learning.md) | ✅ galat gyro ke saath position 53–56 → 5–18 cm; ek doosre raaste par 13 → 20 cm kharab |
| 2026-12-24 | [ARCore Off/On, bada naksha phone par](2026-12-24-arcore-off-on.md) | ⚠️ Redmi par chalta hai; tulna abhi nahi hui (raat, andhera) |
| 2026-12-24 | [Mudne ka kadam seekhna](2026-12-24-turn-steps.md) | ✅ 11 kamre do baar: 22/22, purana 20/22; tez nahi hua |
| 2026-12-24 | [Purani jagah ki pehchan, loop closure, bada ghar](2026-12-24-known-places.md) | ✅ 48 m drive: galti 2.39 m tak → 3.8 cm se kam; seedha ghar 70 → 26 cm |
| 2026-12-24 | [Patle paaye aur deewar ke kone](2026-12-24-legs-and-corners.md) | ⚠️ `chairs` 1/6 → 0/6 takkar; `pocket` 1/14 barabar; 38 drives mein 37 pahunchi, 2 halke chhuna |
| 2026-12-23 | [Doori kam kyun naapi jaati thi](2026-12-23-position-gaps.md) | ✅ 45 drives, aakhri galti 3.2 → 2.0 cm |
| 2026-12-23 | [Camera ki raftaar](2026-12-23-camera-speed.md) | ✅ Redmi 14.2 → 27–28 tasveer/s, der lagbhag aadhi |
| 2026-12-23 | [Goal blocked aur khambe](2026-12-23-goal-blocked.md) | ✅ 11 kamre 20/20, 0 takkar, Redmi theek; BO motor 6/7 |
| 2026-12-23 | [Mudne se pehle peeche hatna](2026-12-23-back-off-before-turning.md) | ✅ BO motor, mushkil kamre 1/4 → 5/5; patle paaye se 1 takkar baaki |
| 2026-12-23 | [Band jagah, poora 360°](2026-12-23-closed-room.md) | ✅ 0/4 → 4/4, Redmi 2/2; baaki kamre barabar |
| 2026-12-23 | [GitHub ke repos](2026-12-23-github-repos.md) | ❌ Kornia SLAM ek camera par: 61 % tasveerein chhodi, nahi liya |
| 2026-12-23 | [11 kamre](2026-12-23-eleven-rooms.md) | ⚠️ 8–9/11, sirf camera |
| 2026-12-23 | [Darje wala E-STOP](2026-12-23-graded-emergency-stop.md) | ✅ chhoti gadbad ke baad 0/6 → 6/6 |
| 2026-12-23 | [Rust banaam Kotlin](2026-12-23-rust-vs-kotlin.md) | ✅ corners 55 → 5.9 ms, jawab barabar |
| 2026-12-23 | [Redmi par speed aur bojh](2026-12-23-phone-speed.md) | ✅ camera 7 → 8–9 fps, screen ka bojh aadha |
| 2026-12-23 | [Code graph banaam khoj](2026-12-23-code-graph-vs-search.md) | chhote sawaal mein grep sasta |
| 2026-12-22 | [Mushkil halaat](2026-12-22-hard-conditions.md) | ⚠️ blur, shake theek; dark aadha |
| 2026-12-22 | [BO motor](2026-12-22-bo-motor.md) | ✅ start power khud seekhi, goal 3/3 |
| 2026-12-22 | [Dabbe ki jagah, khud naap sudhaarna](2026-12-22-box-position-and-self-calibration.md) | ✅ jagah behtar; pahunchna nahi |
| 2026-12-22 | [Mirage model](2026-12-22-mirage-model.md) | ❌ nahi liya |
| 2026-12-20 | [Ruk-ruk kar chalna](../reports/SMOOTH_DRIVE_2026-12-20.md) | ✅ 1.5 m: 11.6 → 7.9 s |
| 2026-12-20 | [Autonomous + E-STOP sudhaar](../reports/AUTONOMY_FIX_2026-12-20.md) | ✅ dabba 0/2 → 5/5 (ultrasonic ke saath) |
| 2026-12-20 | [Redmi par pehla test](../reports/PHONE_TEST_2026-12-20.md) | ❌ Autonomous fail, E-STOP ki 2 gambhir galtiyan mili |
| 2026-12-20 | [Autonomous ki pehli jaanch](../reports/SIMULATOR_AUTONOMY_2026-12-20.md) | ❌ 0.97 m chala, app ne 0.00 m samjha |
| 2026-12-19 | [Simulator, Manual drive](../reports/SIMULATOR_STEP1_2026-12-19.md) | ✅ app nakli robot se judi |
| 2026-12-15 | [V1 ke sudhaar](../reports/V1_FIX_REPORT_2026-12-15.md) | ✅ unit test 368 → 462, 0 fail |

## Nayi file kaise likhein
Naam: `YYYY-MM-DD-<kya>.md`. Upar ek line mein nateeja, phir:
1. **Kaise:** kaunsa phone/simulator, kitni drives, sirf camera ya sensor ke saath
2. **Number:** pehle → baad
3. **Mili dikkatein** aur ilaaj (commit ke saath)
4. **Kya nahi hua / nahi naapa**

Number sirf asli. PC busy hone se atki drives gini nahi jaati, aur ye likha jaata hai.

## Shabd
- **6/9**: 9 drives mein se 6 goal tak pahunchi.
- **takkar**: simulator ka robot (22 × 23 cm, kono samet) kisi cheez se chhua. 2026-12-23 ki `goal-blocked` file se pehle: gol robot, radius 14 cm.
- **sirf camera**: ultrasonic jaise doori sensor band.
