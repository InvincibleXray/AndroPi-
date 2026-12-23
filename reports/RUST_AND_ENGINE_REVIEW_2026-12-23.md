# AndroPi: app, Rust ka kaam, aur jo chhoda gaya (2026-12-23)

Ye report kisi bahar ke reviewer (jaise ChatGPT) ke liye hai. Har daave ke saath likha hai ki wo **naapa** gaya hai ya sirf **andaaza** hai. Kripya andaaze wali baaton ko hi sabse zyada parkhein. Aakhir mein sawaal hain.

## 1. App kya hai
- Android phone hi robot ka dimaag hai: **ek camera + phone ka IMU**. Doori sensor, LiDAR, wheel encoder nahi hain (baad mein aa sakte hain, par zaroori nahi hone chahiye).
- Pahiye: ESP32 + TB6612FNG + 2 DC motor, differential drive. Phone Wi-Fi par TCP/JSON se command bhejta hai.
- Kaam: goal tak khud jaana, cheezon se bachna, ghar lautna, insaan ke peeche chalna.
- Kotlin + Compose app, C++ firmware (Arduino), Rust library `robobrain`, aur PC par simulator (Node + Three.js).
- Test phone: Redmi Note 7 Pro (Snapdragon 675, Android 10). Robot par Mi 11X (Snapdragon 870) lagega.
- **Abhi robot nahi hai.** Autonomous ke saare number simulator ke hain (asli app, nakli robot aur camera). Zameen par autonomous kabhi nahi chala.
- Licence Apache 2.0, isliye GPL code nahi le sakte.

## 2. Ek tasveer ka safar
Camera → corners → points ka peecha (Lucas-Kanade) → farsh/cheez alag karna → position (IMU + farsh ki chaal) → 10 cm khaane wala naksha + cheezon ki yaad → raasta (A*) → agle 40 cm ki disha → arbiter → safety gate → ESP32.
YOLO (insaan, cheezein) TFLite par alag se chalta hai.

## 3. Rust mein kya hai
Lagbhag 2,250 line, koi bahari crate nahi, JNI se judta hai. Har hisse ka barabar Kotlin version app mein hai. Library na mile, input galat ho ya Rust panic kare, to Kotlin chalta hai.

| Hissa | File | Kotlin → Rust | Naapa? |
|---|---|---|---|
| Corners, noise, saaf-dhundhla, chhoti tasveer | `picture.rs` | corners **55 → 5.9 ms** prati tasveer | haan, Redmi, debug build |
| Points ka peecha | `track.rs` | **6.0 → 2.9 ms** prati tasveer | haan, Redmi, debug build |
| Position, landmarks, jhukaav | `locate.rs` | Kotlin mein ~0.2 s prati 110 s drive | Rust ki speed nahi naapi |
| Naksha mein tasveer daalna | `map.rs` | Kotlin mein ~0.2 s prati 110 s drive | Rust ki speed nahi naapi |
| Raasta (A*) | `plan.rs` | Kotlin mein ~0.1 s prati 110 s drive | Rust ki speed nahi naapi |
| Agle kadam ki disha | `ways.rs` | | nahi naapa |

Kotlin ke teeno `s` wale number PC ke hain, Redmi ke nahi.

**Jawab ki barabari (naapi):** vision 1,111 tasveerein, planner + naksha + position 3,168 tasveerein; har number barabar. Uske baad kuch hisse badle hain, unke liye app ke test hain.

## 4. Kya chhoda, aur kyon

| Hissa (Kotlin) | Kyon chhoda | Naapa ya andaaza? |
|---|---|---|
| Camera ka aakhri hisaab: kinare par phailaav, farsh/cheez alag karna, deewar ka pair, takkar ka waqt, RANSAC | Beech ka bojh lagta hai | **Andaaza.** Is hisse ka waqt alag se nahi naapa |
| Cheezon ki yaad (`ObstacleMemory`) | Halka; har call par data copy karna fayda kha sakta hai | **Andaaza.** Rust version likha hua hai (19 test), na Kotlin se milaya, na naapa |
| Faisle: chaaron taraf dekhna, peeche hatna, motor ki shuruaati power | Bahut halka, sirf shartein | Aadha: neeche 1.9 % dekhein |
| Sensor fusion | Abhi sirf camera + IMU hai | **Andaaza** |
| Safety gate, arbiter, E-STOP | Halka; dobara likhne mein risk; rukne ka waqt camera, network aur motor se tay hota hai | Tap se poora rukna **0.29 s**, Wi-Fi katne par **0.37 s** (naapa, simulator). Us waqt ka hissa-hissa nahi naapa |
| YOLO ke aas-paas ke loops | Bachat ek core ka ~2 % | Profile se nikala, aazmaya nahi |
| UI, Camera2, network | Android ka kaam | |

**Mukhya number:** poora faisla-engine Redmi par app ke CPU ka **1.9 %** tha (`simpleperf`, 25 s, band kamre ki drive, debug build). Isi se maana ki baaki dimaag Rust mein le jaane se speed nahi badhegi. Dhyan: isme camera wala aakhri hisaab shaamil hai ya nahi, ye alag se nahi jaancha. Usi profile mein 23.8 % simulator ki nakli JPEG kholne mein gaya, jo asli camera par nahi hota.

**Faisla (user, 2026-12-23):** baaki conversion abhi roka. Kharcha: har hissa do bhashaon mein rakhna aur milana padta hai.

## 5. Redmi par baaki naap
- Asli camera: 8–9 fps (pehle 7). Simulator ki tasveer ke saath 16–17 fps.
- Screen ke 2 threads: ek core ka 57 % → 27 % (60 ki jagah 10 baar/s draw).
- Camera thread ka kaam prati tasveer ~30 % kam hua: bina zaroorat ki JPEG band ki.
- **Nahi naapa:** release build, battery, garmi, Mi 11X, camera se motor tak ka poora waqt.

## 6. Abhi kahan atakta hai
Simulator ka robot 22 × 23 cm hai. Aakhri code par, sirf camera se:

| Jaanch | Nateeja |
|---|---|
| 11 kamre, 20 drives (band kamra aur khambe 4-4 baar) | 20/20 pahuncha, 0 takkar (ek drive mein tasveer 0.4 s atki thi) |
| Hilta camera | 2/2 |
| BO motor (saste peele gear motor) | 6/7 thande start se; ek band kamre mein 134 s tak nahi nikli |

**Asli kamiyan:**
1. **Position 4–8 cm galat** ho jaati hai; loop closure nahi hai. Suraksha doori sirf 5.5 cm hai, isliye kabhi 2–5 cm door se nikalta hai. Pehle ke versions mein isi se takkar hui.
2. **4 cm ke patle paaye** camera ko theek se nahi dikhte.
3. **Saadi deewar** par corner nahi hote; sirf uska pair (farsh se jodh) dikhta hai, jo 4–9 cm galat ho sakta hai.
4. Lens ki oonchai par rakha dhaari-daar danda kabhi galat naapa jaata hai.
5. BO motor bahut dheere chalne par ruk-ruk kar chalti hai.

**Aazmakar chhoda:** Mirage model; Kornia SLAM (ek camera par 61 % tasveerein chhodi); raaste ko cheezon se door khiskana (20 mein 1 takkar); suraksha doori 7.5 cm (80 cm ka raasta band).

## 7. Niyam jo salah mein bhi maanne hain
- E-STOP sabse upar; use sirf insaan kholta hai.
- "Pata nahi" ka matlab "surakshit" nahi. Raasta sirf us jagah jo khaali **dekhi** gayi ho.
- AI safety gate ko paar nahi kar sakta. Watchdog hamesha chalu.
- Bina extra sensor ke bhi chalna chahiye. GPL code nahi.

## 8. Reviewer se sawaal
1. Section 4 ke kaunse andaaze sabse kamzor hain, aur unhe Redmi par sabse saste tareeke se kaise naapein?
2. Kya camera ka poora hisaab ek hi JNI call mein rakhna (tasveer andar, cheezon ki list bahar) alag-alag calls se saaf behtar hoga?
3. 8–9 fps ko badhane ke liye Snapdragon 675 par sabse pehle kya dekhein: Camera2 settings, thread, YOLO ka scheduling, ya NEON?
4. Ek camera + IMU se, bina GPL code, 4–8 cm ki position galti kam karne ka sabse halka tareeka kya hai?
5. 4 cm ke khade paaye kam texture mein kaise pakde jaayein? Hamara vichaar: kinaron se (arXiv 1708.04006).
6. Saadi deewar ki doori ek camera se behtar kaise naapein, jab extra sensor zaroori nahi hona chahiye?
7. Aage 4 pahiye, steering wali gaadi aur zyada sensor aayenge. Kya engine ko tab ke liye abhi se Rust mein le jaana samajhdaari hai, ya us waqt?
