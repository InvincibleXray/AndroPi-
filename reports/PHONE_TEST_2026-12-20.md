# Redmi Note 7 Pro par test — kya kaam nahi karta aur ilaaj (2026-12-20)

**Nateeja:** app phone par chalti hai aur simulator se judti hai, par **Autonomous kaam nahi karta**. Sabse badi wajah: app ko pata hi nahi chalta ki robot kitna chala. Saath mein **E-STOP ki do gambhir galtiyan** mili, jo asli robot par bhi hongi. Trial ilaaj ke saath isi phone par robot 0.5 m aur 1.5 m ke goal tak pahuncha (galti 5 cm), par dabbe aur side wale goal abhi bharosemand nahi hain.

> Phone asli tha, robot aur kamra nakli (PC simulator). Asli robot, asli camera se chalna aur YOLO test **nahi** hue. Phone: Android 10, app `andropi-sim-3`, video ~16 fps.

## 1. Pehle theek karne wali safety galtiyan
| # | Kya hota hai | Kaise jaancha | Ilaaj |
|---|---|---|---|
| S1 | **E-STOP → Clear dabate hi robot khud chal padta hai** (0.96 m aur 1.02 m). Purani drive command mitti nahi | Phone par 2/2 baar; pehle ek aur run mein bhi | E-STOP par manual command mitao. Trial mein 2/2 baar 0.00 m. Patch mein hai |
| S2 | **App band karke kholo to E-STOP khud hat jaata hai**, bina Clear dabaye. Code ka iraada ulta tha | Phone par 1/1, aur trial app mein bhi | App khulte hi CLEAR_ESTOP na bheje; firmware ka latch dikhe to Clear maange. Patch mein **nahi** |
| S3 | **Drive button dabakar chhodne par robot chalta rehta hai**, "Stop" dabane tak. Simulator "Reset" ke baad bhi purani command chal padi | Phone par, aur code (`DriveButton` = click) | Dabaye rakho tab tak chale, chhodo to ruke. Patch mein **nahi** |
| S4 | "Rover is held" aate hi **buttons neeche khisakte hain**; ungli doosre button par padti hai | Phone par screenshot | Chetavni buttons ke neeche. Patch mein hai |
| S5 | **Keyboard khulne par E-STOP screen se bahar** ([photo](images/phone-2026-12-20-keyboard-hides-estop.jpg)) | Phone par | `windowSoftInputMode` galat jagah (`<application>`) likha lagta hai; `<activity>` par lagao. Patch mein **nahi** |

Jo sahi chala: E-STOP dabate hi ruka, Wi-Fi katne par ruka, deewar se ~0.5 m pehle ruka, aur ek baar Wi-Fi 2.5 s atka to app ne khud E-STOP lagaya.

## 2. Kaun sa algorithm kaam karta hai, kaun sa nahi
| Hissa | Haal | Saboot (abhi ki app) |
|---|---|---|
| Duri naapna (visual odometry) | ❌ | Phone par 0.74 m aur 0.83 m chala, app: **0.00 m** dono baar |
| "Chal raha hai ya khada" | ❌ | Robot 0.25 m/s ki command par, app: "Stationary, 100%" ([photo](images/phone-2026-12-20-moving-but-stationary.jpg)) |
| Heading (kitna ghooma) | ⚠️ | Asli 130°, app 104° |
| Goal lena | ❌ | 1.0 m aur 1.5 m mana; 0.5 m liya par robot hila nahi |
| Map par tap se goal | ❌ | Insaan jaisi tap (0.10–0.15 s) **20 mein 1** chali. Har nayi tasveer tap ko radd karti hai |
| Saaf raasta dhoondhna | ❌ | Khade robot ko sirf 0.5 m dikhta hai, chalne ko 1.5 m chahiye: kabhi shuru nahi hota |
| Map | ⚠️ | Position galat hone se rukawat galat jagah banti hai |
| Raasta banana (A*) | ✅ | Trial mein position sahi hote hi raasta bana aur chala |
| SLAM | ❌ | Naam ke tukde hain (keyframe, landmark). Ghoomkar wapas aane par galti sudhaarne wala hissa (loop closure) nahi |
| Rukne ki safety | ✅ | Upar dekho; S1–S3 ko chhodkar |
| YOLO | — | Simulator mein band rehta hai, test nahi hua |

**Screen par galat baatein:** "30.0 FPS" asal fps nahi hai (video 1 fps tha tab bhi 30 likha tha); "Detection: YOLO26n 7 ms" tab bhi dikhta hai jab YOLO band hai; mana kiye goal par bhi "GOAL DISPATCHED" likha aata hai aur wajah nahi dikhti; seedha 2 m aage ki jagah "Follow" button ke neeche hai. Simulator mode mein phone ka apna camera bhi bekaar chalta hai (CPU aur battery).

## 3. Trial ilaaj, isi phone par
| Test | Nateeja |
|---|---|
| Map tap | 10/10 |
| Goal 0.5 m / 1.5 m | 1/1 aur 1/1 pahuncha, position galti 5 cm |
| Dabba beech mein | **0/2** pura, takkar 0, galti 30–55 cm |
| Side wala goal | **0/1**, galti 64 cm, heading 36° galat |
| E-STOP / Wi-Fi kata (goal ke beech) | 0.06 m / 0.01 m mein ruka |

PC par yahi dabba test 3/3 hua tha, phone par nahi. Live run mein heading 10–36° galat hui.

**Sambhavit wajah (pakki nahi):** app gyro ko dheema (~15/s) padhti hai aur har tasveer par ek hi pal ki reading poore antar par lagati hai. Beech mein tasveer chhooti to utna ghoomna kho jaata hai. Code mein ye pakka hai; phone kitni tasveerein chhodta hai, ye naap nahi paya. Simulator mein robot asli se tez (~225°/s) ghoomta bhi hai.

## 4. SLAM aur visual odometry chahiye?
**Visual odometry: haan, sabse pehle.** Ye batati hai robot kitna chala aur ghooma. **SLAM** = visual odometry + jagah pehchankar galti sudhaarna. Abhi goal 4.5 m ke andar hain, isliye pehle achhi odometry; poora SLAM lambe raaston ke liye.

Ek hi recorded video par teen tareeke (position galti, PC par):
| Raasta | Abhi ki app | Mera patch | Standard OpenCV* |
|---|---|---|---|
| Seedha 1.01 m | 1.007 m | 0.003 m | 0.005 m |
| Mod 1.04 m | 0.857 m | 0.185 m | 0.033 m |
| Tedha-medha 2.81 m | 2.03 m | 0.016 m | 0.041 m |
| Dabbe ke paas 2.15 m | 1.59 m | 0.080 m | 0.026 m |
| Ruk-ruk kar jhatke 0.96 m | naapa nahi | 0.051 m | 0.048 m |

*OpenCV pyramidal Lucas-Kanade + farsh ka hisaab + RANSAC + gyro; chhota prayog, app mein nahi hai. ~14 ms per tasveer PC par; phone par naapa nahi.

**Camera ki oonchai aur jhukaav naapna zaroori hai:** oonchai 10% galat → duri ~10% galat; jhukaav 2° galat → duri ~18% galat. App mein abhi 0.20 m ka andaza hai.

### Vikalp
| Vikalp | Achha | Dikkat |
|---|---|---|
| **A. Apna code theek karo** (patch + gyro sahi se jodna) | Simulator mein test hota hai, kisi cheez par nirbhar nahi | Dabba/side goal abhi kamzor |
| **B. Google ARCore** (bana-banaya SLAM: camera + gyro) | **Redmi Note 7 Pro official list mein hai aur is phone mein installed hai.** Robot ke bina, phone haath mein lekar test ho sakta hai | Simulator mein nahi chalega (asli camera leta hai). Mi 11X list mein is naam se nahi mila, phone par dekhna hoga. Is phone par Depth nahi, isliye rukawat ki doori nahi dega |
| **C. OpenVINS / ORB-SLAM3** | Poora control | GPL-3 license: app ka code bhi usi license par kholna padega. Har phone ki calibration. Mehnat sabse zyada |
| **D. Pahiye ke encoder** (baad mein) | Duri ka bharosemand sahara; firmware mein code hai (compile baaki) | Naya hardware, jo abhi aapke niyam mein mana hai |

Sirf camera + gyro wale systems ki jaani-maani kami: samtal farsh par ek hi speed se chalne par meter ka andaza kamzor padta hai; pahiye ka encoder ise theek karta hai. Farsh se oonchai wala hisaab (A) bhi isme madad karta hai.

## 5. Meri salah: is kram mein
1. **Safety (S1–S5)**. Asli robot chalane se pehle zaroori.
2. **Vikalp A:** patch + gyro ko har tasveer ke beech poora jodna, phir dabba/side goal dobara naapna.
3. **ARCore ki jaanch, bina robot ke:** chhoti test screen; phone lekar 2 m aur 5 m naapkar chalna, phir wapas shuruaat par. Galti 5% se kam ho to asli robot par ARCore mukhya, A backup.
4. **Rukawat ki doori:** is phone par ARCore Depth nahi, isliye ToF/ultrasonic (firmware mein code hai, compile baaki) ya AI depth model, jiski speed is phone par naapni hogi.
5. Encoder aur poora SLAM baad mein.

**Faisla aapka:** 1 aur 2 asli robot ka vyavhaar badalte hain, aur "Unknown = not safe" wala goal niyam bhi (CONTEXT section 6). ARCore abhi CONTEXT section 2 mein V2 ke saath parked hai; wajah thi ki device par jaanch nahi ho sakti thi, jo ab Redmi ke liye badal gayi.

## 6. Patch aur sources
- **Update (usi din):** sudhaar app mein lag gaye, nateeja [`AUTONOMY_FIX_2026-12-20.md`](AUTONOMY_FIX_2026-12-20.md) mein. Is report ka side goal (1.2, 0.8) mez se 12 cm door tha, wahan pahunchna namumkin tha.
- `autonomy-fixes-PROPOSED.patch` (lagne ke baad hataya, commit `08f0e53` dekhein): ab S1, S4 aur map tap ka ilaaj bhi. **App mein lagaya nahi.** Us par 507 mein wahi 4 purane tests fail (wajah [subah wali report](SIMULATOR_AUTONOMY_2026-12-20.md) mein).
- Phone mein asli `andropi-sim-3` hi chhodi hai, trial app nahi.
- ARCore list: https://developers.google.com/ar/devices · ARCore = SLAM: https://developers.google.com/ar/develop/fundamentals
- OpenVINS GPL-3: https://docs.openvins.com/ · ORB-SLAM3 Android GPLv3: https://www.uploadvr.com/lynx-releases-open-source-android-6dof-positional-tracking/
- Samtal chaal par scale ki kami: https://arxiv.org/pdf/2603.26740 · encoder se sudhaar: https://arxiv.org/pdf/2503.00551
