# Autonomous simulator mein — report (2026-12-20)

**Nateeja:** simulator ab robot ki aankh (camera) aur gyro bhi deta hai, isliye Autonomous ki asli jaanch ho sakti hai. Jaanch ka jawab: **maujooda algorithm se Autonomous nahi chalta.** App 1.5 m door ka goal leti hi nahi, aur 0.5 m ka goal lekar bhi robot khada rehta hai. Sudhaar alag copy mein aazmaye gaye aur robot goal tak pahuncha, par wo **app mein abhi nahi daale gaye**: user ki manzoori baaki hai.

> Ye sab simulator ke number hain. Asli robot ya asli phone par kuch nahi chalaya gaya. Physical gates G1–G6 baaki hain.

## Kya bana
- **PC → phone:** robot ki aankh ka video (~16 fps) aur nakli gyro, TCP port 8091 par. Picture browser page banata hai, isliye page **khula aur saamne** rehna chahiye.
- **App:** sirf Simulator mode mein yahi uska camera hai. Vision, map, planner aur saari safety checks wahi asli wale chalte hain.
- **PC page:** asli robot ke saath app ka andaza (orange), uska map, raasta aur galti cm mein.
- **Naya bachaav (sirf simulator):** browser page chhupa ho to video ~1 fps ho jaata hai. Pehle robot aise bhi chalta raha aur dabbe se takraya. Ab 5 fps se kam ya 0.5 s se purani picture par Autonomous nahi chalta. Usi 1 fps par dobara chalaya: robot hila nahi.

## Maujooda app (algorithm bina badle)
| Jaanch | Nateeja |
|---|---|
| Seedha 0.97 m chalaya | App ne samjha **0.00 m** |
| Goal 1.5 m aur 2.0 m | Mana: "UNKNOWN IS NOT SAFE" |
| Goal 0.5 m | Manzoor, par robot **hila nahi** |

Khade robot ko sirf 0.5 m tak saaf raasta dikhta hai, par chalne ke liye 1.5 m saaf chahiye. Isliye wo kabhi shuru nahi hota. Ye rok asli robot par bhi lagu hai.

## Mili hui galtiyan
1. **E-STOP apne aap khul sakta hai (safety, asli robot par bhi).** E-STOP laga na ho tab Clear dabao (jaise do baar tap), to agla E-STOP ~0.1 s mein khud khul jaata hai. *(Sudhaar, usi din: code mein ye hai, par phone ke button se 11 mein 0 baar hua. Phone par mili asli gambhir E-STOP galtiyan: [`PHONE_TEST_2026-12-20.md`](PHONE_TEST_2026-12-20.md).)*
2. **Khade-khade deadlock:** upar wala 0.5 m / 1.5 m ka takraav.
3. **Duri nahi naapti:** aage chalne ko "khada hai" maan leti hai; farsh ke point jaldi khatam; tez hilne par point kho jaate hain.
4. **Camera se naapa mod ulta:** sign galat. Purana test bhi isi galat sign ko sahi maanta hai.
5. **Chhoti:** gyro sudhaar mein lens ki focal length 550 fix hai (simulator ke camera ki ~474); map ke khaane kahin round, kahin kaat kar nikalte hain.
6. **App restart ke baad:** ESP32 E-STOP mein atka ho aur app nayi khuli ho to Clear ka asar nahi hota. Code padhkar likha tha. *(Galat nikla: phone par ulta hua, app khulte hi E-STOP bina Clear ke hat gaya.)*

## Prastaavit sudhaar (alag copy mein naapa)
Patch ab app mein hai (commit `08f0e53`); aakhri naap [`AUTONOMY_FIX_2026-12-20.md`](AUTONOMY_FIX_2026-12-20.md) mein.

| Goal | Nateeja | App ki position mein galti |
|---|---|---|
| 0.5 m seedha | 1/1 pahuncha | 2 cm |
| 1.5 m seedha | 2/3 pahuncha (14–16 s); teesra 27 s mein 1.18 m tak | 4–13 cm |
| 2 m, beech mein dabba | 3/3 baaju se nikla, takkar 0 | **26–38 cm** |
| Side wala (1.2, 0.8) | **0/2**: goal se ~0.4 m pehle atka, ghoomta raha | 8–15 cm |

Dabbe wale goal mein app "pahunch gaya" kehti hai, par robot asal mein goal se 0.3–0.4 m door hota hai.

| Rok | Kitna aage gaya | Kitni der mein ruka |
|---|---|---|
| E-STOP | 0.00 m | 0.22 s, atka raha (sahi) |
| Wi-Fi kata | 0.00 m | 0.22 s |
| Camera band (naye bachaav ke saath) | 0.03 m | 0.45 s |
| Camera band (purana 1 s wala niyam, **asli robot par yahi hai**) | 0.19 m | 1.33 s |

Har rok ek-ek baar naapi. Robot us waqt 0.12 m/s par tha.

**Patch par purane tests:** 507 mein 4 fail. Ek ulte sign ko sahi maanta hai, ek purane point filter ka hai, aur **do "unknown goal mana" wale safety niyam ke hain** (`GoalAndPlanningTest`, `StationaryPerceptionBootstrapTest`). Patch mein goal anjaan jagah ho sakta hai, par robot sirf dekhi hui khaali jagah par chalta hai. Ye CONTEXT section 6 ke niyam 2 ko chhoota hai, isliye manzoori zaroori.

## Kya sabit nahi hota
- Nakli gyro bilkul saaf hai; asli phone ka gyro hilta aur drift karta hai.
- YOLO (cheezein pehchanna) test nahi hua.
- Phone par nahi chalaya. Naap PC par app ke usi code se hui.
- 0.12 m/s ka matlab PWM ~31/255 hai. Ho sakta hai asli motor itne par hile hi nahi; G1 mein naapna hoga.
- Simulator mein mudna asli se tez ho sakta hai (motor ka dead zone nahi banaya).

## Tests
- App: `ANDROPI_SIM_HOST=127.0.0.1 ./gradlew testDebugUnitTest assembleDebug --rerun` → 506 tests, 0 fail, 1 skip (naap wala bench, jo maangne par hi chalta hai).
- Simulator: `node --test` → 67 pass / 0 fail.
- APK: `releases/andropi-sim-3/AndroPi-debug.apk` (patch ke **bina**).

Naap dobara lene ke liye: simulator + page kholo, phir `ANDROPI_SIM_BENCH=<output file> ANDROPI_SIM_SCENARIOS=goal,box ./gradlew testDebugUnitTest --rerun --tests '*SimAutonomyBench'`.
