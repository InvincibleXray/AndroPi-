# Autonomous + E-STOP sudhaar: kya badla, kya naapa (2026-12-20)

**Nateeja:** Redmi Note 7 Pro (asli app) + PC ka nakli robot: **dabbe ke paar 5/5, side goal 6/6, seedha goal 2/2, ek bhi takkar nahi.** Pehle dabba 0/2 tha. E-STOP ki paanchon galtiyan (S1–S5) theek.

> **Sudhaar (usi din, baad mein):** ye naap ultrasonic ON ke saath the. Sirf camera par yahi version chalte-chalte rakhe dabbe ko 3/3 chhoo gaya. Theek kiya hua version aur naap: [`SMOOTH_DRIVE_2026-12-20.md`](SMOOTH_DRIVE_2026-12-20.md).

> **Ye asli robot ka saboot nahi hai.** Simulator mein farsh samtal, roshni achhi, phone hilta nahi aur gyro bina galti ka hai. Physical gates G1–G6 waise hi baaki hain.

![Dabbe wala goal](images/phone-2026-12-20-box-goal.jpg)

## 1. Autonomous: pehle aur ab (phone par)
| Test | Pehle (asli app) | Trial app (subah) | **Ab** |
|---|---|---|---|
| Map par tap pakda gaya | 20 mein 1 | – | **10/10** |
| Seedha goal 0.5 m / 1.5 m | mana / hila nahi | pahuncha | **pahuncha** (app ki galti 3–4 cm) |
| Dabba saamne, goal 1.9 m | – | 0/2, galti 0.55 / 0.30 m | **5/5**, galti 3–4 cm (ek baar 17 cm) |
| Daayein (1.2, −0.6) aur baayein (1.2, 0.45) | – | – | **6/6**, galti 1–12 cm |
| Tez seedhi chaal, 0.5 m/s | 0.74 m → 0.00 m | – | **1.02 m → 1.02 m** |
| Chalte-chalte E-STOP | – | – | tap pahunchne ke 0.29 s baad poora ruka |
| Chalte-chalte Wi-Fi cut | – | – | 0.37 s mein ruka; Wi-Fi wapas aane par khud nahi chala |

App goal ko 20 cm ke andar maan leti hai; robot asli goal se 4–18 cm par ruka.

**Purani report mein ek galti thi:** side goal (1.2, 0.8) mez se sirf 12 cm door tha aur robot ka aadha hissa 14 cm hai. Wahan pahunchna namumkin tha. Us goal par robot ab bhi mez se pehle ruk jaata hai (3/3, bina takkar), jo sahi hai.

## 2. Asli wajahein
1. **Gyro adhoora juda tha.** Har tasveer par sirf ek reading li jaati thi, beech ka mudna kho jaata tha. Ab 200 Hz ki har reading judti hai aur do tasveeron ke theek samay ke beech ka mudna nikalta hai. Simulator bhi juda hua angle bhejta hai (`gyro_yaw_deg`).
2. **Dabba farsh maan liya jaata tha**, to duri dugni lagti thi. Farsh se upar ka bindu hamesha zyada duri batata hai, isliye ab sabse chhota pakka jhund hi farsh hai. Farsh kam dikhe to naap hi nahi hota.
3. **"Camera aur gyro mein takraav" ka jhootha alarm** paas ki cheez ke bagal se guzarne par. Ab gyro ka mudna hatane ke baad tasveer na jude tabhi alarm.
4. **Phone peeche reh jaata tha.** Chalte waqt sthiti 250–370 ms par badalti thi aur ~0.5 s purani hoti thi. Naye bindu dhoondhne ka kaam tez kiya (nateeja bit-dar-bit wahi): ab zyadatar 6–12 ms per tasveer, kabhi ~60 ms. Screen ka "30 FPS" bhi jhootha tha; ab asli ginti dikhti hai.

Wahi record kiye raaste, ~185 ms per tasveer, sthiti ki galti (gyro jodne ke baad → duri ke sudhaar ke baad): dabba 0.249 → 0.080 m, slalom 0.147 → 0.010 m, ruk-ruk kar 0.153 → 0.085 m.

## 3. Suraksha (S1–S5)
| # | Pehle | Ab (phone par) |
|---|---|---|
| S1 E-STOP → Clear | khud 0.96 m aur 1.02 m chala | **0.000 m, 4/4** |
| S2 app dobara kholna | E-STOP khud hata | **laga rehta hai, 2/2**; sirf Clear se hatta hai |
| S3 Forward button | ek tap = chalta rahe | **dabaye rakho tab tak**; chhodte hi motor band |
| S4 button khisakna | neeche khisakte the | jagah nahi badalti. Rok ka sandesh neeche aata hai aur us dauraan kuch button dhak jaate hain |
| S5 keyboard | E-STOP chhup jaata tha | dikhta hai aur kaam karta hai |

**Phone par nahi jaancha:** ek ungli Forward par rakhe hue doosri se E-STOP → Clear. `adb` do ungliyan nahi chala sakta. Is haalat ka unit test hai (`EstopRecoveryTest`).

## 4. Bachi hui kamiyan
- **Robot ruk-ruk kar chalta hai** (har 0.3–1 s mein "All visual corridors obstructed"). 1.5 m mein ~12 s lagte hain.
- Goal kisi cheez se sata ho to robot paas jaakar daayein-baayein dekhta rehta hai; "goal blocked" saaf nahi kehta.
- Tasveerein 1 s ruk jayein to us beech chali duri app ko pata nahi chalti (record mein 21 cm).
- Mez jaise khule neeche wale saaman aur patle pair alag se nahi jaanche.
- **Asli robot par:** camera ki oonchai aur jhukaav naapna zaroori (10% galat oonchai → ~10% galat duri), gyro ka apna bahaav aur phone ka hilna naapa nahi.

## 5. Tests
App 539 test, 0 fail, 3 skip · live simulator test 2/2 · simulator 67/67 · `assembleDebug` OK → `releases/andropi-sim-4/AndroPi-debug.apk` (Redmi mein bhi yahi hai).
