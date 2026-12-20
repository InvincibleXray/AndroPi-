# Ruk-ruk kar chalna: wajah, ilaaj, naap (2026-12-20)

**Nateeja:** Redmi Note 7 Pro (asli app) + PC ka nakli robot: seedhe raaste par robot ab **bina ruke** chalta hai (1.5 m: 11.6 s → **7.9 s**). Dabbe ke paar **5/5**. Sirf camera se (ultrasonic band) **10 runs mein takkar 0, goal 8/10**.

> **Ye asli robot ka saboot nahi hai.** Simulator mein farsh, roshni, camera aur gyro saaf hain. Physical gates G1–G6 baaki hain.

## 1. Ek purani galti jo is jaanch mein pakdi gayi
Pichhli report (`AUTONOMY_FIX_2026-12-20.md`) ka "dabba 5/5, 0 takkar" **ultrasonic ON** ke saath tha. Asli robot par abhi koi range sensor pakka nahi hai. Us version ko sirf camera par chalaya to:

| Sirf camera | Pichhla app (sim-4) | **Ab** |
|---|---|---|
| Dabba shuru se saamne | 3/3 ruka (16–21 cm) | takkar 0/3, goal 2/3 |
| Chalte-chalte dabba 0.5 m aage rakha | **3/3 chhoo gaya, 2 mein takkar** | **takkar 0/7, goal 6/7** |

**sim-4 APK asli robot par Autonomous mein mat chalao.**

## 2. Asli wajahein aur ilaaj
| Wajah | Ilaaj |
|---|---|
| Khaali farsh par "khatre ka samay" naapne layak kuch hota hi nahi; app use "pata nahi" maankar rukti thi (25–40% tasveerein) | Farsh sach mein naapa gaya ho to utni door tak saaf (zyada se zyada 1 m) |
| Robot ~0.3 s purani disha se steer karta tha, isliye lehrata tha | Gyro se **abhi** ki disha. Simulator gyro ab har 20 ms alag bhejta hai |
| Halka mod bhi firmware mein "jagah par tez ghoomna" ban jaata tha (0.05 m/s se kam par) | App 0.06 m/s se neeche ka halka mod nahi bhejti |
| Jagah par ghoomna ~200°/s hai; robot har baar 50–100° aage nikal jaata tha | 0.1 s ka chhota jhatka, 0.4 s rukkar dekhna. Command ki umar 150 ms, link atke to ghoomna ruk jaata hai |
| **Rukte hi robot dabba bhool jaata tha** aur dheere-dheere use chhoo leta tha | Naapi hui cheez yaad rehti hai; tabhi mitti hai jab uske peeche farsh dikhe, ya door ho aur 30 s tak na dikhe |
| Ultrasonic ki rok nakshe mein nahi jaati thi, robot hamesha ke liye khada reh jaata tha | 0.6 m ke andar ki reading bhi yaad mein |
| Andaaze wale "khatra" nishaan goal ke upar baith jaate the | Wo jagah ab "pata nahi" hai, "dabba" nahi. Robot wahan phir bhi nahi jaata |
| 25 cm ke khaane 0.8 m ki asli jagah ko band dikhate the | Doori naape hue 10 cm ke bindu se: 34 cm |
| Daayein/baayein baar-baar badalna | Jis taraf munh hai wahi raasta pasand |

## 3. Naap (aakhri app, phone par)
| Test | Nateeja |
|---|---|
| Seedha 1.5 m | 7.9 s, 0 thehraav (pichhle build mein 7.7 s aur 8.0 s, 0 thehraav) |
| Daayein / baayein | 8.4 s / 7.3 s, 2 / 0 thehraav |
| Dabba saamne, ultrasonic ON | 5/5 goal; 16–20 s, ek baar 44 s (galat taraf jaakar lauta); dabbe se kam se kam 16 cm |
| Sirf camera, dabba | 10 runs: 0 takkar, 8 goal; faasla 11–29 cm, **ek baar 4 cm** |
| Mez se sata goal (pahunchna namumkin) | pehle hi ruka, 0 takkar |
| Chalte-chalte E-STOP / Wi-Fi cut | 0.42 s / 0.37 s mein ruka; baad mein khud nahi chala |

**Raaste mein ek takkar hui thi:** 34 cm ki jagah 30 cm rakha tha, to robot ka side dabbe ke pichhle kone se lag gaya (5 mein 1). Isliye 34 cm kiya; uske baad 10 mein 0. 10 runs kam hain, ise "kabhi nahi takraayega" mat samjho.

## 4. Bachi hui kamiyan
- **Dabbe ke aas-paas robot ab bhi rukta hai** (5–11 baar, 16–20 s mein ~3 s khada; 44 s wale run mein 23 baar): mudna, rukkar dekhna, phir chalna.
- Camera side aur peeche nahi dekhta. Isi se 4 cm wala run aaya.
- Sirf camera par 10 mein 2 baar robot 30 s mein goal tak nahi pahuncha.
- Wi-Fi 1 s se zyada atke to E-STOP lagta hai aur goal hat jaata hai (jaanch ke dauraan kai baar hua). Asli robot par bhi yahi hoga.
- Goal kisi cheez se sata ho to app "goal blocked" saaf nahi kehti.
- **Asli robot par badal sakta hai:** 0.1 s ka jhatka asli motor ko hilane ke liye kam pad sakta hai; gate test mein dekhna hai.

## 5. Tests
App 560, 0 fail, 3 skip · live simulator 2/2 · simulator 68/68 · `assembleDebug` OK → `releases/andropi-sim-5/AndroPi-debug.apk` (Redmi mein bhi yahi).
Ek purane test ki ummeed jaan-boojhkar badli: andaaze wala khatra nishaan ab "pata nahi" hai, "dabba" nahi.
