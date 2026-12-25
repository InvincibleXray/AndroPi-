# Raasta cheezon se door (2026-12-25)

**Nateeja:** tang kamron mein cheez se sabse kam doori **3 → 8 cm**, beech ka number **6.5 → 17.5 cm**, aur waqt bhi kam. 29 drives, 0 takkar.

Sab simulator mein, sirf camera se. Asli robot par kuch nahi chala. Physical gate koi pass nahi.

## Kya badla
- Planner pehle sirf "nikal sakta hai ya nahi" dekhta tha. Ab 15 cm ke andar har cell mehnga hai, isliye jagah ho to door se jaata hai; jagah na ho to tang raasta ab bhi khula hai.
- Dabbe ka **chhupa hissa** aur sapaat deewar ka **nichla kinara** bhi gine jaate hain. Inki wajah se koi raasta mana nahi hota, bas door rehta hai.
- Kotlin aur Rust dono mein ek jaisa.

## Pehle → baad (BO motor)
Chhah kamre (`pillars`, `twoboxes`, `clutter`, `chairs`, `pocket`, `gap`), do-do baar.

| Kya | Pehle | Baad |
|---|---|---|
| Pahuncha | 11/12 | 12/12 |
| Cheez se doori, sabse kam | 3 cm | 8 cm |
| Cheez se doori, beech ka number | 6.5 cm | 17.5 cm |
| Ausat waqt (jo pahunchi) | 40 s | 35 s |
| Takkar | 0 | 0 |

- Normal motor, 11 kamre: 11/11, sabse kam 12 cm, 14–40 s.
- BO, khule kamre (`living`, `open`, `door`, `corridor`, `corner`): 5/5, sabse kam 18 cm.
- Bada ghar (normal motor): 10/10 stop, 23 m, 152 s, sabse kam 36 cm.

## Raaste mein mili dikkat
- Pehla roop (sirf naapi hui cheezein mehngi) kaafi nahi tha: `clutter` mein 2 cm, `twoboxes` mein 1 cm, aur ek baar `clutter` mein goal tak nahi pahuncha.
- `clutter` ki recording se wajah: rover ko dabbe ka chhupa hissa pata tha, par planner use ginta nahi tha, isliye saamne wale kinare ke peeche jaldi mud jaata tha. `twoboxes` wali drive alag se nahi jaanchi.
- Redmi simulator se Wi-Fi par judkar link kaat raha tha. Drives `SIM_HOST=127.0.0.1` ke saath chalin.

## Jaanch
- App test 904/904, Rust 75/75. Ek pehle wale poore run mein `NativeGateTest` ka ek test (waqt wala) ek baar fail hua tha; akela 3/3 pass, aur aakhri poore run mein pass.
- 45 recorded drives: raaste ki 51,096 khoj, Rust = Kotlin, 0 farq. In recordings ke alawa phone ki apni jaanch mein ab deewar ka nichla kinara bhi aata hai.
- Aakhri 17 drives mein Rust gate: 0 farq, 0 der, 0 mana.

## Kya nahi hua
- Naya APK Redmi par nahi chala.
- Doori 8 cm (`twoboxes`) aur 10 cm (`chairs`) ab bhi kabhi hoti hai. Har kamra sirf 1–2 baar chala.
