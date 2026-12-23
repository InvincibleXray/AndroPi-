# Band jagah: ab robot poora dekhta hai aur bahar nikalta hai (2026-12-23)

**Nateeja:** `pocket` kamre (U jaisi band jagah) se pehle robot **kabhi nahi** nikla (0/4). Ab PC par **4/4** aur Redmi par **2/2**. Baaki 10 kamron mein naya code purane ke **barabar** hai, behtar nahi.

> App asli thi, robot aur kamra nakli (simulator). **Asli robot ka saboot nahi hai.** Sirf camera, ultrasonic band.

## Kaise jaancha
Purana (`1c341bd`) aur naya code baari-baari, ek waqt mein ek hi drive. Tests: 738, 0 fail.

| Jaanch | Purana | Naya |
|---|---|---|
| Band kamra (`pocket`), PC | 0/4 | **4/4** (104, 38, 44, 42 s) |
| Band kamra, Redmi, goal deewar ke paar | nahi naapa | **2/2** (25 s, 66 s) |
| Baaki 10 kamre, 2-2 baar | 18/20 | 18/20 |
| Gali (`corridor`) | 2/2 | 6/6 |
| Takkar | 0 | 0 |
| BO motor (5 kamre) | nahi naapa | 4/5; `pillars` mein nahi pahuncha, band kamra 65 s |
| Hilta camera (4 kamre) | nahi naapa | 4/4, band kamra 31 s |
| Chhoti gadbad: der se khabar, jhatka, lens dhakna | nahi naapa | 6/6 |

Redmi par: seedha 1.5 m 7.8 s, ghar wapsi 11.7 s, 16–17 fps. Beech raaste E-STOP: ruka, Clear ke bina nahi hila.
CPU profile (25 s, `simpleperf`): poora faisla-engine app ke CPU ka **1.9 %**. Sabse bada kharch 23.8 % simulator ki nakli camera tasveer kholna hai; asli camera mein ye nahi hota.

## Kya badla
1. **Poora 360°** har 30° par rukkar dekhta hai (`LookAround`). Pehle 110–170° hi dekhta tha.
2. **Dekhi hui band disha yaad** rehti hai; planner wahan wapas nahi jaata, nayi jagah se dekhta hai.
3. **Saadi deewar ka pair** (`WallFoot`): jahan deewar farsh se milti hai. Sirf raasta band kar sakta hai, khol nahi sakta.
4. **Saadi deewar ke saamne sirf gyro se mudna**, kadi sharton ke saath ([`CONTEXT.md`](../CONTEXT.md) niyam 14).

## Mili dikkatein
| Dikkat | Ilaaj |
|---|---|
| Farsh ke nishaan deewar samjhe gaye, khula raasta band | Pattern ki seema, aur 3 tasveerein zaroori |
| Deewar ke pair ki wajah se robot 30 cm tak deewar ki taraf bheja ja sakta tha | Pair har chaal ko rokta hai; test juda (purane code par fail hota hai) |
| Dikhi hui deewar bhool jaata tha, gali mein E-STOP laga | "Chup" tasveer ab saboot nahi; aage ka farsh dikhe tabhi bhoole. Uske baad gali 6/6 |

## Kya abhi theek nahi
- **"Goal blocked" par 30 s khada rehna** (purane code mein bhi): cheez ki purani yaad mitne tak dobara dekhta nahi. Agla fix.
- Naya code ek-ek baar `pillars` aur `twoboxes` mein nahi pahuncha; purana `clutter` aur `chairs` mein.
- Jo saadi deewar kabhi dikhi hi nahi, wo ab bhi nahi pata chalti. Iska pakka ilaaj doori sensor hai.
- Drives aapas mein bahut alag nikalti hain; 2 baar se chhota farq saabit nahi hota.
