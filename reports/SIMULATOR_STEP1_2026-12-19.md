# Simulator Step 1 — report (2026-12-19)

PC par nakli ESP32 + 3D kamra. Asli AndroPi app Wi-Fi se isse judti hai, isliye robot ke bina Manual drive, E-STOP, sensors aur link tootna test ho sakta hai. Chalane ka tareeka: [`simulator/README.md`](../simulator/README.md).

> Simulator firmware ki **nakal** hai. Yahan pass hona hardware validation **nahi** hai; physical gates G1–G6 baaki hain.

## Kya bana
- `simulator/`: firmware 1.2.0 ka behaviour, physics, 3D page (`npm start`, page sirf isi PC par `localhost:8090`).
- App: Settings > Simulator (default OFF). ON mein app sirf diye gaye PC address se judti hai, USB band rehta hai aur upar "SIMULATION" chip dikhta hai. OFF mein simulator reject hota hai. Pehchaan `"sim":true` se hoti hai, jo asli firmware kabhi nahi bhejta.
- Navigation, safety logic aur ESP32 firmware nahi badle.

## Jaanch (asli results)
| Jaanch | Result |
|---|---|
| `cd simulator && node --test` | 53 pass / 0 fail |
| `SimulatorModeTest` (naye) | 11 pass |
| `SimulatorLiveTest`: app ka asli transport + command sender ↔ chalta simulator (drive, E-STOP latch, clear) | pass. Bina `ANDROPI_SIM_HOST` ke skip hota hai |
| Nakli phone script + browser: drive, E-STOP, Wi-Fi tod do, sensor kharab, dabba, chaaron views, chhoti screen | theek |
| Poora app suite (493 tests) | **Flaky.** Ek run 493 mein 0 fail (1 skip); aakhri run mein 1 fail. Neeche dekho |
| `assembleDebug` | `releases/andropi-sim-1/AndroPi-debug.apk` |
| Asli phone par app | **run nahi kiya** |

## Update (usi din): dono dikkatein theek
- **Encoder:** shor wali jaanch ab sirf PWM 0 par chalti hai, firmware aur simulator dono mein. Simulator 55/55 pass. Firmware **compile nahi hua**, asli ESP32 par check baaki.
- **Flaky tests:** neeche likhi "sambhavit wajah" adhoori thi. Asli wajah: app ka perception worker jaan-boojhkar kam priority par hai, aur 8 core busy hone par Windows ne use ~5.6 s (median) baad chalaya; normal priority thread 0.07 s mein chala. Tests ab normal priority worker aur asli "frame khatam" signal istemal karte hain. App code nahi badla. Poora suite 3/3 baar 0 fail.

## Phone test ke baad ka fix
User ke phone par connected dikha par robot nahi chala. Pehle wali live jaanch app ki safety chain ko chhodkar command bhejti thi, isliye ye chhoot gaya tha. Phone haath mein hone se uska camera/tilt app ko E-STOP mein rakhta tha. Ab Simulator mode + Manual mein nakli robot ka data dekha jaata hai, aur `SimulatorLiveTest` poori chain chalata hai. App suite 500 pass / 0 fail. Naya APK: `releases/andropi-sim-2/AndroPi-debug.apk`. Phone par dobara test baaki.

## Mili hui dikkatein (pehli jaanch ke waqt)
1. **Firmware bug: dheemi speed par encoder galat "FAULT".** Encoder ON ho aur PWM 80 se kam ho (`ENC_VERIFY_MIN_PWM`, lagbhag 0.31 m/s; app ka SLOW = 64), to firmware asli ticks ko shor samajhkar ~1.5 s mein `enc` ko FAULT karta hai. Code padhkar aur simulator mein dekha (0.2/0.25/0.3 m/s → FAULT, 0.32/0.5 → ONLINE); asli ESP32 par nahi dekha. Sujhaav: shor wali jaanch sirf PWM 0 par ho.
2. **Purane perception tests flaky.** `PerceptionMailboxTest`, `ObjectWorldProjectionTest` aur `MultiModelBenchmarkTest` ke kuch tests kabhi-kabhi fail hote hain. Simulator tests hataakar bhi 3 mein se 2 run fail hue, isliye ye is badlav se nahi hai. Fail 1 s ke intezaar par aata hai, aur wo tests 1–6 s le rahe the; teeno classes alag chalane par 87/87 pass. Sambhavit wajah dheema PC + chhoti time limit hai, pakki nahi. GitHub Actions par bhi aa sakta hai.

## Seemayein
- App ka map 3D robot ke saath nahi chalega: position phone ke asli camera se aati hai (Step 2: nakli camera).
- Manual drive mein phone ka camera/tilt nahi dekha jaata, isliye asli robot wali camera-rok yahan test nahi hoti.
- App 1.5 m par dheemi hoti hai aur 0.5 m par aage jaana rokti hai, firmware ki 0.15 m wali rok se pehle.
