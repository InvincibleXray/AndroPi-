# "Goal blocked" aur khambon wala kamra (2026-12-23)

**Nateeja:** "Goal blocked" par lamba khada rehna gaya, aur `pillars` 4/4. Aakhri navigation code: 11 kamre, 20/20 drives pahunchi, 0 takkar. BO motor thande start se 6/7. Redmi par sab theek.

> App asli thi, robot aur kamra nakli (simulator). **Asli robot ka saboot nahi hai.** Sirf camera, ultrasonic band.

## Dikkat kya thi
Robot kabhi-kabhi 27–46 s "Goal blocked" bol kar khada rehta tha, jabki raasta khula tha. `pillars` kamre mein naya code (6/8 → 4/8) kamzor lag raha tha.

## Asli wajah
| # | Wajah | Ilaaj | Commit |
|---|---|---|---|
| 1 | Simulator app ko robot 28 × 28 cm batata tha, asal mein 22 × 23 cm hai. 60 cm ke khule raaste band dikhte the | Ek hi sachcha naap; takkar ab kono samet naapi jaati hai | `0defd30` |
| 2 | Tedhe seedhe kinare (door ki deewar ka upari sira) par camera ke point kinare ke **saath-saath** sarakte hain. 2.5 m door ki deewar goal par 0.5 m ki cheez ban gayi | Kinare par sirf uske **aar-paar** ki chaal naapi jaati hai (`Expansion`) | `687fb38` |
| 3 | Agla kadam chunne wale hisse (`WayChooser`) ko saadi deewarein batayi hi nahi jaati thin | Ab batayi jaati hain. Unse koi raasta na bache to pehle ki tarah naapi hui cheezon se chunta hai | `74c7291` |
| 4 | BO motor: chalna shuru hote hi ek tasveer "ruko" bole to seekhi hui power bhool jaati thi; drive 3 s mein khatam | 0.5 s se chhota stop kuch nahi bhulata; "atka hua" alarm ki ginti nayi ho to power bhi shuru se | `8839cdb`, `8a7169a` |

## Kaise jaancha
23 recording (11 kamre) par point dobara gine, phir live drives, ek waqt mein ek. Tests: app 752, simulator 99, 0 fail.

| Recording par (wajah 2) | Pehle | Baad |
|---|---|---|
| 12 cm se zyada galat point | 2920 | **1268** |
| Yaad ki hui jhoothi cheezein | 47 | **24** |
| Yaad ki hui sahi jagahein | 526 | 508 |
| `pillars` ki 4 recording, "goal band" tick | 425 / 427 / 0 / 2 | **0** |

| Drives | Sirf wajah 1 theek | 1 + 2 theek | 1 + 2 + 3 theek |
|---|---|---|---|
| `pillars` | 2/4, phir 4/4 | 4/4 | 4/4 (~21 s) |
| `living`, `twoboxes` | 8/8 | 12/12 | 4/4 |
| `pocket` | nahi naapa | 5/5, **ek baar takkar** | 4/4, 0 takkar (ek mein tasveer 0.4 s atki) |
| Baaki 7 kamre | nahi naapa | 19/19 | 8/8 |
| BO motor | nahi naapa | 4/5; thande start se `pocket` 1/3 | 3/4; thande start se `pocket` **0/3** |
| BO motor, wajah 4 bhi theek, har drive thande start se | | | **6/7**, `pocket` 3/4 |
| Hilta camera | nahi naapa | 4/4 | 2/2 |

Sabse kam doori aakhri code par: 4 cm (`door`), BO motor par 2 cm (`pillars`).

**Redmi (APK sim-15, 16–17 fps, nakli robot):** 1.5 m aur ghar wapsi (13.5 s, 12 cm par ruka) ✅; band kamra 27 s ✅; 0 takkar. E-STOP: 0.43 s mein ruka (0.41 s tap ka hi), Clear ke bina nahi hila, par robot tab bahut dheere (0.01 m/s) tha.

## Aazmaya aur hataya
- **Raaste ko cheezon se 8 cm tak hatana** (`RoomToSpare`): 5 tang kamre, 4-4 baar, purane ke saath baari-baari. Naya 19/20 pahuncha aur `clutter` mein **1 takkar**; purana 20/20, 0 takkar. Isliye hataya.
- **Suraksha doori 5.5 → 7.5 cm:** 3 unit test fail (0.8 m ka khula raasta band ho gaya). Drive nahi ki, hataya.

## Kya abhi theek nahi
- **BO motor + `pocket`:** 7 mein se 1 drive lagbhag 100 s ek hi jagah idhar-udhar mudti rahi. Isse pehle ek drive goal se 25 cm par ruk gayi. Wajah nahi dhoondhi.
- Shak, jaancha nahi: `ObstacleMemory.add` mein ek hi tasveer chhupi jagah ko pakki cheez bana sakti hai (2 chahiye).
- **Jagah kam bachti hai.** Robot ko apni jagah 4–8 cm galat pata hoti hai aur cheez ka sira 4–9 cm kam yaad rehta hai; suraksha doori 5.5 cm hai. `pocket` aur `clutter` ki takkar isi se hui. Pakka ilaaj: behtar apni-jagah (loop closure) ya doori sensor.
- Theek camera ki oonchai par rakha dhaari-daar danda kabhi-kabhi ab bhi galat naapa jaata hai.
- Kisi bhi kamre ki 4–5 drive se chhota farq saabit nahi hota.
- "Sabse kam doori" ke purane number (14 cm ke gol robot se naape) in numbers se nahi milaye ja sakte.
- Helium (`agy`) ne galti dhoondhne aur ek simulator test likhne mein madad ki. Wajah 3 aur 4 mein usne 3 asli galtiyan pakdi; theek ki gayin. `8a7169a` usne dobara nahi dekha.
