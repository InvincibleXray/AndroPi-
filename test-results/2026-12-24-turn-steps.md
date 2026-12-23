# Mudne ka kadam seekhna (self-learning), 11 kamre

**Nateeja:** robot ab har drive mein seekhta hai ki ek chhota mudne wala kadam use asal mein kitne degree ghumata hai (baayein aur daayein alag), aur usi hisaab se kadam chunta hai. 11 kamre do-do baar: **naya 22/22, purana 20/22** pahuncha, dono mein 0 takkar.

## Kya bana
- `TurnSteps.kt`: pehle har kadam ek hi lambai ka tha aur robot aksar zyada ghoom jaata tha. Ab beech wali (median) naap se agla kadam. Kamzor motor par kadam apne aap lamba hota hai.
- Zyada se zyada 4 tick, chahe kuch bhi seekha ho. Suraksha gate waisa hi.

## Kaise jaancha
Simulator, sirf camera, ek waqt mein ek drive, PC par aur kuch nahi. "Purana" = isi raat ka build bina `TurnSteps` aur bina door ke goal wale raaste ke.

| Round | Naya | Purana |
|---|---|---|
| 1 | 11/11, 249 s | 10/11 (`chairs` atka), 316 s |
| 2 | 11/11, 260 s | 10/11 (`corridor` atka), 310 s |

- Jin 10 kamron mein round 2 mein dono pahunche: naya 244 s, purana 233 s. Yaani **tez nahi hua**, bas kam atka.
- 22 drives kam hain: 22/22 aur 20/22 ka farq abhi pakka saboot nahi, ishara hai.
- Naye mein sabse paas ki doori 3 cm (`corner`), takkar nahi.

## BO motor ke saath (ek-ek baar, raat ka aakhri build)
| Build | Pahuncha | Samay | Takkar |
|---|---|---|---|
| naya | 10/11 (`pillars` mein goal se 33 cm pehle ruka: mudne ki jagah nahi) | 471 s | 0 |
| purana | 9/11 (`pillars`, `clutter` atke) | 476 s | 0 |

Lagbhag barabar. `pocket` 98 → 60 s, par `open` 19 → 37 s; ek drive se kuch pakka nahi.

## Kya nahi hua
- Hilte phone ke saath ye tulna nahi hui.
- Asli motor par kadam ki lambai alag hogi; wahan robot khud seekhega, par ye naapa nahi.
