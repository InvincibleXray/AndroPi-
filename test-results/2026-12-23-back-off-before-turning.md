# Mudne se pehle jagah banana (2026-12-23)

**Nateeja:** BO motor wale mushkil kamre 1/4 → **5/5**, takkar 0. Cheez ke bagal mein mudte waqt robot ab pehle jagah banata hai.

> Phone/PC par app asli thi, robot aur kamra nakli (simulator). **Asli robot ka saboot nahi hai.**

**Kyun:** robot cheez ke bagal mein 11 cm tak ja sakta hai, par mudte waqt uska kona 13.6 cm tak ghoomta hai. Isliye mudte waqt lagne ka khatra tha.

**Ab:** mudne ki jagah na ho to robot pehle dheere **peeche** hatta hai (kul 12 cm tak, sirf dekhi hui khaali jagah par). Peeche jagah na ho to dheere **aage** (30 cm tak). Safety gate khud bhi check karta hai.

## Mili dikkatein
| Dikkat | Ilaaj |
|---|---|
| Pehle laga ki kona chhoo raha hai. 228 recorded drives naapne par: asli chaukor robot kabhi nahi laga, sabse kam **4 mm** bacha. Simulator robot ko gol maanta hai, isliye "takkar" dikhata tha | Phir bhi 4 mm kam hai, isliye ye sudhaar |
| Alag jaanchne wale (critic) ne pehle version mein 9 kamiyan pakdi, jaise 44 cm tak bina dekhe peeche jaana | 8 theek, 1 aadhi (sonar ka nishaan, jab robot ka size naapa na ho) |
| Robot chup-chaap khada reh gaya (kursi wale kamre mein 71 % samay) | Band ki hui disha 8 s baad phir khulti hai |
| BO motor, `twoboxes`: yaad ke **jhoothe nishaan** bagal mein the (asli dabba 80 cm door), peeche ki hadd poori; 25 s khada raha | Peeche jagah na ho to aage sarko |

## Number: saamanya motor, sirf camera
| Kamre | Pehle | Peeche hatne wala |
|---|---|---|
| Mushkil 3 (`pillars`, `chairs`, `clutter`), hilta camera, 3-3 baar | 4/9 | 6/9 |
| Baaki 8, saaf | nahi chalaya | 7/8 |
| Baaki 8, hilta camera | nahi chalaya | 7/8 |
| Chhoti gadbad wali drives | nahi chalaya | 6/6 |

Ek pehle ke version mein mushkil kamre 6/9 banaam 6/9 the, isliye itne kam runs se fayda **saabit nahi** hota.

**Takkar 1:** `clutter` mein robot seedha 4 cm patle kursi ke paaye mein gaya. Camera ne use dekha hi nahi tha. Ye peeche hatne se nahi hui, aur **theek nahi hui**.

## Number: BO motor, sirf camera
| Kamra | Purana | Sirf peeche hatna | Peeche ya aage (aakhri) |
|---|---|---|---|
| `pillars` | ❌ | ❌ | ✅ 38 s |
| `chairs` | ❌ | ✅ 53 s | ✅ 65 s |
| `clutter` | ✅ 47 s | ✅ 62 s | ✅ 25 s |
| `twoboxes` | ❌ | ❌ 25 s khada | ✅ 42 s, ✅ 40 s |
| **Kul** | **1/4** | **2/4** | **5/5** |

Takkar teeno mein 0. Sabse kam faasla aakhri mein 3 cm. In 5 drives mein "aage sarakna" log mein nahi dikha, wo unit test se jaancha hai; yaani 5/5 ka poora shrey use **nahi** de sakte.

## Aakhri code, dobara
| Jaanch | Nateeja |
|---|---|
| Unit tests | 718, 0 fail |
| Redmi + simulator, goal 1.5 m | 7.8 s, takkar 0 |
| Redmi + simulator, ghar wapsi | 12.7 s, takkar 0 |
| Redmi, chalte-chalte E-STOP | ruka; Clear ke baad khud nahi chala |
| Hilta camera, 6 kamre | 6/6, takkar 0, sabse kam faasla 7 cm |

## Kya nahi hua
- Peeche hatte waqt camera kabhi chaal kam naapta hai: ek baar asli 12 cm mein se 9 cm app ko dikha hi nahi.
- Mudne ke niyam se `pocket` nahi khulta: [`2026-12-23-closed-room.md`](2026-12-23-closed-room.md).
- Asli robot par kuch nahi.
