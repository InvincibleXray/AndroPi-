# Patle paaye aur deewar ke kone: takkar kyun hoti thi

**Nateeja:** patle paaye ab dikhte hain aur kone yaad rehte hain. `chairs` mein 6 mein 1 takkar se **6 mein 0**. `pocket` mein farq saabit nahi hua: 14 mein 1 pehle bhi, 14 mein 1 ab bhi. Kul 38 drives: 37 pahunchi, 2 mein halka chhuna (1–3 mm).

## Kaise jaancha
Simulator, sirf camera. `pocket` (band jagah) aur `chairs` baar-baar, baaki 9 kamre bhi. Har takkar ki recording dobara chalakar dekha ki us waqt robot ko us cheez ka pata tha ya nahi.

## Ek badlav ek baar, aur kya nikla
| Badlav | `pocket` mein takkar | Baat |
|---|---|---|
| Purana (session f) | 0/10 | par doori ka naap kharab, paaye dikhte nahi |
| Gap bharna (position) | 1/6 | |
| + paaye pehchanna | 1/8 | |
| + cheez ko 5 cm mota maanna | 3/12 | |
| + camera tez | 1/14 | |
| + mod mein poora dhaancha dekhna | 1/14, `chairs` 1/6 | akele kaafi nahi |
| **+ yaad rakhne ke niyam (neeche)** | 1/14, `chairs` 0/6 | `twoboxes` 0/1 aur 1/1 |

## Asli wajah
Teeno takkaron mein cheez **pehle dikhi thi, par yaad se nikal gayi thi**:
1. Deewar ka kona 2 cm tak sahi pata tha, par uske bagal se farsh dikha to 1 s mein mita diya gaya.
2. Kursi ka paaya 1.0–1.2 m se dikha, par 0.8 m se door wale paaye phenk diye jaate the.
3. Saadi deewar ke aakhri 8 cm pata nahi the, kyunki kone par pattern hai aur wahan ke column chhod diye jaate the.

## Kya badla
- Cheez tabhi bhoolti hai jab farsh **uske aar-paar aur dono bagal** se dikhe.
- Paaye 1.25 m tak yaad. Ek tasveer mein pehchan ~79 %, khule mein jhoothi pehchan 0, PC par 0.5–0.8 ms.
- Saadi deewar apne kone tak maani jaati hai, sirf robot ke sharir ko bachane ke liye.
- Mod lete waqt gate robot ke **kone** bhi dekhta hai, sirf aadhi chaudai nahi.
- Rust aur Kotlin ek jaise; library na ho to Kotlin.

## Jo 2 takkar bachi, unki wajah
Dono mein cheez ka **door wala kinara kabhi dikha hi nahi tha**: dabba uske kone se 20 cm pehle tak pata tha, deewar apne sire se 6 cm pehle tak. Robot ne wahan mod liya. Naksha 10 cm ke khaanon ka hai, aur khaana thoda sa dikhne par hi "khula" ho jaata hai, isliye niyam ne roka nahi. Ye kami purane code mein bhi thi. Ek baar takkar ke baad simulator robot ko wahin rok deta hai, isliye wo `pocket` drive pahunchi bhi nahi.
Agla ilaaj: dabbe aur deewar ke khade kinaron ko tasveer mein dhoondhna.

## Nahi hua / nahi naapa
- Asli paaye aur asli kamra. Redmi par is hisse ka samay.
- BO motor aur hilte camera ke saath dobara nahi chalaya.
