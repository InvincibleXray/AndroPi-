# ZipDepth ke saath drive (2026-12-25)

**Nateeja:** nishaan bahut sahi (312 sahi, 1 galat), par **rover isse behtar nahi chala**. Isliye `main` ki app mein nahi rakha. Code local branch `depth-model` mein hai.

## Kya banaya tha
Setting (default band): har 250 ms par ek tasveer model ko, 3 jagah se sahmat ho to raasta us cheez se door. Rokta nahi, khaali nahi batata. App ke paas maujood kaali-safed tasveer kaafi hai: 1 m tak app + ZipDepth 77 / 67 % (rangeen 83 / 71 %).

## Kaise jaancha
Simulator, BO motor, sirf camera, wahi code: setting band aur chalu baari-baari, 10 kamre × 2 baar × 2 = 40 drives.

| | Band (20) | Chalu (20) |
|---|---|---|
| Goal par pahuncha | 20 | 20 |
| Takkar | 0 | 0 |
| Cheez se sabse kam doori, ausat | 19.5 cm | 18.6 cm |
| Beech ki doori, ausat | 34.9 cm | 34.6 cm |
| 10 cm se paas chala (raaste ka hissa) | 1.2 % | 1.4 % |
| Raasta, ausat | 3.34 m | 3.02 m |
| Samay, ausat | 30.2 s | 27.2 s (zyadatar `chairs` aur `pocket` se) |

- Kamre-kamre: `twoboxes` 7 → 13 cm aur `corner` 26 → 31 cm behtar; `chairs` 14 → 6 cm aur `pocket` 19 → 11 cm kharab. Har kamre mein 2 hi drive, isliye ye fark ittefaq ho sakte hain.
- `chairs` mein chalu par raasta chhota tha (6.1 → 3.5 m), par paayon ke zyada paas se.
- Pehle dabbon wale 6 kamre chalaye; fayda na dikha to saadi deewar wale 4 bhi, kyunki [recorded drives](2026-12-25-zipdepth-agreement.md) mein naya wahin zyada dikha tha. Wahan bhi fark nahi.

## Fayda kyun nahi (andaza, alag se nahi jaancha)
App raasta sirf wahan banati hai jahan farsh dekhi ho, aur purana `keep-off-things` pehle se door rakhta hai. Zyada cheezein jaanne se raasta kam hi badalta hai.

## Daam
- APK 66 → 125 MB. Redmi par model load hua, setting dikhi. **Nahi naapa:** Redmi par chalte hue bojh, garmi, battery (hataane ke baad zaroorat nahi rahi).
- Us branch par JVM test 947/947.

## Aage kab kaam aa sakta hai
Asli ghar ki saadi deewaron par, agar wahan app cheezein chhode. Dobara jodna: branch `depth-model`, model `%LOCALAPPDATA%/RoboBrainBuild/models/`.
