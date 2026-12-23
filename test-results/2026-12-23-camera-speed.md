# Camera ki raftaar (Redmi Note 7 Pro, asli camera)

**Nateeja:** camera ruk-rukkar chal raha tha. Wajah hamari chhupi preview thi, 12 fps wali rok nahi. Theek hone par camera lagbhag dugni tasveerein deta hai aur nateeja aadhe waqt mein milta hai.

| | pehle | baad |
|---|---|---|
| Camera kitni tasveer deta hai (15 maangne par, asli setting) | 14.2 /s | 27–28 /s |
| Tasveer khinchne se nateeja aane tak | 240–280 ms | ~124 ms |
| 15 maangne par istemal hui | 14.2 /s | 14.3–14.9 /s |

## Wajah
Jab screen par camera nahi dikhta, app ek chhupi preview chalata hai. Uska reader bina looper wale thread par banta tha, isliye banta hi nahi tha (`handler is null but the current thread is not a looper`). Uski jagah jo surface lagta tha use koi khaali nahi karta tha. Camera uske liye ruka rehta tha. Ab uska apna thread hai.

## Kaise jaancha
Ek hi app mein teen tareeke baari-baari, do round (25 fps maanga, camera 30 par fixed):

| Tareeka | Camera deta hai | Tasveer se nateeja |
|---|---|---|
| purana | 15.9 /s (ek round mein number hi nahi aaya) | 282 ms |
| preview ka apna thread | 24.0 / 23.7 /s | 134 / 130 ms |
| preview hi nahi | 26.1 / 26.0 /s | 129 / 122 ms |

Doosra tareeka rakha: preview hatane se fark chhota hai, aur screen par camera dikhane ke liye wo chahiye.

## Saath mein badla
- `FrameCadence`: tasveer chunna ausat raftaar par. Pehle 25 fps ke camera se 12 maango to hisaab se 8.3 milti thi. 3 test.
- Default 12 se **15 fps**. Jisne setting pehle se save ki hai, uska number wahi rahega.
- `CameraTiming`: logcat `AndroPiCam`, har 5 s mein ek line, poore camera thread ka time.
- App jo vision time batata hai, usme ab deewar dhoondhna (`WallFoot`) bhi gina jaata hai.

## Ek tasveer ka kharcha (debug app)
Vision aur naksha 14 ms (thanda phone, 12–25 fps, purana camera), 22–29 ms (garam phone, 37–40 °C). Saaf-pan aur JPEG 2–6 ms, copy 0.3–1.3 ms. **Copy ka kharcha chhota hai**, isliye JNI ya buffer badalne ka kaam nahi kiya.

## Nahi hua
- Release build nahi naapa.
- Camera ko fixed 30 fps par rakhne se fark nahi dikha, isliye nahi rakha. Andhere mein alag se nahi naapa.
- Mi 11X par nahi naapa.
- Pehla naap build fail hone par purani app ka nikla; wo number yahan nahi hain.
