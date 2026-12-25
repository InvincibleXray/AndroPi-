# ZipDepth: kai tasveerein sahmat hon tab (2026-12-25)

**Nateeja:** kaam ka nikla. 1 m ke andar rover ke raaste ki jin asli cheezon ka app ke naksha ko pata tha (49–54 %), ZipDepth jodne par wo **71–83 %** ho jaati hain. **App mein abhi nahi joda**, rover isse chalaya nahi.

## Kaise jaancha
Recorded simulator drives: 34, 1652 tasveerein (har chauthi), 384×384, PC par. Tareeka 17 drives par banaya, phir bina badle baaki 17 par jaancha. Asli dabbon ke naksha se milaya; "app ko pata tha" usi drive ko app ke apne code se dobara chala kar.

**Tareeka**
1. Model se sirf yeh lo ki farsh kahan khatam hoti hai. Doori camera ki unchai se nikalti hai, model ki gehrai se nahi.
2. 10 cm ke khaane mein nishaan tabhi, jab 3 tasveerein (rover 3 cm+ hatkar) haan bolein aur 70 % sahmat hon.

| Akeli tasveer | Pehle (model ki doori) | Ab, banane wali 17 | Ab, alag rakhi 17 |
|---|---|---|---|
| Doori ka anupaat, 0.4–0.7 m | 1.04 | 1.00 | 1.04 |
| Doori ka anupaat, 0.7–1 m | 1.03 | 1.01 | 1.04 |
| 30 %+ door bataya, 0.7–1 m | 14 % | 3 % | 16 % |
| 30 %+ paas bataya, 0.7–1 m | 17 % | 0 % | 1 % |
| Aage 0.7 m mein jhootha khatra | 4 % | 1.6 % | 1.2 % |
| Aage 0.7 m mein cheez dikhi | 65 % (20 mein) | 94 % (32 mein) | **33 %** (15 mein) |

"Pehle" wala column [pichhli jaanch](2026-12-25-zipdepth-speed.md) ki drives ka hai, poori tarah wahi tasveerein nahi.

| 1 m tak, kitni tasveerein sahmat | Galat nishaan (banane / alag) | Asli cheezein: sirf app | app + ZipDepth |
|---|---|---|---|
| 1 | 27 / 36 % | 54 / 49 % | 98 / 95 % |
| 2 | 5 / 15 % | 54 / 49 % | 91 / 76 % |
| **3** | **5 / 11 %** | 54 / 49 % | **83 / 71 %** |
| 4 | 6 / 8 % | 54 / 49 % | 78 / 65 % |

- "Galat" = asli cheez se 15 cm+ door. 3 sahmat par sabse bura 25 cm hata: khuli farsh par jhootha nishaan nahi.
- 1.5 m tak, 3 sahmat: galat 13 / 16 % (sabse bura 60 cm), app + ZipDepth 70 / 68 % (sirf app 36 / 33 %).
- 256×320 (tez) theek nahi: 3 sahmat par galat 19 / 36 %.

## Mili dikkatein
1. **Saadi deewar phooli hui dikhti hai:** gehrai seedhi lene par `corridor` mein deewar 0.8 m ki jagah 0.3–0.4 m lagti thi. Farsh ki rekha sahi thi, isliye doori ab wahin se. (Pehle maine paimane ko doshi maana tha; naapne par galat nikla.)
2. Farsh ki rekha 4 cm oonchai par milti hai, isliye doori 1.25 guna aa rahi thi. Geometry se theek.

## Kami
- **Patle paaye:** alag rakhi drives mein `chairs` thi; aage ki cheez akeli tasveer mein 33 % hi dikhi. Paayon ke liye purana `LegFinder` hi.
- Hawa mein latki cheez (mez ka kinara) ki doori zyada lagegi. 0.4 m se paas kuch nahi bata sakta.
- Mudte waqt ki tasveerein nahi li. Andhera, sapaat farsh, asli camera par nahi jaancha.

## App par bojh
- Model 24.8 MB + onnxruntime (APK kitni badhegi, nahi naapa). Redmi par ek tasveer 148–167 ms, 2 core. AndroPi ke saath chalte hue, garmi, battery: nahi naapa.
- Licence MIT (code aur weights usi repo mein). Model ko Depth Anything V2 Large ke jawabon se sikhaya gaya hai; uska licence alag hai, app ke saath baantne se pehle dekhna hai.

**Niyam agar joda:** sirf `guessedPoints` jaisa "isse door raho". Koi raasta khaali nahi batayega, E-STOP nahi lagayega. Setting se band ho sake.

Dobara chalane ke liye: `tools/bench/depth_agree.py`, `flight/KnownThingsTool`.
