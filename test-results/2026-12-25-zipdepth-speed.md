# ZipDepth: Redmi par raftaar aur doori (2026-12-25)

**Nateeja:** Redmi Note 7 Pro par kaam ke layak tez. 0.4–1 m par doori ka beech ka number sahi, par **har 10 mein ~1 tasveer jhootha khatra** dikhati hai. **App mein abhi nahi joda.**

Ek tasveer se gehrai batane wala chhota model (24.8 MB). Alag test app, onnxruntime 1.32.0, har line 10 baar ka beech wala number (sabse dheema).

| Size | CPU 2 core | CPU 4 core | XNNPACK 2 | XNNPACK 4 | NNAPI |
|---|---|---|---|---|---|
| 192×256 | 57 ms (77) | 106 (170) | 57 (67) | 63 (77) | 307 (339) |
| 256×320 | 93 (95) | 104 (110) | 86 (136) | 100 (104) | 505 (574) |
| 384×384 | 167 (169) | 175 (178) | 148 (151) | 166 (172) | 863 (904) |

- 2 core sabse achhe; NNAPI bahut dheema.
- Simulator ki 5 tasveerein aankh se dekhi: patle khambe aur dabbe alag dikhte hain, dhundhli aur andheri mein bhi. Andhera + sapaat farsh + insaan wali tasveer mein do chhote size farsh ko galat samajhte hain.

**Nahi naapa:** AndroPi ke saath chalte hue raftaar, garmi, battery, asli camera ki tasveer. Doori sirf roshan simulator ki drives par naapi, andhere ya sapaat farsh par nahi.

## Doori kitni sahi
Recorded drives ki 900 tasveerein, asli dabbon ke naksha se milaya (`tools/bench/depth_accuracy.py`). Paimana har tasveer mein neeche wali farsh ki patti se.

| Asli doori | 256×320: beech ka anupaat | 30 %+ door bataya | 30 %+ paas bataya | 384×384: anupaat | door | paas |
|---|---|---|---|---|---|---|
| 0.1–0.4 m | 1.43 | 59 % | 0 % | 1.35 | 55 % | 0 % |
| 0.4–0.7 m | 1.02 | 5 % | 8 % | 1.04 | 11 % | 3 % |
| 0.7–1.0 m | 0.93 | 5 % | 32 % | 1.03 | 14 % | 17 % |
| 1.0–1.5 m | 0.94 | 13 % | 26 % | 1.02 | 11 % | 8 % |

| Seedha aage 0.7 m mein cheez | 256×320 | 384×384 |
|---|---|---|
| Thi, aur dikhi (sirf 20 tasveerein) | 85 % | 65 % |
| Nahi thi, phir bhi dikhi | 12 % | 4 % |

- **0.4 m se paas bharosa nahi:** wahan farsh tasveer mein hota hi nahi, isliye cheez door lagti hai. Paas ka kaam purani yaad aur gate ka hi rahega.
- 192×256 chhoti jaanch (94 tasveerein) mein kaafi kharab tha: 0.4–0.7 m par 44 % cheezein 30 %+ paas.
- Akeli tasveer par rokna theek nahi. Agla prayog: kai tasveerein sahmat hon tabhi "isse door raho" (`guessedPoints`) mein daalna, aur dekhna ki sapaat deewar par madad milti hai ya nahi.

**Niyam agar joda:** sirf rok ya door rakh sakta hai, "khaali" kabhi nahi bolega.
