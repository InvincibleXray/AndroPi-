# Redmi par speed aur bojh (2026-12-20 se 2026-12-23)

**Nateeja:** sabse bada bekaar kharcha camera nahi, **screen** aur **bina zaroorat ki JPEG** nikle.

**Kaise:** Redmi Note 7 Pro (Snapdragon 675, Android 10), debug build, `simpleperf`. Robot nakli.

| Naap | Pehle | Baad | Kya kiya |
|---|---|---|---|
| Screen ke 2 threads (ek core ka) | 57 % | 27 % | 60 baar/s ki jagah 10 baar/s (`c799220`) |
| Camera thread ka kaam, prati tasveer | 100 % | ~70 % | server na ho to JPEG nahi (`7b5b9a8`) |
| Asli camera ki raftaar | 7 fps | 8–9 fps | wahi |
| Corners | 55 ms | 5.9 ms | Rust |
| Points ka peecha | 6.0 ms | 2.9 ms | Rust |
| Seedha 1.5 m (simulator) | 11.6 s | 7.9 s | ruk-ruk kar chalna theek |
| Goal, aakhri version (simulator) | | 8.1–8.5 s | |
| Ghar lautna (simulator) | | 11.7–13.1 s, 12–14 cm par ruka | |
| E-STOP ke tap se poora rukna | | 0.29 s | |
| Wi-Fi katne se rukna | | 0.37 s | |

**Aazmaya nahi kiya:** YOLO ke loops Rust mein; bachat ek core ka sirf ~2 %.

**Nahi naapa:** release build, battery, garmi, Mi 11X.
