# Rust banaam Kotlin (2026-12-23)

**Nateeja:** camera ka hisaab Redmi par kai guna tez, aur jawab number-ba-number barabar. Planner, naksha aur position mein speed ka khaas farak nahi.

**Kaise:** Redmi Note 7 Pro, debug build. Barabari recorded drives se jaanchi.

| Hissa | Kotlin | Rust | Farak |
|---|---|---|---|
| Corners dhoondhna, prati tasveer | 55 ms | 5.9 ms | ~9 guna |
| Points ka peecha, prati tasveer | 6.0 ms | 2.9 ms | ~2 guna |
| Planner + navigation, 110 s ki drive (PC) | ~0.1 s | nahi naapa | bachane ko kuch nahi tha |
| Naksha, wahi drive (PC) | ~0.2 s | nahi naapa | wahi |
| Position, wahi drive (PC) | ~0.2 s | nahi naapa | wahi |

| Barabari | Kitna | Nateeja |
|---|---|---|
| Vision | 5 drives, 1111 tasveerein | har number barabar |
| Planner, naksha, position | 11 drives, 3168 tasveerein | har number barabar |

**Fayda:** visibility ab har tasveer par dekhi jaati hai, pehle 1 s mein ek baar.

**Mili dikkat:** Rust aur Kotlin ki tulna shuru mein navigation loop ko 1–2 s rok deti thi. Ab alag thread par.

**Nahi naapa:** release build, battery, garmi. GitHub par bani APK mein Rust library nahi hoti, wo Kotlin se chalti hai.
