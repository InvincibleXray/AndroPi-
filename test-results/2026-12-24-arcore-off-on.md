# ARCore Off / On, aur bada naksha phone par

**Nateeja:** Settings mein ARCore ka switch hai (shuru mein **Off**). Redmi Note 7 Pro par On karne se ARCore chalta hai, tasveerein deta hai, aur Off karne par purana camera wapas aata hai. ARCore robot ko **nahi chalata**, sirf uski position hamari position se tulna hoti hai. **Tulna abhi nahi hui:** raat thi, phone mez par pada tha, ARCore ne "Too dark" kaha.

## Kaise jaancha
Debug APK, Redmi Note 7 Pro, ARCore 1.58, USB. Switch adb se dabaya, camera ki haalat `dumpsys media.camera` se.

| Jaanch | Nateeja |
|---|---|
| On | 9–10 tasveer/s, "Too dark" |
| On → Off | purana camera wapas, app chalti rahi |
| 3 baar jaldi-jaldi dabana | aakhri halat (On) sahi |
| On ke turant baad Stop | camera band raha (sahi) |

## Mili dikkatein (dono theek)
1. **On par koi tasveer nahi** ("Camera unavailable"). CameraX camera chhodne mein 0.8 s leta hai, aur main thread se hi chhodta hai. Isse pehle ARCore ne camera liya to CameraX ne wapas chheen liya. Ab 1.2 s ruk kar.
2. **Off par app band ho gayi** (`Not in application's main thread`). Purana camera galat thread se shuru ho raha tha. Camera ki permission dene wale raaste mein bhi yahi galti thi. Ab ek hi jagah se, ek baar mein ek badlav.

## Bada naksha aur jaani jagah phone par (simulator ke saath, ARCore Off)
- Goal 1.5 m: 7.6 s, 0 takkar, position ki galti 0.6 cm, 16.1 tasveer/s.
- Aakhri build (`779819e`): goal 9 s, "Return home" 12 s, shuruaat se 19 cm par ruka (goal ki hadd 20 cm), 0 takkar, 144 % CPU. ARCore On/Off/jaldi-jaldi dobara theek, app band nahi hui.
- Doosri jagah se, jahan goal furniture ke peeche tha: 45 s mein nahi pahuncha (raasta dhoondhta raha), 0 takkar.
- Naksha ab poora 20 × 20 m dikhata hai (zoom 0.3×). Pehle screen par "6 × 6 m" likha aur utna hi bana tha.

| App | CPU (100 % = ek core) |
|---|---|
| sim-16 (chhota naksha) | 131 % |
| ab (bada naksha + jaani jagah) | 145–147 % |
| ab, ARCore On | 232 % |

ARCore On lagbhag 85 % zyada leta hai, isliye Off hi rakha hai. Har number ek hi 15–20 s ki naap hai.

**Aazmakar hataya:** naksha ki copy sirf chhue hue hisse ki. 11 test toote, kyunki naksha seedha bhi likha jaata hai; bachat naapi nahi.

## Kya nahi hua
- ARCore aur hamari position ki tulna (roshni + haath mein phone chahiye). Isliye **ARCore Auto nahi banaya:** pehle dikhna chahiye ki wo behtar hai.

## Tulna kaise karein (user, ~5 minute)
1. Kamre ki light jalao, farsh par kuch pattern ya tile ho to achha.
2. App mein Simulator mode **Off**. Settings → Rover & camera: camera ki height wahi likho jis par phone pakdoge (jaise 0.80 m), neeche **Save rover settings**.
3. Settings → ARCore **On**, phir Start. Phone landscape mein, thoda neeche jhuka kar pakdo.
4. Tape se naapi 3 m ki seedhi line par dheere chalo, ghoomo, wapas shuruaat par aao.
5. ARCore card ki line padho: "Own … ARCore … Apart …". Wapas aane par jiska number 0.00 ke paas, wo behtar. Ye line Logs mein bhi har second hai.
