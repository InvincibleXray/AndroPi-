# Purani jagah ki pehchan + loop closure (Rust), bada ghar

**Nateeja:** robot apne raaste ka farsh yaad rakhta hai aur wahan dobara aane par position ki jama hui galti nikaal leta hai. Ek hi 48 m drive par, 12 alag gyro galtiyon ke saath: aakhri galti **0.04–2.39 m → 0.003–0.038 m**, galat sudhaar 0. Ye simulator hai, asli farsh par nahi naapa.

## Kya bana
- `floor_match.rs`: farsh ki upar se tasveer (1 cm khaane) aur do tasveeron ka milaan.
- `pose_graph.rs`: loop closure, yaani galti poore raaste par baantna. Galat loop ko khud chhod deta hai.
- `KnownPlaces.kt`: har 30 cm par ek jagah yaad. Do alag jagah se milaan ek jaisa ho, tabhi maana jaata hai.
- **Suraksha:** naksha, rukawatein aur gate ise dekhte hi nahi. Sirf "shuruaat kahan hai" aur goal ki jagah badalti hai. Galat pehchan robot ko galat jagah bhej sakti hai, takra nahi sakti.
- Simulator mein 10 × 8 m ka ghar, 4 kamre, 10 stop ka chakkar.

## Bade ghar ki drive (gyro perfect)
48 m, 20/20 stop, 0 takkar, sabse paas 12 cm, position ki galti aakhir mein 4 cm.

## Loop closure (usi drive ki recording, gyro mein galti daal kar)
| Gyro ki galti | Shuruaat kitni door samjhi: bina → saath |
|---|---|
| koi nahi | 4.1 → 0.9 cm |
| +0.3 %, +0.01°/s | 41 → 0.5 cm |
| +1 %, +0.02°/s | 102.5 → 0.3 cm |
| −1 %, −0.03°/s | 131.8 → 1.0 cm |
| +2 %, +0.05°/s | 224 → 3.8 cm |
| −2 %, −0.05°/s | 239.2 → 3.3 cm |

Baaki 6 galtiyan bhi 1.3 cm se neeche. Pehle chakkar mein sudhaar nahi ho sakta (purani jagah aati hi nahi), isliye beech ki galti (median) 3.6–27 cm rehti hai.

## Mili dikkatein
1. **Pehli drive mein ek bhi jagah nahi pehchani.** Jis khaane mein deewar par pattern tha, use "farsh nahi" maan liya tha; aadhe se zyada farsh kat jaata tha. Theek.
2. **Ek tile aage wali jagah ko sahi maan leta tha** (galti theek 0.50, 0.71, 1.0 m). 4871 milaan naape: galat wale 0.83 score se upar kabhi nahi gaye. Ab door dhoondhne par kam se kam 0.80 chahiye.
3. Dhoondhne ka daayra chhota tha, tez drift par kuch nahi milta tha. Ab 0.8 m aur 16°.

## Seedha ghar wapas (5 stop ke baad, gyro +1 %, +0.02°/s)
Asli chalti drive (recording nahi), ek-ek baar:

| | Bina raasta-yaad | Raasta yaad karke (`FarWay`) |
|---|---|---|
| Ghar se kitna door ruka | 70 cm | **26 cm** (20 cm par "pahunch gaya" maana jaata hai) |
| Position ki galti | 53 cm, 6.1° | 13 cm, 1.2° (aur shuruaat ki jagah us hisaab se sudhri hui) |
| Purani jagah pehchani | 0 baar | 9 baar |
| Takkar / sabse paas | 0 / 14 cm | 0 / 19 cm |

`FarWay` door ke goal ke liye usi raaste se le jaata hai jis par robot chal chuka hai: naksha kuch second mein bhool jaata hai, par chala hua raasta khula tha ye pata hai. Aur purane raaste par hi purani jagah pehchani ja sakti hai.

## Nahi hua
- Asli farsh, asli gyro, andhera, chamak: nahi naapa.
- Limits ek hi drive se nikli hain; doosri drives par jaanch upar ki "seedha ghar" wali hai.
- Bilkul ek jaisi tiles (har tile ki chhapai same) par jaanch nahi hui.
