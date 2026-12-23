# Robot apne gyro ki galti khud seekhta hai (self-learning)

**Nateeja:** jab robot purani jagah pehchanta hai, use pata chalta hai ki wo asal mein kitna ghooma. Usse wo seekhta hai ki uska gyro hamesha kitna galat hai, aur agli drive se use kaat deta hai. Simulator mein jaan-boojhkar galat gyro (+1 %, +0.02°/s) ke saath ghar ki drive: aakhir mein position ki galti **0.53–0.56 m → 0.05–0.18 m**.

## Kya bana
- `GyroLearner.kt`: do cheezein seekhta hai: mudne par kitna % zyada batata hai, aur khade-khade kitna ghoomta dikhta hai.
- Hamesha kacche gyro se seekhta hai, isliye apne hi sudhaar ke peeche nahi bhaagta.
- Hadd: ±4 % aur ±0.1°/s. Saboot kam ho to kuch nahi badalta.
- App band hone par bhi yaad rehta hai (asli robot ka; simulator ka save nahi hota). Settings → "Learned while driving" mein dikhta hai, wahin se bhula sakte ho.
- **Suraksha:** sirf position ki disha badalti hai. Speed ki hadd, rukne ki doori, gate aur E-STOP ise nahi dekhte.

## Replay: ghar ki 48 m drive, bina jaani jagah ke aakhri galti
| Gyro mein daali galti | Seekha | Galti pehle → baad |
|---|---|---|
| koi nahi | kuch nahi (sahi) | 4.1 → 4.1 cm |
| +0.3 %, +0.01°/s | +0.36 %, +0.007 | 41 → 5.6 cm |
| +1 %, +0.02°/s | +0.60 %, +0.028 | 102.5 → 4.6 cm |
| −1 %, −0.03°/s | −0.74 %, −0.035 | 131.8 → 4.5 cm |
| +2 %, +0.05°/s | +1.95 %, +0.052 | 224 → 4.3 cm |
| −2 %, −0.05°/s | −2.18 %, −0.046 | 239.2 → 4.1 cm |

**Dhyan:** "baad" usi drive par hai jisse seekha, isliye ye sabse achha haal hai. Asli jaanch neeche.

## Doosre raaste par (seekha ghar ki drive se, +1 % / +0.02°/s)
| Drive | Aakhri galti | Beech ki galti (median) |
|---|---|---|
| B, 23.1 m | 13.1 → **19.9 cm (kharab)** | 8.3 → 3.8 cm |
| C, 22.6 m | 53.2 → 1.9 cm | 22.0 → 2.7 cm |

Ek drive se "% wali" aur "samay wali" galti poori alag nahi hoti (0.60 % seekha, asal 1 %). Bilkul sahi value hoti to B par 2.2 cm. Saboot drive-dar-drive judta hai, par kai drives ke baad kitna sahi hota hai ye **nahi naapa**.

## Live simulator mein, galat gyro ke saath (5 stop, phir seedha ghar)
| Drive | Position ki galti | Disha ki galti | Ghar pahuncha |
|---|---|---|---|
| bina seekhe 1 | 0.53 m | 4.6° | haan, 151 s |
| bina seekhe 2 | 0.56 m | 5.0° | haan, 166 s |
| seekha hua 1 | 0.05 m | 0.6° | haan, 166 s |
| seekha hua 2 | 0.08 m | 0.8° | **nahi**, 90 s ki hadd par 1.5 m door |
| seekha hua 3 | 0.18 m | 1.9° | haan, 154 s |
| seekha hua 4 | 0.18 m | 1.9° | haan, 159 s |

- 0 takkar. Jaani jagah ki wajah se bina seekhe bhi robot ghar ke 10–23 cm paas pahuncha; seekhne se **pahunchna behtar nahi hua**, position behtar hui.
- Drive 2 mein robot ek darwaze ke paas 20 s se zyada "Goal blocked" mein ruka raha, phir chal pada. Position tab bhi 8 cm sahi thi, isliye wajah gyro nahi lagti; pakka nahi kaha ja sakta.
- 5 aur 18 cm ka farq shayad is se ki wapas mudte waqt robot kis taraf ghooma. Naapa nahi.

## Mili dikkatein
1. Pehla niyam har value ko alag-alag pakka maangta tha; ek jaise chakkar mein kabhi kuch na seekhta. Ab dono ka saboot ek saath.
2. App dobara khulne par seekhi value 0 ki taraf khisak jaati. Ab purani value se aage seekhta hai.
3. Beech mein tasveer chhoot jaye to wo mod gyro ki galti lagta. Ab wo hissa ginte nahi.
4. "Forget" dabane ke baad bhi purana saboot ghus sakta tha (Helium ne pakda).
5. Mere replay tool ka "worst 2.29 m" naap ki galti thi: tez mudte waqt sach thoda baad ka hota hai. Wo number ab istemal nahi.

Helium (Antigravity) ne code alag se jaancha: 6 baatein, 4 theek ki (do ARCore band karne ki), 2 hamare app mein nahi hoti. Hisaab usne haath se jod kar sahi paaya.

## Kya nahi hua
- Asli phone ke gyro par nahi: uski asli galti kitni hai, abhi pata nahi. Robot ya phone ghumane wali drive chahiye.
