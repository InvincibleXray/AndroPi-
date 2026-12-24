# Tang jagah mein atakna: jad dhoondh kar theek kiya (2026-12-24)

**Nateeja:** 10 jad mili aur theek hui, har ek ka apna commit. `pillars` mein ab 3/3. BO motor ke saath `chairs` aur `clutter` mein kabhi-kabhi ab bhi atakta hai. Phone par ye version abhi **nahi** jaancha.

Sab simulator mein, sirf camera se. Asli robot par kuch nahi chala (robot nahi hai).

## Kya dikkat thi, kya kiya

| # | Robot kyun atakta tha | Ab |
|---|---|---|
| 1 | Cheez ke peeche "kuch chhupa hoga" wala **andaza** wahan bhi rakhta tha jahan farsh abhi-abhi khaali dekha tha | Pichhle 15 s mein dekha hua khaali farsh andaze ko hata deta hai |
| 2 | Lambe raaste ka beech wala padaav band ho to "goal band" maan leta tha | Usi raaste par doosra padaav chunta hai |
| 3 | Bagal mein khadi cheez seedha chalne se bhi rokti thi | Bilkul seedha chalte waqt bagal ki cheez 1.5 cm hawa ho to nahi rokti; samne aane wali cheez pehle se jaldi rokti hai |
| 4 | Tez mod (2 rad/s se zyada) ka hukm bhejne wala hissa mana kar deta tha, robot baaki drive khada | Mod seema ke andar rakha jaata hai, pahiye ki taakat bani rehti hai |
| 5 | Goal kisi cheez ke bagal mein ho to paas ghoomta rehta tha | 15 cm tak paas aur aage band, ya 10 cm paas 12 s tak: pahuncha maana jaata hai |
| 6 | 4–6 kharab door ke point poori raftaar aadhi naap dete the, tab khaali farsh "cheez" lagta tha | Poore farsh ki sahmati un par bhaari |
| 7 | 1 pixel se kam hile point bhi "cheez" yaad ho jaate the | Yaad nahi hote (par farsh bhi nahi gine jaate) |
| 8 | Motor ke jhatke se dono "andhe start" kharch, phir hamesha khada | Farsh khaali dekha ho to 3 start aur, 3-3 s ruk kar |
| 9 | `pillars`: khambhe ke peeche ka andaza 1.8 cm bagal mein tha, niyam 3 cm; na mud sakta tha na aage ja sakta tha | Sirf **andaze** ke liye, sirf bilkul seedha chalte waqt 1.5 cm. Naapi hui cheez ke 3 cm wahi |
| 10 | (Review mein mila, purana bug) STOP theek us pal daba jab pichhla STOP khul raha ho to app use bhool sakta tha | Har STOP gina jaata hai, naya STOP bana rehta hai |

## Number: pehle → baad

| Kya | Pehle | Baad |
|---|---|---|
| BO motor, 11 kamre | 29/33 | review se pehle 32/33; aakhri version 9/11 (ek round) + tulna mein 2/2; neeche dekho |
| Normal motor, 11 kamre | 22/22, 1 takkar | 10/10, 0 takkar; `pocket` nahi chala (round beech mein roka) |
| `pillars`, BO motor, 3 baar | nahi naapa alag se | 3/3 (33, 61, 39 s), 0 takkar, ek mein sirf 1 cm bacha |
| Bada ghar (10 × 8 m) | 20/20 stop | is version par nahi naapa |
| Raftaar "nahi pata" (9,599 tasveer) | 213 | 5 |
| Raftaar asli ke 0.7 se kam | 53 | 23 |
| Robot ke 25 cm mein galat yaad cheezein (33 drive dobara chala kar) | 1216 | 127 |
| Wahi, sahi yaad cheezein | 2980 | 3013 |

- "Pehle" wali drives aur beech wale version baari-baari chale, dono ki apni Rust library.
- Raftaar ke "baad" wale number: niyam ko recordings par chala kar (Python mein wahi hisaab), uske baad kinare wala hisaab thoda badla (dono taraf barabar chhantna), wo recordings par dobara **nahi naapa**.
- "Galat yaad cheezein" ke number review ke sudhaar se pehle ke hain.

## `chairs` aur `clutter` ab bhi kabhi atakte hain (BO motor)
Aakhri version ke round mein ye dono nahi pahunche (80 s ki hadd, 0 takkar). Shak tha ki review ke badlav ne bigada, isliye dono version baari-baari chalaye:

| | `chairs` | `clutter` |
|---|---|---|
| Review se pehle | 44 s, phir **nahi pahuncha** | 52 s, 44 s |
| Aakhri version | 34 s | 32 s |

Yaani review se pehle wala bhi atakta hai: ye kabhi-kabhi hota hai, dono version mein. Drives kam hain, isliye "aakhri version behtar hai" bhi saabit **nahi**. User ne testing kam karne ko kaha, isliye aur round nahi chalaye.

## Kaise jaancha

- App ke unit test: **860/860**, Rust ke 15/15. Kotlin aur Rust ka hisaab barabar.
- `RoverTransportUnificationTest` ke do alag test ek-ek baar fail hue jab PC par bahut load tha (test sirf 50–250 ms rukta hai). Akele 3/3 baar paas, baad ke poore run mein bhi paas. Test nahi badla.
- Review do ne kiya: ek alag Claude agent (suraksha) aur Helium (Antigravity). Asli kamiyan nikli aur theek hui: kam hile point farsh gine ja rahe the; doosre kone ka khaali farsh naye andaze ko mita raha tha; 15 s baad mita hua andaza laut aata tha; low dabbe ki chhat farsh maani ja sakti thi; ruk kar chalne par start gina nahi jaata tha.
- Phone: nahi jaancha. PC user ko chahiye tha, isliye APK banana aur simulator roka gaya.

## Simulator aur GPU

- Simulator ka 3D pehle AMD Vega 8 par banta tha, GTX 1650 khaali tha. Ab GTX 1650 par (22 %, 456 MB).
- Do simulator saath chalaye: CPU 100 %, tasveerein 1.2 s tak atki. Isliye naapne wali drives ek-ek karke.

## Kya nahi hua / nahi naapa

- Asli BO motor, asli robot: nahi.
- Kam uncha chapta dabba (lagbhag 9 cm) jiske aage farsh na dikhe: uski chhat ab bhi kabhi farsh maani ja sakti hai. Review mein hisaab se mila, drive mein nahi dekha.
- 27 tasveer/second par door ki cheezein (0.6 m se aage, seedha samne) der se yaad hoti hain, kyunki ek tasveer mein 1 pixel se kam hilti hain. Hisaab se mila, asar nahi naapa.
- Jahan pichhle 15 s mein farsh khaali dekha tha wahan abhi-abhi aayi cheez (jaise pair): cheez khud dikhti hai, par uske peeche ka andaza 5 cm tak hi hota hai.
- BO motor ke saath `chairs`/`clutter` mein kabhi-kabhi atakne ki jad: nahi dhoondhi.
- Bada ghar aakhri version par: nahi chalaya.

