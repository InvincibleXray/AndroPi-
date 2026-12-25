# Remote app (2026-12-25)

**Nateeja:** doosre phone wali remote app (`:remote`) project mein aa gayi. Redmi par nakli rover ke saath chali, aur usi phone par asli AndroPi app se bhi judi. **Rover ko asli mein chalaya nahi:** na robot tha, na simulator juda tha.

## Kya bana
- `link/`: dono apps ki common baat-cheet (16 akshar ka code, encrypted). `app/.../remote/`: rover ki taraf, default **band**. `remote/`: naya app.
- Live tasveer, dabakar chalana, Manual/Autonomous, E-STOP, Start. Link toote to rover par setting: ruko (default) ya 3 s baad khud chalo.
- Remote ka har hukm AndroPi ke arbiter aur safety gate se hi guzarta hai.

## Kaise jaancha
| Test | Nateeja |
|---|---|
| AndroPi app ke JVM test | 936/936 (117 class) |
| `link` | 56/56 |
| `remote` | 40/40 |

**Redmi + PC par nakli rover (recorded tasveerein):**
- Forward 1.2 s dabaya: har ~100 ms (94–104) ek hukm, chhodte hi 0.
- E-STOP rover tak pahuncha, "stopped" dikha. Start ne wahi stop khola.
- Tasveer band: grey, "3.2 s old". Link tooti: "No link", E-STOP par "NOT SENT: no link".
- Khadi, aadi aur 1.5 guna bade akshar: tasveer, pad, E-STOP saath dikhte hain; bade aksharon mein Reverse ka nichla kinara scroll par.

**Redmi par asli AndroPi app + remote, dono isi phone par (127.0.0.1):**
- Code se judi, asli camera ki live tasveer, battery 100 %, judte hi rover ruka hua.
- E-STOP: naya stop #2 bana.
- Start AndroPi ne nahi maana, sahi: "Rover link is disconnected".

## Mili dikkatein
1. Pad pehle neeche chhupa tha, aadi screen mein tasveer kati thi. Layout naya.
2. Start wahin aata tha jahan Reverse tha: Reverse par baar-baar tap se rover ka khud lagaya E-STOP khul sakta tha. Ab Start 1 s baad, pad 0.6 s baad jaagta hai. E-STOP ke turant baad do tap: stop nahi khula; Start par do tap: rover nahi hila.
3. Start ke baad bhi E-STOP button par "Rover stopped" likha rehta tha. Theek, test joda.
4. Start na maanne par "no reply" likhta tha, jabki rover wajah bhejta tha. Ab wajah dikhti hai.

## Kya nahi hua
- Do alag phone, asli Wi-Fi, door se link, simulator ya asli rover ko remote se chalana.
- "Go on alone" phone par (sirf unit test). Link tootne par E-STOP phone par alag se nahi parkha: rover pehle se ruka tha.
- Animation: purane layout mein 24 % frame der se (90 % frame 21 ms ke andar); naye mein nahi naapa. Battery, garmi nahi naapi.
