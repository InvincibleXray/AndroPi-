# Remote se simulator ka rover chalana (2026-12-25)

**Nateeja:** remote app ne asli AndroPi app (Redmi) ke zariye simulator ka rover chalaya. Aage, baayein, E-STOP, link tootna aur Autonomous par jaana: sab chala. 3 kamiyan mili, teeno theek.

## Kaise jaancha
Remote aur AndroPi dono **ek hi Redmi** par (127.0.0.1), AndroPi Simulator mode mein, simulator PC par USB se. Rover ki jagah simulator ke sach se li, app ke andaze se nahi.

| Test | Nateeja |
|---|---|
| Naye connection ke baad **pehla** Forward | pehle 0/2 hila → baad mein 2/2 |
| Slow, 1.5 s dabaya | 0.35–0.39 m |
| Normal, 1.5 s | 0.77 m |
| Fast, 1.5 s | 1.47 m |
| E-STOP, Normal par, khula raasta (3 baar) | hukm nikalne ke 0.29–0.33 s mein ruka, 7–8 cm chalkar |
| Fast par remote app band kar di (link tooti, 1 baar) | zyada se zyada 1.14 s mein ruka, tab tak 0.33–0.99 m chala; dobara judne par ruka hi raha |
| Dabbe ki taraf dabaye rakha | safety gate ne 0.40 m pehle khud roka |
| Autonomous | modh badla, "No goal", rover khada raha |
| JVM test | app 936/936 (3 baar), remote 41/41 |

E-STOP ka samay AndroPi ke `EMERGENCY_STOP` bhejne se gina hai; ungli se wahan tak ka samay alag se nahi naapa. Link tootne ka theek pal nahi pata (app band hone mein 0.65 s tak), isliye seema likhi hai.

## Mili dikkatein
1. **Pehla Forward bekaar jaata tha.** Rover chalne se pehle ek "0" maangta hai. Remote wo "0" tab bhej deta tha jab rover ruka hua tha, rover use ginta nahi tha. Ab Start ke baad naya "0" jaata hai. Naya test purane code par fail, naye par pass.
2. **Remote hamesha poori raftaar maangta tha.** Ab pad ke beech Slow / Normal / Fast (AndroPi jaise). App khulne par Slow.
3. **Simulator mode mein phone ke apne camera ki tasveer bhi remote ko jaati thi.** Ab sirf simulator ki; asli mode mein sirf phone ki.
4. App ke 3 test kabhi-kabhi fail hote the (PC vyast ho to): nateeje ka 50–250 ms hi intezaar karte the. Ab nateeja aane tak, zyada se zyada 5 s. Jaanch wahi hai.

## Kya nahi hua
- Do alag phone, asli Wi-Fi, door se link. Asli rover.
- "Go on alone" phone par. Remote se goal dena (remote mein goal chunna hai hi nahi).
- Reverse aur Right alag se nahi dabaye. Battery, garmi nahi naapi.
