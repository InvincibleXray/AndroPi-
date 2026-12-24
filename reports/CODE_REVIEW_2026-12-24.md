# Code jaanch, 2026-12-24 (branch `rust-rest`)

**Sirf padh kar jaancha aur theek kiya. Is branch par kuch bhi compile, test ya simulate nahi hua** (user ka PC kaam mein tha). Neeche "theek" ka matlab hai ki code badal diya, chala kar dekha nahi.

Tareeka: `code-review-graph` naya banaya, phir 4 alag jaanchne wale (Superpowers `requesting-code-review`): safety, faisla-engine, yaad + farsh/cheez, aaj ki driving. Atakne ki do kamiyan purane simulator log se bhi milayi (41,678 second-line).

## Safety: theek kiya

| Kami | Ab |
|---|---|
| Operator ka stop dabne ke turant baad do jagah Rust ke jawab ka intezaar ho sakta tha | Stop dabte hi sirf Kotlin |
| Recovery ke beech dabaya gaya STOP purane stop ke saath hi saaf ho sakta tha | Teeno cheezein ek hi taale (lock) mein padhi jaati hain |
| Door se aaya E-STOP kho sakta tha jab 16 command line mein hon | Kabhi nahi chhodta |
| App ka Stop goal nahi hatata tha; dobara Start par robot chal padta | Goal bhi hat jaata hai |
| Akela Rust "ab chal sakte ho" keh sakta tha | Kotlin khud bhi wahi paaye tabhi |
| Rust se yaad wapas lena fail ho to cheezein bhool jaata | Padhne tak Rust mein hi rehti hai; phir bhi na mile to aage ka raasta band maana jaata hai |
| Emergency stop wali command kabhi mamooli STOP ban sakti thi | Hamesha E-STOP hi rehti hai |

## Atakna: theek kiya

| Kami | Log mein | Ab |
|---|---|---|
| Naksha kahe "har raasta band", to robot bas khada rehta | 27 s tak | 3 s baad khud ghoom kar dekhta hai |
| Naksha mein raasta ho par asal mein band ho | 22 s tak | Us jagah jaata hai jo dekhne par khuli mili, sirf FREE farsh par |
| Ek tang jagah mein "aage khisakne" ki hadd agli jagah bhi kharch maani jaati | nahi dekha | 10 cm aam tarah chalne ke baad nayi hadd |
| Ek galat tasveer se "pahunch gaya" | nahi dekha | 1 s tak wahi dikhe tab |

## BO motor `chairs`/`clutter` mein kyun der karta hai

Log ke hisaab se wo hamesha ke liye nahi atakta, **dheema** hai. `chairs` mein 13 se 52 s tak ek hi 20 cm mein idhar-udhar dekhta raha, phir nikal gaya; 80 s poore ho gaye.
**Andaaza (naapa nahi):** `LookAround` 15 cm khisakne ko nayi jagah maanta hai aur poora dekhna shuru se karta hai. Isse badalna simulator ke bina theek nahi, isliye chhoda.

## Khula hai

1. **User ka faisla:** `BodyRoom.isFree` peeche hatte waqt us farsh ko bhi khula maanta hai jahan robot khud pichhle 30 s mein khada tha. CONTEXT niyam 12 kehta hai "sirf dekhi hui FREE cells". Ye badlav `main` par hai. Niyam badle ya code?
2. **Safety, naapna hai:** kamzor motor ke liye PWM uthane ke baad robot maange se kam mudta hai (simulator ke BO model mein hisaab se lagbhag aadha), par gate maange hue modh ko jaanchta hai (`RoverCommandSender.liftedForMotors`). Sakht jaanch jodne se BO motor aur atak sakta hai, isliye pehle naap.
3. Rust gate ka jawab 50 ms se der ho to Rust baaki drive ke liye band ho jaata hai. Phone ki ek chhoti rukawat bhi ye kar sakti hai: phone par naapna hai.
4. Peeche hatna 700 ms mein haar maan leta hai, motor seekhna 1000 ms leta hai: jis motor ka PWM abhi seekha nahi, wo peeche nahi hat payega.
