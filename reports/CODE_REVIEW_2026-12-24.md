# Code jaanch, 2026-12-24 (branch `rust-rest`)

**Us din sirf padh kar jaancha aur theek kiya tha.** Compile, test aur simulator 2026-12-25 ko hua: [`rust-brain-and-curves`](../test-results/2026-12-25-rust-brain-and-curves.md). Neeche "Khula hai" usi din naya kiya gaya.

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

## Khula hai (2026-12-25 ke baad)

1. **User ka faisla, abhi bhi khula:** `BodyRoom.isFree` peeche hatte waqt us farsh ko bhi khula maanta hai jahan robot khud pichhle 30 s mein khada tha. CONTEXT niyam 12 kehta hai "sirf dekhi hui FREE cells". Niyam badle ya code? Salah: niyam mein ye likh do, kyunki robot wahan sach mein khada tha.
2. ~~Kamzor motor ka modh~~ ✅ Naapa: 0.86 rad/s maangne par sirf 0.08 mudta tha. Ab `CurveKeeper` gyro dekh kar sahi karta hai: 0.35 maanga, 0.34 muda.
3. Rust gate ka jawab der se aaye to: ab 5 der wale jawab ke baad hi Rust chhodta hai (har der wale pal robot khada rehta hai). **Phone par naapna baaki.**
4. ~~Peeche hatna aur motor seekhna~~ ✅ Aage khisakne ko 2.2 s milte hain, isme motor ki taakat seekhi ja sakti hai. Peeche wahi 0.7 s, kyunki peeche camera nahi dekhta.
