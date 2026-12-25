# Remote app: plan (2026-12-25)

**Haalat:** sirf plan, code nahi likha. User ki soch: phone rover par laga rahega, screen band; dekhna aur chalana doosre phone se.

## Kaun kya karega

| Rover wala phone (AndroPi) | Doosra phone (Remote) |
|---|---|
| Camera, dimaag, naksha, motor ke hukm | Naksha, camera ki tasveer, haalat dikhana |
| Har hukm khud jaanchta hai (Arbiter + safety gate) | Sirf **maangta** hai: Start, Stop, E-STOP, goal, ghar lauto, haath se chalao |
| Screen band | Screen chalu |

Remote kabhi seedha ESP32 se baat nahi karega, warna safety gate chhoot jaayega.

## Safety
1. **E-STOP sabse upar:** remote har 100 ms par bhejta rahe jab tak rover "ruk gaya" na kahe. Clear bhi sirf operator ke dabane par.
2. **Haath se chalana = dabaye rakho:** hukm 600 ms mein khud khatam (CONTEXT niyam 11).
3. **Remote ka link toota:** manual mein turant ruke. Autonomous mein salah: 1 s baad ruke aur operator ke kehne par hi chale, kyunki screen band hai aur tab E-STOP kisi ke paas nahi hota. **User tay kare.**
4. **Koi aur na chala sake:** pehli baar rover ki screen par dikhe code se jodi bane; uske baad har hukm par us jodi ka nishaan aur badhta number. Purana ya nakli hukm radd.
5. Ek waqt mein ek hi remote chalaye. Baaki sirf dekhein, par E-STOP sab daba sakein.

## Connection
- Wahi Wi-Fi/hotspot jis par ESP32 hai; internet nahi chahiye. Rover dhoondhna: Android ka NSD.
- Do raaste: hukm + haalat (chhota, pehle), tasveer (alag, sirf jab koi dekh raha ho, purani tasveer chhod do).

## Kadam
1. Sajha protocol (`:link`) + unit test: jodi, purana hukm, link tootna.
2. Rover ki taraf server, Arbiter ke manual channel se juda. Simulator mein link kaat kar jaanch.
3. Remote app (`:remote`): pehle sirf haalat + Start/Stop + E-STOP.
4. Naksha, goal, ghar lauto, haath se chalana.
5. Camera ki tasveer.
6. Do phone par simulator ke saath: E-STOP dabne se rukne tak ka waqt, link tootna, 10 minute screen band.

**Chahiye:** kadam 6 ke liye doosra phone (Mi 11X). Kadam 1–5 bina uske ho sakte hain.
