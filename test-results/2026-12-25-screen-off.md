# Rover wala phone screen band karke (2026-12-25)

**Nateeja:** Redmi Note 7 Pro par screen band karke robot simulator mein poori drive karta hai. Bekaar kaam mila aur hataya: screen band hone par bhi app button aur naksha andar hi andar banati rehti thi.

**Kaise:** debug APK, simulator USB se juda, BO motor, `pillars`. Goal dete hi screen band. CPU thread-wise `/proc` se, 12 s ki naap, 100 % = ek core.

## Drives (screen band)

| Drive | Nateeja |
|---|---|
| 1.5 m goal, purani app | pahuncha, 0 takkar |
| 1.5 m goal, nayi app, charger "nikla hua" maan kar + gehri neend (doze) zabardasti | pahuncha, 0 takkar |
| Return home, nayi app | pahuncha (~20 s), 0 takkar |

Camera dono haalat mein lagbhag 12 tasveer/s istemal, 30/s aati hain.

## CPU, robot khada

| | Screen chalu | Screen band |
|---|---|---|
| Pehle: kul | 135–136 % | **157–158 %** |
| Ab: kul | 142 % | **141 %** |
| Pehle: main thread | 21 % | 25 % |
| Ab: main thread | 22 % | **12 %** |

- Screen band par Android app ko dheeme core par bhejta hai (tez core par 14–20 % kaam, chalu par 66–70 %). Wahi kaam zyada waqt leta hai, isliye % badhta hai. **CPU % se battery ki bachat nahi pata chalti.**
- Bache kaam ka ek hissa (lagbhag 20 % samples) simulator ki JPEG kholna hai; asli camera par ye nahi hoga.
- **Purani baat galat thi:** "screen 28 % leti hai aur band hone par khatam ho jaati hai". Aaj drawing ka thread sirf ~3.5 % hai, aur band hone par bhi kaam chalta tha.

## Kya badla
- UI sirf dikhte waqt data leti hai (`collectAsStateWithLifecycle`, `collectForDisplay`); log ki chhanni bhi tabhi.

## ARCore simulator mein?
Seedha nahi: ARCore tasveer aur sensor khud phone ke camera se leta hai. Raaste: (1) asli phone se ARCore recording, baad mein baar-baar playback; Google ke hisaab se nateeja har baar thoda alag ho sakta hai. (2) Android Emulator ka apna nakli kamra, hamara nahi. Dono aazmaye nahi.

## Kya nahi hua
- Lambi screen-band drive, battery, garmi, charger sach mein nikaal kar, asli camera ke saath.
- MIUI ka app ko khud band karna: in chhoti drives mein nahi hua, lambi mein nahi jaancha.
- **Screen band ho to rover wale phone par E-STOP turant nahi dabta.** Remote app banne tak zameen par screen chalu rakho.
