# AndroPi 3D Simulator

## Ye kya hai
Ye ek PC par chalne wala 3D simulator hai. Isse aap bina asli rover ke AndroPi phone app ko test kar sakte hain. Real rover ko (USB ya Wi-Fi se) koi command nahi jata jab app me Simulator mode ON ho.

## Start karna
PowerShell me `simulator` folder ke andar jaayein:

```powershell
cd simulator
```

Sirf pehli baar (internet chahiye):

```powershell
npm install
```

Har baar simulator chalane ke liye:

```powershell
npm start
```

Uske baad browser me ye kholiye: `http://localhost:8090`

Robot ka camera **ek hi** khuli page se aata hai. Drive sirf dekhni ho (jab camera bina khidki wale Chrome se chal raha ho) to `http://localhost:8090/?watch` kholiye: wo page robot ko tasveer nahi bhejta. Buttons wahan bhi asli hain.

## Phone jodna
1. PC aur phone ko **same Wi-Fi** (ya phone hotspot) par rakhein.
2. Phone app me **Settings > Simulator** kholiye.
3. Terminal me jo **PC address** (jaise `192.168.1.5`) dikh raha hai, wahi **PC address** field me daalein.
4. **Simulator mode** ON karein. App apne aap jud jayega.
5. Agar Windows Firewall popup aaye, to sirf **Private networks** par allow karein.

## Kya test karein
- **Manual drive**: phone se aage, peeche, left, right chalayein.
- **Speeds**: slow aur fast speed par response dekhein.
- **E-STOP aur clear**: emergency stop dabayein, rover rukna chahiye; phir clear karke wapas chalayein.
- **Obstacle par rukna**: deewar ki taraf chalein ya page se **Drop box ahead** dabayein. App 1.5 m par raftaar kam karti hai aur **0.5 m par aage jaana rok deti hai**; peeche aur mudna chalta rehta hai. Uske baad firmware ka apna aakhri bachaav 0.15 m par hai, jo app ke rokne ki wajah se aam taur par dikhega nahi.
- **Sensors ON/OFF**: sensor band karke behavior check karein.
- **Cut Wi-Fi**: simulator page se link block karke dekhein ki safety kaise kaam karti hai.
- **Autonomous**: app mein **Start** dabayein, phir Drive > **Autonomous** aur goal chunein. PC page par solid robot = sach, orange = app ka andaza; **App's view** mein galti cm mein dikhti hai. Goal kisi cheez se kam se kam ~25 cm door chunein. Aakhri naap: `reports/SMOOTH_DRIVE_2026-12-20.md`.
- **Hard conditions**: saaf kamra asli kamre se aasaan hai. Page par ye ON karke dekhein (ek ya kai saath; Reset ke baad bhi ON rehte hain):
  - **Motion blur**: chalte aur mudte waqt tasveer dhundhli.
  - **Shaking camera**: chalte waqt phone ~1° tak hilta aur 1.5 mm uchhalta hai. Jhukaav phone ko bataya jaata hai, uchhalna nahi. **Shaking strength** se halka (0.5x), medium ya tez (2x) chunein.
  - **Plain floor**: ek rang ka farsh, bina tile ke.
  - **Dark room**: kam roshni, daanedaar tasveer; dhundhlapan bhi dugna.
  - **Walking person**: raaste ke aar-paar chalta hai aur rover ke saamne ruk jaata hai. Takkar sirf rover ki galti se ho sakti hai.
  - **BO motors**: saste gear motor. Ek pahiya 10% tez, kam power par motor shuru hi nahi hoti, speed kam (~0.6 m/s). App mein **Settings > Autonomous min PWM** ko ~75 rakhein, warna Autonomous mein rover hilega hi nahi.
- **Camera height / Tilt down / Lens ahead**: phone kitna ooncha (8–50 cm), kitna neeche jhuka (−10° se 30°), aur lens pahiyon ke beech se kitna aage (−10 se 20 cm) hai. App ko ye khud pata chal jaata hai; asli robot par app ki Settings mein bharna hota hai.
- **Break (sensor)**: `us_front`, `tof_front`, `enc`, ya `imu_ext` ka fault toggle karke dekhein.

## Kya sabit NAHI hota
- Asli motors (BO motor ka model bhi vendor ke numbers + andaaza hai), wheel slip, battery drop, aur asli camera yahan simulate nahi hote.
- Simulator me sab pass hona hardware validation **nahi** hai.
- Simulator mode mein Manual drive ke liye app phone ka camera aur jhukaav nahi dekhti (phone robot par nahi hota), isliye real rover par camera wali rok Manual mein test nahi hoti. Autonomous mein saari camera checks chalti hain, simulator ke camera par.
- Hard conditions andaaze se banaye hain, asli phone se naapkar nahi. Gyro hamesha bilkul saaf hai aur tasveer ke samay se bilkul milta hai; asli phone mein drift aur kuch ms ka farak hota hai. YOLO yahan test nahi hota.

## Common problems
- **Connected dikhta hai par rover nahi chalta**: app ki Drive screen par "Rover is held" mein wajah likhi hoti hai. E-STOP laga ho to **Clear E-STOP** dabayein.
- **"No picture from the simulator" ya "Simulator video is too slow"**: robot ka camera browser page banata hai. Page ko khula aur saamne rakhein: minimize na karein, doosre tab ke peeche na chhupayein. Screen par jagah na ho to page ko bina khidki ke bhi chala sakte hain: `& "C:\Program Files\Google\Chrome\Application\chrome.exe" --headless=new --user-data-dir="$env:TEMP\andropi-eye" http://localhost:8090` (is PC par 16 fps mila; band karne ke liye Task Manager).
- **Port 8080 busy**: pehle se koi aur program ya purana simulator 8080 port use kar raha hai. Purani terminal window band karke `npm start` dobara chalayein.
- **Phone connect nahi ho raha**: check karein ki PC aur phone same Wi-Fi/hotspot par hain, PC address sahi hai (no typo), aur Windows Firewall me **Private networks** allowed hai.

## Tests
Automated tests chalane ke liye:

```powershell
npm test
```
