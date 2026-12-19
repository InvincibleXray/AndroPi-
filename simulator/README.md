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
- **Break (sensor)**: `us_front`, `tof_front`, `enc`, ya `imu_ext` ka fault toggle karke dekhein.

## Kya sabit NAHI hota
- Asli motors, wheel slip, battery drop, aur asli camera yahan simulate nahi hote.
- Simulator me sab pass hona hardware validation **nahi** hai.
- App ka map abhi simulated rover ko follow nahi karta, kyunki app abhi bhi phone ka asli camera use karti hai.
- Simulator mode mein Manual drive ke liye app phone ka camera aur jhukaav nahi dekhti (phone robot par nahi hota), isliye real rover par camera wali rok yahan test nahi hoti.
- **Autonomous** abhi Simulator mode mein nahi chalta.

## Common problems
- **Connected dikhta hai par rover nahi chalta**: app ki Drive screen par "Rover is held" mein wajah likhi hoti hai. E-STOP laga ho to **Clear E-STOP** dabayein.
- **Port 8080 busy**: pehle se koi aur program ya purana simulator 8080 port use kar raha hai. Purani terminal window band karke `npm start` dobara chalayein.
- **Phone connect nahi ho raha**: check karein ki PC aur phone same Wi-Fi/hotspot par hain, PC address sahi hai (no typo), aur Windows Firewall me **Private networks** allowed hai.

## Tests
Automated tests chalane ke liye:

```powershell
npm test
```
