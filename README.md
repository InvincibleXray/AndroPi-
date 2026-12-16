# 🤖 Robo Brain (AndroPi)

**Android phone = robot ka dimaag.** Raspberry Pi ki jagah ek Android phone camera se dekhta hai, rasta plan karta hai aur ESP32 ko motor commands bhejta hai. ESP32 ek TB6612FNG driver se 2 DC motors chalata hai.

<p align="center">
  <a href="https://github.com/InvincibleXray/AndroPi-/releases/latest/download/RoboBrain-debug.apk">
    <img src="https://img.shields.io/badge/Download-APK-3DDC84?style=for-the-badge&logo=android&logoColor=white" alt="Download APK" height="48">
  </a>
  &nbsp;
  <a href="https://github.com/InvincibleXray/AndroPi-/releases">
    <img src="https://img.shields.io/github/v/release/InvincibleXray/AndroPi-?style=for-the-badge&label=latest" alt="Latest release" height="48">
  </a>
</p>

> **Download APK** button hamesha latest release ka APK deta hai. Purane versions [Releases](https://github.com/InvincibleXray/AndroPi-/releases) page par hain.

---

## ✨ Kya karta hai

| Feature | Detail |
|---|---|
| 📷 Vision navigation | Camera2/CameraX + optical flow + ground-plane geometry → local occupancy map (24×24 cells, 0.25 m) |
| 🧭 Autonomous goal | A* planner + frontier creep + pure-pursuit controller → `DRIVE{v, w}` command |
| 🧠 Object detection | YOLO (TFLite) + ByteTracker; corridor mein insaan/object → slow / stop |
| 🛡️ Safety layers | Tilt check, link watchdog, stale-perception stop, E-stop latch, directional proximity block (aage band, peeche jaana allowed) |
| 🔌 Sensor plug-in | ESP32 khud detect karta hai: ultrasonic, ToF, wheel encoders, external IMU. App mein **SENSORS** card se har sensor ON/OFF |
| 🎮 Manual control | Slow / Normal / Fast (PWM 64 / 128 / 255), E-STOP button |
| 📡 Link | Wi-Fi TCP (phone hotspot, port 8080) ya USB-OTG serial, NDJSON protocol 1.2 |
| 📝 Logs | App se log file export / share (ADB ki zaroorat nahi) |

## 📲 APK install karna

1. Upar **Download APK** dabao (ya Releases page se `RoboBrain-debug.apk`).
2. Phone par "Install unknown apps" allow karo aur APK install karo.
3. App kholo → camera permission do → **Settings** mein camera height, tilt aur track width daalo.

> Ye **debug** build hai (package `com.minesafety.roboeye.debug`). Agar pehle kisi aur computer se bana APK installed hai aur install fail ho, to purana app uninstall karke dobara install karo (signing key alag hoti hai).

## 🔧 Hardware

| Part | Detail |
|---|---|
| Brain | Android phone (Android 7+; tested target: Mi 11X / Redmi Note 7 Pro) |
| Controller | ESP32 Dev Module (WROOM-32), Arduino core 3.x |
| Motor driver | TB6612FNG → 2 DC motors |
| Optional sensors | HC-SR04 (TRIG 27, ECHO 26 via 5V→3.3V divider), VL53L0X ToF (I2C 0x29), MPU6050 (I2C 0x68, SDA 32 / SCL 33), quadrature encoders (34/35, 36/39 + external pull-ups) |

Motor pins: Left PWM 19 / IN1 18 / IN2 13 · Right PWM 23 / IN1 21 / IN2 22 · STBY 25. Poori wiring: [`esp32_controller/README.md`](esp32_controller/README.md).

## ⚡ ESP32 firmware flash karna

1. Arduino IDE mein ESP32 board core 3.x install karo.
2. `esp32_controller/firmware/secrets.example.h` ko **copy karke** `secrets.h` banao (same folder) aur apne phone hotspot ka SSID / password daalo. `secrets.h` gitignored hai, isliye password GitHub par nahi jaata.
3. (Optional, ToF ke liye) Library Manager se Pololu **VL53L0X** install karo aur `config.h` mein `HAVE_VL53L0X_LIB 1` karo.
4. `esp32_controller/firmware/firmware.ino` kholo → board "ESP32 Dev Module" → Upload.
5. Serial Monitor (115200) par `[BOOT] ... Ready` aur `[SENSOR] ...` lines dikhni chahiye.

> Naya firmware (1.2) aur naya APK **saath** use karo. Purana app sensor-rahit heartbeat telemetry ko reject karta hai.

## 🛠️ Source se build

Requirements: JDK 17 (aur 21), Android SDK (compileSdk 36).

```bash
./gradlew testDebugUnitTest assembleDebug
# APK: app/build/outputs/apk/debug/app-debug.apk
```

Naya release: `vX.Y.Z` tag push karo → GitHub Actions tests chalakar APK banata hai aur Release mein attach karta hai ([workflow](.github/workflows/android-release.yml)).

## 📁 Folder structure

```
app/                     Android app (Kotlin, Jetpack Compose)
esp32_controller/        ESP32 firmware (Arduino) + wiring doc
reports/                 Analysis, fix aur review reports (Hinglish)
CONTEXT.md / HANDOFF.md  Project rules, decisions, current status (agents ke liye bhi)
AGENTS.md                AI coding agents ke instructions
```

## ⚠️ Status (imaandari se)

- App unit tests: **481 pass**. Lekin **zameen par autonomous drive abhi physically verify nahi hua**. Sirf bench par (pahiye hawa mein) motor commands check hue hain.
- Firmware 1.2 (sensor auto-detect) abhi hardware par test nahi hua.
- Pehli baar chalate waqt robot ko **sabse dheemi speed** par rakho aur haath **E-STOP** par rakho.

Details: [`HANDOFF.md`](HANDOFF.md) aur [`reports/`](reports/).

## 📄 License

[Apache-2.0](LICENSE)
