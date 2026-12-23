# 🤖 AndroPi

**The robot brain on your Android phone.** AndroPi = Android + Raspberry Pi: the phone you already have does the job a Raspberry Pi would do. It sees through its camera, plans a path and sends motor commands to an ESP32, which drives 2 DC motors through a TB6612FNG driver.

<p align="center">
  <a href="https://github.com/InvincibleXray/AndroPi-/releases/latest/download/AndroPi-debug.apk">
    <img src="https://img.shields.io/badge/Download-APK-3DDC84?style=for-the-badge&logo=android&logoColor=white" alt="Download APK" height="48">
  </a>
  &nbsp;
  <a href="https://github.com/InvincibleXray/AndroPi-/releases">
    <img src="https://img.shields.io/github/v/release/InvincibleXray/AndroPi-?style=for-the-badge&label=latest" alt="Latest release" height="48">
  </a>
</p>

> The **Download APK** button always serves the APK of the latest release. Older versions are on the [Releases](https://github.com/InvincibleXray/AndroPi-/releases) page.

---

## ✨ Features

| Feature | Details |
|---|---|
| 📷 Vision navigation | Camera2/CameraX + optical flow + ground-plane geometry → local occupancy map (10 cm cells, 3 m around the start) |
| 🧭 Autonomous goals | A* planner + frontier creep + pure-pursuit controller → `DRIVE{v, w}` command |
| 🧠 Object detection | YOLO (TFLite) + ByteTracker; a person or object in the driving corridor → slow down / stop |
| 🛡️ Safety layers | Tilt check, link watchdog, stale-perception stop, E-stop latch, directional proximity block (forward blocked, reversing still allowed) |
| 🔌 Sensor plug-in | The ESP32 auto-detects an ultrasonic sensor, a ToF sensor, wheel encoders and an external IMU; each one can be turned ON/OFF from the app's **SENSORS** card |
| 🎮 Manual control | Slow / Normal / Fast (PWM 64 / 128 / 255) and an E-STOP button |
| 📡 Link | Wi-Fi TCP (phone hotspot, port 8080) or USB-OTG serial, NDJSON protocol 1.2 |
| 📝 Logs | Export / share the log file from the app (no ADB needed) |

## 🧪 How it was built and tested

Every test has its own page in [`test-results/`](test-results/README.md): what was tried, what went wrong, the fix and the measured numbers, failures included. The pages are in Hinglish (Hindi in Latin letters). So far everything was measured in the simulator and on a Redmi Note 7 Pro driving a simulated rover, not yet on the real one.

## 📲 Installing the APK

1. Tap **Download APK** above (or get `AndroPi-debug.apk` from the Releases page).
2. On the phone, allow "Install unknown apps" and install the APK.
3. Open the app → grant camera permission → in **Settings**, enter the camera height, camera tilt and track width.

> This is a **debug** build (package `io.github.invinciblexray.andropi.debug`). If installation fails because a build from another computer is already installed, uninstall the old app first (the signing key is different). Versions before 1.3.0 were called "Robo Eye" and are a separate app: uninstall it and re-enter your Settings in AndroPi.

## 🔧 Hardware

| Part | Details |
|---|---|
| Brain | Android phone (Android 7+; target devices: Mi 11X / Redmi Note 7 Pro) |
| Controller | ESP32 Dev Module (WROOM-32), Arduino core 3.x |
| Motor driver | TB6612FNG → 2 DC motors |
| Optional sensors | HC-SR04 (TRIG 27, ECHO 26 through a 5V→3.3V divider), VL53L0X ToF (I2C 0x29), MPU6050 (I2C 0x68, SDA 32 / SCL 33), quadrature encoders (34/35, 36/39 with external pull-ups) |

Motor pins: Left PWM 19 / IN1 18 / IN2 13 · Right PWM 23 / IN1 21 / IN2 22 · STBY 25. Full wiring: [`esp32_controller/README.md`](esp32_controller/README.md).

## ⚡ Flashing the ESP32 firmware

1. Install the ESP32 board core 3.x in the Arduino IDE.
2. **Copy** `esp32_controller/firmware/secrets.example.h` to `secrets.h` in the same folder and fill in your phone hotspot's SSID and password. `secrets.h` is gitignored, so your password never goes to GitHub.
3. (Optional, for ToF) Install Pololu **VL53L0X** from the Library Manager and set `HAVE_VL53L0X_LIB 1` in `config.h`.
4. Open `esp32_controller/firmware/firmware.ino` → board "ESP32 Dev Module" → Upload.
5. The Serial Monitor (115200) should show `[BOOT] ... Ready` and `[SENSOR] ...` lines.

> Use the new firmware (1.2) **together with** the new APK. Older app versions reject the sensor-less heartbeat telemetry that firmware 1.2 sends.

## 🛠️ Building from source

Requirements: JDK 17 and 21, Android SDK (compileSdk 36).

```bash
./gradlew testDebugUnitTest assembleDebug
# APK: app/build/outputs/apk/debug/app-debug.apk
```

New release: push a `vX.Y.Z` tag → GitHub Actions runs the tests, builds the APK and attaches it to a Release ([workflow](.github/workflows/android-release.yml)).

## 📁 Project structure

```
app/                     Android app (Kotlin, Jetpack Compose)
esp32_controller/        ESP32 firmware (Arduino) + wiring doc
rust/                    Vision, planner, map and localization in Rust
simulator/               Simulated rover and room for the PC (Node + Three.js)
test-results/            One page per test, with the measured numbers (Hinglish)
reports/                 Analysis, fix and review reports (Hinglish)
CODE_MAP.md              Every source file in one line
CONTEXT.md / HANDOFF.md  Project rules, decisions, current status (also used by AI agents)
AGENTS.md                Instructions for AI coding agents
```

## ⚠️ Status

- App unit tests: **718 passing**; autonomous driving works in the simulator, also with the app on a real phone ([results](test-results/README.md)). However, **autonomous driving on the ground has not been physically verified yet**. Motor commands have only been checked on the bench (wheels in the air).
- Firmware 1.2 (sensor auto-detection) has not been tested on hardware yet.
- On the first runs, keep the robot at the **lowest speed** with a hand on **E-STOP**.

Details: [`HANDOFF.md`](HANDOFF.md) and [`reports/`](reports/).

## 📄 License

[Apache-2.0](LICENSE). Use it, change it, build on it. If you pass it on, keep the [`NOTICE`](NOTICE) file with it: that is the credit for this work.
