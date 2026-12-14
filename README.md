# 🛡️ Smart Safety Bracelet

**An IoT-enabled wearable prototype for movement-based emergency detection, built on the ESP32.**

---

## 👥 Team

**M.Tech in Artificial Intelligence, MANIT Bhopal (2026–2027)**

| Name | Enrollment No. |
|---|---|
| Rajnandini Tasre | 26215011105 |
| Aileen Toppo | 26215011116 |
| Mandapati Yagnasri | 26215011134 |

---

![Platform](https://img.shields.io/badge/platform-ESP32-blue)
![Framework](https://img.shields.io/badge/framework-Arduino-00979D)
![Language](https://img.shields.io/badge/language-C%2B%2B-orange)
![Status](https://img.shields.io/badge/status-prototype-yellow)

The Smart Safety Bracelet is a wrist-worn safety prototype that monitors a person's movement, heart rate and location, and raises a local alarm when it detects a possible fall, a sudden violent jerk, a sustained abnormal heart-rate spike, or when the wearer manually presses the SOS button.

> ⚠️ **Disclaimer:** This is an academic prototype. It is **not** a medical device, does not replace emergency services, and cannot guarantee detection of every fall. Heart-rate readings are estimates and are not medical-grade.

---

## 📑 Table of Contents

- [Features](#-features)
- [Project Status](#-project-status)
- [Hardware](#-hardware)
- [Wiring / Pin Map](#-wiring--pin-map)
- [System Architecture](#-system-architecture)
- [How It Works](#-how-it-works)
- [Software & Libraries](#-software--libraries)
- [Getting Started](#-getting-started)
- [Usage](#-usage)
- [Tunable Parameters](#-tunable-parameters)
- [Known Limitations](#-known-limitations)
- [Roadmap](#-roadmap)
- [Team](#-team)
- [References](#-references)

---

## ✨ Features

- **Motion classification** using an MPU6050 IMU: `IDLE`, `WALKING`, `RUNNING`, `JERK`, `FALL`
- **Three-phase fall detection:** free-fall → high-G impact → post-impact stillness check
- **Abnormal jerk / struggle detection**
- **Heart-rate monitoring** via MAX30102 (auto-detects MAX30100 too) with finger detection, band-pass style filtering, adaptive peak detection and median-filtered inter-beat intervals
- **High heart-rate alert** (sustained BPM spike while the wearer is *not* running)
- **Manual SOS button** (long-press to trigger, longer press to cancel)
- **Audible alarm** with a pulsing buzzer pattern
- **GPS location** (NEO-6M) with a ready-to-use Google Maps link printed in the SOS report
- **OLED status display** showing activity, heart rate, GPS state and SOS details
- **Fault-tolerant sensors:** every sensor is re-initialised automatically every 2 seconds if it drops offline
- **Three independent buses:** two hardware I²C buses plus a custom bit-banged I²C bus for the IMU to avoid bus contention

---

## 📊 Project Status

| Module | Status |
|---|---|
| ESP32 firmware & diagnostics | ✅ Done |
| SSD1306 OLED display | ✅ Working |
| SOS push button + buzzer | ✅ Working |
| MPU6050 motion sensing & classification | ✅ Working (rule-based) |
| MAX30102 heart-rate measurement | ✅ Working |
| NEO-6M GPS fix | ✅ Valid fix confirmed outdoors |
| Vibration motor pre-alert | 🔲 Planned (not yet in firmware) |
| User-cancellable warning stage for auto-detected events | 🔲 Planned |
| IoT alert delivery (Wi-Fi / cloud / phone) | 🔲 Not yet implemented |
| Companion mobile app | 🔲 Not yet implemented |
| Machine-learning classifier | 🔲 Future work |
| Battery management & wearable enclosure | 🔲 Future work |

> Detection is currently **threshold / rule-based**, not a trained ML model.

---

## 🔧 Hardware

| Component | Qty | Purpose |
|---|---|---|
| ESP32 development board | 1 | Main controller |
| MPU6050 (accelerometer + gyroscope) | 1 | Motion, fall and jerk detection |
| MAX30102 (or MAX30100) | 1 | Heart-rate (PPG) sensing |
| NEO-6M GPS module | 1 | Latitude / longitude |
| SSD1306 OLED 128×64 (I²C) | 1 | Status display |
| Buzzer (with transistor/driver) | 1 | Audible alarm |
| Tactile push button | 1 | Manual SOS |
| Vibration motor | 1 | Haptic warning *(planned)* |
| Battery + charging module | 1 set | Portable power |
| Breadboard, jumper wires, resistors, etc. | – | Prototyping |

**Estimated cost:** ~₹1,800

---

## 🔌 Wiring / Pin Map

| Module | Signal | ESP32 GPIO | Notes |
|---|---|---|---|
| **OLED SSD1306** | SDA / SCL | 21 / 22 | Hardware I²C (`I2C_MAIN`), 400 kHz, addr `0x3C` |
| **MPU6050** | SDA / SCL | 18 / 19 | Software (bit-banged) I²C, addr `0x68` (falls back to `0x69`) |
| **MAX30102** | SDA / SCL | 32 / 33 | Hardware I²C (`I2C_HR`), 100 kHz, addr `0x57` |
| **NEO-6M GPS** | TX → RX2 / RX → TX2 | 16 / 17 | UART2 at 9600 baud |
| **Buzzer** | Control | 26 | Through a transistor / base resistor |
| **SOS Button** | Input | 27 | Other leg to GND, uses `INPUT_PULLUP` |

All I²C modules run at **3.3 V**. Share a common ground between all modules.

> 💡 The MAX30102 init routine first tries the dedicated bus (GPIO 32/33), then falls back to the main OLED bus if nothing responds.

---

## 🏗️ System Architecture

```
 MPU6050   SOS Button   NEO-6M GPS   MAX30102
    │          │            │            │
    └──────────┴─────┬──────┴────────────┘
                     ▼
                   ESP32
                     ▼
        Movement / Heart-rate / Emergency logic
                     ▼
              SOS trigger → Buzzer + OLED + Serial report
                     ▼
        IoT Alert / Companion app   (planned)
```

---

## ⚙️ How It Works

### Motion processing (50 Hz)

The acceleration magnitude is computed from the three axes (±8 g range, 4096 LSB/g):

```
A = √(ax² + ay² + az²)
```

| State | Condition |
|---|---|
| `IDLE` | No steps detected, low dynamic acceleration |
| `WALKING` | ≥1 step in the last 2.5 s, or dynamic accel > 0.18 g |
| `RUNNING` | ≥4 steps in the last 2.5 s |
| `JERK` | Jerk > 22 g/s with fewer than 4 steps → triggers SOS |
| `FALL` | Three-phase fall sequence confirmed → triggers SOS |

### Fall detection (3 phases)

1. **Free-fall:** acceleration drops below **0.45 g**
2. **Impact:** a spike above **2.4 g** arrives at least 60 ms after free-fall began (and within 600 ms)
3. **Stillness:** no significant movement (dynamic accel ≤ 0.35 g) for **1.5 s** after impact → `FALL DETECTED`

### Heart-rate processing

- Reads IR samples from the FIFO (100 Hz)
- Detects finger presence relative to an adaptive ambient IR baseline
- Removes the DC component, then applies a two-stage low-pass filter
- Finds peaks using a dynamic threshold (55 % of a decaying peak envelope)
- Accepts only beats with a plausible inter-beat interval (380–1500 ms) that sits within ±30 % of the running median
- BPM = 60000 / median IBI (needs ≥ 3 valid beats)
- **HR SPIKE alert:** BPM > 135 for 3 s while the motion state is not `RUNNING`

### SOS triggers

| Trigger | Condition |
|---|---|
| Manual | Hold button for **1.5 s** |
| Fall | `FALL DETECTED` |
| Struggle | `ABNORMAL JERK` |
| Heart rate | `HR SPIKE (xxx BPM)` |

When SOS fires, the buzzer pulses (200 ms on/off), the OLED shows the cause, BPM, g-force and GPS coordinates, and a full report with a Google Maps link is printed to the Serial Monitor. **Hold the button for 3 s to cancel.**

---

## 📚 Software & Libraries

- [Arduino IDE](https://www.arduino.cc/en/software) (or PlatformIO) with the **ESP32 Arduino core**
- [Adafruit GFX Library](https://github.com/adafruit/Adafruit-GFX-Library)
- [Adafruit SSD1306](https://github.com/adafruit/Adafruit_SSD1306)
- [TinyGPSPlus](https://github.com/mikalhart/TinyGPSPlus)
- `Wire` (bundled with the ESP32 core)

The MPU6050 and MAX30102 are driven with direct register access, so no extra sensor libraries are needed.

---

## 🚀 Getting Started

### 1. Clone the repository

```bash
git clone https://github.com/<your-username>/<your-repo-name>.git
cd <your-repo-name>
```

### 2. Install the board support & libraries

1. In Arduino IDE, open **Boards Manager** and install **esp32 by Espressif Systems**.
2. Open **Library Manager** and install **Adafruit GFX Library**, **Adafruit SSD1306** and **TinyGPSPlus**.

### 3. Wire the hardware

Follow the [pin map](#-wiring--pin-map) above.

### 4. Upload

1. Open the firmware sketch.
2. Select your board (e.g. **ESP32 Dev Module**) and the correct COM port.
3. Click **Upload**.
4. Open the **Serial Monitor at 115200 baud**.

> For a first GPS fix, take the device **outdoors with a clear view of the sky** and wait a few minutes.

---

## 🕹️ Usage

1. Power the bracelet. A short beep confirms boot.
2. The OLED shows `SAFE BRACELET: ARMED` with live activity, heart-rate and GPS status.
3. For heart rate, place a finger firmly on the MAX30102. The display will move from `Place Finger` → `Stabilizing (n/3)` → `xxx BPM [OK]`.
4. To raise a manual alarm, **hold the button for 1.5 s**. A progress percentage is shown on screen.
5. To cancel an active alarm, **hold the button for 3 s**.

Sample Serial output:

```
State:WALKING | Accel:1.12g | BPM:78 (Beats:4) | GPS_Sats:7 | SOS:OFF

================ SOS ALERT TRIGGERED ================
Reason   : FALL DETECTED
BPM      : 92
Location : 23.216500, 77.408000
Maps URL : https://maps.google.com/?q=23.216500,77.408000
=====================================================
```

---

## 🎛️ Tunable Parameters

All thresholds live in the firmware and can be adjusted to your wearer and sensor placement.

| Parameter | Default | Location |
|---|---|---|
| Free-fall threshold | `0.45 g` | `processMotion()` |
| Impact threshold | `2.4 g` | `processMotion()` |
| Post-impact stillness window | `1500 ms` | `processMotion()` |
| Jerk threshold | `22.0 g/s` | `processMotion()` |
| Step peak range | `1.35 – 2.4 g` | `processMotion()` |
| Step window | `2500 ms` | `processMotion()` |
| High HR threshold | `135 BPM` for `3000 ms` | `processHeartRate()` |
| SOS hold time | `1500 ms` | `processButtonAndBuzzer()` |
| Cancel hold time | `3000 ms` | `processButtonAndBuzzer()` |
| Sensor retry interval | `2000 ms` | `loop()` |

---

## ⚠️ Known Limitations

- Fall and jerk detection is **rule-based** and may produce false positives/negatives; it has not been validated on a labelled dataset.
- Automatic triggers currently raise SOS immediately; a **user-cancellable warning stage** is planned.
- **No remote alert delivery yet.** Location and alert details are currently shown on the OLED and Serial Monitor only.
- The vibration motor is part of the design but is not yet wired into the firmware.
- Wrist-based PPG is sensitive to motion, loose contact and ambient light.
- GPS needs open sky and may not obtain a fix indoors.
- Power management, charging protection and enclosure are still being developed.
- Hardware is currently on a breadboard.

---

## 🗺️ Roadmap

- [ ] Add vibration pre-alert and a cancellable warning countdown
- [ ] IoT communication: send SOS + GPS coordinates over Wi-Fi (e.g. MQTT / HTTP / Telegram / SMS gateway)
- [ ] Companion mobile app for alerts and movement tracking
- [ ] MPU6050 offset/gyro-bias calibration routine
- [ ] SpO₂ estimation from the Red/IR channels
- [ ] Collect a labelled dataset and compare rule-based detection against an ML model
- [ ] Battery management, charging circuit and wearable enclosure/strap
- [ ] Controlled false-alarm and detection-accuracy testing



## 📖 References

1. TDK InvenSense, *MPU-6000/MPU-6050 Product Specification and Register Map*
2. Espressif Systems, *ESP32 Series Datasheet and Technical Reference Manual* — https://www.espressif.com/
3. u-blox, *NEO-6 GPS Modules Data Sheet* — https://www.u-blox.com/
4. Adafruit, *SSD1306 and GFX Library documentation* — https://github.com/adafruit/
5. Mikal Hart, *TinyGPSPlus* — https://github.com/mikalhart/TinyGPSPlus
6. Arduino, *Arduino IDE and ESP32 documentation* — https://docs.arduino.cc/

---

## 📄 License

Add your preferred license here (e.g. MIT) and include a `LICENSE` file in the repository.
