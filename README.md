# Autonomous PID Line-Following Robot (ESP32 + QTR-8RC)

![Competition](https://img.shields.io/badge/Trajectory%202025-3rd%20Place%20in%20Robotrail-gold?style=for-the-badge)
![Microcontroller](https://img.shields.io/badge/MCU-ESP32%20DevKit%20V1-blue?style=for-the-badge)
![Sensor](https://img.shields.io/badge/Sensor-Pololu%20QTR--8RC-orange?style=for-the-badge)
![Control](https://img.shields.io/badge/Control-Closed--Loop%20PID-green?style=for-the-badge)

> **Competition Achievement:** Secured **3rd Place in Robotrail** at **Trajectory 2025** (April 2025), the annual techfest of the **Department of Mechanical Engineering, Jadavpur University** (presented by JUME & JUMEAA, co-sponsored by Exide). See the [Certificate of Achievement](docs/references/trajectory_2025_certificate.jpeg).

---

## Overview

An autonomous, high-speed differential-drive line-following robot powered by an **ESP32 DevKit V1**, a **Pololu QTR-8RC** 8-channel digital IR reflectance array, and an **L298N** dual H-bridge driving two **N20 micro metal gear DC motors**.

Designed and tuned for a **6-meter competition course** featuring high-speed straightaways, sweeping curves, and sharp **90° angled turns**, the firmware runs a continuous closed-loop **PID controller** (`Kp = 0.08`, `Ki = 0.0001`, `Kd = 0.55`) with integral anti-windup clamping and active reverse-braking differential steering.

---

## System Architecture & Circuit Schematic

### Hardware Schematic
![ESP32 PID Line Follower Hardware Schematic](docs/circuit_diagram.svg)

### Control & Power Flow Diagram

```mermaid
flowchart LR
    BAT["3S LiPo Battery (11.1V-12.6V)"] -->|"12V / VMS + GND"| L298N["L298N Dual H-Bridge + 7805 5V Reg"]
    L298N -->|"OUT1 / OUT2"| ML["Left N20 Gear Motor"]
    L298N -->|"OUT3 / OUT4"| MR["Right N20 Gear Motor"]
    L298N -->|"5V OUT (5V-EN ON) -> VIN"| ESP["ESP32 DevKit V1 (3.3V Logic)"]
    ESP -->|"3V3 + GND"| QTR["Pololu QTR-8RC (8-Ch IR Array)"]
    QTR -->|"GPIOs 13, 12, 15, 4, 5, 18, 19, 21"| ESP
    ESP -->|"ENA=14, IN1=27, IN2=26, ENB=25, IN3=33, IN4=32"| L298N
```

---

## Bill of Materials (BOM)

| Component | Specification | Role | Operating Voltage |
| :--- | :--- | :--- | :--- |
| **Microcontroller** | ESP32 DevKit V1 (30-pin or 38-pin) | PID computation, RC discharge timing, LEDC PWM | `5V` at `VIN` (`3.3V` internal logic) |
| **Motor Driver & Regulator** | L298N Dual H-Bridge Module (`5V-EN` jumper installed) | Bidirectional motor PWM + onboard `7805` 5V supply | `11.1V–12.6V` input / `5V` regulated out |
| **Line Sensor Array** | Pololu QTR-8RC (8-channel digital IR reflectance) | Front-mounted black/white track contrast detection | `3.3V` (from `ESP32 3V3`) |
| **Drive Motors** | 2× N20 Micro Metal Gear DC Motors (`300–600 RPM`) + rubber wheels | High-torque differential drive actuation | `6V–12V` DC (driven via L298N) |
| **Power Source** | 3S LiPo Battery (or 3× 18650 Li-ion cells in series) | Single-battery supply for motors and logic | `11.1V–12.6V` DC |
| **Chassis & Hardware** | Acrylic/perfboard base, front caster wheel, jumper wires | Structural mounting and low-friction 3-point support | — |

---

## Pinout Summary

| Subsystem | Signal / Pin | ESP32 GPIO | Purpose |
| :--- | :--- | :--- | :--- |
| **L298N Left Motor** | `ENA` | `GPIO 14` | Left motor PWM speed (`OUT1` / `OUT2`) |
| **L298N Left Motor** | `IN1` / `IN2` | `GPIO 27` / `GPIO 26` | Left motor direction & active reverse braking |
| **L298N Right Motor** | `ENB` | `GPIO 25` | Right motor PWM speed (`OUT3` / `OUT4`) |
| **L298N Right Motor** | `IN3` / `IN4` | `GPIO 33` / `GPIO 32` | Right motor direction & active reverse braking |
| **QTR-8RC IR Array** | `D1` – `D8` (Left → Right) | `13, 12, 15, 4, 5, 18, 19, 21` | 8-channel RC discharge reflectance bus |
| **Status LED** | Onboard Blue LED | `GPIO 2` | `HIGH` during 5s calibration; `LOW` when ready |

For complete power rails, common ground wiring, and ESP32 strapping-pin safety notes, see [`docs/pinout_and_wiring.md`](docs/pinout_and_wiring.md).

---

## Repository Structure

```text
line_follower/
├── .gitignore
├── README.md
├── firmware/
│   └── line_follower_pid/
│       └── line_follower_pid.ino      # ESP32 PID firmware (QTRSensors + L298N)
└── docs/
    ├── architecture_and_pid.md        # Hardware, power & PID tuning deep-dive
    ├── circuit_diagram.svg            # Self-contained vector schematic
    ├── pinout_and_wiring.md           # Point-to-point wiring tables & safety checklist
    └── references/
        ├── gemini-svg.svg             # Initial draft schematic
        ├── line_follower.cpp          # Original baseline firmware sketch
        ├── line_follower_info.pdf     # Extracted hardware & build notes
        └── trajectory_2025_certificate.jpeg
```

---

## Setup & Flashing Guide

### Option A: Arduino IDE

1. **Install the ESP32 Board Package:**
   - Open **File → Preferences** and add the Espressif board manager URL:
     `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
   - Open **Tools → Board → Boards Manager**, search for **`esp32`** by Espressif Systems, and install it.
2. **Install the `QTRSensors` Library:**
   - Open **Sketch → Include Library → Manage Libraries…**
   - Search for **`QTRSensors`** (by Pololu) and install the latest version.
3. **Configure Board & Flash:**
   - Disconnect the `3S LiPo` battery (or unplug `L298N 5V OUT` from `ESP32 VIN`) before connecting USB.
   - Open [`firmware/line_follower_pid/line_follower_pid.ino`](firmware/line_follower_pid/line_follower_pid.ino).
   - Select **Tools → Board → ESP32 Arduino → DOIT ESP32 DEVKIT V1**, choose your COM port, and click **Upload**.

### Option B: PlatformIO

If using PlatformIO (`platformio.ini`), target the `esp32dev` board with `framework = arduino` and add `pololu/QTRSensors` under `lib_deps`:

```ini
[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino
monitor_speed = 115200
lib_deps =
    pololu/QTRSensors
```

---

## Track Calibration & Run Procedure

1. Place the robot's front **QTR-8RC** sensor array near the black track line on the competition arena floor.
2. Power on the `3S LiPo` battery (verify `L298N 5V-EN` jumper is installed and `ENA`/`ENB` jumpers are removed).
3. **5-Second Calibration (`GPIO 2` Blue LED ON):** Immediately sweep the front sensor bar side-to-side across both the black line and white surface for `5 seconds` (`250 × 20 ms`).
4. **Run Start (`GPIO 2` Blue LED OFF):** Place the robot centered on the line right as the blue LED turns off—the closed-loop PID controller engages automatically.

---

## Documentation Index

- **[Pinout & Wiring Guide](docs/pinout_and_wiring.md)** — Full point-to-point wiring tables, `5V-EN` jumper rules, and ESP32 GPIO safety notes.
- **[Architecture & PID Deep-Dive](docs/architecture_and_pid.md)** — Brown-out prevention, QTR-8RC RC timing, weighted line math (`0–7000`), and `Kp`/`Ki`/`Kd` tuning for 90° corners.
- **[Competition Certificate](docs/references/trajectory_2025_certificate.jpeg)** — 3rd Place in Robotrail, Trajectory 2025, Jadavpur University.
