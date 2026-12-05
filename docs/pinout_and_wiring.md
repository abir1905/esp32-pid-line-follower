# Pinout & Point-to-Point Wiring Guide

This document defines the exact electrical connections across the **3S LiPo battery**, **L298N motor driver**, **ESP32 DevKit V1**, **N20 drive motors**, and **Pololu QTR-8RC** reflectance array. Every pin matches [`firmware/line_follower_pid/line_follower_pid.ino`](../firmware/line_follower_pid/line_follower_pid.ino) and [`docs/circuit_diagram.svg`](./circuit_diagram.svg).

---

## 1. Power Distribution (`Battery -> L298N -> ESP32 & QTR-8RC`)

| From | To | Wire Function / Voltage |
| :--- | :--- | :--- |
| **3S LiPo Battery `(+)`** | **L298N `12V / VMS`** | Unregulated `11.1V–12.6V` motor supply and input to onboard 7805 regulator |
| **3S LiPo Battery `(-)`** | **L298N `GND`** | Common system ground |
| **L298N `5V OUT`** | **ESP32 `VIN` (or `5V` pin)** | Regulated `5.0V` supply from L298N's onboard 7805 (`5V-EN` jumper installed) |
| **L298N `GND`** | **ESP32 `GND`** | Common ground reference (required for valid PWM/direction logic levels) |
| **ESP32 `3V3`** | **QTR-8RC `VCC`** | Regulated `3.3V` logic power for the IR sensor array |
| **ESP32 `GND`** | **QTR-8RC `GND`** | Sensor return ground |

> [!IMPORTANT]
> **Verify the L298N `5V-EN` Jumper:** Keep the `5V-EN` jumper installed on the L298N module so the onboard `7805` linear regulator steps `11.1V–12.6V` down to `5V` for the ESP32 `VIN` pin. Do **not** power `QTR-8RC VCC` from `5V`—ESP32 GPIOs are **3.3V-only and not 5V-tolerant**.

---

## 2. Motor Outputs (`L298N -> N20 Micro Metal Gear Motors`)

| L298N Terminal | Connected Actuator | Notes |
| :--- | :--- | :--- |
| **`OUT1` / `OUT2`** | **Left N20 DC Motor** | Controlled by `ENA` (PWM), `IN1`, and `IN2` |
| **`OUT3` / `OUT4`** | **Right N20 DC Motor** | Controlled by `ENB` (PWM), `IN3`, and `IN4` |

*(Tip: If either wheel spins backward when commanded forward during initial testing, swap that motor's two leads at `OUT1/OUT2` or `OUT3/OUT4` rather than changing firmware logic.)*

---

## 3. L298N Motor Control Signals (`ESP32 -> L298N`)

| L298N Pin | ESP32 GPIO | Firmware Constant | Purpose |
| :--- | :--- | :--- | :--- |
| **`ENA`** | **`GPIO 14`** | `ENA_PIN` | Left motor PWM speed control (`0–255`) |
| **`IN1`** | **`GPIO 27`** | `IN1_PIN` | Left motor direction input A |
| **`IN2`** | **`GPIO 26`** | `IN2_PIN` | Left motor direction input B |
| **`ENB`** | **`GPIO 25`** | `ENB_PIN` | Right motor PWM speed control (`0–255`) |
| **`IN3`** | **`GPIO 33`** | `IN3_PIN` | Right motor direction input A |
| **`IN4`** | **`GPIO 32`** | `IN4_PIN` | Right motor direction input B |

> [!NOTE]
> Remove the default plastic jumpers on `ENA` and `ENB` on the L298N board before connecting `GPIO 14` and `GPIO 25`, otherwise the motors will remain locked at 100% duty cycle.

---

## 4. QTR-8RC IR Array Mapping (`QTR-8RC -> ESP32`)

Sensors are ordered **leftmost (`D1`) to rightmost (`D8`)** when facing the front of the robot:

| Sensor Channel | ESP32 GPIO | Position Weight (`readLineBlack`) |
| :--- | :--- | :--- |
| **`D1` (Far Left)** | **`GPIO 13`** | `0` |
| **`D2`** | **`GPIO 12`** | `1000` |
| **`D3`** | **`GPIO 15`** | `2000` |
| **`D4`** | **`GPIO 4`** | `3000` |
| **`D5`** | **`GPIO 5`** | `4000` |
| **`D6`** | **`GPIO 18`** | `5000` |
| **`D7`** | **`GPIO 19`** | `6000` |
| **`D8` (Far Right)** | **`GPIO 21`** | `7000` |

**Status Indicator:** Onboard ESP32 blue LED on **`GPIO 2`** (`STATUS_LED_PIN`) stays `HIGH` during the 5-second startup calibration sweep and turns `LOW` once calibration completes.

---

## 5. Electrical & Boot-Safety Checklist

1. **USB Flashing Isolation:** Disconnect the `3S LiPo` battery (or unplug the `L298N 5V OUT -> ESP32 VIN` wire) before plugging USB into the ESP32 DevKit V1 so back-feeding between USB `5V` and the `7805` regulator is avoided.
2. **ESP32 Strapping Pins (`GPIO 12`, `GPIO 15`, `GPIO 5`):** `GPIO 12` (MTDI) must not be pulled `HIGH` during power-up/reset (it selects flash voltage). The QTR-8RC sensor outputs only pull `HIGH` briefly when actively driven by the MCU during RC charge cycles, keeping boot safe—if you ever experience boot loops on a specific DevKit clone, inspect `GPIO 12` voltage at reset.
3. **3S LiPo Protection:** Never discharge a 3S LiPo below `9.6V` (`3.2V/cell` under load). If using `3× 18650` Li-ion cells in series, use a protected holder or inline switch to cut power between runs.
4. **Common Ground:** A missing ground link between `L298N GND`, `ESP32 GND`, and `QTR-8RC GND` causes erratic motor twitching and noisy sensor timings. Always verify continuity across all `GND` pins before powering up.
