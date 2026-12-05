# System Architecture & PID Control Deep-Dive

This document explains the electromechanical design, single-battery power architecture, optical sensing physics, and closed-loop PID tuning behind the **ESP32 Line-Following Robot** that won **3rd Place in Robotrail at Trajectory 2025** (Dept. of Mechanical Engineering, Jadavpur University, April 2025).

---

## 1. Electromechanical Hardware Architecture

The robot uses a lightweight **differential-drive chassis** (acrylic/perfboard base with a low-friction front caster wheel):

- **Compute (`ESP32 DevKit V1`)**: Dual-core 240 MHz microcontroller providing microsecond-resolution timing for the 8-channel RC sensor array and 8-bit hardware PWM (LEDC) for motor speed control.
- **Sensing (`Pololu QTR-8RC`)**: Front-mounted 8-channel IR emitter/phototransistor bar positioned ahead of the drive axle to give the control loop forward look-ahead before the wheels reach a curve or 90° corner.
- **Actuation (`L298N` + `2× N20 Micro Metal Gear Motors`)**: Two rear-mounted `300–600 RPM` N20 DC gear motors paired with high-grip rubber wheels. Steering is achieved purely by varying left/right wheel velocities and polarity through the `L298N` dual H-bridge.

### Why L298N on a 3S LiPo?
The `L298N` uses bipolar Darlington transistors, which introduce roughly `1.8V–2.0V` of internal voltage drop across the H-bridge. Supplying `11.1V–12.6V` from a 3S LiPo leaves approximately `9V–10.5V` effective peak voltage at the N20 motor terminals—delivering fast acceleration on straightaways and decisive reverse-torque braking on sharp turns without needing a separate external buck converter.

*(Note: For future weight/efficiency optimization, replacing the `L298N` with a MOSFET driver such as `TB6612FNG` plus a standalone `LM2596` 5V buck converter reduces voltage drop and heat, though the `L298N` integrated `7805` simplified wiring and proved reliable throughout competition heats.)*

---

## 2. Single-Battery Power Regulation & Brown-Out Prevention

Running both high-current inductive DC motors and a sensitive `3.3V` microcontroller from one battery pack requires careful voltage headroom management:

```text
3S LiPo (11.1V–12.6V)
  ├──► L298N 12V/VMS ──► N20 Left & Right Motors (OUT1–OUT4)
  └──► L298N Onboard 7805 (5V-EN Jumper ON)
         └──► Regulated 5.0V ──► ESP32 VIN
                                   └──► Onboard 3.3V LDO ──► ESP32 Core & QTR-8RC VCC
```

1. **Brown-Out Immunity**: The ESP32 triggers a brown-out reset if its `3.3V` rail drops below ~`2.43V`. During abrupt 90° pivots—when one N20 motor reverses polarity instantaneously—current spikes briefly pull the battery voltage down. Because a `3S LiPo` (`11.1V` nominal) stays comfortably above the `7805` minimum input threshold (`~7.0V`), the `5.0V` rail into `ESP32 VIN` and the downstream `3.3V` rail remain stable.
2. **3.3V Sensor Logic Protection**: ESP32 GPIOs are **not 5V-tolerant**. Powering `QTR-8RC VCC` directly from the `ESP32 3V3` pin guarantees that all 8 RC sensor lines (`GPIOs 13, 12, 15, 4, 5, 18, 19, 21`) operate strictly at `0V–3.3V`.
3. **Star/Common Ground Reference**: Connecting `Battery (-)` → `L298N GND` → `ESP32 GND` → `QTR-8RC GND` provides a single shared reference so PWM duty cycles and RC timing thresholds do not drift under motor load.

---

## 3. QTR-8RC Reflectance Sensing & Calibration

Unlike analog IR bars that require 8 ADC pins, the **Pololu QTR-8RC** uses **RC capacitor discharge timing** on standard digital GPIOs:

1. **Charge Phase**: The `QTRSensors` library drives pins `{13, 12, 15, 4, 5, 18, 19, 21}` `OUTPUT HIGH` for ~`10 µs`, charging each channel's onboard capacitor to `3.3V`.
2. **Discharge & Timing Phase**: The ESP32 switches those pins to high-impedance `INPUT` mode and counts microseconds until each pin falls below the `LOW` logic threshold:
   - **White surface (high IR reflectance)** → phototransistor conducts strongly → capacitor drains **quickly** (low microsecond value).
   - **Black tape line (low IR reflectance)** → phototransistor conducts weakly → capacitor drains **slowly** (high microsecond value).

### Automated 5-Second Track Calibration
Before each run (`calibrateSensors()`), the onboard blue LED (`GPIO 2`) turns `HIGH` for `5 seconds` (`250 iterations × 20 ms`). Sweeping the front sensor bar side-to-side across both the black line and white arena floor records each individual phototransistor's minimum and maximum discharge time. Every subsequent reading is normalized from `0` (pure white) to `1000` (pure black), compensating for venue lighting changes and slight IR LED manufacturing variances.

---

## 4. Weighted Line-Position Mathematics (`0` to `7000`)

`qtr.readLineBlack(sensorValues)` computes a continuous sub-millimeter estimate of the black line's center across the 8 sensors (`D1` through `D8`) using a weighted average:

$$\text{position} = \frac{\sum_{i=0}^{7} (1000 \cdot i) \cdot s_i}{\sum_{i=0}^{7} s_i}$$

where $s_i \in [0, 1000]$ is the calibrated reflectance of sensor $i$:
- `0` → line is directly under `D1` (far left, `GPIO 13`)
- `3500` → line is dead-center between `D4` (`GPIO 4`) and `D5` (`GPIO 5`)
- `7000` → line is directly under `D8` (far right, `GPIO 21`)

The closed-loop tracking error is defined around center (`TARGET_POSITION = 3500`):

$$\text{error} = \text{position} - 3500 \in [-3500, +3500]$$

- **Negative error** (`position < 3500`): the line has shifted **left** → robot must steer left (`leftSpeed` decreases, `rightSpeed` increases).
- **Positive error** (`position > 3500`): the line has shifted **right** → robot must steer right (`leftSpeed` increases, `rightSpeed` decreases).

---

## 5. PID Control Law & Competition Track Tuning

The firmware runs a discrete PID loop every sensor scan cycle:

$$\text{correction} = K_p \cdot e_k + K_i \cdot \text{clamp}\!\left(\sum_{j=0}^{k} e_j, -I_{\max}, +I_{\max}\right) + K_d \cdot (e_k - e_{k-1})$$

Differential motor mixing maps the correction into signed PWM commands (`[-255, +255]`):

$$\text{leftSpeed} = \text{constrain}(\text{BASE\_SPEED} + \text{correction}, -255, +255)$$
$$\text{rightSpeed} = \text{constrain}(\text{BASE\_SPEED} - \text{correction}, -255, +255)$$

### Final Competition Gains (6-Meter Track)

| Parameter | Value | Role on the 6m Trajectory 2025 Track |
| :--- | :--- | :--- |
| **`KP`** | `0.08` | Scales max edge error (`±3500`) to `±280` PWM—strong enough to overpower `BASE_SPEED = 170` and reverse the inner motor on extreme offsets. |
| **`KI`** | `0.0001` | Gentle steady-state trim that compensates for minor mechanical friction/RPM mismatch between the two N20 gearboxes on long straights. |
| **`KD`** | `0.55` | Provides strong damping (`KD ≈ 6.9 × KP`) to kill sinusoidal fishtailing on straights while injecting an immediate steering kick the moment `D1` or `D8` encounters a **90° angled turn**. |
| **`BASE_SPEED`** | `170` | ~67% PWM cruise speed; keeps `85` PWM of upward headroom (`255 - 170`) so the outer wheel accelerates smoothly through sweeping arcs. |
| **`INTEGRAL_MAX`** | `10000` | **Anti-windup clamp** preventing the integral term from saturating during prolonged 90° corner recoveries, avoiding post-turn overshoot. |

### Active Reverse Braking on 90° Turns
In `setMotorChannel()`, when `correction > BASE_SPEED` (`170`), the inner wheel's speed becomes negative. Instead of merely coasting (`PWM = 0`), the L298N flips `IN1/IN2` (or `IN3/IN4`) polarity and applies reverse PWM, actively braking and pivoting the robot around its inner wheel so it snaps cleanly onto perpendicular 90° segments without overshooting the tape.
