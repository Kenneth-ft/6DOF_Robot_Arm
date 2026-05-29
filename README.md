# 6DOF Robot Arm Project

**Current Status:** `PHASE 1 - Single Axis Closed-Loop Validation`

This repo contains the code for a 6-DOF articulated robot arm. The core objective is to abandon open-looop stepper assumptions and implement strict, closed-loop control using AS5048A magnetic encoders.

Currently, the architecture is running a PI control loop on Joint 1, dynamically adjusting step speeds based on real-time continuous angle tracking.

## 🛠️ System Architecture & Features

This isn't a standard, blocking `delay()` loop. The firmware is built for non-blocking execution and hardware-level fault tolerance.

| Feature | Implementation Details |
| :--- | :--- |
| **Control Loop** | Proportional-Integral (PI) loop modulating stepper speed. Includes a deadband (`0.2°`) to prevent resting windup and jitter. |
| **Sensor Fusion** | AS5048A 14-bit magnetic encoder over 10MHz SPI. Features continuous multi-turn tracking (unwrapping 359° -> 0° flips). |
| **Signal Filtering** | Exponential Moving Average (EMA) filter acting as a digital flywheel to crush 1-bit static and sensor noise. |
| **Comms Override** | Non-blocking Serial listener. Acts like a command-line terminal to inject new angle setpoints on the fly without halting the main loop. |
| **Kernel Panics** | Verbose diagnostic mode built-in. Uses GCC's `__builtin_parity()` for hardware-level SPI frame validation to catch clock desyncs. |

## 📍 Pin Mapping (Current Setup)

### Teensy 4.1
* **SPI Bus:** `MOSI/MISO/SCK` (Hardware Default)
* **Encoder CS:** Pin `10`
* **Joint 1 Stepper:** `PUL: 24` | `DIR: 25` | `ENA: 26`
* **Debug/Status LEDs:** Pins `22`, `23`

## 🗺️ Roadmap & Future Tasks

The project is being built out in stages to verify kinematics and control theory before scaling to the full 6DOF matrix. 

- [x] SPI communication with AS5048A encoder.
- [x] Multi-turn angle tracking and EMA filtering.
- [x] Joint 1 PI loop speed control with anti-windup deadband.
- [ ] Add Joint 2 and Joint 3 to the control loop.
- [ ] Migrate the PI calculation into a hardware timer interrupt to guarantee a deterministic `dt` (currently reliant on `micros()` delta).
- [ ] Implement Inverse Kinematics (IK) solver to translate Cartesian XYZ coordinates to joint angles.
- [ ] Implement trajectory generation (e.g., cubic splines) to prevent infinite acceleration spikes on new setpoints.
