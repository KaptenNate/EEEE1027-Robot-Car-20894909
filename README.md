# EEEE1027 Multi-Sensor Line-Following Robot Car

**Students:**
  
  Mohamed Majdaoui (20888623)
  
  Nathan Wesley Goh Tsu Kien (20894909)
  
  
  
**Module:** EEEE1027 — Applied Electrical and Electronic Engineering Construction Project  
**Institution:** University of Nottingham Malaysia  

## Overview
Arduino Uno (ATmega328P) autonomous line-following robot car developed for Project Weeks 1–3, featuring dual IR reflectance sensors, a slotted optical wheel encoder, an HC-SR04 ultrasonic sensor, an MPU-6050 IMU, an HC-05 Bluetooth module, an L298N H-bridge motor driver, and an LCD keypad shield.

## Sketches
| Sketch | Stage / Task | Description |
| :--- | :--- | :--- |
| `v31` | Week 2 & Week 3 – I (Group E28) | Line following with encoder distance, 280 cm timed stop (3 s), and LCD readout |
| `v32` | Week 3 – III | Adds HC-SR04 obstacle detection (15 cm threshold, no reverse, 0.5 s clear delay) |
| `v33` | Week 3 – IV | HC-05 Bluetooth control via Carino app (`F/B/L/R/S`, `G/I/H/J`, `0–9`, `q`) |
| `v36` | Week 3 – II | Ramp angle measurement (accelerometer), 4 s stop at top, and 360° gyroscope turn |

## Pin Connections (Arduino Uno)
| Arduino Pin | Component / Function | Notes |
| :--- | :--- | :--- |
| `D4–D9, A0` | LCD Keypad Shield | `D10` unused (backlight) |
| `A1, A2` | L298N `IN1`, `IN2` (left motor) | `ENA` jumpered HIGH; software PWM |
| `A3, D13` | L298N `IN3`, `IN4` (right motor) | `IN4` moved from `A4` to `D13` for I²C; `ENB` jumpered HIGH |
| `D12, D11` | Left, Right IR line sensors | White = `HIGH`, Black = `LOW` |
| `D3, D2` | Left, Right wheel encoders | External interrupts; 1 ms debounce |
| `D2` | HC-SR04 `Trig` + `Echo` | Single-pin mode (right encoder disabled in `v32`) |
| `D0, D1` | HC-05 `TXD`, `RXD` | `RXD` via 1 kΩ / 2 kΩ divider (3.33 V); disconnect when uploading |
| `A4, A5` | MPU-6050 `SDA`, `SCL` | I²C address `0x68`, 400 kHz |

## Key Parameters
- **Encoder calibration:** `k = 1.97 pulses/cm` (0.51 cm resolution; 20-slot disc, 65 mm wheel diameter)
- **Straight-line speeds:** Left `80`, Right `110` (0–255 scale, software PWM at 200 Hz)
- **Timed stop:** `280 cm` (≈ 552 pulses) for `3 s`
- **Obstacle stop:** `< 15 cm` (2 consecutive readings), resume after `0.5 s` clear
- **Ramp & 360° turn:** Accelerometer tilt threshold `> 8°` (top `< 4°`), `4 s` stop, gyro cut-off at `345°` (15° coast compensation)
- **Power supply:** 2 x 3.7 V, 2000 mAh

## Upload Note
Disconnect the HC-05 Bluetooth module from `D0`/`D1` before uploading sketches via USB.
