# MPU6050 I2C Driver with Sensor Fusion

A from-scratch I2C device driver for the MPU6050 6-axis MEMS accelerometer/gyroscope, built on Arduino Uno and simulated in [Wokwi](https://wokwi.com). The project implements register-level I2C communication, sensor calibration, noise filtering, and real-time sensor fusion (complementary filter) to compute tilt angle — plus a Python post-processing pipeline for data visualization.

Built as a hands-on embedded systems project to develop practical skills in device driver design, digital communication protocols, and signal processing — areas directly relevant to embedded systems and semiconductor validation engineering.

---

## Table of Contents
- [Overview](#overview)
- [Hardware](#hardware)
- [Circuit Diagram](#circuit-diagram)
- [I2C Protocol Implementation](#i2c-protocol-implementation)
- [Register Map](#register-map)
- [Software Architecture](#software-architecture)
- [Calibration Methodology](#calibration-methodology)
- [Noise Filtering](#noise-filtering)
- [Sensor Fusion — Complementary Filter](#sensor-fusion--complementary-filter)
- [Data Pipeline & Visualization](#data-pipeline--visualization)
- [Results](#results)
- [How to Run](#how-to-run)
- [Known Limitations](#known-limitations)
- [What I Learned](#what-i-learned)

---

## Overview

The MPU6050 is a MEMS (Micro-Electro-Mechanical System) sensor combining a 3-axis accelerometer and 3-axis gyroscope on a single silicon package, communicating over I2C. This project implements a complete driver stack for it:

1. I2C bus initialization and device addressing
2. Datasheet-driven register verification (self-test)
3. Multi-byte register reads for raw sensor data
4. Startup bias calibration
5. Moving-average noise filtering
6. Complementary filter sensor fusion (accelerometer + gyroscope → tilt angle)
7. Non-blocking, timer-based sampling
8. CSV-formatted serial output for downstream analysis
9. Python-based data visualization

No external libraries were used for I2C communication — all register reads/writes use Arduino's `Wire` library directly, with manual register addressing per the [MPU6050 datasheet](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Datasheet1.pdf).

---

## Hardware

| Component | Notes |
|---|---|
| Arduino Uno | Acts as I2C master |
| MPU6050 | 6-axis MEMS accelerometer + gyroscope, I2C slave (address `0x68`) |
| Simulation platform | [Wokwi](https://wokwi.com) — browser-based circuit simulator, no physical hardware used |

### Wiring

| MPU6050 Pin | Arduino Uno Pin | Purpose |
|---|---|---|
| VCC | 5V | Power |
| GND | GND | Ground reference |
| SCL | A5 | I2C clock line |
| SDA | A4 | I2C data line |

A4/A5 are the Arduino Uno's dedicated hardware I2C (TWI) pins — this is fixed in hardware, not a software-configurable choice.

---

## Circuit Diagram

![Wokwi Circuit Diagram](circuit_screenshot.png)

*Arduino Uno connected to the MPU6050 via I2C (SDA → A4, SCL → A5), simulated entirely in Wokwi.*

---

## I2C Protocol Implementation

I2C (Inter-Integrated Circuit) is a two-wire serial bus protocol allowing a master device to communicate with multiple addressable slave devices over shared SDA (data) and SCL (clock) lines.

This driver implements the core I2C master operations manually:

- **Device addressing** — communicating with the MPU6050 at its fixed 7-bit address `0x68`
- **Register pointer writes** — selecting which internal register to read/write before each transaction
- **Multi-byte reads** — reconstructing 16-bit sensor values from two sequential 8-bit register reads (high byte + low byte)
- **Write transactions** — used to configure the sensor's power management register

---

## Register Map

| Register | Address | Purpose |
|---|---|---|
| `WHO_AM_I` | `0x75` | Returns fixed device ID (`0x68`) — used to verify correct device identity |
| `PWR_MGMT_1` | `0x6B` | Power management — clearing bit 6 wakes the sensor from default sleep mode |
| `ACCEL_XOUT_H` | `0x3B` | First of 6 sequential registers containing X/Y/Z accelerometer data (high+low byte pairs) |
| `GYRO_XOUT_H` | `0x43` | First of 6 sequential registers containing X/Y/Z gyroscope data (high+low byte pairs) |

Full register map available in the [MPU6050 Register Map datasheet](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map1.pdf).

---

## Software Architecture

The firmware follows a non-blocking sampling loop:

```
setup():
  → Initialize I2C bus
  → Run self-test (WHO_AM_I verification)
  → Wake sensor from sleep mode
  → Run bias calibration routine
  → Print CSV header

loop() [every 500ms, non-blocking]:
  → Read raw accelerometer registers (X, Y, Z)
  → Read raw gyroscope registers (X, Y, Z)
  → Apply bias correction
  → Apply moving-average filter (Z-axis)
  → Compute tilt angle via complementary filter
  → Output CSV row over serial
```

Sampling uses a `millis()`-based timing check rather than `delay()`, avoiding blocking execution — a standard pattern in real-time embedded firmware where the processor may need to remain responsive to other tasks.

---

## Calibration Methodology

MEMS sensors exhibit inherent manufacturing offset error — a stationary sensor rarely reads exactly zero on axes with no acceleration. At startup, this driver:

1. Collects 200 accelerometer samples while assumed stationary
2. Averages them to cancel random noise, isolating the consistent offset
3. Stores this offset as a per-axis bias correction (subtracting the expected 1g gravitational reading on the Z-axis)
4. Applies this correction to every subsequent reading

This mirrors real sensor characterization workflows used in hardware validation.

---

## Noise Filtering

Raw sensor readings contain sample-to-sample noise. A **10-sample moving average filter** is applied to the Z-axis acceleration signal, trading a small amount of response latency for significantly reduced noise — a standard trade-off in digital signal processing.

The filter exhibits an expected ramp-up period on startup (empty buffer filling with initial readings) before converging to a stable output.

---

## Sensor Fusion — Complementary Filter

Tilt angle cannot be reliably determined from either sensor alone:

- **Accelerometer** gives an absolute angle estimate (via gravity direction) but is noisy and sensitive to vibration/motion
- **Gyroscope** gives a smooth, high-resolution rate of rotation, but integrating it over time accumulates drift error

This project implements a **complementary filter** to fuse both sources:

```
pitch = α × (pitch + gyro_rate × dt) + (1 − α) × accel_angle
```

With `α = 0.98`, the filter primarily trusts the gyroscope's short-term smoothness while slowly correcting long-term drift using the accelerometer's absolute reference — a widely used technique in low-cost IMU-based orientation estimation (e.g., drones, robotics).

Accelerometer-derived tilt angle is computed via `atan2(gY, gZ)`, converting the gravity vector's direction into an angle in degrees.

---

## Data Pipeline & Visualization

Sensor output is formatted as CSV over serial (`gX,gY,gZ,gZ_filtered,gyroX,pitch`), enabling straightforward post-processing. A Python script (`plot_sensor.py`) using `pandas` and `matplotlib`:

- Loads recorded sensor output
- Plots raw vs. filtered Z-axis acceleration
- Plots computed pitch angle over time
- Exports both as PNG images

This demonstrates a complete firmware-to-analysis pipeline, from embedded C++ through to data visualization in Python.

---

## Results

**Raw vs. Filtered Accelerometer Output**

![Accelerometer Plot](accel_plot.png)

The filtered signal shows the expected moving-average ramp-up over the first 10 samples before converging to the stable ~1.0g reading (gravity, sensor lying flat).

**Sensor Fusion — Pitch Angle**

![Pitch Plot](pitch_plot.png)

With the simulated sensor stationary, computed pitch remains at 0°, consistent with a flat, non-rotating orientation — validating that the fusion algorithm correctly holds a stable estimate under static conditions.

---

## How to Run

**Simulate the circuit:**
1. Open [Wokwi](https://wokwi.com), create a new Arduino Uno project
2. Replace `diagram.json` and `sketch.ino` with the files in this repo
3. Run the simulation and open the Serial Monitor

**Run the Python visualization:**
```bash
pip install pandas matplotlib
python plot_sensor.py
```
(Requires `sensor_data.csv` — a sample recording is included, or generate your own from the Serial Monitor output.)

---

## Known Limitations

- Simulated in Wokwi rather than on physical hardware — the MPU6050 remains stationary in simulation, so dynamic motion/tilt behavior is not demonstrated, only validated under static conditions
- Python visualization uses recorded (not live) serial data, since Wokwi's browser-based simulation doesn't expose a native serial port to the host machine without additional Web Serial bridging
- Complementary filter `α` value was set based on common literature defaults rather than empirically tuned against physical motion data

---

## What I Learned

This project was my first hands-on embedded systems build, taken from zero prior Arduino/C++ experience through to a complete driver with signal processing and sensor fusion. Key takeaways:

- How I2C works at the protocol level — addressing, register pointers, multi-byte transactions
- How to read and apply a hardware datasheet (register maps, scale factors, power management)
- Why raw sensor data requires calibration and filtering before it's usable
- How complementary filters combine complementary error characteristics (drift vs. noise) from two sensors
- Practical Git/GitHub workflow via command line
- The full pipeline from embedded firmware to structured data to analysis/visualization

---

## Tech Stack

`C++ (Arduino)` `I2C` `Wokwi` `Python` `pandas` `matplotlib` `Git`
