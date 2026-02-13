# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

**AeroTrackNow CanSat** — Arduino/Teensy firmware for an autonomous parafoil guidance system that achieves precision landing of a CubeSat-class vehicle. The system uses multi-sensor fusion (GNSS, IMU, barometer), real-time wind estimation, and model predictive control to guide a parafoil to a target landing point.

## Repository Structure

- `Cansat Autonomous system for guiding the parafoil_code.txt` — Flight firmware (~1600 lines, single-file Arduino sketch). This is the core of the project.
- `AeroTrackNow_ground_station_code.txt` — Ground station LoRa receiver firmware (~80 lines).
- `Cansat Design Report.pdf` — System design documentation (requirements, architecture, design choices).
- `Stencils for the parafoil.pdf` — Parafoil geometry and construction.
- `parafoil_rigging_assembly_v4.pdf` — Rigging and integration procedures.

## Build & Deploy

Platform: **Arduino IDE or PlatformIO**, targeting **Teensy 4.x** (implied by Serial5, pin count, and capabilities).

### Dependencies (Arduino libraries)

- RadioLib (SX1262 LoRa)
- SparkFun u-blox GNSS Arduino Library
- Adafruit_BMP280
- Adafruit_BNO08x
- Standard: Servo, SD, Wire, SPI

No automated tests or CI exist — validation is done through hardware-in-the-loop and flight testing.

## Architecture

### Flight Firmware State Machine

9 states with altitude-gated transitions:

```
BOOT → WAIT_FOR_DROP → WAIT_FOR_STABLE_DESCENT → GUIDED_DESCENT →
FINAL_APPROACH (30m) → TERMINAL_HOMING (50m) → FLARE (3m) → TERMINAL (1m) → LANDED
```

- Drop detection: accelerometer spike (>8g, debounced)
- Descent stability: sustained sink rate 4.5–6.5 m/s for 1.5s
- Landing detection: low sink rate hold

### Core Subsystems

**Sensor Fusion**: Complementary filter blends barometric altitude (short-term) with GNSS altitude (long-term). Extended Kalman Filter (EKF) estimates position, velocity, and wind state (6-state: pos_N, pos_E, vel_N, vel_E, wind_N, wind_E).

**Wind Estimation**: Altitude-layered wind profile (80 layers, 25m steps) with temporal decay. Gust detection temporarily reduces control gains. Wind estimated from difference between ground track and heading-derived airspeed vector.

**Guidance**: Model Predictive Control (MPC) during GUIDED_DESCENT (12-step horizon, 21 samples). Switches to cross-track error controller in TERMINAL_HOMING/FINAL_APPROACH phases. PID heading controller with anti-windup throughout.

**Glide-Slope Management**: Modulates symmetric brake to control sink rate and manage energy for reaching the target.

**Telemetry**: 1 Hz binary LoRa packets (42-byte struct with CRC16-CCITT). SD card CSV logging with 21 fields.

### Hardware Map

| Component | Interface | Pins |
|-----------|-----------|------|
| GNSS (u-blox) | Serial5 | RX=21, TX=20 |
| IMU (BNO085) | I2C | SDA=18, SCL=19 |
| Barometer (BMP280) | I2C | SDA=18, SCL=19 |
| LoRa (SX1262) | SPI | CS=10, DIO1=7, RST=8 |
| SD Card | SPI | CS=23 |
| Servos (left/right) | PWM | 3, 4 |

### Key Tunable Parameters

All constants are `static constexpr` at the top of the flight firmware file. Key groups:

- **Parafoil aerodynamics**: `BRAKE_TABLE[]`, `SINK_RATE_TABLE[]`, `GLIDE_RATIO_TABLE[]` — 5-point lookup curves mapping brake position to performance
- **Control gains**: `KP_HEADING=0.9`, `KI_HEADING=0.05`, `KD_HEADING=0.12`, `KP_CROSSTRACK=0.07`, `KD_CROSSTRACK=0.18`
- **EKF noise**: `EKF_Q_*` (process), `EKF_R_*` (measurement) — tune after flight data collection
- **Safety limits**: `MAX_WIND_FOR_GUIDANCE=8 m/s`, `MIN_GNSS_SATS_FOR_GUIDANCE=6`, `MAX_BANK_ANGLE_RAD=0.48`

## Calibration Workflow (Required Before Flight)

1. Set `HEADING_CALIBRATION_MODE = true` in flight firmware
2. Upload, point vehicle North, read heading from Serial Monitor
3. Calculate: `HEADING_OFFSET_RAD = (0.0 - measured_value)`
4. Update the constant, set `HEADING_CALIBRATION_MODE = false`, re-upload

Barometer sea-level pressure is auto-calibrated from GNSS altitude at boot.

## Code Conventions

- Single-file firmware architecture (all code in one `.txt` file, intended as `.ino`)
- All configurable parameters as `static constexpr` at file top
- Sections delimited by `// ===================== SECTION NAME =====================`
- Math helpers are `static inline` functions
- Lookup tables with linear interpolation for aerodynamic data
- Bug fixes marked with `// ✓ FIXED:` comments
- Calibration items marked with `// ⚠️ CALIBRATE THIS!`
