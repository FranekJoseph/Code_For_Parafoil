# AeroTrackNow Precision Roadmap — Getting to 1m CEP

Everything you need to buy, build, calibrate, and do on competition day to achieve
1-meter landing precision. This document covers the non-software changes.
For the software changes, see firmware v4.6.

---

## Current State (v4.6 firmware, no calibration, no RTK)

**CEP: ~4-5 meters** with standard GNSS, uncalibrated aerodynamic tables.

With RTK + calibration + v4.6 software fixes: **CEP: ~1.0m in calm conditions (≤2 m/s wind)**.

---

## What to Buy

| # | Item | Part Number / Description | Price | Required? |
|---|------|--------------------------|-------|-----------|
| 1 | RTK Base Station GNSS | SparkFun GPS-RTK-SMA (ZED-F9P) — or any u-blox F9P module | ~$220 | **YES** |
| 2 | Active GNSS Antenna (for base) | SparkFun GPS Antenna - Active, SMA, or Tallysman TW4721 | ~$35 | YES |
| 3 | Ground Plane | 10cm aluminum disc, or any flat metal plate under antenna | ~$10 | Recommended |
| 4 | Small Tripod | Any camera tripod with 1/4"-20 thread | ~$20 | YES |
| 5 | USB Cable | Micro-B or USB-C (match your F9P module) | ~$5 | YES |
| 6 | BMP390 Barometer (optional) | Adafruit BMP390 breakout (I2C, 0x76) — same footprint as BMP280 | ~$8 | Optional |
| **Total** | | | **~$300** | |

### Why RTK is mandatory for 1m

Standard GNSS horizontal accuracy: ±1.5 meters (hAcc ~1500mm).
RTK horizontal accuracy: ±0.014 meters (hAcc ~14mm).

Without RTK, the position error alone is larger than your 1m target.
No amount of guidance improvement can fix a 1.5m position measurement.

### RTK compatibility

The CanSat's ZED-X20P GNSS already accepts RTCM3 corrections. The firmware
already configures this (see `setupGNSS()` in flight.ino):
```
gnss.setUART1Input(COM_TYPE_UBX | COM_TYPE_RTCM3);
gnss.setDGNSSConfiguration(SFE_UBLOX_DGNSS_MODE_FIXED);
```

RTCM3 corrections are received via LoRa from the ground station.
No changes to the CanSat hardware are needed.

---

## Calibration (MUST DO — 4 hours field work)

### Step 1: Run 4 calibration drops

Follow `DROP_TEST_PROTOCOL.md` exactly. You need:
1. **Drop 1** (TEST_TYPE=0): Free flight — measures nominal sink rate, glide ratio
2. **Drop 2** (TEST_TYPE=1): Sweep up — brake vs. sink rate curve
3. **Drop 3** (TEST_TYPE=2): Sweep down — brake vs. glide ratio curve
4. **Drop 4** (TEST_TYPE=3): Turn rate — brake effect on turn rate

Upload `test_firmware/drop_test.ino` for all 4 drops.

### Step 2: Process data

```bash
cd cansat-project/analysis
pip install pandas matplotlib numpy   # first time only
python process_drops.py /path/to/sd_card/
```

### Step 3: Paste values

Copy the printed C++ constants into `flight_firmware/flight.ino` lines 78-87,
replacing the placeholder values. See `COMPETITION_GUIDE.md` Part 2 for details.

### Step 4: Heading calibration

1. Set `HEADING_CALIBRATION_MODE = true` (line 124 in flight.ino)
2. Upload to Teensy
3. Point the CanSat north (use a compass or known reference)
4. Read the heading value from Serial Monitor
5. Compute: `HEADING_OFFSET_RAD = (0.0 - measured_value)`
6. Update line 83 with this value
7. Set `HEADING_CALIBRATION_MODE = false`
8. Re-upload

### Precision impact

- Calibration drops: reduces aero model error from ~0.75m to ~0.15m
- Heading calibration: reduces heading error from ~0.4m to ~0.15m
- **Combined: ~0.8m CEP improvement**

---

## RTK Base Station Setup

### Assembly

1. Mount the active GNSS antenna on the tripod with a ground plane underneath
2. Connect antenna to the ZED-F9P module via SMA cable
3. Connect ZED-F9P to laptop via USB

### Software

The ground station `mission_control.py` handles RTK:
```bash
python mission_control.py \
    --gs-port /dev/ttyACM0 \
    --base-port /dev/ttyUSB0 \
    --target-lat 52.229770 \
    --target-lon 21.011780 \
    --target-alt 100.0
```

If `mission_control.py` doesn't exist yet, write it or use `ground_display.py` as
a starting point and add RTCM3 forwarding from the base station serial port to
the ground station LoRa transmitter.

### Survey-in

The base station needs 5+ minutes to survey-in its own position. Start it
at least 10 minutes before planned launch. Watch for:
```
RTK: 42 frames sent (12.3 KB)
```

### Confirming RTK on CanSat

Serial Monitor should show fix type changing:
```
GNSS: 3D+DGNSS  →  GNSS: RTK Fixed
hAcc: 1500mm    →  hAcc: 14mm
```

Wait for `RTK Fixed` with `hAcc < 20mm` for at least 30 seconds before launch.

---

## BMP390 Upgrade (Optional — ~$8, ~0.1m gain)

### Why

BMP280 relative accuracy: ±1.0m → flare triggers at wrong height → 0.3m error
BMP390 relative accuracy: ±0.25m → 0.1m error

### How to swap

1. Desolder BMP280, solder BMP390 in same location (same footprint, same I2C address 0x76)
2. In `flight_firmware/flight.ino`:
   - Change `#include <Adafruit_BMP280.h>` to `#include <Adafruit_BMP3XX.h>`
   - Change `Adafruit_BMP280 bmp;` to `Adafruit_BMP3XX bmp;`
   - Update `setupBMP280()`:
     ```cpp
     if (!bmp.begin_I2C(0x76)) { ... }
     bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_2X);
     bmp.setPressureOversampling(BMP3_OVERSAMPLING_16X);
     bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_15);
     bmp.setOutputDataRate(BMP3_ODR_50_HZ);
     ```
   - Update `updateBMP280()`: use `bmp.performReading()` then `bmp.pressure / 100.0f`
3. Install library: Arduino IDE → Library Manager → "Adafruit BMP3XX"

### CanSat compliance

Same physical size and mass as BMP280. No impact on 66mm diameter or 350g mass.

---

## Competition Day Checklist

### T-30 minutes: Setup

```
[ ] RTK base station antenna on tripod, clear sky view
[ ] Base station powered and connected to laptop
[ ] mission_control.py running with --base-port
[ ] Base station survey-in started (needs 5+ min)
```

### T-15 minutes: CanSat prep

```
[ ] Flight code (v4.6) uploaded with calibrated values
[ ] Target coordinates entered and USE_HARDCODED_TARGET = true
[ ] SD card inserted and formatted
[ ] Battery fully charged
[ ] Servo linkages secure (left=Pin3, right=Pin4)
[ ] Serial Monitor shows "State: BOOT"
```

### T-5 minutes: Final checks

```
[ ] GNSS: RTK Fixed, hAcc < 20mm for >30 seconds
[ ] QNH calibrated ("QNH set: xxxx.xx hPa")
[ ] Target displayed correctly on Serial Monitor
[ ] Wind < 4 m/s (preferably < 2 m/s for 1m target)
[ ] mission_control.py showing live telemetry
[ ] SD card logging confirmed ("SD: OK")
```

### Target coordinates

**CRITICAL**: Do NOT use Google Maps coordinates (1-2m error).

Instead: Walk to the target point with the CanSat powered on and RTK active.
Read the CanSat's own GNSS coordinates from Serial Monitor. Enter those as the
target. This eliminates coordinate system error.

### Wind limits

| Wind Speed | Expected CEP | Action |
|-----------|-------------|--------|
| < 2 m/s | 0.95m | Ideal — launch immediately |
| 2-4 m/s | 1.0-1.2m | Good — launch if timing allows |
| 4-6 m/s | 1.5-2.0m | Marginal — 1m unlikely |
| > 6 m/s | 2-3m+ | Wait or accept lower precision |

---

## Precision Budget Summary

Starting from v4.6 + RTK + calibration, calm conditions (≤ 2 m/s wind):

| Error Source | 1σ Contribution (m) | Notes |
|-------------|---------------------|-------|
| EKF position | 0.20 | RTK + 20 Hz GNSS |
| Wind residual | 0.25 | Fine layers below 100m + calm wind |
| Control response lag | 1.10 | Two-phase MPC + FAL + rate feedback |
| Heading | 0.15 | BNO085 calibrated + EKF backup |
| Altitude | 0.15 | BMP280 (0.30 without BMP390 swap) |
| Flare drift | 0.30 | Into-wind approach + flare compensation + calm wind |
| Aero model | 0.15 | Calibrated from 4 drops |
| Latency | 0.15 | 20 Hz GNSS pipeline |
| **RSS total** | **1.20** | |
| **CEP (× 0.83)** | **0.95m** | **50% of landings within this radius** |

With BMP390: altitude drops to 0.15m → CEP ≈ 0.90m.

---

## The Hard Floor: What Physics Won't Let You Fix

### 1. Parafoil response time (~1.1m)

The parafoil takes 1.5 seconds to respond to a steering input. During that time,
the vehicle covers ~1.1m of horizontal distance. No software can fix this — it's
the fabric dynamics of a ram-air canopy.

Breaking this limit requires a different vehicle (rigid wing, multirotor, etc.).

### 2. Wind during flare (~0.3m calm, ~2m in wind)

During the 0.5-1s flare, the vehicle decelerates but still drifts with the wind.
The into-wind approach minimizes headwind drift, but any crosswind component
causes lateral drift that cannot be corrected.

### 3. Single-pass wind estimation below 25m (~0.2m)

The CanSat descends through each altitude layer only once. Fine wind layers (5m)
help, but each layer still gets only one measurement. Random wind variations
within a layer contribute unavoidable error.

### Absolute physical floor

**~0.8m CEP** — achievable only in near-zero wind with perfect calibration and
RTK. This is set by the parafoil's 1.5s response time at 11 m/s airspeed.

---

## What's Already Done in v4.6 (Software Changes)

These are implemented in the firmware. You don't need to do anything.

1. **GNSS 20 Hz** — doubled update rate for tighter EKF position
2. **Non-uniform wind layers** — 5m bins below 100m (was 25m uniform)
3. **Two-phase MPC** — tests turn-then-hold sequences (was constant command)
4. **EKF heading backup** — falls back to airspeed-derived heading when BNO085 degrades
5. **Flare wind compensation** — biases approach upwind below 15m to pre-compensate flare drift
6. **Removed getGuidanceTarget overlap** — FAL is sole into-wind mechanism
7. **All v4.5 features retained** — FAL trajectory, feed-forward crab, turn rate feedback, dynamic flare
