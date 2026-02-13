# AeroTrackNow Competition Guide

Step-by-step instructions for going from calibration drops to precision landing.

---

## Overview: What to Do and When

```
CALIBRATION DROPS (4 drops)          YOU ARE HERE
        |
        v
PROCESS DATA (run process_drops.py)  ~5 minutes
        |
        v
PLUG IN VALUES (edit flight.ino)     ~5 minutes
        |
        v
AUTONOMOUS TEST (Drop 5)            RECOMMENDED
        |
        v
COMPETITION DAY                      ~30 min setup
```

---

## Part 1: After the 4 Calibration Drops

### 1.1 Get the SD Card Data

1. Remove SD card from CanSat
2. Copy CSV files to your computer. They will be named like:
   ```
   drop_T0_12345.csv    (Drop 1: free flight, TEST_TYPE=0)
   drop_T1_23456.csv    (Drop 2: sweep up, TEST_TYPE=1)
   drop_T2_34567.csv    (Drop 3: sweep down, TEST_TYPE=2)
   drop_T3_45678.csv    (Drop 4: turn rate, TEST_TYPE=3)
   ```
3. Put all CSVs in one folder (e.g., `sd_data/`)

### 1.2 Run the Processing Script

```bash
cd cansat-project/analysis
pip install pandas matplotlib numpy    # first time only
python process_drops.py ../sd_data/
```

This reads ALL CSV files in the folder and outputs:
- Plots saved to `analysis/plots/`
- A block of C++ code printed to terminal

### 1.3 What the Output Looks Like

The script prints something like this at the end:

```
============================================================
COPY-PASTE INTO FLIGHT CODE
============================================================

// ===== Calibrated from drop tests =====
static constexpr float SINK_RATE_TABLE[] = {5.8f, 6.2f, 6.7f, 7.1f, 7.5f};
static constexpr float NOMINAL_SINK_RATE = 5.8f;
static constexpr float GLIDE_RATIO_TABLE[] = {1.85f, 1.72f, 1.58f, 1.41f, 1.25f};
static constexpr float PARAFOIL_GLIDE_RATIO = 1.85f;
static constexpr float TURN_RATE_SCALE_TABLE[] = {1.00f, 1.04f, 1.08f, 1.12f, 1.16f};
static constexpr float HEADING_OFFSET_RAD = -0.1234f;
static constexpr float STABLE_SINK_MIN = 4.8f;
static constexpr float STABLE_SINK_MAX = 6.8f;
```

### 1.4 Sanity Check the Values

Before proceeding, verify the numbers make sense:

| Value | Expected Range | Red Flag If... |
|-------|---------------|----------------|
| NOMINAL_SINK_RATE | 4.0 - 8.0 m/s | Below 3 or above 10 |
| PARAFOIL_GLIDE_RATIO | 1.0 - 3.0 | Below 0.5 or above 4.0 |
| SINK_RATE_TABLE | Increases left to right | Decreases (means more brake = slower sink, impossible) |
| GLIDE_RATIO_TABLE | Decreases left to right | Increases (more brake should reduce glide) |
| TURN_RATE_SCALE_TABLE | Close to 1.0 (0.5-2.0) | Negative or above 3.0 |
| HEADING_OFFSET_RAD | -0.5 to +0.5 | Above 1.0 (means IMU is very wrong) |
| STABLE_SINK_MIN/MAX | ~1.0 apart | Same value or inverted |

If sanity checks **FAIL**, check:
- Were all 4 drops completed without problems?
- Did the parafoil deploy correctly in each drop?
- Was there strong wind that contaminated measurements?
- Re-run specific drops if needed

---

## Part 2: Plug In the Values

### 2.1 Open the Flight Code

Open `flight_firmware/flight.ino` in Arduino IDE (or any editor).

### 2.2 Find the Calibration Section

Look for this block near the top of the file (lines 67-87):

```cpp
// =====================================================================
//  CALIBRATION VALUES — from process_drops.py output
// =====================================================================
```

### 2.3 Replace Each Line

Copy each line from the `process_drops.py` output and replace the corresponding line in `flight.ino`.

**Line 78** — Replace the SINK_RATE_TABLE:
```cpp
// BEFORE (default):
static constexpr float SINK_RATE_TABLE[]       = {5.5f, 5.9f, 6.4f, 6.9f, 7.2f};     // REPLACE
// AFTER (your values):
static constexpr float SINK_RATE_TABLE[]       = {5.8f, 6.2f, 6.7f, 7.1f, 7.5f};     // CALIBRATED
```

**Line 79** — Replace the GLIDE_RATIO_TABLE:
```cpp
// BEFORE:
static constexpr float GLIDE_RATIO_TABLE[]     = {2.0f, 1.9f, 1.7f, 1.55f, 1.4f};     // REPLACE
// AFTER:
static constexpr float GLIDE_RATIO_TABLE[]     = {1.85f, 1.72f, 1.58f, 1.41f, 1.25f}; // CALIBRATED
```

**Line 80** — Replace the TURN_RATE_SCALE_TABLE:
```cpp
// BEFORE:
static constexpr float TURN_RATE_SCALE_TABLE[] = {1.0f, 1.05f, 1.1f, 1.15f, 1.2f};    // REPLACE
// AFTER:
static constexpr float TURN_RATE_SCALE_TABLE[] = {1.00f, 1.04f, 1.08f, 1.12f, 1.16f}; // CALIBRATED
```

**Line 81** — Replace NOMINAL_SINK_RATE:
```cpp
static constexpr float NOMINAL_SINK_RATE       = 5.8f;     // CALIBRATED
```

**Line 82** — Replace PARAFOIL_GLIDE_RATIO:
```cpp
static constexpr float PARAFOIL_GLIDE_RATIO    = 1.85f;    // CALIBRATED
```

**Line 83** — Replace HEADING_OFFSET_RAD:
```cpp
static constexpr float HEADING_OFFSET_RAD      = -0.1234f; // CALIBRATED
```

**Lines 86-87** — Replace stability thresholds:
```cpp
static constexpr float STABLE_SINK_MIN = 4.8f;   // CALIBRATED
static constexpr float STABLE_SINK_MAX = 6.8f;   // CALIBRATED
```

### 2.4 Verify: Count the Array Sizes

Each table must have exactly **5 values** (matching the 5 brake levels 0%, 25%, 50%, 75%, 100%):

```
SINK_RATE_TABLE:       5 values?  [ ]
GLIDE_RATIO_TABLE:     5 values?  [ ]
TURN_RATE_SCALE_TABLE: 5 values?  [ ]
```

---

## Part 3: Set the Target Coordinates

### 3.1 Find Your Target GPS Coordinates

Methods (pick one):
- **Google Maps**: Right-click the exact landing spot, click the coordinates to copy
- **On-site GNSS**: Stand on the target with CanSat powered on, read coordinates from Serial Monitor
- **Competition organizers**: They may provide exact coordinates

You need three numbers:
- **Latitude** in decimal degrees (e.g., `52.229770`)
- **Longitude** in decimal degrees (e.g., `21.011780`)
- **Altitude MSL** in meters (e.g., `100.0`)

### 3.2 Get Target Altitude

The altitude must be **meters above Mean Sea Level (MSL)**, not above the ground.

To find it:
1. Google Earth: hover over the target point, read "elev" at the bottom
2. Or at the field: power on CanSat, wait for 3D fix, read `gnss_alt_m` from Serial Monitor
3. Or use an altitude lookup website with your lat/lon

### 3.3 Enter Coordinates in Flight Code

Open `flight_firmware/flight.ino` and find the TARGET section (lines 55-64):

```cpp
// =====================================================================
//  TARGET COORDINATES — SET BEFORE EVERY FLIGHT
// =====================================================================
```

Replace lines 61-64:
```cpp
static constexpr double HARDCODED_TARGET_LAT = 52.229770;   // YOUR latitude
static constexpr double HARDCODED_TARGET_LON = 21.011780;   // YOUR longitude
static constexpr double HARDCODED_TARGET_ALT = 100.0;       // YOUR altitude MSL
static constexpr bool   USE_HARDCODED_TARGET = true;        // CHANGE false -> true
```

**IMPORTANT**: Change `USE_HARDCODED_TARGET` from `false` to `true` or the CanSat will wait for a LoRa target packet instead.

### 3.4 Alternative: Send Target via Ground Station

If you prefer not to hardcode (or want to change target without re-uploading):
1. Leave `USE_HARDCODED_TARGET = false`
2. Pass coordinates to `mission_control.py` (see Part 4)
3. The ground station sends target via LoRa before launch

**Recommendation**: Do BOTH. Hardcode as primary, ground station as backup/override.

---

## Part 4: Competition Day Setup

### 4.1 Equipment Checklist

```
[ ] CanSat with flight code uploaded
[ ] Ground station Teensy (USB cable)
[ ] Laptop with Python + pyserial installed
[ ] RTK base station GNSS module (optional but recommended)
[ ] USB cables for both serial devices
[ ] SD card in CanSat (formatted, working)
[ ] Battery fully charged
[ ] Parachute/parafoil packed correctly
[ ] Servo linkages checked (left=Pin3, right=Pin4)
```

### 4.2 Upload Flight Code

1. Open `flight_firmware/flight.ino` in Arduino IDE
2. Board: Teensy 4.0
3. USB Type: Serial
4. Verify (compile) — should compile with 0 errors
5. Upload to CanSat Teensy
6. Open Serial Monitor (115200 baud)
7. You should see:
   ```
   =============================================
     AeroTrackNow Flight Firmware v4.0
   =============================================
     State: BOOT
     Target: hardcoded 52.229770, 21.011780 (alt 100.0m)
     Calibration: sink=5.8 glide=1.85 heading_offset=-0.12rad
     Waiting for GNSS fix...
   ```

### 4.3 Verify GNSS Fix

Wait until Serial Monitor shows:
```
  GNSS: 3D fix | Sats: 12 | hAcc: 1500mm
  QNH calibration: averaging... (3/5)
```

Then:
```
  QNH set: 1013.25 hPa from 5 GNSS samples
  Baro alt: 101.2 m MSL
```

If it says "No fix" after 60 seconds:
- Check antenna has clear sky view
- Check GNSS wiring (Serial5, pins 20/21)

### 4.4 Find Your Serial Ports

Plug in ground station Teensy and (optionally) RTK base station.

**Linux:**
```bash
ls /dev/ttyACM* /dev/ttyUSB*
# Ground station Teensy: usually /dev/ttyACM0
# RTK base station:      usually /dev/ttyUSB0
```

**Windows:**
- Open Device Manager -> Ports (COM & LPT)
- Ground station Teensy: COMx
- RTK base station: COMy

### 4.5 Start Mission Control

**With RTK base station:**
```bash
cd cansat-project/ground_station
python mission_control.py \
    --gs-port /dev/ttyACM0 \
    --base-port /dev/ttyUSB0 \
    --target-lat 52.229770 \
    --target-lon 21.011780 \
    --target-alt 100.0
```

**Without RTK (telemetry + target only):**
```bash
python mission_control.py \
    --gs-port /dev/ttyACM0 \
    --target-lat 52.229770 \
    --target-lon 21.011780 \
    --target-alt 100.0
```

You should see:
```
=======================================================
   AeroTrackNow Mission Control
=======================================================
  GS port: /dev/ttyACM0  Base port: /dev/ttyUSB0
  Target:  52.229770°N, 21.011780°E, 100.0m MSL
  Sending TargetPacket... (waiting for flight to confirm)
```

### 4.6 RTK Base Station Setup (Optional)

If using RTK for centimeter-level landing precision:

1. Place base station GNSS antenna on a tripod with clear sky view
2. Let it survey-in for at least 5 minutes (or use fixed position)
3. Connect to laptop via USB
4. The `--base-port` flag in mission_control.py handles everything automatically
5. Watch the display for RTK status:
   ```
   RTK: 42 frames sent (12.3 KB)
   ```

When the CanSat receives enough corrections, its fix type changes:
```
GNSS: 3D+DGNSS  ->  GNSS: RTK Fixed
hAcc: 1500mm     ->  hAcc: 14mm
```

### 4.7 Pre-Launch Checks

Before handing off the CanSat for launch:

```
[ ] Serial Monitor shows "State: BOOT" (not ERROR)
[ ] GNSS has 3D fix (ideally RTK Fixed or RTK Float)
[ ] QNH is calibrated ("QNH set: xxxx.xx hPa")
[ ] Target coordinates displayed correctly
[ ] mission_control.py running and showing telemetry
[ ] SD card logging (Serial Monitor shows "SD: OK")
[ ] Battery voltage OK
[ ] Servos move on power-up self-test (you hear them twitch)
```

---

## Part 5: During Flight

### 5.1 State Machine — What to Watch

The display shows the current state. Here is the expected sequence:

```
BOOT              CanSat powered on, initializing, waiting for GNSS fix
  |               (if USE_HARDCODED_TARGET=true, target set immediately)
  v
WAIT_DROP         Waiting for drop detection
  |               (accelerometer free-fall or altitude change > 50m)
  v
WAIT_STABLE       Parafoil deploying, waiting for stable descent
  |               (sink rate between STABLE_SINK_MIN and STABLE_SINK_MAX)
  |               (15s relaxed timeout, 20s hard timeout)
  v
GUIDED            MPC guidance, steering toward target
  |               (altitude > 50m AGL)
  v
FINAL_APPROACH    Heading-hold controller, refining approach
  |               (altitude 30-50m AGL)
  v
TERMINAL          Cross-track EKF controller, final corrections
  |               (altitude 3-30m AGL)
  v
FLARE             Both brakes pulled 70%, slowing descent
  |               (altitude 1-3m AGL)
  v
TERMINAL_LAND     Servos neutral, free descent
  |               (altitude < 1m AGL)
  v
LANDED            Motion stopped, logging continues
```

### 5.2 What to Monitor

On the mission_control.py display, watch for:

**Good signs:**
- State transitions happening at correct altitudes
- Predicted landing error decreasing over time
- Heading pointing toward target
- Wind estimate stable (not jumping wildly)
- RTK Fixed maintained (if using RTK)

**Warning signs:**
- State stuck on WAIT_DROP (CanSat not detecting the drop)
- State stuck on WAIT_STABLE (parafoil deployment problem)
- Predicted landing error increasing (wind estimation wrong, or servo direction reversed)
- Speed > 15 m/s (abnormal, possible deployment failure)
- No telemetry packets (LoRa link lost)

### 5.3 You Cannot Intervene

Once launched, the CanSat is fully autonomous. There is no manual override. The ground station only receives telemetry — it cannot send commands after the target is set.

This is by design: at 2km altitude, the LoRa link may be intermittent, and the CanSat must be able to operate independently.

---

## Part 6: After Landing

### 6.1 Retrieve the CanSat

1. Note the landing position from the last telemetry packet
2. Walk to the predicted location
3. Retrieve the CanSat

### 6.2 Measure Landing Accuracy

1. Measure distance from the CanSat to the target center
2. Record it for your team log

### 6.3 Retrieve SD Card Data

The SD card contains the full flight log:

```bash
# Copy the log file
cp /path/to/sd_card/flight_*.csv analysis/

# The log has these columns:
# time_ms, lat_e7, lon_e7, alt_m, baro_alt_m, sink_rate, speed,
# heading_deg, servo_L, servo_R, pred_lat, pred_lon, wind_n, wind_e,
# state, heading_offset_mrad, hacc_mm
```

### 6.4 Post-Flight Analysis

You can use the same `process_drops.py` infrastructure to plot the flight data. Or just load the CSV in a spreadsheet:

Key things to check:
- Did the state machine transition at the right altitudes?
- Was the wind estimate accurate? (compare early vs late estimates)
- Did the predicted landing converge to the actual landing spot?
- How much heading offset correction was applied?

---

## Part 7: Troubleshooting

### Problem: CanSat doesn't detect the drop

Possible causes:
1. Accelerometer not working -> Check BNO085 I2C connection
2. Gentle release (no free-fall) -> The altitude backup (50m change) should catch it
3. Timer fallback disabled -> The 20s hard timeout in WAIT_FOR_STABLE_DESCENT should handle this

If it happens repeatedly, you can add a timer fallback by modifying `TIMER_FALLBACK_MS` (set to e.g., 30000 for 30 seconds).

### Problem: Parafoil doesn't stabilize (stuck in WAIT_STABLE)

Possible causes:
1. Sink rate outside STABLE_SINK_MIN/MAX range -> Check calibration values
2. Parafoil didn't deploy -> Mechanical issue
3. Very turbulent conditions -> The 20s hard timeout will force transition

### Problem: CanSat flies away from target

Possible causes:
1. **Servo direction reversed** -> Most common! If left servo pulls right brake, the CanSat will steer in the opposite direction. Fix: swap the `+` to `-` in the `setServosNormalized()` function, or physically swap the servo cables.
2. Heading offset wrong -> Check HEADING_OFFSET_RAD sign
3. Target coordinates wrong -> Double-check lat/lon (common to swap them)
4. Wind estimation wrong -> Check if wind layer data looks reasonable in SD log

### Problem: No telemetry on ground station

1. Check LoRa antenna connected on both CanSat and ground station
2. Check ground station Teensy is powered (LED on)
3. Check correct serial port in mission_control.py
4. Check baud rate is 115200
5. Try running `ground_display.py` as a simpler test

### Problem: RTK corrections not reaching CanSat

1. Check base station has a fix (LED blinking)
2. Check `--base-port` is correct
3. Watch mission_control.py display for "RTK: X frames sent"
4. If frames are being sent but CanSat doesn't get RTK fix:
   - LoRa range might be exceeded
   - Base station might not be surveyed-in yet (needs 5+ min)

### Problem: Landing error > 5 meters

After analyzing the SD data:
1. Check wind estimation: if wind changed dramatically at low altitude, the prediction couldn't adapt
2. Check state transitions: if FINAL_APPROACH or TERMINAL didn't activate, guidance stopped too early
3. Check heading accuracy: if heading offset is >20 degrees, the CanSat was aiming wrong
4. Consider re-running calibration drops in conditions closer to competition conditions

---

## Part 8: Drop 5 — Autonomous Guidance Test

**STRONGLY RECOMMENDED** before competition.

After plugging in calibration values from the 4 drops, do one test drop with the full flight code to verify everything works end-to-end.

### 8.1 Setup

1. Upload `flight_firmware/flight.ino` with calibrated values and target coordinates
2. Start `mission_control.py` on your laptop
3. Set a target on an open field
4. Drop from 500-1000m (doesn't need to be full altitude — saves time and battery)

### 8.2 What to Verify

- [ ] Drop detection works (transitions to WAIT_STABLE within 5s)
- [ ] Stable descent detected (transitions to GUIDED within 20s)
- [ ] CanSat steers TOWARD the target (not away)
- [ ] Predicted landing error decreases during descent
- [ ] State transitions happen at correct altitudes
- [ ] Servos are responding (check SD log for non-zero servo commands)
- [ ] Landing detection works (transitions to LANDED after touchdown)

### 8.3 Interpreting Results

| Landing Error | Verdict | Action |
|--------------|---------|--------|
| < 5 m | Excellent | Ready for competition |
| 5 - 15 m | Good | Check heading offset, consider re-calibrating |
| 15 - 50 m | Needs work | Check servo direction, wind estimation, heading offset |
| > 50 m | Something wrong | Likely servo direction reversed or target coordinates wrong |
| Flew away | Critical issue | Servo direction definitely reversed, or heading offset ~180 degrees |

### 8.4 Common Fix: Servo Direction

If the CanSat flies away from the target, the #1 most likely cause is reversed servo direction. To fix:

In `flight_firmware/flight.ino`, find the `setServosNormalized()` function and change:
```cpp
// If left pull makes it turn RIGHT (should turn LEFT), swap the sign:
int left_us  = SERVO_NEUTRAL_US - (int)(left  * SERVO_RANGE_US);  // was +, now -
int right_us = SERVO_NEUTRAL_US + (int)(right * SERVO_RANGE_US);  // was -, now +
```

Or simply swap the servo cables on Pin 3 and Pin 4.

---

## Quick Reference Card

### Files

| File | Purpose |
|------|---------|
| `flight_firmware/flight.ino` | Main flight code — upload to CanSat Teensy |
| `ground_station/mission_control.py` | Ground station — run on laptop during flight |
| `test_firmware/drop_test.ino` | Calibration test code — upload for Drops 1-4 |
| `analysis/process_drops.py` | Processes SD card data into calibration values |
| `ground_station/ground_display.py` | Simple telemetry display (backup) |

### Calibration Values (lines 78-87 in flight.ino)

| Line | Constant | What It Is | Comes From |
|------|----------|-----------|------------|
| 78 | SINK_RATE_TABLE[] | Sink rate at 5 brake levels | Drops 1+2 |
| 79 | GLIDE_RATIO_TABLE[] | Glide ratio at 5 brake levels | Drops 1+2 |
| 80 | TURN_RATE_SCALE_TABLE[] | Turn rate effect of braking | Drop 4 |
| 81 | NOMINAL_SINK_RATE | Sink rate at 0% brake | Drop 1 |
| 82 | PARAFOIL_GLIDE_RATIO | Glide ratio at 0% brake | Drop 1 |
| 83 | HEADING_OFFSET_RAD | IMU-to-GNSS heading correction | Drop 1 |
| 86 | STABLE_SINK_MIN | Lower bound for descent detection | Computed |
| 87 | STABLE_SINK_MAX | Upper bound for descent detection | Computed |

### Target Coordinates (lines 61-64 in flight.ino)

| Line | Constant | What It Is |
|------|----------|-----------|
| 61 | HARDCODED_TARGET_LAT | Target latitude (decimal degrees) |
| 62 | HARDCODED_TARGET_LON | Target longitude (decimal degrees) |
| 63 | HARDCODED_TARGET_ALT | Target altitude MSL (meters) |
| 64 | USE_HARDCODED_TARGET | Set to `true` to use these coords |

### Mission Control Commands

```bash
# Full setup (RTK + target + telemetry):
python mission_control.py --gs-port /dev/ttyACM0 --base-port /dev/ttyUSB0 \
    --target-lat 52.229770 --target-lon 21.011780 --target-alt 100.0

# Without RTK:
python mission_control.py --gs-port /dev/ttyACM0 \
    --target-lat 52.229770 --target-lon 21.011780 --target-alt 100.0
```
