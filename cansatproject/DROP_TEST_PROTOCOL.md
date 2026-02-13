# AeroTrackNow CanSat — Drop Test Protocol

**Date:** February 2026
**Version:** 2.0 (RTK)
**Purpose:** Collect calibration data for autonomous flight parameters
**Location:** Warsaw, Poland area

---

## How to Use This Document

This protocol is designed so that **someone with zero experience** can follow it
from start to finish and successfully complete all four drop tests. Every step
explains **WHY** it matters, shows the **exact expected output**, and tells you
**what to do if something goes wrong**.

Read each step fully before doing it. Do not skip steps. Do not improvise.
If something unexpected happens, go to [Part 5: Troubleshooting](#part-5-troubleshooting).

---

## Table of Contents

- [Part 0: Understanding the System](#part-0-understanding-the-system)
- [Part 1: Night-Before Preparation](#part-1-night-before-preparation)
- [Part 2: Field Setup — Base Station + Ground Station + RTK](#part-2-field-setup)
- [Part 3: Drop Procedures](#part-3-drop-procedures)
- [Part 4: Post-Flight Data Processing](#part-4-post-flight-data-processing)
- [Part 5: Troubleshooting](#part-5-troubleshooting)

---

# Part 0: Understanding the System

> **WHY read this?** If you understand what each piece does, you can diagnose
> problems in the field instead of staring at a screen hoping someone knows what
> to do.

## What is the CanSat?

The CanSat is a small autonomous vehicle that descends under a parafoil (like a
parachute you can steer). It has sensors, a computer, and servos that pull the
parafoil's brake lines to steer toward a target. But first, we need to know
**how** the parafoil behaves — how fast it sinks, how fast it turns, how much
braking slows it down. That's what these drop tests measure.

## The Hardware

```
┌─────────────────────────────────────────────────┐
│                  CanSat (Flight Unit)            │
│                                                 │
│  ┌──────────┐  ┌──────────┐  ┌──────────┐      │
│  │ ZED-X20P │  │ BMP280   │  │ BNO085   │      │
│  │ GNSS     │  │ Barometer│  │ IMU      │      │
│  │          │  │          │  │          │      │
│  │ Where    │  │ How high │  │ Which    │      │
│  │ am I?    │  │ am I?    │  │ way am I │      │
│  │ (lat/lon)│  │ (meters) │  │ facing?  │      │
│  └────┬─────┘  └────┬─────┘  └────┬─────┘      │
│       │ Serial5     │ I2C         │ I2C         │
│       │ (38400)     │ (0x76)      │ (0x4A)      │
│       │             │             │             │
│  ┌────┴─────────────┴─────────────┴─────┐       │
│  │           Teensy 4.0                  │       │
│  │         (main computer)               │       │
│  └──┬────────────┬────────────┬─────────┘       │
│     │            │            │                  │
│  ┌──┴──┐    ┌───┴───┐   ┌───┴───┐              │
│  │SX1262│    │ SD    │   │Servos │              │
│  │LoRa  │    │ Card  │   │L + R  │              │
│  │radio │    │       │   │       │              │
│  │      │    │ Saves │   │ Pull  │              │
│  │Sends │    │ ALL   │   │brake  │              │
│  │data  │    │ data  │   │lines  │              │
│  │to us │    │ @20Hz │   │       │              │
│  └──────┘    └───────┘   └───────┘              │
└─────────────────────────────────────────────────┘
```

### What each sensor does

| Sensor | Type | What it measures | Why we need it | Connection |
|--------|------|-----------------|----------------|------------|
| **ZED-X20P** | GNSS receiver | Latitude, longitude, altitude | Know where the CanSat is and where it's going | Serial5 (pins 21/20), 38400 baud |
| **BMP280** | Barometer | Air pressure, temperature | Calculate altitude (more precise than GNSS for height) | I2C (pins 18/19), address 0x76 |
| **BNO085** | IMU (compass + accel) | Heading direction, acceleration | Know which way CanSat faces; detect free-fall for drop | I2C (pins 18/19), address 0x4A |
| **SX1262** | LoRa radio | Sends/receives data wirelessly | Live telemetry to ground; receive RTK corrections | SPI (CS=10, DIO1=7, RST=8) |
| **SD card** | Storage | Records all data at 20 Hz | Full-resolution data for analysis (LoRa only sends 1 Hz) | SPI (CS=23) |
| **Servos** | Actuators | Pull left/right brake lines | Control the parafoil during test sequences | PWM (pins 3 and 4) |

### What is RTK and why do we need it?

Standard GNSS (GPS) gives you position accurate to about **2 meters**. That's
fine for driving a car, but we want to land within **1 meter** of a target. To
do that, we use **RTK (Real-Time Kinematic)** corrections.

**How RTK works:**
1. A **base station** GNSS sits on the ground at a known, fixed position
2. It receives the same satellite signals as the flight GNSS
3. It calculates **correction data** (what errors the satellites are introducing)
4. It sends these corrections to the flight GNSS via LoRa radio
5. The flight GNSS applies the corrections and gets **2-centimeter accuracy**

**What changes with RTK:**
- GNSS fix type goes from **3** (standard 3D fix) to **5** (RTK Fixed)
- Horizontal accuracy goes from **~2000 mm** to **~15-50 mm**
- This precision matters for calibrating our guidance algorithms

### What does the test firmware do?

The **test firmware** is different from the **flight firmware**. It does NOT try
to guide the parafoil to a target. Instead, it:

1. **WAITING state**: Sits on the ground (or on the drone), logging data, waiting for drop
2. **Drop detection**: Senses free-fall (accelerometer < 3 m/s² for 5 consecutive readings)
3. **DESCENDING state**: Runs a pre-programmed servo sequence and logs everything
4. **LANDED state**: Stops logging, closes the file

There are 4 test types, one per drop:

| TEST_TYPE | Name | What it does | What we learn |
|-----------|------|-------------|---------------|
| **0** | FREE_FLIGHT | Servos stay neutral (no braking) | Baseline sink rate, glide ratio, heading offset |
| **1** | SWEEP_UP | 0%→25%→50%→75%→100% brake, 60s each | Sink rate and glide ratio at each brake level |
| **2** | SWEEP_DOWN | 100%→75%→50%→25%→0% brake, 60s each | Same data, reversed — checks consistency |
| **3** | TURN_RATE | Left 100%, Right 100%, Left 50%, Right 50% | How fast the parafoil turns at each brake level |

## The Ground Equipment

```
┌─────────────────────────────────────────────────────────┐
│                    LAPTOP                                │
│                                                         │
│   ┌─────────┐                  ┌─────────┐              │
│   │USB Port │ ←── reads ──── │USB Port │              │
│   │   "A"   │     RTCM3      │   "B"   │              │
│   │         │ ────writes────► │         │              │
│   │         │   RTCM+0x02    │         │ ←── reads    │
│   └────┬────┘                 └────┬────┘    telemetry │
│        │                          │                     │
│   rtk_relay.py handles BOTH ports                       │
│   (RTCM forwarding + telemetry display)                 │
└────────┼──────────────────────────┼─────────────────────┘
         │ USB cable                │ USB cable
    ┌────┴────────┐           ┌────┴────────────┐
    │ ArduSimple  │           │ Ground Station  │
    │ simpleRTK4  │           │ Teensy          │
    │ Optimum     │           │                 │
    │             │           │ ┌─────┐ ┌─────┐│
    │ ┌────────┐  │           │ │SX1262│ │ USB ││
    │ │ZED-X20P│  │           │ │LoRa │ │     ││
    │ │ (base) │  │           │ │     │ │     ││
    │ └────────┘  │           │ └──┬──┘ └─────┘│
    │             │           │    │   Yagi     │
    │  Outputs    │           │    │  antenna   │
    │  RTCM3      │           └────┼────────────┘
    │  corrections│                │
    │  via USB    │                │ LoRa 433 MHz
    └─────────────┘                │ (bidirectional)
                                   │
         2x Li-Ion 8.4V           │
         + step-down              │
         converter                │
                              ┌───┴────────────┐
                              │  Flight CanSat  │
                              │  (in the air)   │
                              └────────────────┘
```

---

# Part 1: Night-Before Preparation

> **WHY do this tonight?** Installing software and configuring hardware in the
> field is stressful, slow, and error-prone. Doing it tonight means tomorrow you
> only need to set up, fly, and collect data.

## Step 1.1: Install Software

### Arduino IDE + Teensy Support

> **WHY?** The Arduino IDE compiles and uploads the test firmware to the Teensy.
> Without it, you cannot program the flight computer.

1. Install Arduino IDE 2.x from https://www.arduino.cc/en/software
2. Install Teensy board support:
   - Open Arduino IDE
   - Go to **File → Preferences**
   - In "Additional Boards Manager URLs", add:
     ```
     https://www.pjrc.com/teensy/package_teensy_index.json
     ```
   - Click OK
   - Go to **Tools → Board → Boards Manager**
   - Search "Teensy" and install **Teensyduino**

### Arduino Libraries

> **WHY?** These libraries let our code talk to the sensors and radio. Without
> them, the firmware won't compile.

Open Arduino IDE. Go to **Sketch → Include Library → Manage Libraries**.
Search for and install each one:

| Library | Author | Search term | What it's for |
|---------|--------|------------|---------------|
| RadioLib | Jan Gromes | "RadioLib" | SX1262 LoRa radio |
| SparkFun u-blox GNSS Arduino Library | SparkFun | "SparkFun u-blox" | ZED-X20P GNSS |
| Adafruit BMP280 Library | Adafruit | "Adafruit BMP280" | Barometer |
| Adafruit BNO08x | Adafruit | "Adafruit BNO08x" | IMU/compass |

After installing all four, verify by clicking **Sketch → Include Library** —
you should see all four in the list under "Contributed Libraries".

### Python Packages

> **WHY?** Python scripts display live telemetry, relay RTK corrections, and
> process drop test data after the flight.

Open a terminal (Command Prompt on Windows, Terminal on Linux):

```
pip install pandas matplotlib numpy pyserial
```

If that fails, try:
```
pip3 install pandas matplotlib numpy pyserial
```

**Verify it worked:**
```
python -c "import pandas; import matplotlib; import numpy; import serial; print('All packages OK')"
```

You should see exactly:
```
All packages OK
```

If you see `ModuleNotFoundError`, the install failed. Try `pip3` instead of `pip`.

### u-center 2

> **WHY?** u-center 2 configures the base station GNSS to output RTCM3
> correction data. Without this, there are no RTK corrections. You MUST use
> u-center 2 (not classic u-center) because the ZED-X20P is a generation 10
> receiver (F10 chipset).

1. Go to https://www.u-blox.com/en/product/u-center
2. Download **u-center 2** (NOT "u-center" — that's the old version)
3. Install it (Windows only — if you're on Linux, you'll need a Windows machine or VM for this step)

## Step 1.2: Format the SD Card

> **WHY?** The Teensy writes data to the SD card during flight. If the card is
> formatted wrong (exFAT, NTFS), the write will silently fail and you lose all
> your data.

1. Insert SD card into laptop
2. Format as **FAT32** (not exFAT, not NTFS):
   - **Windows:** Right-click in File Explorer → Format → File system: FAT32 → Start
   - **Linux:** `sudo mkfs.vfat -F 32 /dev/sdX1` (replace sdX1 with your device)
3. Eject safely
4. Label it "DROP TEST"

## Step 1.3: Configure the Base Station GNSS

> **WHY?** The ArduSimple board with ZED-X20P needs to be told to (a) determine
> its own position via survey-in, and (b) output RTCM3 correction messages on
> USB. By default, it only outputs UBX/NMEA navigation messages, which are
> useless for RTK corrections.

### Connect the base station to your laptop

1. Connect the ArduSimple simpleRTK4 Optimum to your laptop via USB
2. Power it (USB provides enough power for configuration)
3. Open u-center 2
4. Click the **Connect** icon (top-left plug icon)
5. Select the COM port for the ArduSimple
   - It usually shows as "u-blox GNSS receiver" in Device Manager
   - If unsure, unplug the ArduSimple, note which ports exist, plug it back in,
     note the new port — that's the one
6. Set baud rate to **115200** and click Connect

**Expected:** u-center 2 shows satellite view and position data. The "Fix"
indicator should show "3D Fix" or "No Fix" (No Fix is OK — we're configuring,
not navigating yet).

### Enable RTCM3 output on USB

> **WHY?** By default, the receiver outputs UBX and NMEA messages. We need it to
> output RTCM3 messages, which contain the correction data for RTK.

1. In u-center 2, go to **Device → Ports** (or **Configuration → Ports**)
2. Find the **USB** port configuration
3. Under "Protocol out", enable **RTCM3** (check the box)
4. You can disable NMEA output (uncheck it) to reduce unnecessary traffic
5. Click **Send** or **Apply**

### Set RTCM message rates

> **WHY?** Not all RTCM messages are needed, and some are too large for our LoRa
> radio (max 255 bytes per packet). We use MSM4 messages which are smaller than
> MSM7 but still provide enough data for centimeter-level RTK.

Go to **Configuration → Messages** (or **Device → Messages**).

Enable these RTCM messages with these rates:

| Message | Description | Rate | Set to |
|---------|------------|------|--------|
| **RTCM 1005** | Station position (ARP) | Every 5 seconds | 5 |
| **RTCM 1074** | GPS MSM4 observations | Every 1 second | 1 |
| **RTCM 1084** | GLONASS MSM4 observations | Every 1 second | 1 |
| **RTCM 1094** | Galileo MSM4 observations | Every 1 second | 1 |
| **RTCM 1124** | BeiDou MSM4 observations | Every 1 second | 1 |
| **RTCM 1230** | GLONASS code-phase biases | Every 5 seconds | 5 |

**DO NOT enable these** (they are too large for LoRa):
- RTCM 1077 (GPS MSM7) — can be >254 bytes
- RTCM 1087 (GLONASS MSM7) — can be >254 bytes
- RTCM 1097 (Galileo MSM7) — can be >254 bytes
- RTCM 1127 (BeiDou MSM7) — can be >254 bytes

### Configure survey-in

> **WHY?** The base station needs to know its own position very precisely before
> it can calculate corrections. Survey-in averages its position over time to get
> an accurate fix. Once complete, it starts outputting RTCM3 corrections.

1. Go to **Configuration → Timing Mode** (or **Configuration → TMODE3**)
2. Set mode to **Survey-in**
3. Set minimum observation time: **60 seconds**
4. Set required 3D accuracy: **2.0 meters**
5. Click **Send** or **Apply**

### Save configuration to flash

> **WHY?** Without saving, all your settings are lost when you unplug the
> ArduSimple. Saving to flash means it remembers the configuration permanently.

1. Go to **Configuration → Save** (or **Device → Save Configuration**)
2. Select **BBR + Flash** (both)
3. Click **Save**
4. Wait for confirmation message

### Verify the configuration

1. Keep the ArduSimple connected
2. Place it near a window or outdoors (it needs satellites for survey-in)
3. In u-center 2, watch the **Survey-in** status:
   - It will show "Survey-in in progress" with a countdown timer
   - After 60+ seconds (and <2.0m accuracy achieved), it shows "Survey-in valid"
4. Once survey-in is valid, check the **Messages** view:
   - You should see RTCM messages being generated (1074, 1084, 1094, 1124, etc.)
   - If you see these messages, the base station is configured correctly

**If survey-in won't complete:**
- Move the antenna to a better sky view (rooftop or open field)
- Lower the accuracy requirement to 5.0 meters
- Increase the minimum time to 120 seconds
- Wait longer — indoors or with poor sky view, it can take 10+ minutes

## Step 1.4: Verify Test Firmware Compiles and Uploads

> **WHY?** If the firmware doesn't compile, you can't do anything tomorrow.
> Finding compilation errors tonight is much better than finding them in the
> field.

1. Open Arduino IDE
2. Go to **File → Open** and navigate to:
   ```
   cansat-project/test_firmware/drop_test.ino
   ```
3. Select board: **Tools → Board → Teensy 4.0**
4. Click the **checkmark** button (Verify/Compile) — NOT the arrow (Upload)
5. Wait for compilation. You should see:
   ```
   Done compiling.
   ```
   with no red error messages.
6. If you get errors about missing libraries, go back to Step 1.1

### Upload to Teensy

1. Connect the Teensy 4.0 (flight unit) via USB-C
2. In Arduino IDE: **Tools → Port** → Select the Teensy port
   - **Windows:** Something like `COM3` or `COM4`
   - **Linux:** Something like `/dev/ttyACM0`
3. Make sure `TEST_TYPE` is set to `0` at the top of `drop_test.ino` (line 28):
   ```cpp
   static constexpr int TEST_TYPE = 0;  // 0=free, 1=sweep_up, 2=sweep_down, 3=turn_rate
   ```
4. Click the **arrow** button (Upload)
5. Open **Serial Monitor**: **Tools → Serial Monitor**
6. Set baud rate to **115200** (dropdown in bottom-right of Serial Monitor)
7. You should see:

```
=============================================
  AeroTrackNow Drop Test Firmware v1.1 (RTK)
=============================================
  Test type: 0 (FREE_FLIGHT)
  Timer fallback: DISABLED (free-fall only)
  Deploy delay: 5000 ms
---------------------------------------------
Initializing sensors...
  BMP280 OK
  BNO085 OK
  GNSS OK (RTCM3 input enabled)
  LoRa OK
Initializing SD card...
  SD OK — logging to: drop_T0_XXXXX.csv
=============================================
READY — Waiting for drop detection...
  (Free-fall accel < 3.0 m/s²)
=============================================
```

**What each line means:**
- `v1.1 (RTK)` — Confirms you have the RTK-enabled firmware
- `GNSS OK (RTCM3 input enabled)` — GNSS is configured to accept RTK corrections
- `SD OK — logging to: drop_T0_XXXXX.csv` — SD card is working, file created

**If you see errors:**
- `ERROR: BMP280 not found at 0x76!` → Check I2C wiring (SDA=pin 18, SCL=pin 19)
- `ERROR: BNO085 not found at 0x4A!` → Check I2C wiring, try power cycle
- `ERROR: GNSS not found on Serial5!` → Check Serial5 wiring (RX=pin 21, TX=pin 20)
- `ERROR: LoRa init failed` → Check SPI wiring (CS=10, DIO1=7, RST=8)
- `ERROR: SD init failed!` → Format SD card as FAT32, check CS=pin 23

### Verify status readings

After 5-10 seconds, the Serial Monitor will print status lines every second:

```
--------------------------------------------
State: WAITING | Test: FREE_FLIGHT | Phase: -1
GNSS: fix=0(No fix) sats=0 hacc=9999mm lat=0.000000 lon=0.000000 alt=0.0 m
Baro: 1013.2 hPa | Alt: 0.0 m | Sink: 0.00 m/s (raw: 0.00)
IMU:  accel=9.81 m/s² | heading=0.0° (conf=0.00)
Servo: L=0.00 (1500 us) R=0.00 (1500 us)
SD: 150 lines | QNH: PENDING (1013.2 hPa)
Timer fallback: DISABLED (free-fall only)
--------------------------------------------
```

**Check these values:**

| Reading | Expected (indoors) | Expected (outdoors) | If wrong, see |
|---------|-------------------|--------------------|----|
| Baro pressure | 950-1050 hPa | 950-1050 hPa | Troubleshooting: BMP280 |
| Accel magnitude | 9.0-11.0 m/s² | 9.0-11.0 m/s² | Troubleshooting: BNO085 |
| GNSS fix | 0 (No fix) — normal indoors | 3 (3D) after 1-5 min | Troubleshooting: GNSS |
| GNSS sats | 0 — normal indoors | 8-20 | — |
| Servo L/R | 0.00 (1500 us) | 0.00 (1500 us) | — |
| QNH | PENDING (needs GNSS fix) | OK after GNSS fix | — |

**GNSS indoors shows fix=0 — this is completely normal.** The GNSS needs clear
sky view. Don't worry about it tonight; it will work outdoors tomorrow.

### Test SD card logging

1. With firmware running, wait 10 seconds
2. Power off Teensy (unplug USB)
3. Remove SD card
4. Insert into laptop
5. You should see a file named `drop_T0_XXXXX.csv`
6. Open it — first line should be:
   ```
   time_ms,baro_press_hPa,temp_c,baro_alt,lat,lon,gnss_alt_msl,...
   ```
   Followed by rows of numbers.
7. If the file is empty or doesn't exist → see Troubleshooting: SD card

## Step 1.5: Heading Calibration Reference

> **WHY?** The BNO085 magnetometer needs to be checked in the field to measure
> the heading offset between the sensor's reading and true geographic North. We
> do a quick check here to make sure the sensor works, and do the real
> calibration at the field site.

This step is optional tonight but useful to verify the compass works:

1. Place the CanSat on a flat surface, away from metal objects (>1 meter from laptop)
2. Use a phone compass to find approximate North
3. Point the **front** of the CanSat toward North
4. Watch the `heading=XXX.X°` value in Serial Monitor
5. It should read roughly 0° (or 360°) when pointing North
   - ±30° is OK for a quick check — the exact calibration uses flight data
6. Rotate to East (90°), South (180°), West (270°) — values should follow
7. If the compass seems random or stuck at one value, wave the CanSat in a
   figure-8 pattern for 30 seconds to calibrate the magnetometer, then retry

## Step 1.6: Equipment Packing Checklist

> **WHY?** Forgetting one cable means no data. Check everything tonight.

### Flight Unit
- [ ] CanSat unit (fully assembled with parafoil)
- [ ] USB-C cable (for programming Teensy)
- [ ] SD card (formatted FAT32, tested in Step 1.4)
- [ ] Spare SD card (formatted FAT32)
- [ ] Battery for CanSat (charged)

### Ground Station
- [ ] Ground station Teensy with LoRa radio
- [ ] Yagi antenna (connected to ground station LoRa)
- [ ] USB cable for ground station Teensy
- [ ] ArduSimple simpleRTK4 Optimum (base station GNSS, configured in Step 1.3)
- [ ] USB cable for ArduSimple
- [ ] 2x Li-Ion batteries (8.4V, charged) + step-down converter for ground station

### Laptop & Software
- [ ] Laptop (charged) + charger
- [ ] Portable battery pack for laptop
- [ ] Arduino IDE installed with libraries
- [ ] Python packages installed (pyserial, pandas, matplotlib, numpy)
- [ ] u-center 2 installed
- [ ] SD card reader (USB adapter)

### Drone
- [ ] Drone with release mechanism
- [ ] Drone batteries (fully charged) — at least 3
- [ ] Drone RC controller
- [ ] Spare propellers

### Field Essentials
- [ ] Printed copy of this protocol
- [ ] Pen for ticking off checklists
- [ ] Zip-lock bags for SD cards (label: "Drop 1", "Drop 2", etc.)
- [ ] Tape + marker for labeling
- [ ] Basic tool kit (screwdrivers for CanSat)
- [ ] Phone with compass app
- [ ] Water and snacks (4 drops take 2-3 hours)

## Step 1.7: Create Working Folders

> **WHY?** The data processing script expects files in specific locations.

In a terminal:
```
cd cansat-project
mkdir -p analysis/plots analysis/results
```

On Windows:
```
cd cansat-project
mkdir analysis\plots
mkdir analysis\results
```

---

# Part 2: Field Setup

> **WHY is this a separate section?** Everything in Part 1 was done at home with
> WiFi, power, and no time pressure. Part 2 is done at the field site — work
> through it methodically.

## Step 2.1: Set Up the Ground Station Hardware

> **WHY?** The ground station bridges the laptop to the flight unit wirelessly.
> Without it, you have no live data and no RTK corrections.

1. Place the ground station Teensy on a stable surface (table, car roof, tripod)
2. Connect the Yagi antenna — point it roughly toward the drop zone
3. Power the ground station:
   - Connect the 2x Li-Ion batteries (8.4V) to the step-down converter
   - The step-down converter powers the ground station Teensy
   - The green LED on the Teensy should turn on
4. Connect the ground station Teensy to your laptop via USB cable

## Step 2.2: Set Up the Base Station GNSS

> **WHY?** The base station provides RTK corrections. It needs clear sky view
> and time to determine its position (survey-in).

1. Place the ArduSimple simpleRTK4 Optimum in a location with **clear sky view**:
   - Away from buildings (>5 meters)
   - Away from trees overhead
   - On a stable surface (won't move during the test)
   - It does NOT need to be near the landing zone
2. Connect the ArduSimple to your laptop via USB cable
3. The receiver will automatically start survey-in (we configured this in Step 1.3)

## Step 2.3: Identify USB Ports

> **WHY?** Your laptop now has TWO USB serial devices plugged in (base GNSS +
> ground station). You need to know which port is which. Swapping them means
> RTCM goes nowhere and telemetry is garbled.

### On Linux:
```
ls /dev/ttyUSB* /dev/ttyACM*
```

You should see two devices. To identify which is which:
```
# Unplug the ArduSimple, run ls again — the port that disappears is the base GNSS
# Plug it back in
ls /dev/ttyUSB* /dev/ttyACM*
```

Write down:
```
Base GNSS port:      /dev/tty______
Ground station port: /dev/tty______
```

### On Windows:
1. Open **Device Manager** → **Ports (COM & LPT)**
2. You should see two COM ports
3. The ArduSimple usually shows as "u-blox GNSS receiver" or "USB Serial Device"
4. The Teensy usually shows as "USB Serial (Teensy)" or "USB Serial Device"
5. If both show the same name: unplug the ArduSimple, note which COM port
   disappears, plug it back in

Write down:
```
Base GNSS port:      COM__
Ground station port: COM__
```

## Step 2.4: Start the RTK Relay

> **WHY?** The RTK relay script reads RTCM3 corrections from the base GNSS and
> sends them to the flight unit through the ground station LoRa link. It also
> shows live telemetry from the flight unit. Without this script running, there
> are no RTK corrections and no live display.

Open a terminal and run:

```
cd cansat-project/ground_station
python rtk_relay.py <base_gnss_port> <ground_station_port>
```

**Example (Linux):**
```
python rtk_relay.py /dev/ttyUSB0 /dev/ttyACM0
```

**Example (Windows):**
```
python rtk_relay.py COM5 COM3
```

**Expected output:**
```
Opening base GNSS on /dev/ttyUSB0 at 115200 baud...
  Base GNSS connected.
Opening ground station on /dev/ttyACM0 at 115200 baud...
  Ground station connected.

RTK Relay active! Forwarding RTCM3 corrections...
Telemetry display will appear when first packet arrives.
Press Ctrl+C to quit.
```

**If you see errors:**
- `Cannot open base GNSS port` → Check USB cable, check port name
- `Cannot open ground station port` → Check USB cable, check port name
- `Permission denied` → On Linux, run `sudo chmod 666 /dev/ttyUSB0 /dev/ttyACM0`
  or add your user to the `dialout` group: `sudo usermod -a -G dialout $USER`
  (then log out and back in)

**Leave this terminal running for the entire test session.** Do not close it.

## Step 2.5: Wait for Survey-In and RTK

> **WHY?** The base station needs 1-5 minutes to determine its position. Until
> survey-in completes, no RTCM corrections are sent, and the flight unit stays
> at standard GNSS accuracy.

Watch the rtk_relay.py display. Once the base station completes survey-in and
starts outputting RTCM, you'll see the RTCM counter start increasing:

```
RTCM:      1284 bytes fwd  4.2 frames/s  (21 total)
```

If the RTCM bytes counter stays at 0 for more than 5 minutes:
1. Check that the ArduSimple has clear sky view
2. Open u-center 2 and check survey-in status
3. The survey-in may need more time if sky view is poor
4. See Troubleshooting: RTK section

## Step 2.6: Power On the Flight Unit and Verify RTK

> **WHY?** This confirms the entire correction chain works before you put the
> CanSat on the drone. If RTK doesn't work on the ground, it won't work in the
> air.

1. Insert the formatted SD card into the Teensy
2. Power on the flight unit (connect battery or USB)
3. If using USB, open a **second terminal** and open Serial Monitor:
   ```
   # On Linux, you can use screen or minicom:
   screen /dev/ttyACM1 115200
   # Or use Arduino IDE Serial Monitor (BUT close rtk_relay.py first if using
   # the same port — the flight unit has its OWN USB port, separate from the
   # ground station)
   ```

4. Watch the Serial Monitor output:

```
=============================================
  AeroTrackNow Drop Test Firmware v1.1 (RTK)
=============================================
  Test type: 0 (FREE_FLIGHT)
...
GNSS OK (RTCM3 input enabled)
...
READY — Waiting for drop detection...
```

5. Wait for GNSS to get a fix (1-5 minutes outdoors):
```
GNSS: fix=3(3D) sats=12 hacc=2145mm lat=52.123456 lon=20.987654 alt=125.3 m
```

6. **If RTK corrections are flowing**, within 30-60 seconds you should see:
```
GNSS: fix=4(3D+DGNSS) sats=15 hacc=850mm lat=52.123456 lon=20.987654 alt=125.3 m
```
Then:
```
GNSS: fix=5(RTK Fixed) sats=15 hacc=24mm lat=52.1234567 lon=20.9876543 alt=125.32 m
```

**What the fix types mean:**
| Fix type | Name | Accuracy | Status |
|----------|------|----------|--------|
| 0 | No fix | None | No satellites visible |
| 2 | 2D | ~10 m | Only horizontal, not enough sats |
| 3 | 3D | ~2 m | Standard GPS — minimum for testing |
| 4 | 3D+DGNSS | ~0.5 m | Corrections arriving, converging |
| 5 | RTK Fixed | ~0.02 m | Full RTK — this is what we want |

**RTK convergence timeline:**
- 0-30 seconds: fix stays at 3 (corrections received but not yet processed)
- 30-60 seconds: fix moves to 4 (corrections being applied, converging)
- 60-120 seconds: fix reaches 5 (RTK fixed, centimeter accuracy)
- hacc drops from ~2000mm → ~500mm → ~15-50mm

**If RTK doesn't converge after 2 minutes:**
1. Check rtk_relay.py display — is the RTCM byte counter increasing?
2. Check Serial Monitor — does it still show fix=3?
3. Check that the base and flight GNSS are within 50 km of each other
4. See Troubleshooting: RTK section

7. Watch the rtk_relay.py display (the terminal you left running):

When telemetry packets start arriving, you'll see:
```
============================================================
   AeroTrackNow Ground Station — LIVE TELEMETRY + RTK
============================================================
  >>> RTK FIXED <<<   hAcc: 24 mm
------------------------------------------------------------
  State: WAITING       Test: FREE_FLIGHT
  Phase:  -1           Time: 45 s
------------------------------------------------------------
  GNSS:  52.1234567N  20.9876543E
  Alt:       0.3 m AGL
  Speed:    0.02 m/s
------------------------------------------------------------
  Baro:   1013.2 hPa    Temp: 18.5C
  Heading:  125.3 deg  (conf: 0.85)
------------------------------------------------------------
  Servo L: +0.000    Servo R: +0.000
------------------------------------------------------------
  Telemetry: 45 pkts  Errors: 0
  RTCM:      15632 bytes fwd  4.1 frames/s  (184 total)
============================================================
```

**If you see "RTK FIXED" and hacc < 50mm, the system is working perfectly.**

8. Disconnect the Teensy from USB (if connected)
9. The flight unit should now be running on battery power
10. Verify the ground station still receives telemetry (check rtk_relay.py display)

## Step 2.7: Heading Calibration (Field)

> **WHY?** The BNO085 compass needs to be validated outdoors, away from the
> magnetic interference of buildings and cars. We measure the offset between the
> compass reading and true geographic North. The post-processing script uses the
> flight data to calculate the exact offset, but this field check confirms the
> compass is working.

1. Place the CanSat on a flat, non-magnetic surface **at least 3 meters from any car, metal fence, or building**
2. Use your phone compass to find geographic North
   - In Warsaw, magnetic declination is ~6° East
   - Geographic North is about 6° to the LEFT of where the compass points
   - For this calibration, phone compass accuracy is sufficient
3. Point the **front** of the CanSat toward North
4. Watch the heading reading in Serial Monitor or rtk_relay.py display
5. Wait 30 seconds for the magnetometer to stabilize
6. Record 5 readings:
   ```
   Reading 1: _____ °
   Reading 2: _____ °
   Reading 3: _____ °
   Reading 4: _____ °
   Reading 5: _____ °
   Average:   _____ °
   ```
7. The average should be close to 0° (or 360°)
8. Rotate CanSat to East (90°), South (180°), West (270°) — values should match
9. If readings are random or stuck, wave the CanSat in a figure-8 for 30 seconds

---

# Part 3: Drop Procedures

> **WHY is each drop separate?** Each drop measures different parafoil behavior.
> The firmware must be reconfigured for each drop (different TEST_TYPE). The
> order matters: Drop 1 (free flight) gives baseline data, Drops 2-3 (brake
> sweeps) give brake response, Drop 4 (turn rate) gives steering data.

## Pre-Drop Checklist (Use Before EVERY Drop)

**PRINT THIS PAGE. Tick off each item with a pen before each drop.**

### Flight unit preparation:
- [ ] **TEST_TYPE is correct** for this drop:
  - Drop 1: `TEST_TYPE = 0` (FREE_FLIGHT)
  - Drop 2: `TEST_TYPE = 1` (SWEEP_UP)
  - Drop 3: `TEST_TYPE = 2` (SWEEP_DOWN)
  - Drop 4: `TEST_TYPE = 3` (TURN_RATE)
- [ ] Firmware uploaded (arrow button in Arduino IDE)
- [ ] Serial Monitor shows correct firmware version: `v1.1 (RTK)`
- [ ] Serial Monitor shows correct test type name
- [ ] All sensors OK: BMP280 OK, BNO085 OK, GNSS OK, LoRa OK, SD OK
- [ ] Baro pressure reasonable: **950-1050 hPa** (write: _____ hPa)
- [ ] Accel magnitude reasonable: **9.0-11.0 m/s²** (write: _____ m/s²)
- [ ] GNSS has fix ≥ 3 with sats ≥ 6 (write: fix=_____ sats=_____)
- [ ] **RTK status: fix=5 (RTK Fixed), hacc < 50mm** (write: hacc=_____mm)
  - If RTK not available, fix ≥ 3 is minimum. Data is still useful without RTK.
- [ ] QNH calibrated (Serial Monitor says "Baro calibrated: QNH = XXX.X hPa")
- [ ] SD card is inserted
- [ ] SD file created (see filename in Serial Monitor)
- [ ] Wind check: ground wind < 5 m/s (write: _____ m/s)
- [ ] Disconnect USB cable from flight unit
- [ ] Flight unit running on battery
- [ ] CanSat casing is closed
- [ ] Parafoil properly packed for deployment
- [ ] Attached to drone release mechanism
- [ ] **Tell ground station operator: "Drop X, Type Y, ready to go"**

### Ground station operator:
- [ ] rtk_relay.py is running and showing telemetry
- [ ] RTCM bytes counter is increasing (corrections flowing)
- [ ] Telemetry shows state=WAITING
- [ ] Confirm to pilot: "Ground station ready, telemetry confirmed"

### Drone pilot:
- [ ] Drone battery charged > 80%
- [ ] Drone GPS lock
- [ ] Target altitude: **2000 m AGL** (or maximum permitted)
- [ ] Release signal agreed: **"3, 2, 1, DROP"**

---

## Drop 1: Free Flight Baseline (TEST_TYPE = 0)

### Purpose
> Collect baseline data with no brake input. This gives us:
> - **Nominal sink rate** → how fast the parafoil descends with no braking
> - **Glide ratio** → how far it moves forward for each meter of descent
> - **Heading offset** → the difference between compass reading and actual direction
> - **Drop detection signature** → what the accelerometer sees at the moment of release
> - **Landing detection parameters** → what "landed" looks like in the data

### Firmware Configuration
At the top of `drop_test.ino` (line 28), set:
```cpp
static constexpr int TEST_TYPE = 0;  // 0=free, 1=sweep_up, 2=sweep_down, 3=turn_rate
```
Upload the firmware. Verify Serial Monitor shows `Test type: 0 (FREE_FLIGHT)`.

### What will happen during the drop
1. **WAITING**: Firmware logs data while on the drone ascending. Servos neutral (0%).
2. **Drop moment**: When the drone releases, free-fall is detected (accel < 3 m/s² for 5 consecutive readings). The timer fallback is disabled — only free-fall detection triggers the test sequence.
3. **5-second deployment delay**: Servos stay neutral. Parafoil inflates.
4. **DESCENDING**: Servos stay at neutral (0% brake). Parafoil glides freely.
5. **LANDED**: When sink rate < 0.5 m/s for 3 seconds (after at least 30s of descent). Servos neutral. File closed.

### Expected timing
- Ascent: depends on drone (5-15 minutes to reach 2000m)
- Descent at ~5.5-6.2 m/s sink rate: **320-360 seconds** (~5.5-6 minutes)
- Total from drop to landing: ~6 minutes

### What to watch on ground station display
```
State: DESCENDING | Test: FREE_FLIGHT | Phase: 0
GNSS: fix=5(RTK Fixed) sats=15 hacc=28mm ...
Alt:   1456.3 m AGL        ← should decrease steadily
Speed:   10.2 m/s          ← forward speed, typically 8-12 m/s
Servo L: +0.000  Servo R: +0.000   ← should stay at 0.000
```

- Altitude should decrease steadily (not jump around)
- Speed should be roughly 8-12 m/s
- Servo values should remain exactly 0.000
- RTK status should remain fix=5 (may occasionally flicker to 4, that's OK)
- Phase should stay at 0

### After landing
- State changes to LANDED
- Servo values go to 0.000 (already there for this test)
- Ground station display may stop updating (LoRa range from ground level is shorter)
- **Go recover the CanSat immediately**

### Success criteria
- [ ] At least 250 seconds of descent data
- [ ] GNSS maintained fix ≥ 3 throughout (ideally fix=5)
- [ ] SD card file is readable and not corrupted
- [ ] Sink rate was 4-8 m/s during steady descent
- [ ] CanSat landed safely

---

## Drop 2: Brake Sweep UP (TEST_TYPE = 1)

### Purpose
> Measure sink rate and glide ratio at each brake level, going from no braking
> to full braking. Combined with Drop 3 data, this tells us exactly how much
> each brake level affects the parafoil's descent.

### Firmware Configuration
Change line 28:
```cpp
static constexpr int TEST_TYPE = 1;  // SWEEP_UP
```
Upload. Verify: `Test type: 1 (SWEEP_UP)`.

### Servo sequence after drop + 5s deploy delay
| Time | Phase | Brake | Servo L | Servo R | What to observe |
|------|-------|-------|---------|---------|-----------------|
| 0-60s | 0 | 0% | 0.000 | 0.000 | Baseline — same as Drop 1 |
| 60-120s | 1 | 25% | 0.250 | 0.250 | Slightly faster sink, slightly slower forward |
| 120-180s | 2 | 50% | 0.500 | 0.500 | Noticeably faster sink |
| 180-240s | 3 | 75% | 0.750 | 0.750 | Much faster sink, reduced forward speed |
| 240-300s | 4 | 100% | 1.000 | 1.000 | Maximum sink rate, minimum forward speed |
| 300s+ | 5 | 0% | 0.000 | 0.000 | Safety: brakes off |

### What to watch
- Servo values should step up every 60 seconds
- Sink rate should **increase** at each step (more brake = faster descent)
- Ground speed should **decrease** at each step (more brake = less forward motion)
- At 100% brake: expect noticeably faster descent, possibly some oscillation
- The CanSat should NOT spin — if it starts spinning, there's a parafoil issue

### Expected values per phase
| Phase | Brake | Sink rate | Ground speed |
|-------|-------|-----------|-------------|
| 0 | 0% | 5.0-6.5 m/s | 8-14 m/s |
| 1 | 25% | 5.5-7.0 m/s | 7-12 m/s |
| 2 | 50% | 6.0-7.5 m/s | 5-10 m/s |
| 3 | 75% | 6.5-8.0 m/s | 3-8 m/s |
| 4 | 100% | 7.0-9.0 m/s | 2-5 m/s |

### Success criteria
- [ ] All 5 brake levels held for at least 50 seconds each
- [ ] Sink rate increased at each step
- [ ] SD file readable

---

## Drop 3: Brake Sweep DOWN (TEST_TYPE = 2)

### Purpose
> Same measurements as Drop 2 but in reverse order. This validates the data and
> checks for hysteresis (does the parafoil behave differently going from high
> brake to low brake vs low to high?).

### Firmware Configuration
Change line 28:
```cpp
static constexpr int TEST_TYPE = 2;  // SWEEP_DOWN
```
Upload. Verify: `Test type: 2 (SWEEP_DOWN)`.

### Servo sequence after drop + 5s deploy delay
| Time | Phase | Brake | Servo L | Servo R |
|------|-------|-------|---------|---------|
| 0-60s | 0 | 100% | 1.000 | 1.000 |
| 60-120s | 1 | 75% | 0.750 | 0.750 |
| 120-180s | 2 | 50% | 0.500 | 0.500 |
| 180-240s | 3 | 25% | 0.250 | 0.250 |
| 240-300s | 4 | 0% | 0.000 | 0.000 |
| 300s+ | 5 | 0% | 0.000 | 0.000 |

### What to watch
- Sink rate should **decrease** at each step (less brake = slower descent)
- Results should be roughly consistent with Drop 2 (±0.5 m/s per level)
- If results differ significantly from Drop 2, that's hysteresis — note it

### Success criteria
- [ ] All 5 brake levels held for at least 50 seconds each
- [ ] Results roughly match Drop 2 (±0.5 m/s per level)
- [ ] SD file readable

---

## Drop 4: Turn Rate Test (TEST_TYPE = 3)

### Purpose
> Measure how fast the parafoil turns with asymmetric braking (one side braked,
> other side free). This tells us the turn rate at full and half brake, for both
> left and right turns. Combined with the brake sweep data, this is everything
> the guidance algorithm needs.

### Firmware Configuration
Change line 28:
```cpp
static constexpr int TEST_TYPE = 3;  // TURN_RATE
```
Upload. Verify: `Test type: 3 (TURN_RATE)`.

### Servo sequence after drop + 5s deploy delay
| Time | Phase | Maneuver | Servo L | Servo R |
|------|-------|----------|---------|---------|
| 0-40s | 0 | Full LEFT turn | 1.000 | 0.000 |
| 40-55s | 1 | Neutral recovery | 0.000 | 0.000 |
| 55-95s | 2 | Full RIGHT turn | 0.000 | 1.000 |
| 95-110s | 3 | Neutral recovery | 0.000 | 0.000 |
| 110-140s | 4 | Half LEFT turn | 0.500 | 0.000 |
| 140-155s | 5 | Neutral recovery | 0.000 | 0.000 |
| 155-185s | 6 | Half RIGHT turn | 0.000 | 0.500 |
| 185s+ | 7 | Safety neutral | 0.000 | 0.000 |

### What to watch
- During turn phases: heading should change continuously
- Full brake turns: expect ~20-40°/s rotation
- Half brake turns: expect ~10-20°/s rotation
- Left and right should be roughly symmetric (within 20%)
- During neutral recovery phases: heading should stabilize
- The CanSat will lose altitude faster during turns (expected)

### Success criteria
- [ ] At least 30 seconds of data per turn direction
- [ ] Heading changed continuously during turn phases
- [ ] Turn rates roughly symmetric (left ≈ right within 20%)
- [ ] SD file readable

---

## Post-Drop Checklist (After EVERY Drop)

> **WHY do this immediately?** If the SD card is corrupted or the data is bad,
> you want to know NOW so you can redo the drop. Finding out at home that Drop 3
> has no data means you've wasted the day.

### Step 1: Recover the CanSat
- [ ] CanSat found and recovered
- [ ] No visible damage to parafoil or structure
- [ ] Servos not stuck or jammed (move gently by hand)

### Step 2: Extract the data
1. Power off the Teensy (disconnect battery/USB)
2. Remove the SD card carefully
3. Insert SD card into laptop SD reader
4. Check that a CSV file exists: `drop_T<type>_<number>.csv`
   - Example: `drop_T0_12345.csv` for free flight
5. Check file size: should be **at least 500 KB** for a full descent from 2km
   - If < 100 KB → something went wrong, see Troubleshooting
6. Copy the file to `cansat-project/analysis/`:
   - Drop 1: rename to `drop1_free.csv`
   - Drop 2: rename to `drop2_sweep_up.csv`
   - Drop 3: rename to `drop3_sweep_down.csv`
   - Drop 4: rename to `drop4_turn_rate.csv`
7. Label the SD card and put it in a zip-lock bag

### Step 3: Quick data verification (in the field)

Open the CSV file in a text editor. Check:

**First line** should be the column header:
```
time_ms,baro_press_hPa,baro_temp_C,baro_alt_m,gnss_lat,gnss_lon,gnss_alt_m,gnss_speed_mps,gnss_track_deg,gnss_fix,gnss_sats,gnss_hacc_mm,gnss_vacc_mm,gnss_vert_vel_mps,accel_x,accel_y,accel_z,accel_mag,heading_rad,heading_conf,servo_cmd_L,servo_cmd_R,servo_us_L,servo_us_R,test_phase,sink_rate_raw,sink_rate_filtered
```

**Check these columns:**
| Column | Expected during descent | If wrong |
|--------|----------------------|----------|
| baro_press_hPa | 700-1013 (decreases with altitude) | Sensor error |
| gnss_fix | 3, 4, or 5 | No GNSS lock |
| gnss_hacc_mm | 15-50 (RTK), 2000-5000 (standard) | No RTK |
| accel_mag | 9-11 (flying), <3 (dropping) | Sensor error |
| test_phase | Changes per test sequence table | Wrong TEST_TYPE |
| sink_rate_filtered | 4-8 m/s during descent | Baro or calibration issue |

### Step 4: Quick sanity check (optional, if Python is available)

```
cd cansat-project/analysis
python process_drops.py drop1_free.csv
```

Look for:
- "Drop detected at..." — should show a reasonable time
- "Landing detected at..." — should show a time after drop
- No "ERROR" messages
- Sink rate and glide ratio values in expected ranges

### Step 5: Prepare for next drop
- [ ] Re-insert SD card (same card — new file gets a unique name)
- [ ] Reconnect battery/USB
- [ ] Change `TEST_TYPE` in firmware for next drop
- [ ] Upload firmware
- [ ] Verify Serial Monitor shows correct test type
- [ ] Wait for GNSS fix and RTK convergence
- [ ] Go through Pre-Drop Checklist again

**Time between drops:** Allow 15-20 minutes for:
- Recovery walk (5-10 min depending on landing distance)
- Data extraction (3-5 min)
- Firmware change + upload + GPS lock + RTK convergence (5-10 min)
- Drone battery swap (2 min)

---

# Part 4: Post-Flight Data Processing

> **WHY?** The raw CSV data needs to be processed to extract the calibration
> parameters that go into the flight firmware. The processing script does this
> automatically and generates validation plots.

## Step 4.1: Organize Files

Your `analysis/` folder should look like this:
```
analysis/
├── process_drops.py
├── requirements.txt
├── drop1_free.csv
├── drop2_sweep_up.csv
├── drop3_sweep_down.csv
├── drop4_turn_rate.csv
├── plots/           (will be created by script)
└── results/         (will be created by script)
```

## Step 4.2: Run the Processing Script

Open a terminal:

```
cd cansat-project/analysis
python process_drops.py drop1_free.csv drop2_sweep_up.csv drop3_sweep_down.csv drop4_turn_rate.csv
```

**Expected output (abbreviated):**

```
=== Processing: drop1_free.csv ===
  Loaded 12450 data points
  Drop detected at t=45.2s (accel dropped below 3.0 m/s²)
  Landing detected at t=365.8s
  Descent duration: 320.6 seconds

  Free flight analysis:
    Nominal sink rate: 5.8 m/s
    Glide ratio: 2.1
    Heading offset: 0.087 rad (5.0°)

=== Processing: drop2_sweep_up.csv ===
  Loaded 13200 data points
  ...
  Brake response table:
    0% brake: sink=5.8 m/s, glide=2.10
   25% brake: sink=6.2 m/s, glide=1.85
   50% brake: sink=6.7 m/s, glide=1.55
   75% brake: sink=7.3 m/s, glide=1.20
  100% brake: sink=8.1 m/s, glide=0.85

=== Processing: drop3_sweep_down.csv ===
  ...

=== Processing: drop4_turn_rate.csv ===
  ...
  Turn rate at 100% asymmetric brake: 28.5 °/s
  Turn rate at 50% asymmetric brake: 14.2 °/s

============================================================
SANITY CHECKS
============================================================
  [OK] Sink rate monotonically increasing with brake
  [OK] Glide ratio monotonically decreasing with brake
  [OK] Nominal sink rate 5.8 m/s in expected range [4.0, 8.0]
  [OK] Glide ratio 2.1 in expected range [1.0, 4.0]
  [OK] Turn rates symmetric (left 28.5, right 27.8, diff 2.5%)
  [WARN] Drop 2 vs Drop 3 difference at 50% brake: 0.6 m/s (>0.5)

============================================================
COPY-PASTE INTO FLIGHT CODE
============================================================

static constexpr float SINK_RATE_TABLE[] = {5.8, 6.2, 6.7, 7.3, 8.1};
static constexpr float NOMINAL_SINK_RATE = 5.8f;
static constexpr float GLIDE_RATIO_TABLE[] = {2.10, 1.85, 1.55, 1.20, 0.85};
static constexpr float PARAFOIL_GLIDE_RATIO = 2.10f;
static constexpr float HEADING_OFFSET_RAD = 0.0873f;
static constexpr float STABLE_SINK_MIN = 4.5f;
static constexpr float STABLE_SINK_MAX = 7.0f;
```

## Step 4.3: Copy Values Into Flight Code

1. Open the flight firmware (`Cansat Autonomous system for guiding the parafoil_code.txt`)
2. Find the brake tables near the top (around lines 35-38)
3. Replace the placeholder values with the values from the script output
4. Save the file

**These values will be used when we fly the actual guided mission.**

## Step 4.4: Check the Plots

Open the files in `analysis/plots/`:

| Plot | What it shows | What "good" looks like |
|------|-------------|----------------------|
| `*_overview.png` | Full flight timeline | Smooth altitude decrease, stable sink rate |
| `*_brake_response.png` | Sink rate vs brake level | Monotonically increasing curve |
| `*_heading.png` | IMU heading vs GNSS track | Two lines with constant offset |
| `*_drop_signature.png` | Accelerometer at drop moment | Sharp transition from ~10 to ~0 m/s² |

**Warning signs in plots:**
- Altitude jumps or flat spots → GNSS or baro issue
- Sink rate spikes or dropouts → Wind gust or sensor glitch
- Heading looks random → Magnetometer interference
- No clear drop signature → Free-fall detection may have used timer fallback

---

# Part 5: Troubleshooting

> **WHY a separate section?** Because in the field, something WILL go wrong.
> This section is organized as a decision tree: find your symptom, follow the
> steps.

## "BMP280 not found at 0x76!"

**What it means:** The barometer sensor is not responding on I2C.

**Check these in order:**
1. I2C wiring: SDA connected to pin 18, SCL connected to pin 19
2. Power: BMP280 has 3.3V and GND connected
3. Address: some BMP280 boards use address 0x77 (check the board documentation). If yours is 0x77, you need to change `bmp.begin(0x76)` to `bmp.begin(0x77)` in the firmware.
4. Power cycle: unplug and replug the Teensy
5. Run an I2C scanner sketch to verify the device is on the bus

## "BNO085 not found at 0x4A!"

**What it means:** The IMU/compass sensor is not responding on I2C.

**Check these in order:**
1. Same I2C wiring as BMP280 (SDA=18, SCL=19) — they share the bus
2. Power: BNO085 has 3.3V and GND connected
3. The BNO085 takes 1-2 seconds to boot — the firmware already has a delay, but try power cycling
4. Check that BNO085 address is 0x4A (some boards use 0x4B)

## "GNSS not found on Serial5!"

**What it means:** The ZED-X20P is not responding on the serial port.

**Check these in order:**
1. Wiring: GNSS TX → Teensy pin 21 (Serial5 RX), GNSS RX → Teensy pin 20 (Serial5 TX)
   - Note: TX→RX and RX→TX (they cross!)
2. Baud rate: the GNSS should be at 38400 baud (default for SparkFun library)
3. Power: GNSS needs 3.3V and GND
4. Try power cycling

## "GNSS shows 0 satellites / No fix"

**What it means:** The GNSS cannot see any satellites.

**This is normal indoors!** Go outdoors with clear sky view.

**If outdoors and still no fix after 5 minutes:**
1. Check antenna connection (is the GNSS antenna plugged in?)
2. Move away from buildings — need clear view of sky in all directions
3. First fix after power-on can take 1-5 minutes (cold start)
4. Make sure nothing is covering/blocking the GNSS antenna

## "SD init failed!" or "Could not create log file!"

**What it means:** The SD card is not responding or cannot be written to.

**Check these in order:**
1. SD card inserted correctly (click it in firmly)
2. SD card is formatted as **FAT32** (not exFAT, not NTFS)
3. CS pin is connected to pin 23
4. Try a different SD card
5. Try reformatting the SD card
6. Check if the SD card is write-protected (small physical switch on the side)

## "LoRa init failed (code X)"

**What it means:** The SX1262 radio module is not responding.

**Check these in order:**
1. SPI wiring: CS=pin 10, DIO1=pin 7, RESET=pin 8
2. Power: 3.3V and GND connected to the LoRa module
3. RadioLib error codes:
   - `-2`: SPI communication failed — check wiring
   - `-6`: Module not found — check CS pin
4. Power cycle the Teensy

## RTK not converging (fix stays at 3)

**What it means:** RTCM corrections are not reaching the flight GNSS, or the
GNSS can't achieve RTK fix.

**Decision tree:**

```
Is the RTCM byte counter in rtk_relay.py increasing?
├── NO → Corrections not flowing from base station
│   ├── Is the ArduSimple connected and powered?
│   │   ├── NO → Connect it!
│   │   └── YES → Is survey-in complete?
│   │       ├── NO → Wait longer (1-5 min). Move to better sky view.
│   │       └── YES → Check u-center 2: are RTCM messages being generated?
│   │           ├── NO → Reconfigure: follow Step 1.3 again
│   │           └── YES → Port mismatch? Try swapping the two USB port arguments
│   │               in rtk_relay.py
│
└── YES → Corrections are flowing but not reaching flight GNSS
    ├── Is the ground station receiving RTCM? (check ground station Serial)
    │   ├── NO → Ground station not forwarding. Check USB cable to ground station.
    │   └── YES → Is LoRa transmitting? (check txInProgress)
    │       └── Check LoRa link: is flight unit receiving any telemetry?
    │           ├── NO → LoRa link is down. Check frequency (433 MHz both sides),
    │           │       check CRC setting (enabled both sides), check range
    │           └── YES → RTCM reaching flight but RTK not converging
    │               ├── Baseline too long? (base and flight >50km apart)
    │               ├── Wait longer (can take up to 2 min for first fix)
    │               ├── Check that GNSS has good sky view (sats ≥ 10)
    │               └── Check that base station has MSM4 messages enabled
    │                   (not just 1005 — need 1074/1084/1094/1124)
```

## Servos not moving

**Check these in order:**
1. Wiring: Left servo = pin 3, Right servo = pin 4
2. Servo power: MG92B servos need 4.8-6V, not just USB 5V
   - If running on USB only, servos may not have enough power
   - Connect the battery/power supply
3. Listen for servo hum — a quiet hum means they're powered
4. Check that `test_state` is DESCENDING (servos only move after drop detection)
5. If in WAITING state, servos stay at neutral — that's correct behavior

## Data file too small (< 100 KB)

**Possible causes:**
1. SD write failed mid-flight — SD card may have popped loose during drop
2. CanSat lost power during descent — check battery connection
3. Firmware crashed — check for wiring issues that might cause shorts
4. The descent was very short (low drop altitude)

**What to do:** Check the file that IS there. If it has some data but not all,
you can still process the partial data. If it's empty, you'll need to redo the
drop.

## Drop not detected (stuck in WAITING state)

**What it means:** The accelerometer didn't detect free-fall. The timer fallback
is disabled, so the firmware will wait indefinitely for a free-fall event.

**Possible causes:**
- The drone release was too gentle (no sharp free-fall moment)
- The accelerometer is not working properly
- The CanSat was already detached but caught by the parafoil immediately

**What to do:**
- If the CanSat is descending but still in WAITING state, the data still logs
  (sensors run at 20 Hz in all states). The servo sequence won't run, but the
  baseline sensor data is still valuable.
- For future drops, you can re-enable the timer fallback by changing line 36 in
  `drop_test.ino`: set `TIMER_FALLBACK_MS` to a value larger than your ascent
  time (e.g., 900000 for 15 minutes).

## LoRa not receiving telemetry on ground

**Check these in order:**
1. Both LoRa modules on same frequency (433 MHz)
2. Both have CRC enabled (`radio.setCRC(true)`)
3. Ground station baud rate is 115200
4. Yagi antenna is connected and pointed toward the flight unit
5. Range: on the ground, LoRa range is 200-500m. In the air (line of sight to
   elevated unit), range is typically 2-10 km
6. If close range doesn't work, try without the Yagi (direct connection) to rule
   out antenna issues

## process_drops.py errors

| Error message | Cause | Fix |
|---------------|-------|-----|
| "FileNotFoundError" | CSV file not found | Check file path and name |
| "Could not detect drop time" | No clear free-fall in data | Open CSV, find accel_mag column, manually find the drop time |
| "Sink rate NOT monotonically increasing" | One brake level had bad data | Check for wind gusts in that phase; may need to redo |
| "Nominal sink rate outside expected range" | Unusual parafoil behavior | Check raw data in plots; parafoil may be wrong size |
| "KeyError" | CSV columns don't match expected | Check CSV header row — firmware version mismatch? |

---

## Expected Values Reference

| Parameter | Expected Range | Too Low | Too High |
|-----------|---------------|---------|----------|
| Baro pressure at ground (hPa) | 950-1050 | < 900 (sensor error) | > 1100 (sensor error) |
| Temperature (C) | -10 to 30 | < -20 (sensor error) | > 50 (sensor error) |
| Accel on ground (m/s²) | 9.0-10.5 | < 7 (IMU error) | > 15 (vibration?) |
| Accel in free fall (m/s²) | 0-3 | — | > 5 (not falling) |
| GNSS fix type | 3-5 | 0-2 (no/2D fix) | — |
| GNSS hAcc with RTK (mm) | 15-50 | — | > 100 (not fully converged) |
| GNSS hAcc without RTK (mm) | 1500-3000 | — | > 5000 (poor conditions) |
| GNSS satellites | 8-20 | < 6 (poor sky view) | — |
| Sink rate, 0% brake (m/s) | 4.5-7.0 | < 3 (updraft?) | > 9 (parafoil issue) |
| Sink rate, 100% brake (m/s) | 6.5-9.0 | < 5 (unexpected) | > 12 (something wrong) |
| Glide ratio, 0% brake | 1.5-3.0 | < 1.0 (not gliding) | > 4.0 (unlikely) |
| Ground speed (m/s) | 5-15 | < 2 (no forward) | > 20 (sensor error?) |
| Turn rate at 100% asym (deg/s) | 10-50 | < 5 (brakes weak) | > 80 (spinning) |
| Descent from 2km (seconds) | 280-400 | < 200 (too fast) | > 500 (floating?) |
| RTCM correction rate (frames/s) | 3-5 | < 1 (base issue) | — |

---

## Quick Reference Card (Print and Keep in Pocket)

```
╔════════════════════════════════════════════════════════╗
║   AeroTrackNow Drop Test — Quick Reference v2.0       ║
╠════════════════════════════════════════════════════════╣
║                                                        ║
║  Drop 1: TEST_TYPE = 0  (free flight — no brakes)      ║
║  Drop 2: TEST_TYPE = 1  (sweep 0%→100% brake)          ║
║  Drop 3: TEST_TYPE = 2  (sweep 100%→0% brake)          ║
║  Drop 4: TEST_TYPE = 3  (turn rate test)               ║
║                                                        ║
║  BEFORE EACH DROP:                                     ║
║    1. Change TEST_TYPE in firmware                     ║
║    2. Upload to Teensy                                 ║
║    3. Check Serial Monitor: all sensors OK             ║
║    4. Wait for GNSS fix=5 (RTK), hacc < 50mm           ║
║    5. Verify SD file created                           ║
║    6. Disconnect USB, close casing                     ║
║    7. Attach to drone                                  ║
║    NOTE: Timer fallback is DISABLED.                   ║
║    Drop detection = free-fall only.                    ║
║                                                        ║
║  GROUND STATION:                                       ║
║    Run: python rtk_relay.py <base_port> <gs_port>      ║
║    Must see: "RTK FIXED" and RTCM bytes increasing     ║
║    Leave running entire session!                       ║
║                                                        ║
║  AFTER EACH DROP:                                      ║
║    1. Recover CanSat                                   ║
║    2. Power off, remove SD                             ║
║    3. Copy CSV to laptop (>500 KB = good)              ║
║    4. Quick check: gnss_fix, sink_rate columns         ║
║    5. Re-insert SD, change TEST_TYPE, re-upload        ║
║                                                        ║
║  EXPECTED VALUES:                                      ║
║    Sink rate: 4.5-7.0 m/s (no brake)                  ║
║    Glide ratio: 1.5-3.0                               ║
║    Descent from 2km: ~6 minutes                        ║
║    RTK hacc: 15-50 mm                                  ║
║                                                        ║
║  EMERGENCY:                                            ║
║    Spinning/tumbling → brakes causing it               ║
║    Next drop use TEST_TYPE=0                           ║
║    RTK not working → still safe to fly (just less      ║
║    accurate data, fix=3 is minimum)                    ║
║                                                        ║
╚════════════════════════════════════════════════════════╝
```
