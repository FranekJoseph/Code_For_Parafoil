# AeroTrackNow CanSat — Complete Technical Evaluation
## Target: Consistent Sub-1-Meter Landing Precision

**Firmware version evaluated: v4.2** (9-state EKF, 12 bug fixes, RTK support)
**Evaluation date: 2026-02-13**

---

## Part 3: Mathematical Correctness

### 3.1 Coordinate Frame Audit

**NED Frame**: The EKF9 uses a local NED (North-East-Down) frame with origin set at first 3D GNSS fix. This is correct for flat-earth navigation at CanSat scale (~2 km max range).

- `origin_alt_msl` stored at origin set (line 709)
- GNSS down measurement: `meas_d = -(gnss_alt_msl - origin_alt_msl)` (line 958) — **correct** (MSL altitude increasing = D decreasing)
- EKF altitude writeback: `fused_alt_msl = origin_alt_msl - ekf9.x[D]` (line 1220) — **correct**
- Vertical velocity: `meas_vd = -gnss_vertical_velocity` (line 976) — **correct** (u-blox reports positive=up, NED wants positive=down)

**Flat Earth Approximation**: `metersPerDegLat()` returns constant 111111.0, `metersPerDegLon()` uses `cos(lat)`. At a typical European competition latitude (~52°N), this introduces:
- Latitude error: ~0.01% (negligible — Earth's oblateness matters only above ~10 km range)
- Longitude error: correctly handled via cos(lat)
- **Verdict: Adequate** for sub-km flight envelopes

**BNO085 Heading**: The BNO085 reports quaternions in ENU (East-North-Up) frame. Heading extraction via `atan2(siny_cosp, cosy_cosp)` (lines 1621-1624) extracts yaw, then applies offset. The heading ends up in NED convention (0° = North, positive clockwise) because:
- ENU yaw 0° = East, but the BNO085 `SH2_ROTATION_VECTOR` with `atan2(2*(qw*qz + qx*qy), 1-2*(qy²+qz²))` gives heading from North
- **Issue**: The BNO085 rotation vector's heading convention depends on the mounting orientation. The auto-heading calibration (line 1581-1599) compensates for this by comparing against GNSS ground track, which is a robust approach.

### 3.2 Trigonometric Units

All trig functions use radians internally. Conversions found:
- `gnss.getHeading() * 1e-5 * DEG_TO_RAD` (line 1461) — u-blox reports heading in deg × 10⁵, so this correctly converts to radians
- `RAD_TO_DEG` used only for display/logging
- `wrapAngle()` wraps to [-π, π] — correct
- **No degree/radian mixing errors found**

### 3.3 atan2 Quadrant Handling

- `bearingRad()` (line 494): uses `atan2(dLon_scaled, dLat)` — correct NED bearing (0°=North)
- `atan2(err_e, err_n)` in cross-track controller (line 2143, terminal homing) — correct NED bearing
- Wind direction display in ground station uses `atan2(wind_e, wind_n)` — correct
- **No quadrant errors found**

### 3.4 EKF9 Jacobian Verification

**F matrix** (prediction, line 874-880):
```
F = I + dt * [0 0 0 | 1 0 0 | 0 0 0]
             [0 0 0 | 0 1 0 | 0 0 0]
             [0 0 0 | 0 0 1 | 0 0 0]
             ...remaining rows = identity...
```
This is correct for constant-velocity model: `pos += vel * dt`. Velocity, bias, and wind have no coupling (random walk), which is a standard choice for this type of system.

**Baro H vector** (line 998-1000): `H = [0, 0, -1, 0, 0, 0, +1, 0, 0]`
- Measurement model: `baro_alt_msl = origin_alt_msl - D + bias`
- `z_adj = baro_alt_msl - origin_alt_msl`, so `h(x) = -D + bias`
- `dh/dD = -1`, `dh/d(bias) = +1` — **correct**

**Model pseudo-measurement H** (lines 1029-1031, 1038-1040):
- vN - wN = airspeed·cos(heading): `H = [0,0,0, +1,0,0, 0,-1,0]` — **correct**
- vE - wE = airspeed·sin(heading): `H = [0,0,0, 0,+1,0, 0,0,-1]` — **correct**

### 3.5 Aerodynamic Model Plausibility

For a 0.141 m² ram-air parafoil at 350g:
- **Wing loading**: 350g / 0.141 m² = 2.48 kg/m² — typical for micro-parafoils
- **Default sink rate**: 5.5 m/s at 0% brake — plausible but on the high side (typical range: 4-6 m/s for this wing loading)
- **Default glide ratio**: 2.0 — low but realistic for a small ram-air with D-line steering. Research parafoils achieve 2.5-3.5, but miniature canopy efficiency is lower.
- **Turn rate**: `g * tan(bank) / airspeed` (line 584) — correct bank-to-turn physics
- **Airspeed model**: `airspeed = sink_rate × glide_ratio` — this is correct: L/D = horizontal_speed / vertical_speed = glide_ratio, so horizontal_speed = sink × L/D
- **Placeholder values are reasonable** for initial testing. After calibration they'll be replaced with measured values.

### 3.6 Unit Consistency

- GNSS coordinates: deg × 10⁷ from u-blox → `* 1e-7` → degrees — **correct**
- Ground speed: mm/s from u-blox → `/ 1000.0` → m/s — **correct**
- Vertical velocity: mm/s from u-blox → `/ 1000.0` → m/s — **correct**
- Altitude MSL: mm from u-blox → `/ 1000.0` → m — **correct**
- Accuracy: mm from u-blox → `* 0.001f` → m in EKF — **correct**
- Heading: deg × 10⁵ from u-blox → `* 1e-5 * DEG_TO_RAD` → radians — **correct**
- Barometric formula: `44330 * (1 - (P/P0)^(1/5.255))` — standard hypsometric formula, **correct**

**Overall mathematical correctness: GOOD.** No sign errors, unit errors, or frame mismatches found.

---

## Part 4: Estimation Pipeline Evaluation

### 4.1 9-State EKF Accuracy (Expected)

**Steady state with good GNSS (8+ sats, 3D fix)**:
- Horizontal position: ~1.5-2.5m 1σ (limited by GNSS R floor of 1.0 m²)
- Vertical position: ~1.5-2.0m 1σ (baro + GNSS fusion via bias state)
- Velocity: ~0.3-0.5 m/s 1σ (GNSS Doppler is precise)
- Wind: ~1.0-1.5 m/s 1σ (depends on heading quality and model accuracy)
- Baro bias: converges within ~30s to ~0.5m accuracy if GNSS altitude is available

**With RTK (fix type 5, 20mm horizontal)**:
- Horizontal position: ~0.05-0.15m 1σ
- Vertical position: ~0.3-0.5m 1σ (RTK vertical 2-3× worse than horizontal)
- Wind: ~0.5-1.0 m/s 1σ (better position → better velocity → better wind)

**During GNSS dropout (>2s)**:
- Adaptive Q inflation doubles velocity noise, triples wind noise
- Baro bias frozen — altitude estimate degrades at ~sqrt(0.5 * dt) m/s
- After 5s dropout: horizontal uncertainty grows ~5-10m (constant velocity coast)
- Vertical: ~1-2m growth (baro still updating, bias frozen)

### 4.2 Observability Analysis

| State | Observable from | Notes |
|-------|----------------|-------|
| N, E | GNSS position | Directly |
| D | GNSS altitude, baro | Via bias-corrected baro + GNSS |
| vN, vE | GNSS velocity, model pseudo | Directly + model constraint |
| vD | GNSS vertical vel, baro (via D coupling) | Baro provides indirect velocity info |
| baro_bias | GNSS altitude vs baro | Only observable when both GNSS and baro active |
| wN, wE | Model pseudo-measurement | Only when heading confidence > 0.6 AND guided states |

**Critical observability gaps**:
1. **Wind during non-guided states**: wN, wE are unobservable in BOOT, WAIT_FOR_DROP, WAIT_FOR_STABLE_DESCENT. They coast on initial estimate with growing uncertainty. This is acceptable because wind estimation during these states would be unreliable anyway (no airspeed reference before parafoil deployment).

2. **Baro bias during GNSS dropout**: Intentionally frozen (Q_bias = 0). The bias is slowly varying (thermal drift), so freezing for 5-10s is safe. Longer dropout would accumulate baro drift error.

3. **D and baro_bias coupling**: Both baro_bias and D affect the barometric measurement. With only baro, the system is unobservable (can't distinguish altitude change from bias change). GNSS altitude resolves this, but with poor GNSS vertical accuracy (R_v = 4.0 m² floor), bias convergence is slow. **RTK dramatically improves this.**

### 4.3 Q/R Realism

**R matrices** — well justified from datasheets:
- GNSS horizontal: `max((hacc_mm/1000)², 1.0)` — u-blox reports real accuracy, floor prevents underconfidence
- GNSS vertical: `max((vacc_mm/1000)², 4.0)` — vertical accuracy ~2× worse, matches u-blox specs
- GNSS velocity: 0.0625 m²/s² (= 0.25 m/s σ) — u-blox Doppler velocity spec is 0.05-0.1 m/s, so this is conservative (good)
- Baro: 1.0 m² — BMP280 relative accuracy ±1m, appropriate
- Model: 4.0 m²/s² calibrated, 16.0 uncalibrated — model error ~2 m/s is realistic

**Q matrices** — reasonable:
- Position Q = 0.01 m²/s — small, appropriate since position is driven by velocity
- Velocity Q = 2.0 m²/s³ — ~1.4 m/s/√s, accounts for gusts and model error. Might be slightly high for calm conditions but safe.
- Baro bias Q = 0.005 m²/s — 0.07 m/√s drift, consistent with BMP280 thermal drift over a 2-minute descent
- Wind Q = 0.25 m²/s³ — 0.5 m/s/√s, reasonable for atmospheric turbulence

**Concern**: Q is not adaptive to conditions. In calm air, Q_vel = 2.0 is too high (smooths out true velocity changes); in gusty air, it might be too low. The gust detector reduces *control gains* but doesn't inflate Q. **Recommendation**: Consider increasing Q_vel during gust_active by 1.5-2×.

### 4.4 Wind Convergence Time

Wind states start at P_init = 12.0 m² (σ = 3.5 m/s). Model pseudo-measurement R = 4.0 m²/s² (calibrated). With 10 Hz GNSS providing velocity updates:

Approximate convergence:
- After 10 updates (~1s): P_wind ≈ 3-4 m²
- After 30 updates (~3s): P_wind ≈ 1.5-2.0 m²
- Steady state: P_wind ≈ 0.8-1.5 m² depending on heading quality

**The wind estimate will be useful within 2-3 seconds of guided descent start.** This is fast enough — the system typically starts guidance at 200+ meters AGL (~35-40s of flight time).

### 4.5 Filter Divergence Conditions

The `ekf9Healthy()` function checks:
- NaN/Inf in state vector
- P diagonal negative or > 1e6 or NaN

**Potential divergence paths**:
1. **Stale heading causing bad model updates**: If heading is stuck but confidence remains high, the model pseudo-measurement will inject wrong information. Mitigated by confidence threshold (0.6) and NIS gating (15.0).
2. **Long GNSS dropout**: After ~30s, covariance will grow large. The Q_vel inflation helps but P could reach 1e4+ territory. The 1e6 threshold is generous — could tighten to 1e4 for earlier detection.
3. **Numerical underflow**: Diagonal floor of 1e-6 prevents covariance collapse. Joseph form prevents numerical issues. Symmetry enforcement runs every update. **Low risk.**

**Missing**: No automatic EKF reset mechanism. If `ekf9.healthy` goes false, it stays false forever. The code should reinitialize the EKF if health is lost and GNSS is available.

---

## Part 5: Guidance & Trajectory Evaluation

### 5.1 MPC Formulation

**Implementation** (line 1279-1336):
- 21 uniformly-spaced control samples in [-1, +1]
- 12-step horizon, dt = 0.4s → 4.8s lookahead
- Constant control throughout horizon (no receding optimization)
- Cost = final_distance + |control| × 0.15

**Strengths**:
- Wind-aware: uses altitude-layered wind in forward simulation
- Servo dynamics modeled (first-order lag with SERVO_TIME_CONSTANT_S)
- Turn rate physics included (bank → turn rate → heading change)
- Computationally cheap (21 × 12 = 252 forward steps per iteration)

**Weaknesses**:
1. **Constant control**: Real MPC optimizes a control *trajectory*, not a single value. With constant control, the MPC can't plan S-curves or energy-optimal paths. For a 4.8s horizon this is acceptable at high altitude but suboptimal below 100m.
2. **No terminal cost**: The cost is purely final distance — no penalty for arriving at a bad heading or with poor energy state. Adding a heading-to-target term would improve final approach setup.
3. **No energy management in cost**: The separate glide-slope controller handles energy, but MPC and glide-slope can fight each other. Integrating energy into MPC cost would be cleaner.
4. **4.8s horizon**: At 11 m/s ground speed, this looks ahead ~53m. At 200m AGL (35s to landing), this captures only 14% of remaining flight. Missing the big picture can cause poor energy management in strong wind.
5. **Discrete resolution**: 21 samples gives ~0.1 control resolution, which is adequate but not precise. 41 samples would cost 2× compute but give better resolution.

### 5.2 Into-Wind Final Approach

**Current behavior**: Below 50m, the system switches from MPC to heading-following (line 1399-1403). Below 30m, cross-track PD controller with EKF-based error drives the final approach.

**Missing**: There is **no explicit into-wind final approach leg**. The system follows a straight-line bearing to the target. In moderate wind, this works. In strong wind (>5 m/s), the optimal strategy is:
1. Fly downwind of the target at altitude
2. Turn into the wind for the final approach
3. Approach from downwind — this maximizes ground time near the target and reduces ground speed, giving more time for corrections

**This is the single biggest precision limiter in the guidance algorithm.** Without into-wind approach, in 5 m/s wind the system arrives at the target traveling at ~16 m/s ground speed (11 m/s airspeed + 5 m/s tailwind) instead of ~6 m/s (11 - 5 headwind). The 1-2s GNSS latency at 16 m/s produces 16-32m of uncontrolled drift — far exceeding the 1m target.

### 5.3 Energy Management

The glide-slope controller (line 667-687) modulates symmetric brake to control sink rate:
- Target sink varies linearly from 5.6 m/s (high) to 4.6 m/s (low)
- PI controller with KP=0.12, KI=0.02

**Issue**: The glide-slope target sink rate is hardcoded, not derived from required glide slope to the target. If the system is upwind and far from the target, it should brake less (lower sink, higher glide ratio) to extend range. If it's downwind and close, it should brake more. **The current system cannot adapt energy management to wind conditions.**

### 5.4 Minimum Turn Radius

- MAX_BANK_ANGLE_RAD = 0.48 rad (~27.5°)
- At 11 m/s airspeed: turn rate = g × tan(0.48) / 11 = 0.46 rad/s
- Turn radius = 11 / 0.46 = 24m

This means the system **cannot correct for position errors smaller than ~24m** using pure heading changes. Below this radius, the cross-track PD controller and lateral damping are the only mechanisms. This is adequate — the cross-track controller should keep errors well within this range by the time terminal homing starts at 30m.

### 5.5 State-of-the-Art Comparison

Research parafoil guidance systems (e.g., Draper Labs, US Army JPADS, university AGAS systems) typically use:
1. **Band steering**: Fly a circular holding pattern at altitude, then commit to final approach when geometry is right — **not implemented here**
2. **Multi-phase trajectory optimization**: Plan a full descent trajectory including energy and heading management — **not implemented**
3. **Into-wind final approach**: Nearly universal in precision systems — **not implemented**

The current approach (MPC → heading following → cross-track PD) is a reasonable simplified version but lacks the strategic planning that achieves consistent sub-meter results.

---

## Part 6: Control System Evaluation

### 6.1 Loop Frequency

- Main loop: runs as fast as possible (no `delay()`)
- GNSS: 10 Hz (line 1428: `gnss.setNavigationFrequency(10)`)
- BMP280: reads every loop (~20-50 Hz depending on I2C speed), sink rate updated at 10 Hz (100ms interval)
- BNO085: 50 Hz report rate (line 1575-1577)
- EKF prediction: only at GNSS rate (triggered in `updateGNSS()`)
- Servo update: every loop via `setServosNormalized()` rate limiting

**Issue**: The EKF is only predicted at GNSS update rate (~10 Hz), not every loop iteration. Between GNSS updates, the EKF state is stale. The barometric update calls `ekf9UpdateBaro()` which does a measurement update but no preceding prediction step. This means the baro update is applied to a slightly stale state — the D prediction hasn't advanced since the last GNSS-triggered predict.

**Recommendation**: Run `ekf9Predict(dt)` at the start of every main loop iteration (20-50 Hz), and have measurement updates happen asynchronously. This gives smoother state estimates between GNSS updates.

**For control purposes**: The servo rate limiter (SERVO_MAX_RATE = 2.0/s) and servo time constant (0.10s) mean the mechanical actuator bandwidth is ~10 rad/s. The parafoil's dynamic bandwidth is ~0.5-1.0 rad/s (turn rate 0.46 rad/s). So the 10 Hz control rate is adequate — the parafoil can't respond faster than ~1 Hz regardless.

### 6.2 Heading PID Stability

PID gains: KP=0.9, KI=0.05, KD=0.12

For a parafoil with turn rate ≈ 0.46 rad/s per unit control:
- Open-loop gain at heading error = 1 rad: 0.9 × 0.46 ≈ 0.41 rad/s heading rate
- With wind factor reducing gains to 0.6×: 0.25 rad/s

This gives an effective closed-loop bandwidth of ~0.3-0.5 rad/s, which is conservative but stable. The D-term provides damping against oscillation.

**Anti-windup**: Integral clamped to ±1.5 (line 1362). At KI=0.05, this saturates at ±1.5/0.05 = 30 seconds of steady error. This is very conservative — steady errors lasting 30s indicate a fundamental problem (persistent crosswind). The clamp could be tighter (±0.5) without losing performance.

**Gain scheduling**: Altitude-based gain interpolation (line 1395-1397) and wind-based reduction (line 1366-1371) are good practices. The wind gain reduction prevents aggressive maneuvering in high wind. Gust factor (0.7) provides temporary gain reduction during gusts.

### 6.3 Cross-Track PD Controller (Terminal Homing)

KP_CROSSTRACK = 0.07, KD_CROSSTRACK = 0.18

The cross-track error is computed in body frame (perpendicular to heading). This is correct for the terminal phase where the heading is approximately toward the target.

**D/P ratio**: 0.18/0.07 = 2.6 — this is heavily damped, which prevents oscillation but may be slow to correct cross-track errors. Given the short time window (30m AGL at 5.5 m/s sink ≈ 5.5 seconds), some undershoot is expected.

**Lateral velocity damping** (line 1406-1411): Uses EKF velocity in body frame. Gain = 0.15. This provides additional damping against lateral drift — essentially feedforward compensation for cross-wind. **This is a good feature that significantly improves terminal precision.**

### 6.4 Servo Smoothness

Rate limiting: 2.0 units/s (line 1711). At ±300 µs range, this means full-scale deflection takes 0.5s. This is slower than the MG92B's capability (~0.1s for 60°) but prevents jerky control that would excite parafoil dynamics.

Deadband: 0.02 (line 1706) — prevents servo chatter around neutral.

**No filtering on servo commands**: The raw control output goes through rate limiting but not low-pass filtering. High-frequency noise in the heading PID (especially the D-term) could produce rapid small oscillations within the rate limit. A simple first-order filter with ~0.1s time constant on the servo command would help.

---

## Part 7: Sensor Robustness

### 7.1 GNSS (u-blox ZED-X20P)

**Failure modes handled**:
- Fix loss: `gnss_fix_type < 3` blocks EKF updates, wind estimation, and QNH calibration. **Good.**
- Stale data: `MAX_GNSS_AGE_MS = 1500` in `guidanceSafe()`. **Good.**
- Poor accuracy: Dynamic capture radius scales with fix quality (line 1447-1451). **Good.**
- RTK dropout: Falls back to standard 3D fix. R adapts via accuracy report. **Good.**
- Multipath/HDOP spikes: Chi-squared innovation gating (NIS > 9.21) rejects outliers. **Good.**

**Failure modes NOT handled**:
- **Spoofing/jamming**: No detection mechanism. Low risk for CanSat competition.
- **Position jump on re-acquisition**: After long dropout, the first GNSS fix may be poor. The re-acquisition R inflation (5 updates) mitigates this. **Adequate.**
- **Velocity error at low speed**: Below 0.5 m/s, ground track is invalid (line 1460-1464). However, GNSS velocity (used by EKF) still works — Doppler velocity is valid even at rest. **No issue.**

### 7.2 IMU (BNO085)

**Failure modes handled**:
- Heading jump rejection: >1.2 rad in <150ms is rejected (line 1629-1630). **Good.**
- Staleness: heading_valid checked with 1s timeout (line 547, 553). **Good.**
- Confidence degradation: heading_confidence tracks both delta magnitude and update interval. **Good.**

**Failure modes NOT handled**:
- **BNO085 I2C failure**: No re-initialization on communication failure. If BNO085 locks up, `bno08x.getSensorEvent()` returns false forever. Heading goes stale after 1s and guidance falls back to ground track. **Acceptable degradation.**
- **Magnetic distortion**: BNO085 has internal mag calibration, but strong nearby magnets (e.g., servo motors, LoRa module) can corrupt the heading. The auto-heading calibration compensates for static offset but not dynamic distortion. **Risk: moderate.**
- **Quaternion staleness**: `imu_quat_valid` is set but never used by the EKF. The quaternion is stored for future body-to-NED rotation but isn't currently consumed. **Not a bug — prepared for future use.**

### 7.3 Barometer (BMP280)

**Failure modes handled**:
- QNH not calibrated: Falls back to GNSS altitude, then standard atmosphere (line 1534-1540). **Good.**
- QNH accuracy: 5-sample average with vertical accuracy gate (line 1491-1492). **Good.**
- Raw sink rate noise: Low-pass filter with α=0.35 (line 1548-1549). Filtered output clamped to [0, 9] m/s. **Good.**
- Large altitude jumps handled by the EKF9's baro_bias state

**Failure modes NOT handled**:
- **Dynamic pressure effect**: In forward flight, airflow over the BMP280 can cause pressure errors of ~0.5-2 hPa (5-17m altitude error). The EKF baro_bias state will absorb this as a slowly-varying offset, which is correct if the effect is roughly constant. **During maneuvers** (turning, braking), the dynamic pressure changes rapidly — this will appear as baro noise. R_baro = 1.0 m² may be too tight for dynamic conditions. **Recommendation**: Increase R_baro to 2.0-4.0 during active maneuvering.
- **BMP280 I2C failure**: No re-initialization. If BMP280 fails, `bmp.readPressure()` returns garbage. The EKF baro update will see a large innovation, which the chi-squared gate (NIS > 12.0) should reject. **Partially mitigated.**
- **Temperature lag**: BMP280 temperature compensation lags in rapid descent (200+ m descent in 30-40s with ~6°C lapse rate). This causes ~0.5-1m altitude error. The baro_bias state absorbs most of this. **Acceptable.**

### 7.4 SD Card

**Failure modes handled**:
- SD init failure: Warning printed, `logFile` stays null, all logging operations check `if (logFile)`. **Good.**
- Write latency: Flush every 10s instead of every write (line 1884-1888). **Good.**

**Failure modes NOT handled**:
- **Power loss during write**: No wear leveling, no journaling. A power loss during SD write could corrupt the file. For flight data logging this is acceptable — data up to the last flush is safe.
- **SD card full**: No check for remaining space. If the card fills during flight, `logFile.printf()` silently fails. **No impact on flight safety** — logging is telemetry only.

---

## Part 8: Software Reliability

### 8.1 Blocking Calls

**I2C operations**: `bmp.readPressure()`, `bno08x.getSensorEvent()` are blocking I2C transactions. At 400 kHz I2C, each transaction takes ~0.5-1ms. With 3 sensors (BMP280, BNO085, GNSS), worst case ~3-5ms per loop. **Acceptable.**

**GNSS polling**: `gnss.checkUblox()` processes the Serial5 buffer. With autoPVT, this is non-blocking. `gnss.getPVT()` returns cached data. **No blocking.**

**SD card**: `logFile.printf()` can block for 1-10ms during SD sector writes. `logFile.flush()` can block for 10-100ms during cluster allocation. The 10s flush interval limits this to rare events. **Acceptable, but a flush at the wrong time could cause a 100ms control gap.** Consider flushing only during non-critical states (WAIT_FOR_DROP, LANDED).

**LoRa**: `radio.startTransmit()` is non-blocking. `radio.finishTransmit()` is called 200ms later in `checkLoRaTxDone()`. **Good — non-blocking design.**

### 8.2 Memory Usage (Estimated)

**Static RAM**:
- EKF9State: 9×8 (x) + 81×4 (P) + misc ≈ 420 bytes
- Wind layers: 80×8×2 + 80×4 = 1,600 bytes
- Servo, GNSS, baro globals: ~200 bytes
- String constants (Serial.println): in Flash
- Total static: ~3-4 KB
- Stack: ~2 KB worst case (9×9 matrix temporaries in EKF)
- **Total: ~6 KB of 512 KB SRAM (1.2%)** — very safe

**Flash**:
- Code: ~30-50 KB estimated
- Libraries: ~80-120 KB (GNSS, BNO085, RadioLib, SD)
- **Total: ~150 KB of 2 MB Flash** — very safe

### 8.3 NaN/Inf Propagation

**Paths checked**:
1. Division by zero in `ekf9UpdateGeneral()`: S < 1e-8 check prevents div/0 (line 761). **Safe.**
2. Division by zero in heading PID: dt clamped to [0.005, 0.2] (line 1357). **Safe.**
3. Division by zero in `turnRateFromBank()`: airspeed < 0.1 returns 0 (line 583). **Safe.**
4. Division by zero in `lookupTable()`: denominator `x[i+1]-x[i]` could be zero if two table entries are equal. Unlikely with current tables but not guarded. **Minor risk.**
5. `sqrt()` of negative: `distanceMeters()` uses `sqrt(a)` where `a` is a sum of squares — always ≥ 0. **Safe.**
6. `pow()` domain: `pow(pressure_hPa / sea_level_pressure_hpa, 1.0/5.255)` — if pressure is negative or zero, result is NaN. Pressure is from sensor, should always be positive. **Low risk.**

**EKF NaN check**: `ekf9Healthy()` checks all 9 state elements and P diagonal for NaN/Inf. If found, healthy=false. **But there's no recovery** — once healthy goes false, the system falls back to raw GNSS forever. Should add EKF reinit capability.

### 8.4 Loop Timing

**Worst case per loop**:
- I2C reads: ~3 ms
- EKF predict + 6 updates + model: ~1-2 ms (9×9 matrices at 600 MHz)
- MPC (21 × 12 sims): ~0.5-1 ms
- SD write: ~1 ms (non-flush)
- LoRa check: ~0.1 ms
- **Total: ~6-8 ms, leaving 12-14 ms margin for 50 Hz**

**SD flush worst case**: ~100 ms. Happens every 10s. During this time, one control cycle is missed. The servo rate limiter ensures smooth output even with a skipped cycle. **Acceptable but not ideal.**

---

## Part 9: Monte Carlo Thought Experiment

### Scenario 1: Light Wind (0-2 m/s)

**Trajectory**: Near-straight descent. MPC finds optimal heading early. Minimal corrections needed.
**Wind estimation**: Slow to converge (small wind signal hard to distinguish from heading error). P_wind stays higher (~3-4 m²) than in stronger wind.
**Terminal phase**: Cross-track error dominated by heading accuracy (~2-5°). At 11 m/s airspeed, 3° heading error = 0.6m lateral error per second. Over 5s terminal phase: ~1-3m miss.
**Expected CEP**: 2-4m (standard GNSS), 0.3-0.8m (RTK)

### Scenario 2: Moderate Wind (3-6 m/s)

**Trajectory**: Significant drift during descent. MPC plans reasonable trajectory but with constant control assumption. Wind layers help landing prediction.
**Key issue**: No into-wind final approach. System arrives at target with ground speed 11±5 = 6-16 m/s depending on approach direction. If approaching downwind: ground speed ≈ 16 m/s, terminal phase lasts only 30m/16 ≈ 2s — insufficient for cross-track correction.
**Expected CEP**: 5-10m (standard GNSS), 1-3m (RTK) — dominated by approach direction luck

### Scenario 3: Strong Wind (7-10 m/s)

**Trajectory**: Severe drift. Ground speed ranges from 1-21 m/s depending on heading. System may not be able to reach target if launched upwind with insufficient altitude.
**Wind gain reduction**: Kicks in above 4 m/s, reducing control authority to 60% at 8 m/s.
**Safety check**: `MAX_WIND_FOR_GUIDANCE = 8.0 m/s` — above this, guidance goes neutral. **Good safety feature.**
**At 7 m/s wind**: Glide ratio = 2.0 → horizontal airspeed = 11 m/s. Wind > 50% of airspeed. Upwind ground speed = 4 m/s. Time to cover 50m upwind = 12.5s but only 9s before landing at 5.5 m/s sink. **May not reach target if upwind approach needed.**
**Expected CEP**: 8-20m (standard GNSS), 3-8m (RTK) — very approach-direction dependent

### Scenario 4: GNSS Dropout 5s During Terminal Homing (30m AGL)

**Timeline**: 30m AGL → 5.5 m/s sink → reaches ground in 5.5s. 5s dropout means essentially no GNSS for entire terminal phase.
**EKF behavior**: Coasts on velocity model. Position error grows at ~sqrt(2.0 × 5) ≈ 3.2 m/s/√s → after 5s: ~7m position uncertainty.
**Control**: Cross-track controller trusts EKF position, which drifts. Baro altitude still works (bias frozen). State machine transitions (FLARE, TERMINAL) still trigger correctly.
**Expected miss**: 5-15m — EKF coast is the best available option but insufficient for 1m precision.

### Scenario 5: 90° Wind Shift at 30m AGL

**Impact**: Sudden 90° wind change means:
1. Global wind estimate is now wrong — takes ~3s to converge (α=0.03 filter)
2. EKF wind states: model pseudo-measurement will detect mismatch, chi-squared might gate initial updates (NIS > 15). After 2-3 accepted updates, wind states adjust.
3. Landing prediction suddenly wrong by wind_speed × (time_to_land / 2)
4. Cross-track controller will see unexpected lateral drift and try to correct, but at 30m AGL there's only ~5s left.

**Expected miss**: 3-10m — depends on wind magnitude. At 3 m/s wind, shift causes ~5-8m prediction error, partially corrected. At 6 m/s, shift causes ~12-18m error, mostly uncorrected.

### Scenario 6: One Servo Stuck at Neutral

**Impact**: Only one brake line functional. System can only turn in one direction. Symmetric braking impossible.
**Detection**: None. The code sends servo commands assuming both work. No feedback from servos.
**MPC response**: Will find that only positive OR negative turn commands work. Will optimize within the working set. But can't brake symmetrically for energy management.
**Expected miss**: 5-30m — completely depends on whether the needed turns happen to be in the working direction. If target requires opposite-direction turn: catastrophic miss.

### Scenario 7: IMU Garbage for 2s

**Impact**: BNO085 reports garbage quaternion for 2s.
**Heading jump filter**: If garbage heading changes by >1.2 rad in <150ms, it's rejected (line 1629-1630). **This protects against sudden jumps.**
**If garbage passes the filter** (slowly drifting heading): heading_confidence degrades due to large delta_factor. At confidence < 0.6, EKF model update is disabled. At confidence < 0.4, wind estimation stops. Guidance falls back to ground track heading.
**Recovery**: After 2s, BNO085 returns good data. Heading confidence rebuilds in ~0.5s. **Graceful degradation.**
**Expected miss**: 2-5m — mostly from 2s of degraded heading, partially compensated by ground track fallback.

### Scenario 8: Barometer 10 hPa Offset (Sudden QNH Error)

**Magnitude**: 10 hPa ≈ 85m altitude error.
**EKF response**: The baro measurement will show a large innovation. NIS = (85)²/S where S ≈ P_D + R_baro ≈ 10. NIS ≈ 722, far exceeding threshold of 12.0. **Baro update rejected.** The EKF coasts on GNSS altitude alone. P_D and P_bias grow due to process noise, but altitude remains accurate from GNSS.
**If QNH error is gradual** (thermal drift): The baro_bias state tracks this. With GNSS constraining D, the bias state absorbs the drift. P_bias grows but stabilizes. **This is exactly what the bias state is designed for.**
**State machine impact**: If baro error corrupts `fused_alt_msl`, state transitions (FLARE at 3m, TERMINAL at 1m) fire at wrong altitude. With EKF9 altitude writeback active, this is prevented. **If EKF is unhealthy** and baro error exists: state machine uses wrong altitude. **Could cause FLARE at 88m instead of 3m.**
**Expected miss with EKF healthy**: 0.5-2m — GNSS-only altitude is adequate. With EKF unhealthy: catastrophic.

---

## Part 10: What Is Missing

### 10.1 Into-Wind Final Approach (Critical)

Every competitive precision airdrop system uses into-wind final approach. The concept:
1. At altitude, fly to a point downwind of the target
2. Turn into the wind
3. Final approach has minimum ground speed → maximum time for corrections → minimum overshoot

**Impact of missing this**: In 5 m/s wind, a tailwind approach has 3× the ground speed of a headwind approach. Landing precision scales roughly linearly with ground speed in the final seconds. This alone could improve CEP from 5-10m to 2-4m.

### 10.2 Ground-Level Wind Estimation

The wind profile during descent captures wind at various altitudes. But the wind at ground level (0-10m) is often different from the wind at 30m due to surface friction, buildings, and terrain. The system has `MIN_WIND_UPDATE_ALT_M = 10.0` — no wind updates below 10m.

**Impact**: The final 10m of flight (~2s) uses wind estimated at higher altitude. If ground-level wind is 2 m/s different, this creates 2-4m of uncompensated drift.

### 10.3 Trajectory Optimization / Successive Convexification

Research systems (e.g., SAMARA, Draper AGAS) use full trajectory optimization:
- Plan the entire descent path from current position to target
- Account for wind profile, energy constraints, turn radius
- Re-plan every few seconds

This is computationally expensive but achievable on a Teensy 4.0 (600 MHz ARM Cortex-M7). The current MPC with 4.8s horizon is a local optimizer that can't reason about the full descent.

### 10.4 Dynamic Model Adaptation

The aerodynamic model (sink rate, glide ratio, turn rate tables) is calibrated once before flight. During flight, the actual aerodynamic performance may differ due to:
- Payload mass slightly different from calibration
- Parafoil deployment quality (partially open cells)
- Temperature/density altitude effects

An online model adaptation system could track the actual sink rate and glide ratio and update the EKF model pseudo-measurement accordingly. This would improve wind estimation and landing prediction accuracy.

### 10.5 Pre-Flight Wind Profiling During Ascent

If the CanSat is carried to altitude by drone or balloon, it could log GNSS ground speed during ascent (when it's not flying, so ground_speed ≈ wind_speed). This would initialize the wind layers with real data instead of zeros, giving the system a head start on wind estimation after deployment.

### 10.6 IMU-Aided Prediction

The BNO085 provides accelerometer data at 50 Hz. In the EKF prediction step, accelerometer data rotated to NED (using the stored quaternion) could improve velocity prediction during GNSS gaps. Currently, the EKF uses constant-velocity prediction (no accelerometer input). During turning maneuvers, this means the velocity estimate lags the true velocity change.

**Benefit**: ~2-3× better velocity estimation during GNSS dropout, especially during turns. Requires careful handling of gravity subtraction and vibration rejection.

### 10.7 Automatic EKF Recovery

If `ekf9.healthy` goes false, the system falls back to raw GNSS forever. There's no mechanism to:
1. Detect when conditions have improved
2. Reinitialize the EKF with fresh data
3. Resume EKF-based navigation

This should be added: if healthy=false and GNSS is available for >3s, reinitialize.

---

## Part 11: Honest Verdict & Roadmap

### 11.1 Realistic CEP Estimate

Based on the analysis above:

| Condition | CEP (Standard GNSS) | CEP (RTK Fixed) |
|-----------|---------------------|-----------------|
| Light wind (0-2 m/s) | 3-5m | 0.5-1.5m |
| Moderate wind (3-6 m/s) | 6-12m | 2-5m |
| Strong wind (7-10 m/s) | 10-25m | 5-12m |
| Average (mixed conditions) | **6-10m** | **2-4m** |

**Sub-1-meter CEP is NOT achievable with the current system in any wind condition** using standard GNSS.

**Sub-1-meter CEP is achievable with RTK in light wind only** (0-2 m/s), and even then it requires luck with approach direction.

### 11.2 Single Biggest Precision Limiter

**Without RTK**: GNSS horizontal accuracy (1.5-2.5m CEP for standard 3D fix). No algorithm can beat sensor accuracy. The EKF smooths trajectories but can't add information that isn't there.

**With RTK**: The **lack of into-wind final approach**. With RTK providing 2cm positions, the system has the sensor accuracy for sub-meter, but the guidance doesn't set up the optimal final approach geometry. In 3+ m/s wind, the system frequently arrives at the target from the wrong direction, traveling too fast for the cross-track controller to correct.

### 11.3 Tiered Improvement Roadmap

#### Tier 1: 5-10m CEP → 3-5m CEP (Software Only)

1. **Into-wind final approach** (2-3 days work): At 100m AGL, compute the optimal approach point (downwind of target by ~50m). Navigate to that point, turn into wind, fly straight to target. This single change is worth 2-4m CEP improvement in moderate wind.

2. **EKF prediction every loop** (1 hour work): Move `ekf9Predict(dt)` to the start of `loop()` so estimates are fresh between GNSS updates.

3. **EKF auto-recovery** (1 hour work): Reinitialize EKF after health failure when GNSS is available.

4. **Servo command filtering** (30 min work): Low-pass filter on servo output to reduce oscillation.

#### Tier 2: 3-5m → 1-3m CEP (RTK Required)

5. **RTK ground station** (hardware + 1 day software): The ZED-X20P supports RTK corrections via RTCM3. The ground relay already exists (`rtk_relay.py`). With RTK fixed, horizontal accuracy drops to 2cm. The EKF's R adapts automatically.

6. **Dynamic R_baro** (1 hour work): Inflate baro R during active maneuvering to account for dynamic pressure effects.

7. **Extended MPC horizon** (2 hours work): Increase to 30-step horizon with variable dt (0.2s near, 1.0s far). Add terminal cost for heading-to-target alignment.

8. **Pre-flight wind profiling** (1 day work): Log wind during ascent, initialize wind layers.

#### Tier 3: 1-3m → 0.3-1.0m CEP (Significant Engineering)

9. **Full trajectory optimization** (1-2 weeks): Replace MPC with multi-phase trajectory planner that optimizes the entire descent including energy management, approach geometry, and wind compensation. Use band steering pattern at altitude.

10. **IMU-aided EKF prediction** (2-3 days): Add accelerometer data to EKF prediction for better velocity between GNSS updates. Requires body-to-NED rotation via stored quaternion.

11. **Online model adaptation** (3-5 days): Track actual vs predicted sink rate and glide ratio. Adjust aerodynamic tables in real time.

12. **Ground-level wind compensation** (2 days): Use final approach data (below 10m) to estimate ground wind and apply last-second corrections.

#### Tier 4: <0.3m CEP (Physical Limits)

At this level, precision is limited by:
- **Parafoil dynamics**: A 0.14 m² ram-air parafoil has ~0.5-1m of "slop" in directional control due to canopy flexibility, line stretch, and pilot delay
- **Ground wind turbulence**: Even with perfect estimation, ground-level gusts cause 0.2-0.5m random scatter
- **Flare dynamics**: The 3m flare pulls the system forward by ~1-2m depending on timing and speed
- **Timing precision**: At 5 m/s ground speed, 100ms of servo timing error = 0.5m

**Achieving <0.3m would require**: A larger, more responsive parafoil (0.3+ m²), faster servo actuators, and possibly active ranging to the ground (lidar/sonar for final meter precision).

### 11.4 What I'd Do Differently From Scratch

1. **Start with into-wind approach from day one** — it's the foundation of parafoil precision
2. **Use a larger parafoil** (0.25-0.35 m²) for lower wing loading, slower speed, and better control authority
3. **Two EKF modes**: GNSS-primary (standard) and RTK-primary with tighter Q/R for when RTK is available
4. **Full-descent trajectory planner** instead of MPC + phase-based control
5. **On-board accelerometer integration** in the EKF from the start
6. **Hardware PWM** instead of Servo library for more precise timing
7. **Dedicated landing sensor** (ultrasonic or ToF lidar) for the final 5m — GNSS vertical is the weakest link near ground

### 11.5 Bottom Line

The v4.2 firmware is a **solid, well-structured autonomous parafoil guidance system**. The 9-state EKF, chi-squared gating, adaptive filtering, and wind estimation are technically sound. The code is clean, the safety mechanisms are appropriate, and the bugs from v4.0 have been fixed.

**The honest truth**: With standard GNSS, this system will land **within 5-10 meters** of the target in typical conditions. With RTK and the into-wind approach modification (Tier 1 item #1), it can achieve **1-3 meters consistently**. Sub-1-meter requires RTK + trajectory optimization + model adaptation, and sub-0.3m is at the physical limit of this size parafoil.

**The single best investment of engineering time is implementing into-wind final approach.** It costs 2-3 days of work and delivers more CEP improvement than any other single change.
