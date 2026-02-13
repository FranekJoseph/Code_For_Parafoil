/*
 * AeroTrackNow CanSat — Production Flight Firmware v4.6
 * ======================================================
 * Autonomous parafoil guidance for precision landing.
 *
 * Hardware:
 *   Teensy 4.0, ZED-X20P GNSS (Serial5, 38400), BMP280 (I2C 0x76),
 *   BNO085 (I2C 0x4A), SX1262 LoRa (433MHz), SD card, 2x MG92B servos.
 *
 * Parafoil:
 *   Ram-air, DA2 airfoil, 8 cells, 0.141 m² active area, 0.550 m projected span.
 *   System mass 0.350 kg. Differential D-line brake steering.
 *
 * What this code does:
 *   1. Waits for drop detection (free-fall accelerometer spike or altitude change)
 *   2. Waits for stable parafoil descent
 *   3. Guides toward target using MPC (high alt), heading control (mid alt),
 *      and cross-track EKF controller (low alt)
 *   4. Flares at 3m, goes neutral at 1m, detects landing
 *
 * Before flight:
 *   1. Run 4 calibration drops with test_firmware/drop_test.ino
 *   2. Run: python analysis/process_drops.py <sd_card_path>
 *   3. Copy output values to CALIBRATION SECTION below
 *   4. Set target coordinates in TARGET SECTION below
 *   5. Upload to Teensy
 *   See COMPETITION_GUIDE.md for full instructions.
 */

#include <Arduino.h>
#include <Wire.h>
#include <Servo.h>
#include <SD.h>
#include <SparkFun_u-blox_GNSS_Arduino_Library.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_BNO08x.h>
#include <RadioLib.h>

// =====================================================================
//  HARDWARE PINOUT — matches your Teensy 4.0 wiring, DO NOT CHANGE
// =====================================================================
static constexpr int PIN_GNSS_RX       = 21;   // Serial5 RX
static constexpr int PIN_GNSS_TX       = 20;   // Serial5 TX
static constexpr int PIN_I2C_SDA       = 18;
static constexpr int PIN_I2C_SCL       = 19;
static constexpr int PIN_LORA_CS       = 10;
static constexpr int PIN_LORA_DIO1     = 7;
static constexpr int PIN_LORA_RESET    = 8;
static constexpr int PIN_LORA_BUSY     = -1;   // not connected
static constexpr int PIN_SD_CS         = 23;
static constexpr int PIN_SERVO_LEFT    = 3;
static constexpr int PIN_SERVO_RIGHT   = 4;

// =====================================================================
//  TARGET COORDINATES — SET BEFORE EVERY FLIGHT
// =====================================================================
// Enter your landing target GPS coordinates here.
// How to find altitude: Google Earth, or read GNSS MSL at the target spot.
// Set USE_HARDCODED_TARGET = true after entering valid coordinates.
//
static constexpr double HARDCODED_TARGET_LAT = 0.0;    // decimal degrees, e.g. 52.229770
static constexpr double HARDCODED_TARGET_LON = 0.0;    // decimal degrees, e.g. 21.011780
static constexpr double HARDCODED_TARGET_ALT = 0.0;    // meters MSL at the landing spot
static constexpr bool   USE_HARDCODED_TARGET = false;   // !! SET true WHEN COORDS ARE ENTERED !!

// =====================================================================
//  CALIBRATION VALUES — from process_drops.py output
// =====================================================================
// After 4 calibration drops, run:
//   python analysis/process_drops.py /path/to/sd_card/
// Copy the printed values here, replacing the defaults below.
//
// BRAKE_TABLE is fixed (the brake input levels tested):
static constexpr float BRAKE_TABLE[] = {0.0f, 0.25f, 0.5f, 0.75f, 1.0f};
static constexpr int   BRAKE_TABLE_SIZE = sizeof(BRAKE_TABLE) / sizeof(BRAKE_TABLE[0]);

// These are the values to REPLACE with process_drops.py output:
static constexpr float SINK_RATE_TABLE[]       = {5.5f, 5.9f, 6.4f, 6.9f, 7.2f};     // REPLACE
static constexpr float GLIDE_RATIO_TABLE[]     = {2.0f, 1.9f, 1.7f, 1.55f, 1.4f};     // REPLACE
static constexpr float TURN_RATE_SCALE_TABLE[] = {1.0f, 1.05f, 1.1f, 1.15f, 1.2f};    // REPLACE
static constexpr float NOMINAL_SINK_RATE       = 5.5f;     // REPLACE (sink at 0% brake)
static constexpr float PARAFOIL_GLIDE_RATIO    = 2.0f;     // REPLACE (glide at 0% brake)
static constexpr float HEADING_OFFSET_RAD      = 0.0f;     // REPLACE (from heading calibration)

// Stability detection thresholds (also from process_drops.py):
static constexpr float STABLE_SINK_MIN = 4.5f;   // REPLACE (nominal - 1.0)
static constexpr float STABLE_SINK_MAX = 6.5f;   // REPLACE (nominal + 1.0)

// =====================================================================
//  PHYSICAL PARAMETERS — from CDR and Surfplan data
// =====================================================================
static constexpr float PARAFOIL_AREA_M2       = 0.141f;  // active lift area
static constexpr float SYSTEM_MASS_KG         = 0.350f;
static constexpr float NOMINAL_AIRSPEED        = NOMINAL_SINK_RATE * PARAFOIL_GLIDE_RATIO;
static constexpr float SERVO_TIME_CONSTANT_S   = 0.10f;  // MG92B response time

// Wind profile (disabled by default; real-time estimation is preferred)
static constexpr bool  USE_SEEDED_WIND_PROFILE = false;
static constexpr float WARSAW_PROFILE_MAX_ALT_M = 2000.0f;
static constexpr float WARSAW_WIND_DIR_DEG[]   = {0.0f};
static constexpr float WARSAW_WIND_SPD_MPS[]   = {0.0f};
static constexpr int   WARSAW_WIND_BINS        = sizeof(WARSAW_WIND_SPD_MPS) / sizeof(WARSAW_WIND_SPD_MPS[0]);

// =====================================================================
//  CONTROL PARAMETERS
// =====================================================================
// Heading PID
static constexpr float KP_HEADING = 0.9f;
static constexpr float KI_HEADING = 0.05f;
static constexpr float KD_HEADING = 0.12f;
static constexpr float HEADING_D_FILTER_ALPHA  = 0.3f;    // low-pass on D-term (~0.15s tau at 20 Hz)
static constexpr float MAX_BANK_ANGLE_RAD      = 0.48f;   // ~27.5 degrees
static constexpr float MAX_TURN_RATE_RAD_S     = 0.8f;

// Heading quality
static constexpr float HEADING_JUMP_MAX_RAD    = 1.2f;
static constexpr uint32_t HEADING_JUMP_MAX_DT_MS = 150;
static constexpr float MIN_GROUND_SPEED_FOR_TRACK = 0.5f;
static constexpr float HEADING_CONFIDENCE_MAX_DELTA_RAD = 0.35f;
static constexpr float HEADING_CONFIDENCE_MIN_FOR_WIND  = 0.4f;
static constexpr uint32_t HEADING_CONFIDENCE_MAX_DT_MS  = 300;

// Heading calibration mode (set true, upload, point north, read serial, compute offset)
static constexpr bool  HEADING_CALIBRATION_MODE = false;

// Servo
static constexpr float SERVO_TRIM       = 0.0f;
static constexpr int   SERVO_NEUTRAL_US = 1500;
static constexpr int   SERVO_RANGE_US   = 300;   // ±300 µs from neutral
static constexpr float SERVO_MAX_RATE    = 2.0f;  // max change per second
static constexpr float SERVO_DEADBAND    = 0.02f;
static constexpr float SERVO_FILTER_ALPHA = 0.3f;  // low-pass on targets (~0.1s tau at 50 Hz)

// State machine altitudes (descending order)
static constexpr float FINAL_APPROACH_HEIGHT_M   = 50.0f;  // GUIDED_DESCENT → FINAL_APPROACH
static constexpr float TERMINAL_HOMING_HEIGHT_M  = 30.0f;  // FINAL_APPROACH → TERMINAL_HOMING
static constexpr float FLARE_HEIGHT_M            = 6.0f;   // → FLARE (dynamic trigger or altitude backup)
static constexpr float TERMINAL_HEIGHT_M         = 1.0f;   // → TERMINAL (neutral)
static constexpr float CAPTURE_RADIUS_M          = 1.0f;   // RTK precision
static constexpr float CAPTURE_RADIUS_GNSS_M     = 5.0f;   // standard GNSS
static constexpr float CAPTURE_RADIUS_POOR_M     = 10.0f;  // poor GNSS

// Stable descent detection
static constexpr uint32_t STABLE_HOLD_MS             = 1500;
static constexpr uint32_t STABLE_DESCENT_TIMEOUT_MS  = 15000;  // 15 s relaxed
static constexpr uint32_t STABLE_DESCENT_HARD_MS     = 20000;  // 20 s forced
static constexpr float    STABLE_SINK_MIN_RELAXED    = 3.0f;
static constexpr float    STABLE_SINK_MAX_RELAXED    = 8.0f;

// Drop detection
static constexpr float    DROP_ACCEL_SPIKE     = 8.0f;   // m/s² deviation from 1g
static constexpr int      DROP_DEBOUNCE_COUNT  = 3;
static constexpr double   DROP_ALT_CHANGE_M    = 50.0;   // altitude backup threshold

// Sink rate filtering
static constexpr uint32_t BARO_UPDATE_INTERVAL_MS = 100;  // ✓ FIXED: 10Hz for lower lag
static constexpr float    SINK_FILTER_ALPHA = 0.35f;      // ✓ FIXED: faster response (~0.3s tau)
static constexpr float    SINK_RATE_MAX     = 9.0f;

// Wind estimation
static constexpr float    WIND_FILTER_ALPHA       = 0.03f;   // global wind EMA (slow, for gust baseline)
static constexpr float    WIND_LAYER_FILTER_ALPHA = 0.20f;   // per-layer EMA (fast, single-pass convergence)
static constexpr float    MAX_WIND_ESTIMATE       = 18.0f;
static constexpr float    MAX_WIND_UPDATE_DELTA   = 8.0f;
static constexpr float    MAX_WIND_LAYER_DELTA    = 10.0f;
static constexpr float    MIN_WIND_UPDATE_ALT_M   = 10.0f;
// Non-uniform wind layers: 5m steps below 100m (20 layers), 25m above (76 layers)
static constexpr float    WIND_LAYER_FINE_STEP_M  = 5.0f;    // step below 100m
static constexpr float    WIND_LAYER_COARSE_STEP_M= 25.0f;   // step above 100m
static constexpr float    WIND_LAYER_FINE_CEIL_M  = 100.0f;  // transition altitude
static constexpr int      WIND_LAYER_FINE_COUNT   = 20;      // 100m / 5m
static constexpr int      WIND_LAYER_COARSE_COUNT = 76;      // (2000m - 100m) / 25m
static constexpr int      WIND_LAYER_COUNT        = 96;      // 20 + 76
static constexpr float    WIND_LAYER_DECAY_PER_S  = 0.0005f; // nearly frozen — each layer visited once
static constexpr float    MAX_WIND_FOR_GUIDANCE   = 8.0f;
static constexpr float    WIND_GAIN_REDUCTION_START = 4.0f;
static constexpr float    WIND_GAIN_MIN_FACTOR    = 0.6f;
static constexpr float    WIND_LAYER_SMOOTH_ALPHA = 0.12f;
static constexpr int      WIND_LAYER_BLEND_RADIUS = 2;

// Gust detection
static constexpr float    GUST_SPEED_SPIKE_MPS = 3.0f;
static constexpr uint32_t GUST_HOLD_MS         = 1500;
static constexpr float    GUST_GAIN_FACTOR     = 0.7f;

// Glide-slope management
static constexpr float GLIDESLOPE_TARGET_SINK_HIGH  = 5.6f;
static constexpr float GLIDESLOPE_TARGET_SINK_LOW   = 4.6f;
static constexpr float GLIDESLOPE_TARGET_HIGH_ALT_M = 200.0f;
static constexpr float GLIDESLOPE_TARGET_LOW_ALT_M  = 20.0f;
static constexpr float GLIDESLOPE_MAX_BRAKE         = 0.35f;
static constexpr float GLIDESLOPE_KP                = 0.12f;
static constexpr float GLIDESLOPE_KI                = 0.02f;

// Lateral damping
static constexpr float LATERAL_DAMPING_GAIN = 0.15f;

// Safety
static constexpr float    MAX_EKF_SPEED_MPS          = 25.0f;
static constexpr int      MIN_GNSS_SATS_FOR_GUIDANCE = 6;
static constexpr uint32_t MAX_GNSS_AGE_MS            = 1500;

// MPC — two-phase command sequences (captures turn-then-straighten maneuvers)
static constexpr int   MPC_HORIZON         = 12;
static constexpr int   MPC_PHASE1_STEPS    = 4;    // first phase: variable command
static constexpr int   MPC_PHASE2_STEPS    = 8;    // second phase: different command (hold)
static constexpr int   MPC_CMD_LEVELS      = 7;    // command levels per phase
static constexpr float MPC_CONTROL_WEIGHT  = 0.15f;
static constexpr float MPC_SMOOTH_WEIGHT   = 0.05f; // penalize command change between phases
static constexpr float APPROACH_GAIN      = 1.8f;

// Final Approach Line (FAL) trajectory planning
static constexpr float FAL_MIN_WIND_MPS          = 1.0f;   // below this, no FAL (fly direct)
static constexpr float FAL_FREEZE_HEIGHT_M       = 80.0f;  // freeze FAL direction below this
static constexpr float FAL_UPDATE_INTERVAL_MS    = 10000;  // recompute every 10s

// Turn rate feedback (inner rate loop)
static constexpr float TURN_RATE_FB_GAIN         = 0.4f;   // rate damping gain (dimensionless)
static constexpr float TURN_RATE_FILTER_ALPHA    = 0.25f;  // low-pass on measured yaw rate

// Feed-forward wind compensation
static constexpr float WIND_FF_GAIN              = 0.8f;   // <1.0 for stability margin

// Dynamic flare
static constexpr float FLARE_TRIGGER_TIME_S      = 1.2f;   // seconds-to-impact threshold

// Flare wind compensation: pre-offset to compensate drift during flare
static constexpr float FLARE_COMP_HEIGHT_M       = 15.0f;  // start compensating below this
static constexpr float FLARE_COMP_TIME_S          = 0.6f;   // estimated flare drift time

// Terminal cross-track controller
static constexpr float KP_CROSSTRACK              = 0.07f;
static constexpr float KD_CROSSTRACK              = 0.18f;
static constexpr float MAX_CROSSTRACK_CMD          = 1.0f;
static constexpr float HEADING_GAIN_HIGH_ALT       = 0.7f;
static constexpr float HEADING_GAIN_LOW_ALT        = 1.25f;
static constexpr float HEADING_GAIN_HIGH_ALT_M     = 150.0f;
static constexpr float HEADING_GAIN_LOW_ALT_M      = 20.0f;
static constexpr float CROSSTRACK_GAIN_HIGH_ALT    = 0.8f;
static constexpr float CROSSTRACK_GAIN_LOW_ALT     = 1.3f;
static constexpr float CROSSTRACK_GAIN_HIGH_ALT_M  = 60.0f;
static constexpr float CROSSTRACK_GAIN_LOW_ALT_M   = 10.0f;

// ---- 9-state EKF tuning ----
// State: [N, E, D, vN, vE, vD, baro_bias, wN, wE]
// Process noise (per second, applied as Q*dt each prediction step)
static constexpr float EKF9_Q_POS       = 0.01f;   // position (m²/s) — small, driven by velocity
static constexpr float EKF9_Q_VEL_H     = 2.0f;    // horizontal velocity (m²/s³) — gusts/model error
static constexpr float EKF9_Q_VEL_V     = 0.5f;    // vertical velocity (m²/s³) — sink rate variation
static constexpr float EKF9_Q_BARO_BIAS = 0.005f;   // baro bias drift (m²/s) — thermal during descent
static constexpr float EKF9_Q_WIND      = 0.25f;    // wind turbulence (m²/s³)
// Measurement noise (R matrices)
static constexpr float EKF9_R_POS_H_FLOOR  = 1.0f;    // min GNSS horizontal position R (m²)
static constexpr float EKF9_R_POS_V_FLOOR  = 4.0f;    // min GNSS vertical position R (m²)
static constexpr float EKF9_R_VEL_H        = 0.0625f;  // GNSS horizontal velocity (m²/s²) — 0.25 m/s
static constexpr float EKF9_R_VEL_V        = 0.25f;    // GNSS vertical velocity (m²/s²) — 0.5 m/s
static constexpr float EKF9_R_BARO         = 1.0f;     // barometric altitude (m²) — BMP280 relative ±1m
static constexpr float EKF9_R_MODEL        = 4.0f;     // parafoil model pseudo-measurement (m²/s²)
static constexpr float EKF9_R_MODEL_UNCAL  = 16.0f;    // uncalibrated model (m²/s²)
// Innovation gating thresholds (chi-squared, 1 DOF)
static constexpr float EKF9_NIS_POS   = 9.21f;   // GNSS position — 99% confidence
static constexpr float EKF9_NIS_VEL   = 6.63f;   // GNSS velocity — 99%
static constexpr float EKF9_NIS_BARO  = 12.0f;   // barometric — lenient (drift is gradual)
static constexpr float EKF9_NIS_MODEL = 15.0f;   // model — very lenient (approximate)

// Auto heading calibration (runtime backup for HEADING_OFFSET_RAD)
static constexpr float    AUTO_HEADING_MIN_SPEED      = 2.0f;
static constexpr float    AUTO_HEADING_MAX_BRAKE_DIFF = 0.05f;
static constexpr int      AUTO_HEADING_MIN_SAMPLES    = 20;
static constexpr float    AUTO_HEADING_MAX_CORRECTION  = 0.8f;   // ✓ FIXED: max ~46 deg (covers most BNO085 offsets)

// =====================================================================
//  RADIO SETTINGS
// =====================================================================
static constexpr float    LORA_FREQ_MHZ       = 433.0f;
static constexpr int      LORA_TX_DBM         = 14;
static constexpr uint32_t TELEMETRY_PERIOD_MS = 1000;

// =====================================================================
//  PACKET STRUCTURES
// =====================================================================
#pragma pack(push, 1)
struct TelemetryPacket {
  uint8_t  msgType;                // 0x03
  uint32_t time_ms;
  int32_t  lat_e7;
  int32_t  lon_e7;
  int16_t  height_agl_dm;
  uint16_t pressure_hPa_x10;
  int16_t  temp_c_x10;
  uint16_t ground_speed_cms;
  int16_t  servo_left_x1000;
  int16_t  servo_right_x1000;
  int32_t  pred_lat_e7;
  int32_t  pred_lon_e7;
  int16_t  wind_north_cms;
  int16_t  wind_east_cms;
  int16_t  heading_deg_x10;
  uint16_t heading_confidence_x1000;
  uint16_t wind_rejects;
  uint16_t wind_layer_rejects;
  uint8_t  mission_state;
  uint16_t crc16;
};
#pragma pack(pop)

#pragma pack(push, 1)
struct TargetPacket {
  uint8_t  msgType;       // 0x01
  int32_t  tgt_lat_e7;
  int32_t  tgt_lon_e7;
  int32_t  tgt_alt_cm;    // meters MSL * 100
  uint16_t crc16;
};
#pragma pack(pop)

static constexpr uint8_t MSG_TARGET    = 0x01;
static constexpr uint8_t MSG_RTK       = 0x02;
static constexpr uint8_t MSG_TELEMETRY = 0x03;

// =====================================================================
//  STATE MACHINE
// =====================================================================
// Flight sequence:
//   BOOT → WAIT_FOR_DROP → WAIT_FOR_STABLE_DESCENT → GUIDED_DESCENT (>50m)
//   → FINAL_APPROACH (50m) → TERMINAL_HOMING (30m) → FLARE (3m)
//   → TERMINAL (1m) → LANDED
enum MissionState : uint8_t {
  BOOT = 0,
  WAIT_FOR_DROP,
  WAIT_FOR_STABLE_DESCENT,
  GUIDED_DESCENT,
  FINAL_APPROACH,
  TERMINAL_HOMING,
  FLARE,
  TERMINAL,
  LANDED
};
MissionState state = BOOT;
MissionState last_state = BOOT;

// =====================================================================
//  GLOBAL OBJECTS
// =====================================================================
SFE_UBLOX_GNSS gnss;
Adafruit_BMP280 bmp;
Adafruit_BNO08x bno08x(-1);
sh2_SensorValue_t bnoValue;
SX1262 radio = new Module(PIN_LORA_CS, PIN_LORA_DIO1, PIN_LORA_RESET, PIN_LORA_BUSY);
Servo servoL, servoR;
File logFile;

// =====================================================================
//  STATE VARIABLES
// =====================================================================
// Target
bool   targetReceived = false;
double target_lat     = 0.0;
double target_lon     = 0.0;
double target_alt_msl = 0.0;

// GNSS
double   lat = 0.0, lon = 0.0;
double   gnss_alt_msl        = 0.0;
double   ground_speed        = 0.0;
double   ground_track_rad    = 0.0;
bool     ground_track_valid  = false;
double   gnss_vertical_velocity = 0.0;
uint8_t  gnss_fix_type       = 0;
uint8_t  gnss_satellites     = 0;
uint32_t gnss_h_accuracy_mm  = 9999;
uint32_t gnss_v_accuracy_mm  = 9999;
uint32_t last_gnss_update    = 0;

// Heading (BNO085)
double   heading_rad       = 0.0;
bool     heading_valid     = false;
uint32_t last_heading_ms   = 0;
double   last_heading_rad  = 0.0;
float    heading_confidence = 0.0f;

// IMU quaternion (BNO085 rotation vector — body to ENU frame)
float    imu_qw = 1.0f, imu_qx = 0.0f, imu_qy = 0.0f, imu_qz = 0.0f;
bool     imu_quat_valid = false;
uint32_t last_quat_ms   = 0;

// IMU accel
float    imu_ax = 0.0f, imu_ay = 0.0f, imu_az = 0.0f;
bool     imu_accel_valid = false;
uint32_t last_imu_ms     = 0;

// Barometric
double   pressure_hPa     = 0.0;
double   temp_c           = 0.0;
double   baro_alt_msl     = 0.0;
double   last_baro_alt    = 0.0;
uint32_t last_baro_ms     = 0;

// Fused altitude
double fused_alt_msl      = 0.0;
double fused_alt_velocity = 0.0;

// Sink rate
double sink_rate_raw      = NOMINAL_SINK_RATE;
double sink_rate_filtered = NOMINAL_SINK_RATE;
double sink_rate_gnss     = NOMINAL_SINK_RATE;

// Wind estimation
double   wind_north = 0.0, wind_east = 0.0;
double   wind_speed = 0.0;
double   wind_layer_north[WIND_LAYER_COUNT]{};
double   wind_layer_east[WIND_LAYER_COUNT]{};
uint32_t wind_layer_ms[WIND_LAYER_COUNT]{};
bool     gust_active  = false;
uint32_t gust_until_ms = 0;
double   last_wind_speed = 0.0;
uint16_t wind_update_rejects = 0;
uint16_t wind_layer_rejects  = 0;

// Glide-slope
float glide_integral = 0.0f;

// Prediction
double pred_lat = 0.0, pred_lon = 0.0;
double predicted_error_m = 999.0;

// Servo state
float    cmdL_current = 0.0f, cmdR_current = 0.0f;
float    cmdL_target  = 0.0f, cmdR_target  = 0.0f;
float    cmdL_filtered = 0.0f, cmdR_filtered = 0.0f;
uint32_t last_servo_update_ms = 0;

// IMU-derived turn rate (for inner rate loop)
float    measured_turn_rate     = 0.0f;
double   prev_heading_for_rate  = 0.0;
uint32_t prev_heading_rate_ms   = 0;

// Final Approach Line (trajectory planning)
struct ApproachPlan {
  double fal_bearing_rad;      // bearing from upwind toward target (direction to fly)
  double fal_dn, fal_de;       // unit vector along FAL (toward target)
  double upwind_n, upwind_e;   // unit vector pointing upwind
  bool valid;
  uint32_t last_update_ms;
};
static ApproachPlan approach_plan{};

// Flare state
bool     flare_active   = false;

// Drop detection
int    drop_spike_count   = 0;
double drop_check_alt     = 0.0;
bool   drop_check_alt_set = false;

// Stability detection
uint32_t stableStartMs        = 0;
uint32_t stable_wait_start_ms = 0;

// Landing detection (global, not static, so we can reset on state change)
uint32_t landing_still_start = 0;

// Timers
uint32_t lastTelemetryMs = 0;
uint32_t loop_start_ms   = 0;
bool     lora_tx_pending  = false;

// Sea level pressure
double sea_level_pressure_hpa = 1013.25;
bool   sea_level_calibrated   = false;
int    qnh_sample_count       = 0;
double qnh_accum              = 0.0;

// Heading controller state
double   heading_error_integral   = 0.0;
double   last_heading_error       = 0.0;
float    heading_d_filtered       = 0.0f;  // low-pass filtered D-term
uint32_t last_heading_update_ms   = 0;

// Navigation frame
double origin_lat = 0.0, origin_lon = 0.0;
double origin_alt_msl = 0.0;
bool   origin_set = false;

// 9-state EKF
static constexpr int EKF9_N = 9;
// State indices
static constexpr int EKF9_N_IDX  = 0, EKF9_E_IDX  = 1, EKF9_D_IDX  = 2;
static constexpr int EKF9_VN_IDX = 3, EKF9_VE_IDX = 4, EKF9_VD_IDX = 5;
static constexpr int EKF9_BIAS_IDX = 6;
static constexpr int EKF9_WN_IDX = 7, EKF9_WE_IDX = 8;

struct EKF9State {
  double   x[EKF9_N];                // state vector
  float    P[EKF9_N][EKF9_N];        // covariance matrix
  bool     initialized;
  uint32_t last_predict_ms;
  uint32_t last_gnss_ms;
  uint32_t gnss_dropout_duration_ms;  // saved for R inflation
  uint8_t  gnss_reacq_countdown;      // updates remaining with inflated R
  float    last_nis[EKF9_N];          // last NIS per channel (diagnostic)
  uint16_t gnss_reject_count;
  uint16_t baro_reject_count;
  bool     healthy;
};
static EKF9State ekf9{};

// Auto heading calibration (runtime)
int    auto_heading_count   = 0;
double auto_heading_accum   = 0.0;
bool   auto_heading_done    = false;
float  heading_offset_runtime = 0.0f;

// =====================================================================
//  UTILITY FUNCTIONS
// =====================================================================
static uint16_t crc16_ccitt(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; b++) {
      if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
      else crc <<= 1;
    }
  }
  return crc;
}

static inline double metersPerDegLat() { return 111111.0; }
static inline double metersPerDegLon(double lat_deg) {
  return 111111.0 * cos(lat_deg * DEG_TO_RAD);
}

static double distanceMeters(double lat1, double lon1, double lat2, double lon2) {
  const double R = 6371000.0;
  double dLat = (lat2 - lat1) * DEG_TO_RAD;
  double dLon = (lon2 - lon1) * DEG_TO_RAD;
  double a = sin(dLat / 2) * sin(dLat / 2) +
             cos(lat1 * DEG_TO_RAD) * cos(lat2 * DEG_TO_RAD) *
             sin(dLon / 2) * sin(dLon / 2);
  return R * 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
}

static double bearingRad(double fromLat, double fromLon, double toLat, double toLon) {
  double dLat = toLat - fromLat;
  double dLon = (toLon - fromLon) * cos(fromLat * DEG_TO_RAD);
  return atan2(dLon, dLat);
}

static float clampf(float v, float lo, float hi) {
  return (v < lo) ? lo : (v > hi) ? hi : v;
}
static double clampd(double v, double lo, double hi) {
  return (v < lo) ? lo : (v > hi) ? hi : v;
}
static float lerpf(float a, float b, float t) {
  return a + (b - a) * t;
}

static float lookupTable(const float *x, const float *y, int size, float value) {
  if (size <= 0) return 0.0f;
  if (value <= x[0]) return y[0];
  if (value >= x[size - 1]) return y[size - 1];
  for (int i = 0; i < size - 1; i++) {
    if (value >= x[i] && value <= x[i + 1]) {
      float denom = x[i + 1] - x[i];
      if (fabsf(denom) < 1e-6f) return y[i];  // guard against duplicate x entries
      float t = (value - x[i]) / denom;
      return lerpf(y[i], y[i + 1], t);
    }
  }
  return y[size - 1];
}

static float altitudeGain(double height_agl, float high_gain, float low_gain,
                          float high_m, float low_m) {
  if (height_agl >= high_m) return high_gain;
  if (height_agl <= low_m)  return low_gain;
  if (fabs(high_m - low_m) < 0.001f) return low_gain;
  float t = (float)((height_agl - low_m) / (high_m - low_m));
  return lerpf(low_gain, high_gain, t);
}

static float wrapAngle(float angle) {
  while (angle > PI) angle -= TWO_PI;
  while (angle < -PI) angle += TWO_PI;
  return angle;
}
static float wrapAngleDeg(float angle) {
  while (angle >= 360.0f) angle -= 360.0f;
  while (angle < 0.0f)    angle += 360.0f;
  return angle;
}

// =====================================================================
//  HEADING HELPERS
// =====================================================================
// EKF-derived airspeed heading: ground velocity minus wind = airspeed vector
static constexpr float EKF_HEADING_MIN_AIRSPEED = 3.0f;  // m/s minimum to trust direction
static double getEKFAirspeedHeading(bool &valid) {
  valid = false;
  if (!ekf9.initialized || !ekf9.healthy) return 0.0;
  double air_n = ekf9.x[EKF9_VN_IDX] - ekf9.x[EKF9_WN_IDX];
  double air_e = ekf9.x[EKF9_VE_IDX] - ekf9.x[EKF9_WE_IDX];
  double air_speed = sqrt(air_n * air_n + air_e * air_e);
  if (air_speed < EKF_HEADING_MIN_AIRSPEED) return 0.0;
  valid = true;
  return atan2(air_e, air_n);
}

static double getHeadingRad() {
  bool bno_ok = heading_valid && (millis() - last_heading_ms) < 1000;
  if (bno_ok && heading_confidence >= 0.3f) {
    return heading_rad;  // BNO085 is good — use it
  }
  // BNO085 degraded — try EKF airspeed heading
  bool ekf_heading_ok = false;
  double ekf_hdg = getEKFAirspeedHeading(ekf_heading_ok);
  if (ekf_heading_ok) {
    if (bno_ok) {
      // Blend: low BNO confidence → weight toward EKF
      float w = clampf(heading_confidence / 0.3f, 0.0f, 1.0f);  // 1.0 at conf=0.3, 0.0 at conf=0
      double delta = wrapAngle(heading_rad - ekf_hdg);
      return wrapAngle(ekf_hdg + delta * w);
    }
    return ekf_hdg;
  }
  // Fallbacks
  if (bno_ok) return heading_rad;
  if (ground_track_valid) return ground_track_rad;
  return last_heading_rad;
}
static bool isHeadingFresh() {
  bool bno_ok = heading_valid && (millis() - last_heading_ms) < 1000;
  if (bno_ok) return true;
  // EKF heading counts as fresh if available
  bool ekf_ok = false;
  getEKFAirspeedHeading(ekf_ok);
  return ekf_ok;
}
static float getHeadingConfidence() {
  if (!heading_valid) {
    // No BNO085 — check if EKF heading available
    bool ekf_ok = false;
    getEKFAirspeedHeading(ekf_ok);
    return ekf_ok ? 0.5f : 0.0f;  // EKF heading has moderate confidence
  }
  uint32_t age_ms = millis() - last_heading_ms;
  if (age_ms >= HEADING_CONFIDENCE_MAX_DT_MS) return 0.0f;
  float age_factor = 1.0f - (float)age_ms / (float)HEADING_CONFIDENCE_MAX_DT_MS;
  return clampf(heading_confidence * age_factor, 0.0f, 1.0f);
}

// =====================================================================
//  BRAKE / AERODYNAMIC LOOKUPS
// =====================================================================
static float normalizeBrake(float left, float right) {
  // Only count positive brake (negative = slack line, no physical effect)
  return clampf(0.5f * (fmaxf(0.0f, left) + fmaxf(0.0f, right)), 0.0f, 1.0f);
}
static float brakeToSinkRate(float brake) {
  return clampf(lookupTable(BRAKE_TABLE, SINK_RATE_TABLE, BRAKE_TABLE_SIZE, brake),
                1.0f, SINK_RATE_MAX);
}
static float brakeToGlideRatio(float brake) {
  return clampf(lookupTable(BRAKE_TABLE, GLIDE_RATIO_TABLE, BRAKE_TABLE_SIZE, brake),
                0.8f, 3.5f);
}
static float brakeToTurnRateScale(float brake) {
  return clampf(lookupTable(BRAKE_TABLE, TURN_RATE_SCALE_TABLE, BRAKE_TABLE_SIZE, brake),
                0.5f, 2.0f);
}
static float turnRateFromBank(float bank_rad, float airspeed) {
  if (airspeed < 0.1f) return 0.0f;
  return (9.81f * tanf(bank_rad)) / airspeed;
}

// =====================================================================
//  WIND LAYER HELPERS
// =====================================================================
static int windLayerIndex(double height_agl) {
  if (height_agl < 0) return 0;
  if (height_agl < WIND_LAYER_FINE_CEIL_M) {
    // Fine layers: 5m steps below 100m → indices 0-19
    int idx = (int)floor(height_agl / WIND_LAYER_FINE_STEP_M);
    return min(idx, WIND_LAYER_FINE_COUNT - 1);
  }
  // Coarse layers: 25m steps above 100m → indices 20-95
  int idx = WIND_LAYER_FINE_COUNT +
            (int)floor((height_agl - WIND_LAYER_FINE_CEIL_M) / WIND_LAYER_COARSE_STEP_M);
  if (idx >= WIND_LAYER_COUNT) idx = WIND_LAYER_COUNT - 1;
  return idx;
}

// Convert wind layer index back to representative altitude (layer center)
static float windLayerAltitude(int idx) {
  if (idx < WIND_LAYER_FINE_COUNT) {
    return idx * WIND_LAYER_FINE_STEP_M + WIND_LAYER_FINE_STEP_M * 0.5f;
  }
  return WIND_LAYER_FINE_CEIL_M +
         (idx - WIND_LAYER_FINE_COUNT) * WIND_LAYER_COARSE_STEP_M +
         WIND_LAYER_COARSE_STEP_M * 0.5f;
}

// Step size for a given wind layer (used in landing prediction descent simulation)
static float windLayerStepSize(int idx) {
  return (idx < WIND_LAYER_FINE_COUNT) ? WIND_LAYER_FINE_STEP_M : WIND_LAYER_COARSE_STEP_M;
}

static void smoothWindLayers() {
  // Use temp buffers so smoothing reads only from original values (no directional bias)
  // Only include VISITED neighbors to avoid biasing toward zero
  static double tmp_n[WIND_LAYER_COUNT], tmp_e[WIND_LAYER_COUNT];
  for (int i = 0; i < WIND_LAYER_COUNT; i++) {
    if (wind_layer_ms[i] == 0) {
      // Unvisited layer: leave as-is (will use fallback wind at query time)
      tmp_n[i] = wind_layer_north[i];
      tmp_e[i] = wind_layer_east[i];
      continue;
    }
    int lo = max(0, i - (int)WIND_LAYER_BLEND_RADIUS);
    int hi = min(WIND_LAYER_COUNT - 1, i + (int)WIND_LAYER_BLEND_RADIUS);
    double sum_n = 0.0, sum_e = 0.0;
    int count = 0;
    for (int j = lo; j <= hi; j++) {
      if (wind_layer_ms[j] == 0) continue;  // skip unvisited neighbors
      sum_n += wind_layer_north[j];
      sum_e += wind_layer_east[j];
      count++;
    }
    if (count > 0) {
      double avg_n = sum_n / count;
      double avg_e = sum_e / count;
      tmp_n[i] = wind_layer_north[i] * (1.0 - WIND_LAYER_SMOOTH_ALPHA) +
                 avg_n * WIND_LAYER_SMOOTH_ALPHA;
      tmp_e[i] = wind_layer_east[i] * (1.0 - WIND_LAYER_SMOOTH_ALPHA) +
                 avg_e * WIND_LAYER_SMOOTH_ALPHA;
    } else {
      tmp_n[i] = wind_layer_north[i];
      tmp_e[i] = wind_layer_east[i];
    }
  }
  memcpy(wind_layer_north, tmp_n, sizeof(wind_layer_north));
  memcpy(wind_layer_east,  tmp_e, sizeof(wind_layer_east));
}

static void seedWindProfile() {
  if (!USE_SEEDED_WIND_PROFILE) {
    for (int i = 0; i < WIND_LAYER_COUNT; i++) {
      wind_layer_north[i] = 0.0;
      wind_layer_east[i]  = 0.0;
      wind_layer_ms[i]    = 0;  // 0 = never observed
    }
    return;
  }
  for (int i = 0; i < WIND_LAYER_COUNT; i++) {
    float altitude = windLayerAltitude(i);
    float t = altitude / WARSAW_PROFILE_MAX_ALT_M;
    float idx_f = t * (WARSAW_WIND_BINS - 1);
    int idx0 = (int)floor(idx_f);
    int idx1 = idx0 + 1;
    if (idx0 < 0) idx0 = 0;
    if (idx1 >= WARSAW_WIND_BINS) idx1 = WARSAW_WIND_BINS - 1;
    float mix = idx_f - idx0;
    float dir_deg = wrapAngleDeg(WARSAW_WIND_DIR_DEG[idx0] * (1.0f - mix) +
                                 WARSAW_WIND_DIR_DEG[idx1] * mix);
    float spd = WARSAW_WIND_SPD_MPS[idx0] * (1.0f - mix) +
                WARSAW_WIND_SPD_MPS[idx1] * mix;
    float dir_rad = dir_deg * DEG_TO_RAD;
    wind_layer_north[i] = -spd * cosf(dir_rad);
    wind_layer_east[i]  = -spd * sinf(dir_rad);
    wind_layer_ms[i]    = millis();
  }
}

// =====================================================================
//  SAFETY & GUIDANCE HELPERS
// =====================================================================
static bool isGNSSQualityGood();  // forward declaration

static bool guidanceSafe() {
  if (wind_speed > MAX_WIND_FOR_GUIDANCE) return false;
  if (gnss_satellites < MIN_GNSS_SATS_FOR_GUIDANCE) return false;
  if (millis() - last_gnss_update > MAX_GNSS_AGE_MS) return false;
  if (ekf9.initialized && ekf9.healthy) {
    double speed = sqrt(ekf9.x[EKF9_VN_IDX] * ekf9.x[EKF9_VN_IDX] +
                        ekf9.x[EKF9_VE_IDX] * ekf9.x[EKF9_VE_IDX]);
    if (speed > MAX_EKF_SPEED_MPS) return false;
  }
  return true;
}

static float applyGlideSlope(double height_agl) {
  // ✓ FIXED: Use actual elapsed time instead of BARO_UPDATE_INTERVAL_MS
  static uint32_t last_glide_ms = 0;
  uint32_t now = millis();
  float dt = 0.05f;  // default to 20Hz loop period
  if (last_glide_ms > 0) {
    dt = clampf((now - last_glide_ms) / 1000.0f, 0.01f, 0.5f);
  }
  last_glide_ms = now;

  float target_sink = altitudeGain(height_agl,
                                   GLIDESLOPE_TARGET_SINK_HIGH,
                                   GLIDESLOPE_TARGET_SINK_LOW,
                                   GLIDESLOPE_TARGET_HIGH_ALT_M,
                                   GLIDESLOPE_TARGET_LOW_ALT_M);
  float sink_err = (float)(sink_rate_filtered - target_sink);
  glide_integral += sink_err * dt;
  glide_integral = clampf(glide_integral, -1.0f, 1.0f);
  float cmd = GLIDESLOPE_KP * sink_err + GLIDESLOPE_KI * glide_integral;
  return clampf(cmd, -GLIDESLOPE_MAX_BRAKE, GLIDESLOPE_MAX_BRAKE);
}

static void updateGustDetector() {
  double delta = wind_speed - last_wind_speed;
  last_wind_speed = wind_speed;
  // BUG #12 FIX: detect both wind increases AND decreases
  if (fabs(delta) > GUST_SPEED_SPIKE_MPS) {
    gust_active = true;
    gust_until_ms = millis() + GUST_HOLD_MS;
  }
  if (gust_active && millis() > gust_until_ms) {
    gust_active = false;
  }
}

// =====================================================================
//  NAVIGATION FRAME
// =====================================================================
static void setOriginIfNeeded() {
  if (!origin_set && gnss_fix_type >= 3) {
    origin_lat = lat;
    origin_lon = lon;
    origin_alt_msl = gnss_alt_msl;
    origin_set = true;
  }
}

static void latLonToNE(double in_lat, double in_lon, double &n, double &e) {
  n = (in_lat - origin_lat) * metersPerDegLat();
  e = (in_lon - origin_lon) * metersPerDegLon(origin_lat);
}
static void neToLatLon(double n, double e, double &out_lat, double &out_lon) {
  out_lat = origin_lat + n / metersPerDegLat();
  out_lon = origin_lon + e / metersPerDegLon(origin_lat);
}
static void getEstimatedLatLon(double &out_lat, double &out_lon) {
  if (origin_set && ekf9.initialized) {
    neToLatLon(ekf9.x[EKF9_N_IDX], ekf9.x[EKF9_E_IDX], out_lat, out_lon);
    return;
  }
  out_lat = lat;
  out_lon = lon;
}

// =====================================================================
//  9-STATE EKF IMPLEMENTATION
// =====================================================================
// State: x = [N, E, D, vN, vE, vD, baro_bias, wN, wE]
// Prediction: constant-velocity position propagation, Q scaled by dt.
// Measurements: GNSS pos/vel, barometric altitude (with bias), parafoil model.
// Features: Joseph-form covariance, chi-squared gating, adaptive GNSS dropout.
// =====================================================================

// --- General scalar measurement update with arbitrary H vector ---
// H[EKF9_N]: measurement Jacobian row. z: measurement. r: noise variance.
// Returns true if accepted, false if chi-squared rejected or degenerate.
static bool ekf9UpdateGeneral(const float H[EKF9_N], float z, float r,
                               float nis_threshold, float *nis_out) {
  // Innovation: y = z - H*x
  double hx = 0.0;
  for (int i = 0; i < EKF9_N; i++) hx += (double)H[i] * ekf9.x[i];
  float y = (float)((double)z - hx);

  // P*H^T vector
  float PHt[EKF9_N];
  for (int i = 0; i < EKF9_N; i++) {
    float s = 0.0f;
    for (int j = 0; j < EKF9_N; j++) s += ekf9.P[i][j] * H[j];
    PHt[i] = s;
  }

  // Innovation covariance: S = H*P*H^T + r
  float S = r;
  for (int i = 0; i < EKF9_N; i++) S += H[i] * PHt[i];
  if (S < 1e-8f) return false;

  // Chi-squared innovation gate
  float nis = y * y / S;
  if (nis_out) *nis_out = nis;
  if (nis > nis_threshold) return false;

  // Kalman gain: K = P*H^T / S
  float K[EKF9_N];
  for (int i = 0; i < EKF9_N; i++) K[i] = PHt[i] / S;

  // State update
  for (int i = 0; i < EKF9_N; i++) ekf9.x[i] += (double)K[i] * (double)y;

  // Joseph form: P = (I-KH)*P*(I-KH)^T + K*r*K^T
  // Step 1: A = (I-KH)*P  where A[i][j] = P[i][j] - K[i]*HP[j]
  float HP[EKF9_N];  // H*P: HP[j] = sum_k H[k]*P[k][j]
  for (int j = 0; j < EKF9_N; j++) {
    float s = 0.0f;
    for (int k = 0; k < EKF9_N; k++) s += H[k] * ekf9.P[k][j];
    HP[j] = s;
  }
  float A[EKF9_N][EKF9_N];
  for (int i = 0; i < EKF9_N; i++)
    for (int j = 0; j < EKF9_N; j++)
      A[i][j] = ekf9.P[i][j] - K[i] * HP[j];

  // Step 2: P = A*(I-KH)^T + K*r*K^T = A - AHt*K^T + K*r*K^T
  float AHt[EKF9_N];  // A*H^T
  for (int i = 0; i < EKF9_N; i++) {
    float s = 0.0f;
    for (int j = 0; j < EKF9_N; j++) s += A[i][j] * H[j];
    AHt[i] = s;
  }
  for (int i = 0; i < EKF9_N; i++)
    for (int j = 0; j < EKF9_N; j++)
      ekf9.P[i][j] = A[i][j] - AHt[i] * K[j] + K[i] * r * K[j];

  // Enforce symmetry
  for (int i = 0; i < EKF9_N; i++)
    for (int j = i + 1; j < EKF9_N; j++) {
      float avg = 0.5f * (ekf9.P[i][j] + ekf9.P[j][i]);
      ekf9.P[i][j] = avg;
      ekf9.P[j][i] = avg;
    }

  // Diagonal floor (prevent covariance collapse)
  for (int i = 0; i < EKF9_N; i++)
    if (ekf9.P[i][i] < 1e-6f) ekf9.P[i][i] = 1e-6f;

  return true;
}

// Identity-H wrapper: measurement directly observes state[idx]
static bool ekf9UpdateScalar(int idx, float z, float r,
                              float nis_threshold, float *nis_out) {
  float H[EKF9_N] = {};
  H[idx] = 1.0f;
  return ekf9UpdateGeneral(H, z, r, nis_threshold, nis_out);
}

// --- Initialization (requires QNH calibration + 3D GNSS + origin) ---
static uint32_t ekf9_recovery_start_ms = 0;

static void ekf9Init() {
  // Allow reinit if health failed
  if (ekf9.initialized && ekf9.healthy) return;
  if (!sea_level_calibrated || gnss_fix_type < 3 || !origin_set) return;

  // For reinit after health failure, require 3s of continuous good GNSS
  if (ekf9.initialized && !ekf9.healthy) {
    if (millis() - last_gnss_update > 1000) {
      ekf9_recovery_start_ms = 0;  // reset timer if GNSS stale
      return;
    }
    if (ekf9_recovery_start_ms == 0) { ekf9_recovery_start_ms = millis(); return; }
    if (millis() - ekf9_recovery_start_ms < 3000) return;  // wait 3s good GNSS
    ekf9_recovery_start_ms = 0;
    Serial.println("EKF9 REINIT after health failure");
  }

  memset(ekf9.x, 0, sizeof(ekf9.x));
  // Position: [0,0,0] since origin set from same fix
  // Velocity from GNSS
  ekf9.x[EKF9_VN_IDX] = ground_speed * cos(ground_track_rad);
  ekf9.x[EKF9_VE_IDX] = ground_speed * sin(ground_track_rad);
  ekf9.x[EKF9_VD_IDX] = -gnss_vertical_velocity;  // NED positive-down
  // Baro bias: initial estimate of barometer error
  ekf9.x[EKF9_BIAS_IDX] = baro_alt_msl - gnss_alt_msl;
  // Wind from current estimate
  ekf9.x[EKF9_WN_IDX] = wind_north;
  ekf9.x[EKF9_WE_IDX] = wind_east;

  // Initial covariance
  memset(ekf9.P, 0, sizeof(ekf9.P));
  ekf9.P[0][0] = 4.0f;    // N  — 2m 1-sigma
  ekf9.P[1][1] = 4.0f;    // E
  ekf9.P[2][2] = 9.0f;    // D  — 3m (vertical less certain)
  ekf9.P[3][3] = 4.0f;    // vN — 2 m/s
  ekf9.P[4][4] = 4.0f;    // vE
  ekf9.P[5][5] = 2.0f;    // vD — 1.4 m/s
  ekf9.P[6][6] = 25.0f;   // baro_bias — 5m (QNH may be imperfect)
  ekf9.P[7][7] = 12.0f;   // wN — 3.5 m/s
  ekf9.P[8][8] = 12.0f;   // wE

  ekf9.last_predict_ms = millis();
  ekf9.last_gnss_ms = millis();
  ekf9.gnss_dropout_duration_ms = 0;
  ekf9.gnss_reacq_countdown = 0;
  ekf9.gnss_reject_count = 0;
  ekf9.baro_reject_count = 0;
  ekf9.healthy = true;
  memset(ekf9.last_nis, 0, sizeof(ekf9.last_nis));
  ekf9.initialized = true;
  Serial.printf("EKF9 init: bias=%.1f wN=%.1f wE=%.1f\n",
                ekf9.x[EKF9_BIAS_IDX], ekf9.x[EKF9_WN_IDX], ekf9.x[EKF9_WE_IDX]);
}

// --- Prediction: constant-velocity with adaptive Q ---
static void ekf9Predict(float dt) {
  if (!ekf9.initialized || dt <= 0.0f || dt > 1.0f) return;

  // State propagation
  ekf9.x[EKF9_N_IDX]  += ekf9.x[EKF9_VN_IDX] * dt;
  ekf9.x[EKF9_E_IDX]  += ekf9.x[EKF9_VE_IDX] * dt;
  ekf9.x[EKF9_D_IDX]  += ekf9.x[EKF9_VD_IDX] * dt;
  // velocity, bias, wind: random walk (no change in prediction)

  // F = I + position-velocity coupling
  float F[EKF9_N][EKF9_N];
  memset(F, 0, sizeof(F));
  for (int i = 0; i < EKF9_N; i++) F[i][i] = 1.0f;
  F[0][3] = dt;  // dN/dvN
  F[1][4] = dt;  // dE/dvE
  F[2][5] = dt;  // dD/dvD

  // P = F*P*F^T
  float FP[EKF9_N][EKF9_N];
  for (int i = 0; i < EKF9_N; i++)
    for (int j = 0; j < EKF9_N; j++) {
      float s = 0.0f;
      for (int k = 0; k < EKF9_N; k++) s += F[i][k] * ekf9.P[k][j];
      FP[i][j] = s;
    }
  for (int i = 0; i < EKF9_N; i++)
    for (int j = 0; j < EKF9_N; j++) {
      float s = 0.0f;
      for (int k = 0; k < EKF9_N; k++) s += FP[i][k] * F[j][k];
      ekf9.P[i][j] = s;
    }

  // Adaptive Q during GNSS dropout (>2s without GNSS) and gusts
  float q_vel_scale = 1.0f, q_wind_scale = 1.0f, q_bias_scale = 1.0f;
  uint32_t gnss_age = millis() - ekf9.last_gnss_ms;
  if (gnss_age > 2000) {
    q_vel_scale = 2.0f;    // velocity less certain without GNSS
    q_wind_scale = 3.0f;   // wind highly uncertain
    q_bias_scale = 0.0f;   // freeze bias so baro provides clean altitude
  }
  // Gust: velocity and wind change faster than steady-state model expects
  if (gust_active) {
    q_vel_scale  = fmaxf(q_vel_scale, 1.5f);
    q_wind_scale = fmaxf(q_wind_scale, 2.0f);
  }

  // Add process noise Q*dt
  ekf9.P[0][0] += EKF9_Q_POS * dt;
  ekf9.P[1][1] += EKF9_Q_POS * dt;
  ekf9.P[2][2] += EKF9_Q_POS * dt;
  ekf9.P[3][3] += EKF9_Q_VEL_H * q_vel_scale * dt;
  ekf9.P[4][4] += EKF9_Q_VEL_H * q_vel_scale * dt;
  ekf9.P[5][5] += EKF9_Q_VEL_V * q_vel_scale * dt;
  ekf9.P[6][6] += EKF9_Q_BARO_BIAS * q_bias_scale * dt;
  ekf9.P[7][7] += EKF9_Q_WIND * q_wind_scale * dt;
  ekf9.P[8][8] += EKF9_Q_WIND * q_wind_scale * dt;

  // Enforce symmetry
  for (int i = 0; i < EKF9_N; i++)
    for (int j = i + 1; j < EKF9_N; j++) {
      float avg = 0.5f * (ekf9.P[i][j] + ekf9.P[j][i]);
      ekf9.P[i][j] = avg;
      ekf9.P[j][i] = avg;
    }
}

// --- GNSS measurement update (position + velocity, adaptive R) ---
static void ekf9UpdateGNSS() {
  if (!ekf9.initialized || gnss_fix_type < 3 || !origin_set) return;

  uint32_t now = millis();
  uint32_t gnss_gap = now - ekf9.last_gnss_ms;

  // Detect re-acquisition after dropout
  if (gnss_gap > 2000 && ekf9.gnss_reacq_countdown == 0) {
    ekf9.gnss_reacq_countdown = 5;
    ekf9.gnss_dropout_duration_ms = gnss_gap;
  }
  ekf9.last_gnss_ms = now;

  // Adaptive R from GNSS accuracy reports
  float hacc_m = gnss_h_accuracy_mm * 0.001f;
  float vacc_m = gnss_v_accuracy_mm * 0.001f;
  float r_h = fmaxf(hacc_m * hacc_m, EKF9_R_POS_H_FLOOR);
  float r_v = fmaxf(vacc_m * vacc_m, EKF9_R_POS_V_FLOOR);

  // Re-acquisition: inflate R to prevent large innovation spike
  if (ekf9.gnss_reacq_countdown > 0) {
    float dropout_s = ekf9.gnss_dropout_duration_ms * 0.001f;
    float inflate = fmaxf(1.0f, dropout_s * 0.5f);
    r_h *= inflate;
    r_v *= inflate;
    ekf9.gnss_reacq_countdown--;
  }

  // Position measurements
  double meas_n = 0.0, meas_e = 0.0;
  latLonToNE(lat, lon, meas_n, meas_e);
  double meas_d = -(gnss_alt_msl - origin_alt_msl);  // NED down

  float nis;
  if (!ekf9UpdateScalar(EKF9_N_IDX, (float)meas_n, r_h, EKF9_NIS_POS, &nis))
    ekf9.gnss_reject_count++;
  ekf9.last_nis[0] = nis;

  if (!ekf9UpdateScalar(EKF9_E_IDX, (float)meas_e, r_h, EKF9_NIS_POS, &nis))
    ekf9.gnss_reject_count++;
  ekf9.last_nis[1] = nis;

  if (!ekf9UpdateScalar(EKF9_D_IDX, (float)meas_d, r_v, EKF9_NIS_POS, &nis))
    ekf9.gnss_reject_count++;
  ekf9.last_nis[2] = nis;

  // Velocity measurements
  double meas_vn = ground_speed * cos(ground_track_rad);
  double meas_ve = ground_speed * sin(ground_track_rad);
  double meas_vd = -gnss_vertical_velocity;  // positive down

  if (!ekf9UpdateScalar(EKF9_VN_IDX, (float)meas_vn, EKF9_R_VEL_H, EKF9_NIS_VEL, &nis))
    ekf9.gnss_reject_count++;
  ekf9.last_nis[3] = nis;

  if (!ekf9UpdateScalar(EKF9_VE_IDX, (float)meas_ve, EKF9_R_VEL_H, EKF9_NIS_VEL, &nis))
    ekf9.gnss_reject_count++;
  ekf9.last_nis[4] = nis;

  if (!ekf9UpdateScalar(EKF9_VD_IDX, (float)meas_vd, EKF9_R_VEL_V, EKF9_NIS_VEL, &nis))
    ekf9.gnss_reject_count++;
  ekf9.last_nis[5] = nis;
}

// --- Barometric altitude update (non-identity H, estimates bias) ---
static void ekf9UpdateBaro() {
  if (!ekf9.initialized || !origin_set) return;

  // Measurement model: baro_alt_msl = origin_alt_msl - D + baro_bias
  // H = [0, 0, -1, 0, 0, 0, +1, 0, 0]
  // Adjusted z: z_adj = baro_alt_msl - origin_alt_msl, h(x) = -D + bias
  float H[EKF9_N] = {};
  H[EKF9_D_IDX] = -1.0f;
  H[EKF9_BIAS_IDX] = 1.0f;

  float z_adj = (float)(baro_alt_msl - origin_alt_msl);
  // Dynamic R: inflate during maneuvering (differential brake causes dynamic pressure transients)
  float brake_diff = fabsf(cmdL_current - cmdR_current);
  float r_baro = EKF9_R_BARO + brake_diff * 3.0f;  // up to 4.0 m² during full differential
  float nis;
  if (!ekf9UpdateGeneral(H, z_adj, r_baro, EKF9_NIS_BARO, &nis))
    ekf9.baro_reject_count++;
  ekf9.last_nis[6] = nis;
}

// --- Parafoil model pseudo-measurement (velocity-wind constraint) ---
static void ekf9UpdateModel() {
  if (!ekf9.initialized) return;
  if (!isHeadingFresh() || getHeadingConfidence() < 0.6f) return;
  if (state != GUIDED_DESCENT && state != FINAL_APPROACH &&
      state != TERMINAL_HOMING) return;

  // R depends on calibration state (detect placeholder values)
  float r = (SINK_RATE_TABLE[0] == 5.5f && GLIDE_RATIO_TABLE[0] == 2.0f)
            ? EKF9_R_MODEL_UNCAL : EKF9_R_MODEL;

  float brake = normalizeBrake(cmdL_current, cmdR_current);
  double airspeed = brakeToSinkRate(brake) * brakeToGlideRatio(brake);
  double heading = getHeadingRad();
  double as_n = airspeed * cos(heading);
  double as_e = airspeed * sin(heading);

  // Constraint: vN - wN ≈ airspeed * cos(heading)
  // z = as_n, h(x) = x[vN] - x[wN], H = [0,0,0,1,0,0,0,-1,0]
  {
    float H[EKF9_N] = {};
    H[EKF9_VN_IDX] = 1.0f;
    H[EKF9_WN_IDX] = -1.0f;
    float nis;
    ekf9UpdateGeneral(H, (float)as_n, r, EKF9_NIS_MODEL, &nis);
    ekf9.last_nis[7] = nis;
  }
  // Constraint: vE - wE ≈ airspeed * sin(heading)
  {
    float H[EKF9_N] = {};
    H[EKF9_VE_IDX] = 1.0f;
    H[EKF9_WE_IDX] = -1.0f;
    float nis;
    ekf9UpdateGeneral(H, (float)as_e, r, EKF9_NIS_MODEL, &nis);
    ekf9.last_nis[8] = nis;
  }
}

// --- Health monitoring ---
static bool ekf9Healthy() {
  if (!ekf9.initialized) return false;
  for (int i = 0; i < EKF9_N; i++) {
    if (isnan(ekf9.x[i]) || isinf(ekf9.x[i])) {
      ekf9.healthy = false;
      return false;
    }
  }
  for (int i = 0; i < EKF9_N; i++) {
    if (ekf9.P[i][i] < 0.0f || ekf9.P[i][i] > 1e6f || isnan(ekf9.P[i][i])) {
      ekf9.healthy = false;
      return false;
    }
  }
  ekf9.healthy = true;
  return true;
}

// --- Convenience: get EKF9 estimated position as lat/lon ---
static void ekf9GetLatLon(double &out_lat, double &out_lon) {
  if (ekf9.initialized && origin_set) {
    neToLatLon(ekf9.x[EKF9_N_IDX], ekf9.x[EKF9_E_IDX], out_lat, out_lon);
  } else {
    out_lat = lat;
    out_lon = lon;
  }
}

// --- Convenience: get EKF9 altitude MSL ---
static double ekf9GetAltMSL() {
  if (ekf9.initialized && origin_set)
    return origin_alt_msl - ekf9.x[EKF9_D_IDX];
  return fused_alt_msl;
}

// =====================================================================
//  WIND ESTIMATION (sole authority for wind_north/wind_east)
// =====================================================================
static void estimateWind() {
  if (state != GUIDED_DESCENT && state != FINAL_APPROACH &&
      state != TERMINAL_HOMING && state != WAIT_FOR_STABLE_DESCENT)
    return;

  double height_agl = fused_alt_msl - target_alt_msl;
  if (height_agl < MIN_WIND_UPDATE_ALT_M) return;

  float heading_conf = getHeadingConfidence();
  if (ground_speed < 0.5 || sink_rate_filtered < 1.0 || !isHeadingFresh() ||
      !ground_track_valid || !isGNSSQualityGood() ||
      heading_conf < HEADING_CONFIDENCE_MIN_FOR_WIND)
    return;

  float brake = normalizeBrake(cmdL_current, cmdR_current);
  double airspeed = brakeToSinkRate(brake) * brakeToGlideRatio(brake);
  double heading_used = getHeadingRad();
  double airspeed_north  = airspeed * cos(heading_used);
  double airspeed_east   = airspeed * sin(heading_used);
  double ground_vel_north = ground_speed * cos(ground_track_rad);
  double ground_vel_east  = ground_speed * sin(ground_track_rad);

  double wind_north_measured = ground_vel_north - airspeed_north;
  double wind_east_measured  = ground_vel_east  - airspeed_east;

  // Reject outliers
  double delta_n = wind_north_measured - wind_north;
  double delta_e = wind_east_measured  - wind_east;
  if (fabs(delta_n) > MAX_WIND_UPDATE_DELTA || fabs(delta_e) > MAX_WIND_UPDATE_DELTA) {
    wind_update_rejects++;
    return;
  }

  // Update global wind
  // ✓ FIXED: First measurement sets wind directly for fast initialization
  static bool wind_first_sample = true;
  if (wind_first_sample) {
    wind_north = wind_north_measured;
    wind_east  = wind_east_measured;
    wind_first_sample = false;
  } else {
    wind_north = wind_north * (1.0 - WIND_FILTER_ALPHA) + wind_north_measured * WIND_FILTER_ALPHA;
    wind_east  = wind_east  * (1.0 - WIND_FILTER_ALPHA) + wind_east_measured  * WIND_FILTER_ALPHA;
  }

  // Update wind layer — fast alpha for single-pass convergence
  int idx = windLayerIndex(height_agl);
  if (wind_layer_ms[idx] == 0) {
    // First measurement for this layer: initialize directly (no alpha lag)
    wind_layer_north[idx] = wind_north_measured;
    wind_layer_east[idx]  = wind_east_measured;
  } else if (fabs(wind_north_measured - wind_layer_north[idx]) <= MAX_WIND_LAYER_DELTA &&
             fabs(wind_east_measured  - wind_layer_east[idx])  <= MAX_WIND_LAYER_DELTA) {
    wind_layer_north[idx] = wind_layer_north[idx] * (1.0 - WIND_LAYER_FILTER_ALPHA) +
                            wind_north_measured * WIND_LAYER_FILTER_ALPHA;
    wind_layer_east[idx]  = wind_layer_east[idx]  * (1.0 - WIND_LAYER_FILTER_ALPHA) +
                            wind_east_measured  * WIND_LAYER_FILTER_ALPHA;
  } else {
    wind_layer_rejects++;
  }
  wind_layer_ms[idx] = millis();

  // ✓ FIXED: Incremental decay based on time since last call, not total age
  // Old code applied exp(-rate * total_age) every iteration, causing ~100x over-decay
  static uint32_t last_decay_ms = 0;
  uint32_t now_decay = millis();
  if (last_decay_ms > 0) {
    float dt_s = (now_decay - last_decay_ms) / 1000.0f;
    if (dt_s > 0.001f && dt_s < 2.0f) {
      float decay = expf(-WIND_LAYER_DECAY_PER_S * dt_s);
      for (int i = 0; i < WIND_LAYER_COUNT; i++) {
        if (wind_layer_ms[i] > 0) {
          wind_layer_north[i] *= decay;
          wind_layer_east[i]  *= decay;
        }
      }
    }
  }
  last_decay_ms = now_decay;
  smoothWindLayers();

  // Clamp
  wind_speed = sqrt(wind_north * wind_north + wind_east * wind_east);
  if (wind_speed > MAX_WIND_ESTIMATE) {
    double scale = MAX_WIND_ESTIMATE / wind_speed;
    wind_north *= scale;
    wind_east  *= scale;
    wind_speed  = MAX_WIND_ESTIMATE;
  }
  updateGustDetector();
}

// =====================================================================
//  ALTITUDE FUSION (✓ FIXED: proper complementary filter)
// =====================================================================
// Predict with baro change (high-frequency), correct toward GNSS (low-frequency).
// This eliminates baro drift while keeping baro's fast response.
static void updateAltitudeFusion() {
  static double last_baro_for_fusion = 0.0;
  static bool fusion_initialized = false;
  static double last_fused = 0.0;
  static uint32_t last_ms = 0;
  uint32_t now = millis();
  float dt = 0.05f;
  if (last_ms > 0) {
    dt = clampf((now - last_ms) / 1000.0f, 0.001f, 0.5f);
  }
  last_ms = now;

  if (!fusion_initialized) {
    fused_alt_msl = (gnss_fix_type >= 3) ? gnss_alt_msl : baro_alt_msl;
    last_baro_for_fusion = baro_alt_msl;
    last_fused = fused_alt_msl;
    fusion_initialized = true;
    return;
  }

  // Predict: integrate baro change (tracks fast altitude changes with zero lag)
  double baro_change = baro_alt_msl - last_baro_for_fusion;
  last_baro_for_fusion = baro_alt_msl;
  fused_alt_msl += baro_change;

  // Correct: slowly pull toward GNSS to remove baro drift
  if (gnss_fix_type >= 3) {
    float alpha;
    if (gnss_fix_type == 5 && gnss_v_accuracy_mm < 150) {
      alpha = 0.20f;  // RTK: fast correction, trust GNSS vertical
    } else {
      float acc_m = gnss_v_accuracy_mm * 0.001f;
      alpha = clampf(0.05f / max(acc_m, 0.5f), 0.005f, 0.10f);
    }
    double gnss_error = gnss_alt_msl - fused_alt_msl;
    fused_alt_msl += alpha * gnss_error;
  }
  // No GNSS: coast on baro (baro_change already applied)

  // EKF9 altitude writeback — replaces complementary filter when EKF is healthy
  if (ekf9.initialized && ekf9.healthy) {
    fused_alt_msl = origin_alt_msl - ekf9.x[EKF9_D_IDX];
    fused_alt_velocity = -ekf9.x[EKF9_VD_IDX];  // positive = climbing
  } else if (dt > 0.01) {
    fused_alt_velocity = (fused_alt_msl - last_fused) / dt;
  }
  last_fused = fused_alt_msl;
}

// =====================================================================
//  LANDING PREDICTION (BUG #1 FIX: no wind double-counting)
// =====================================================================
static void predictLandingWithPhysics() {
  double height_agl = fused_alt_msl - target_alt_msl;
  if (height_agl < 0.5) {
    getEstimatedLatLon(pred_lat, pred_lon);
    predicted_error_m = distanceMeters(lat, lon, target_lat, target_lon);
    return;
  }
  double remaining = height_agl;
  double sim_lat = 0.0, sim_lon = 0.0;
  getEstimatedLatLon(sim_lat, sim_lon);
  double heading_used = getHeadingRad();
  // Use EKF wind when available (lower latency than global EMA)
  double wind_n = (ekf9.initialized && ekf9.healthy) ? ekf9.x[EKF9_WN_IDX] : wind_north;
  double wind_e = (ekf9.initialized && ekf9.healthy) ? ekf9.x[EKF9_WE_IDX] : wind_east;

  // Estimate current turn rate from servo differential for heading propagation
  float brake = normalizeBrake(cmdL_current, cmdR_current);
  float diff_cmd = cmdR_current - cmdL_current;  // positive = right turn
  float bank_rad = diff_cmd * 0.5f * MAX_BANK_ANGLE_RAD;
  float airspeed0 = brakeToSinkRate(brake) * brakeToGlideRatio(brake);
  float current_turn_rate = turnRateFromBank(bank_rad, airspeed0) *
                            brakeToTurnRateScale(brake);
  current_turn_rate = clampf(current_turn_rate, -MAX_TURN_RATE_RAD_S, MAX_TURN_RATE_RAD_S);
  // Propagate turn for first 10s (after that, assume heading converges)
  double turn_budget_s = 10.0;

  while (remaining > 0.5) {
    int idx = windLayerIndex(remaining);
    double layer_step = windLayerStepSize(idx);
    double step = (remaining > layer_step) ? layer_step : remaining;
    double sink = brakeToSinkRate(brake);
    double glide = brakeToGlideRatio(brake);
    double airspeed = sink * glide;
    double dt = step / sink;

    // Propagate heading using current turn rate while budget remains
    if (turn_budget_s > 0.0) {
      double turn_dt = fmin(dt, turn_budget_s);
      heading_used = wrapAngle(heading_used + current_turn_rate * turn_dt);
      turn_budget_s -= turn_dt;
    }

    double airspeed_north = airspeed * cos(heading_used);
    double airspeed_east  = airspeed * sin(heading_used);

    // BUG #1 FIX: Use layer wind only; fall back to global wind for unvisited layers
    double layer_wind_n = wind_layer_north[idx];
    double layer_wind_e = wind_layer_east[idx];
    if (wind_layer_ms[idx] == 0) {
      layer_wind_n = wind_n;
      layer_wind_e = wind_e;
    }

    double ground_vel_n = airspeed_north + layer_wind_n;
    double ground_vel_e = airspeed_east  + layer_wind_e;
    sim_lat += (ground_vel_n * dt) / metersPerDegLat();
    sim_lon += (ground_vel_e * dt) / metersPerDegLon(sim_lat);
    remaining -= step;
  }
  pred_lat = sim_lat;
  pred_lon = sim_lon;
  predicted_error_m = distanceMeters(pred_lat, pred_lon, target_lat, target_lon);
}

// =====================================================================
//  FINAL APPROACH LINE (FAL) — TRAJECTORY PLANNING
// =====================================================================
// The FAL is the into-wind line passing through the target.
// Above 50m: predictive/MPC guidance positions the vehicle upwind of target.
// Below 50m: the FAL controller tracks this line inbound for precision.

static void updateApproachPlan() {
  double height_agl = fused_alt_msl - target_alt_msl;

  // Freeze FAL direction below transition altitude for stability
  if (approach_plan.valid && height_agl < FAL_FREEZE_HEIGHT_M) return;

  // Rate-limit updates
  if (approach_plan.valid && millis() - approach_plan.last_update_ms < (uint32_t)FAL_UPDATE_INTERVAL_MS) return;

  double w_n = (ekf9.initialized && ekf9.healthy) ? ekf9.x[EKF9_WN_IDX] : wind_north;
  double w_e = (ekf9.initialized && ekf9.healthy) ? ekf9.x[EKF9_WE_IDX] : wind_east;
  double w_mag = sqrt(w_n * w_n + w_e * w_e);

  if (w_mag < FAL_MIN_WIND_MPS) {
    approach_plan.valid = false;
    return;
  }

  // Upwind unit vector (into the wind)
  approach_plan.upwind_n = -w_n / w_mag;
  approach_plan.upwind_e = -w_e / w_mag;

  // FAL direction: from upwind toward target (downwind)
  approach_plan.fal_dn = -approach_plan.upwind_n;
  approach_plan.fal_de = -approach_plan.upwind_e;

  approach_plan.fal_bearing_rad = atan2(approach_plan.fal_de, approach_plan.fal_dn);

  approach_plan.valid = true;
  approach_plan.last_update_ms = millis();
}

// Compute cross-track and along-track error relative to FAL line through target.
// cross_track: positive = vehicle is right of FAL (looking toward target)
// along_track: positive = vehicle is upwind of target (still approaching)
static void getFALErrors(double veh_lat, double veh_lon,
                          double &cross_track_m, double &along_track_m) {
  if (!approach_plan.valid) {
    cross_track_m = 0.0;
    double dn = (target_lat - veh_lat) * metersPerDegLat();
    double de = (target_lon - veh_lon) * metersPerDegLon(target_lat);
    along_track_m = sqrt(dn * dn + de * de);
    return;
  }
  // Vector from target to vehicle
  double vn = (veh_lat - target_lat) * metersPerDegLat();
  double ve = (veh_lon - target_lon) * metersPerDegLon(target_lat);

  // Cross-track: 2D cross product of FAL direction and vehicle vector
  // Positive = vehicle is to the right of FAL when looking toward target
  cross_track_m = approach_plan.fal_dn * ve - approach_plan.fal_de * vn;

  // Along-track: negative projection (positive = vehicle is before target)
  along_track_m = -(vn * approach_plan.fal_dn + ve * approach_plan.fal_de);
}

// =====================================================================
//  TURN RATE FEEDBACK (inner rate loop)
// =====================================================================
// Damps actual turn rate toward the commanded turn rate.
// Suppresses parafoil yaw oscillations and improves heading stability.
static float applyTurnRateFeedback(float turn_cmd) {
  if (!heading_valid || !isHeadingFresh()) return turn_cmd;
  float desired_rate = turn_cmd * MAX_TURN_RATE_RAD_S;
  float rate_error = measured_turn_rate - desired_rate;
  turn_cmd -= TURN_RATE_FB_GAIN * rate_error / MAX_TURN_RATE_RAD_S;
  return clampf(turn_cmd, -1.0f, 1.0f);
}

// =====================================================================
//  FAL GUIDANCE (cross-track + heading + feed-forward + rate loop)
// =====================================================================
// Tracks the into-wind Final Approach Line for precision terminal guidance.
// Used by FINAL_APPROACH and TERMINAL_HOMING. Returns true if active.
static bool computeFALGuidance(double height_agl) {
  if (!approach_plan.valid || !origin_set || !ekf9.initialized || !ekf9.healthy)
    return false;

  double veh_lat, veh_lon;
  ekf9GetLatLon(veh_lat, veh_lon);

  // FAL errors
  double cross_track_m, along_track_m;
  getFALErrors(veh_lat, veh_lon, cross_track_m, along_track_m);

  // Direct distance for telemetry
  double vn = (veh_lat - target_lat) * metersPerDegLat();
  double ve = (veh_lon - target_lon) * metersPerDegLon(target_lat);
  predicted_error_m = sqrt(vn * vn + ve * ve);

  // Pre-compensate for wind drift during flare: bias the cross-track target
  // slightly upwind so flare drift brings the vehicle back to center.
  if (height_agl < FLARE_COMP_HEIGHT_M) {
    float wn_comp = (float)(ekf9.initialized ? ekf9.x[EKF9_WN_IDX] : wind_north);
    float we_comp = (float)(ekf9.initialized ? ekf9.x[EKF9_WE_IDX] : wind_east);
    // Crosswind component relative to FAL (positive = wind pushing right of FAL)
    float cw = approach_plan.fal_dn * we_comp - approach_plan.fal_de * wn_comp;
    // Bias: shift target upwind of crosswind. If wind pushes right, aim left (negative bias).
    float taper = 1.0f - clampf((float)height_agl / FLARE_COMP_HEIGHT_M, 0.0f, 1.0f);
    cross_track_m += cw * FLARE_COMP_TIME_S * taper;
  }

  // Cross-track velocity (positive = moving right of FAL)
  double cross_track_rate = approach_plan.fal_dn * ekf9.x[EKF9_VE_IDX]
                          - approach_plan.fal_de * ekf9.x[EKF9_VN_IDX];

  // Altitude-dependent gains
  float cross_gain = altitudeGain(height_agl,
      CROSSTRACK_GAIN_HIGH_ALT, CROSSTRACK_GAIN_LOW_ALT,
      CROSSTRACK_GAIN_HIGH_ALT_M, CROSSTRACK_GAIN_LOW_ALT_M);

  // Cross-track PD: negative feedback for error and rate (damping)
  float cross_cmd = -KP_CROSSTRACK * cross_gain * (float)cross_track_m
                    - KD_CROSSTRACK * cross_gain * (float)cross_track_rate;
  cross_cmd = clampf(cross_cmd, -MAX_CROSSTRACK_CMD, MAX_CROSSTRACK_CMD);

  // Heading: blend between FAL bearing (far upwind) and direct-to-target (near/past target)
  float along_blend = clampf((float)(along_track_m / 30.0), 0.0f, 1.0f);
  double direct_bearing = bearingRad(veh_lat, veh_lon, target_lat, target_lon);
  double angle_diff = wrapAngle(approach_plan.fal_bearing_rad - direct_bearing);
  double base_heading = wrapAngle(direct_bearing + along_blend * angle_diff);

  // Feed-forward: crab angle to compensate crosswind
  float brake = normalizeBrake(cmdL_current, cmdR_current);
  float airspeed = brakeToSinkRate(brake) * brakeToGlideRatio(brake);
  float wn_est = (float)(ekf9.initialized ? ekf9.x[EKF9_WN_IDX] : wind_north);
  float we_est = (float)(ekf9.initialized ? ekf9.x[EKF9_WE_IDX] : wind_east);
  float crosswind = (float)(approach_plan.fal_dn * we_est - approach_plan.fal_de * wn_est);
  float crab_angle = 0.0f;
  if (airspeed > 1.0f) {
    // Negative: if wind pushes right, crab left
    crab_angle = -asinf(clampf(crosswind * WIND_FF_GAIN / airspeed, -0.7f, 0.7f));
  }

  double desired_heading = wrapAngle(base_heading + crab_angle);

  // Heading controller
  float heading_gain = altitudeGain(height_agl,
      HEADING_GAIN_HIGH_ALT, HEADING_GAIN_LOW_ALT,
      HEADING_GAIN_HIGH_ALT_M, HEADING_GAIN_LOW_ALT_M);
  float heading_cmd = computeHeadingControl(desired_heading, heading_gain);

  // Combine heading and cross-track
  float turn_cmd = clampf(heading_cmd + cross_cmd, -1.0f, 1.0f);

  // Turn rate feedback (inner loop)
  turn_cmd = applyTurnRateFeedback(turn_cmd);

  // Glide-slope
  float glide_cmd = applyGlideSlope(height_agl);

  cmdL_target = clampf(-turn_cmd + glide_cmd, -1.0f, 1.0f);
  cmdR_target = clampf( turn_cmd + glide_cmd, -1.0f, 1.0f);
  return true;
}

// =====================================================================
//  MPC GUIDANCE
// =====================================================================
static float computeMPCControl() {
  float best_cmd = 0.0f;
  float best_cost = 1e9f;
  double current_lat = 0.0, current_lon = 0.0;
  getEstimatedLatLon(current_lat, current_lon);
  double current_heading = getHeadingRad();
  double current_alt = fused_alt_msl;
  double fallback_wind_n = ekf9.initialized ? ekf9.x[EKF9_WN_IDX] : wind_north;
  double fallback_wind_e = ekf9.initialized ? ekf9.x[EKF9_WE_IDX] : wind_east;
  float current_cmd = clampf(0.5f * (cmdR_current - cmdL_current), -1.0f, 1.0f);
  float dt = 0.4f;
  float servo_alpha = dt / (SERVO_TIME_CONSTANT_S + dt);

  // Two-phase MPC: test MPC_CMD_LEVELS^2 = 49 command sequences
  // Phase 1 (first 4 steps): one command. Phase 2 (remaining 8): another command.
  // This captures turn-then-straighten and other two-phase maneuvers.
  for (int p1 = 0; p1 < MPC_CMD_LEVELS; p1++) {
    float cmd1 = -1.0f + (2.0f / (MPC_CMD_LEVELS - 1)) * p1;
    for (int p2 = 0; p2 < MPC_CMD_LEVELS; p2++) {
      float cmd2 = -1.0f + (2.0f / (MPC_CMD_LEVELS - 1)) * p2;

      double sim_lat = current_lat, sim_lon = current_lon;
      double sim_heading = current_heading;
      double sim_alt = current_alt;
      float cmd_state = current_cmd;

      for (int step = 0; step < MPC_HORIZON; step++) {
        float cmd_target = (step < MPC_PHASE1_STEPS) ? cmd1 : cmd2;
        cmd_state += servo_alpha * (cmd_target - cmd_state);
        float brake_sim = clampf(fabs(cmd_state), 0.0f, 1.0f);
        float glide_sim = brakeToGlideRatio(brake_sim);
        float sink_sim  = brakeToSinkRate(brake_sim);
        float airspeed  = sink_sim * glide_sim;
        float bank = cmd_state * MAX_BANK_ANGLE_RAD;
        float turn_rate = turnRateFromBank(bank, airspeed) * brakeToTurnRateScale(brake_sim);
        turn_rate = clampf(turn_rate, -MAX_TURN_RATE_RAD_S, MAX_TURN_RATE_RAD_S);
        sim_heading = wrapAngle(sim_heading + turn_rate * dt);

        double sim_height_agl = sim_alt - target_alt_msl;
        int layer_idx = windLayerIndex(sim_height_agl);
        double sim_wind_n, sim_wind_e;
        if (wind_layer_ms[layer_idx] > 0) {
          sim_wind_n = wind_layer_north[layer_idx];
          sim_wind_e = wind_layer_east[layer_idx];
        } else {
          sim_wind_n = fallback_wind_n;
          sim_wind_e = fallback_wind_e;
        }

        sim_lat += (airspeed * cos(sim_heading) + sim_wind_n) * dt / metersPerDegLat();
        sim_lon += (airspeed * sin(sim_heading) + sim_wind_e) * dt / metersPerDegLon(sim_lat);
        sim_alt -= sink_sim * dt;
        if (sim_alt < target_alt_msl) break;
      }
      double final_error = distanceMeters(sim_lat, sim_lon, target_lat, target_lon);
      float total_cost = final_error
                       + fabs(cmd1) * MPC_CONTROL_WEIGHT
                       + fabs(cmd1 - cmd2) * MPC_SMOOTH_WEIGHT;  // penalize abrupt phase change
      if (total_cost < best_cost) {
        best_cost = total_cost;
        best_cmd  = cmd1;  // return the phase-1 command (what to do NOW)
      }
    }
  }
  return best_cmd;
}

// =====================================================================
//  HEADING CONTROLLER
// =====================================================================
static void resetHeadingController() {
  heading_error_integral = 0.0;
  last_heading_error     = 0.0;
  heading_d_filtered     = 0.0f;
  last_heading_update_ms = 0;
}
static void resetGuidanceIntegrators() {
  resetHeadingController();
  glide_integral = 0.0f;
}

static float computeHeadingControl(double desired_bearing, float gain_multiplier) {
  double heading_error = wrapAngle(desired_bearing - getHeadingRad());
  uint32_t now = millis();
  float dt = 0.02f;
  if (last_heading_update_ms > 0) {
    dt = (now - last_heading_update_ms) / 1000.0f;
    dt = clampf(dt, 0.005f, 0.2f);
  }
  last_heading_update_ms = now;

  heading_error_integral += heading_error * dt;
  heading_error_integral = clampf(heading_error_integral, -1.5f, 1.5f);
  float raw_rate = (float)((heading_error - last_heading_error) / dt);
  // Low-pass filter on D-term to suppress magnetometer noise spikes
  heading_d_filtered += HEADING_D_FILTER_ALPHA * (raw_rate - heading_d_filtered);
  float heading_error_rate = heading_d_filtered;
  last_heading_error = heading_error;

  float wind_factor = 1.0f;
  if (wind_speed > WIND_GAIN_REDUCTION_START) {
    float t = (float)((wind_speed - WIND_GAIN_REDUCTION_START) /
                      (MAX_WIND_FOR_GUIDANCE - WIND_GAIN_REDUCTION_START));
    wind_factor = 1.0f - clampf(t, 0.0f, 1.0f) * (1.0f - WIND_GAIN_MIN_FACTOR);
  }
  float gust_factor = gust_active ? GUST_GAIN_FACTOR : 1.0f;
  float kp = KP_HEADING * gain_multiplier * wind_factor * gust_factor;
  float ki = KI_HEADING * gain_multiplier * wind_factor * gust_factor;
  float kd = KD_HEADING * gain_multiplier * wind_factor * gust_factor;

  return clampf(kp * heading_error + ki * heading_error_integral +
                kd * heading_error_rate, -1.0f, 1.0f);
}

// =====================================================================
//  PREDICTIVE GUIDANCE
// =====================================================================
static void runPredictiveGuidance() {
  estimateWind();
  predictLandingWithPhysics();
  double height_agl = fused_alt_msl - target_alt_msl;
  if (height_agl < 0.5) {
    cmdL_target = 0.0f;
    cmdR_target = 0.0f;
    return;
  }

  // Steer toward target (FAL handles into-wind approach at lower altitudes)
  double desired_bearing = bearingRad(pred_lat, pred_lon, target_lat, target_lon);
  float altitude_gain_val = altitudeGain(height_agl,
                                         HEADING_GAIN_HIGH_ALT, HEADING_GAIN_LOW_ALT,
                                         HEADING_GAIN_HIGH_ALT_M, HEADING_GAIN_LOW_ALT_M);
  float turn_cmd;
  if (height_agl > 60.0 && state == GUIDED_DESCENT) {
    turn_cmd = computeMPCControl() * altitude_gain_val;
  } else {
    float gain = (state == FINAL_APPROACH) ? APPROACH_GAIN : 1.0f;
    turn_cmd = computeHeadingControl(desired_bearing, gain * altitude_gain_val);
  }

  // Lateral velocity damping
  if (ekf9.initialized) {
    double heading = getHeadingRad();
    double vel_lat = -ekf9.x[EKF9_VN_IDX] * sin(heading) + ekf9.x[EKF9_VE_IDX] * cos(heading);
    turn_cmd -= (float)(LATERAL_DAMPING_GAIN * vel_lat);
  }
  turn_cmd = clampf(turn_cmd, -1.0f, 1.0f);

  // Turn rate feedback (inner loop) — damps yaw oscillations
  turn_cmd = applyTurnRateFeedback(turn_cmd);

  float glide_cmd = applyGlideSlope(height_agl);
  cmdL_target = clampf(-turn_cmd + glide_cmd, -1.0f, 1.0f);
  cmdR_target = clampf( turn_cmd + glide_cmd, -1.0f, 1.0f);
}

// =====================================================================
//  GNSS (BUG #8 FIX: QNH averaged over 5 samples)
// =====================================================================
static void setupGNSS() {
  Serial5.begin(38400);
  if (!gnss.begin(Serial5)) {
    Serial.println("ERROR: GNSS not found!");
    return;
  }
  gnss.setNavigationFrequency(20);  // 20 Hz for tighter EKF updates
  gnss.setAutoPVT(true);
  gnss.setUART1Output(COM_TYPE_UBX);
  gnss.setUART1Input(COM_TYPE_UBX | COM_TYPE_RTCM3);
  gnss.setDGNSSConfiguration(SFE_UBLOX_DGNSS_MODE_FIXED);
  Serial.println("GNSS initialized (RTCM3 enabled)");
}

static bool isGNSSQualityGood() {
  if (gnss_fix_type < 3) return false;
  if (gnss_satellites < 6) return false;
  if (millis() - last_gnss_update > 2000) return false;
  if (gnss_fix_type == 5) {
    if (gnss_h_accuracy_mm > 100) return false;
    if (gnss_v_accuracy_mm > 150) return false;
  }
  return true;
}

static float getDynamicCaptureRadius() {
  if (gnss_fix_type == 5 && gnss_h_accuracy_mm < 100) return CAPTURE_RADIUS_M;
  if (gnss_fix_type >= 3 && gnss_satellites >= 8) return CAPTURE_RADIUS_GNSS_M;
  return CAPTURE_RADIUS_POOR_M;
}

static void updateGNSS() {
  gnss.checkUblox();
  if (gnss.getPVT()) {
    lat = gnss.getLatitude() * 1e-7;
    lon = gnss.getLongitude() * 1e-7;
    gnss_alt_msl = gnss.getAltitudeMSL() / 1000.0;
    ground_speed = gnss.getGroundSpeed() / 1000.0;
    if (ground_speed >= MIN_GROUND_SPEED_FOR_TRACK) {
      ground_track_rad = gnss.getHeading() * 1e-5 * DEG_TO_RAD;
      ground_track_valid = true;
    } else {
      ground_track_valid = false;
    }
    gnss_vertical_velocity = gnss.getVerticalVelocity() / 1000.0;
    gnss_fix_type      = gnss.getFixType();
    gnss_satellites    = gnss.getSIV();
    gnss_h_accuracy_mm = gnss.getHorizontalAccuracy();
    gnss_v_accuracy_mm = gnss.getVerticalAccuracy();
    last_gnss_update   = millis();

    setOriginIfNeeded();

    // 9-state EKF: init if ready, then GNSS measurement update
    // (predict runs every loop in loop(), not here)
    ekf9Init();
    if (ekf9.initialized) {
      ekf9UpdateGNSS();
      ekf9UpdateModel();
      ekf9Healthy();
    }

    // BUG #8 FIX: Average 5 GNSS samples for QNH calibration
    // ✓ FIXED: Require reasonable vertical accuracy to prevent 10m+ altitude bias
    if (!sea_level_calibrated && gnss_fix_type >= 3 && pressure_hPa > 800.0 &&
        gnss_v_accuracy_mm < 5000) {  // <5m vertical accuracy required
      qnh_accum += pressure_hPa / pow(1.0 - gnss_alt_msl / 44330.0, 5.255);
      qnh_sample_count++;
      if (qnh_sample_count >= 5) {
        sea_level_pressure_hpa = qnh_accum / qnh_sample_count;
        sea_level_calibrated = true;
        Serial.printf("Baro calibrated: QNH = %.1f hPa (5-sample avg)\n",
                      sea_level_pressure_hpa);
      }
    }
  } else if (millis() - last_gnss_update > MAX_GNSS_AGE_MS) {
    ground_track_valid = false;
  }
}

static void feedRTKToGNSS(const uint8_t *rtcm, size_t len) {
  Serial5.write(rtcm, len);
}

// =====================================================================
//  BMP280 (BUG #4 FIX: no raw sink rate clamping, BUG #11 FIX: GNSS fallback)
// =====================================================================
static void setupBMP280() {
  if (!bmp.begin(0x76)) {
    Serial.println("ERROR: BMP280 not found!");
    return;
  }
  bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                  Adafruit_BMP280::SAMPLING_X2,
                  Adafruit_BMP280::SAMPLING_X16,
                  Adafruit_BMP280::FILTER_X16,
                  Adafruit_BMP280::STANDBY_MS_63);
  last_baro_ms  = millis();
  last_baro_alt = 0.0;
  Serial.println("BMP280 initialized");
}

static void updateBMP280() {
  pressure_hPa = bmp.readPressure() / 100.0;
  temp_c       = bmp.readTemperature();

  // BUG #11 FIX: Use GNSS altitude if QNH not yet calibrated
  if (sea_level_calibrated) {
    baro_alt_msl = 44330.0 * (1.0 - pow(pressure_hPa / sea_level_pressure_hpa, 1.0 / 5.255));
  } else if (gnss_fix_type >= 3) {
    baro_alt_msl = gnss_alt_msl;
  } else {
    baro_alt_msl = bmp.readAltitude(1013.25);
  }

  uint32_t now = millis();
  uint32_t dt_ms = now - last_baro_ms;
  if (dt_ms >= BARO_UPDATE_INTERVAL_MS) {
    double dt_sec = dt_ms / 1000.0;
    // BUG #4 FIX: Do NOT clamp raw sink rate — let the filter handle it
    sink_rate_raw = (last_baro_alt - baro_alt_msl) / dt_sec;
    sink_rate_filtered = sink_rate_filtered * (1.0 - SINK_FILTER_ALPHA) +
                         sink_rate_raw * SINK_FILTER_ALPHA;
    // Clamp only the filtered output (floor at 0 for landing detection)
    sink_rate_filtered = clampd(sink_rate_filtered, 0.0, SINK_RATE_MAX);
    last_baro_alt = baro_alt_msl;
    last_baro_ms  = now;
  }

  if (gnss_fix_type >= 3 && fabs(gnss_vertical_velocity) < 20.0) {
    sink_rate_gnss = -gnss_vertical_velocity;
  }
  updateAltitudeFusion();

  // 9-state EKF: barometric altitude update
  if (ekf9.initialized) {
    ekf9UpdateBaro();
  }
}

// =====================================================================
//  BNO085 + AUTO HEADING CALIBRATION (BUG #9)
// =====================================================================
static void setupBNO085() {
  if (!bno08x.begin_I2C(0x4A, &Wire)) {
    Serial.println("ERROR: BNO085 not found!");
    return;
  }
  bno08x.enableReport(SH2_GEOMAGNETIC_ROTATION_VECTOR, 50);
  bno08x.enableReport(SH2_ROTATION_VECTOR, 50);
  bno08x.enableReport(SH2_ACCELEROMETER, 50);
  Serial.println("BNO085 initialized");
}

static void updateAutoHeadingCalibration() {
  if (auto_heading_done) return;
  if (ground_speed < AUTO_HEADING_MIN_SPEED) return;
  if (!ground_track_valid || !heading_valid) return;
  if (fabs(cmdL_current - cmdR_current) > AUTO_HEADING_MAX_BRAKE_DIFF) return;

  double delta = wrapAngle(ground_track_rad - heading_rad);
  auto_heading_accum += delta;
  auto_heading_count++;

  if (auto_heading_count >= AUTO_HEADING_MIN_SAMPLES) {
    float correction = (float)(auto_heading_accum / auto_heading_count);
    correction = clampf(correction, -AUTO_HEADING_MAX_CORRECTION,
                        AUTO_HEADING_MAX_CORRECTION);
    heading_offset_runtime = correction;
    auto_heading_done = true;
    Serial.printf("Auto-heading offset: %.3f rad (%.1f deg)\n",
                  correction, correction * RAD_TO_DEG);
  }
}

static void updateIMU() {
  while (bno08x.getSensorEvent(&bnoValue)) {
    if (bnoValue.sensorId == SH2_ACCELEROMETER) {
      imu_ax = bnoValue.un.accelerometer.x;
      imu_ay = bnoValue.un.accelerometer.y;
      imu_az = bnoValue.un.accelerometer.z;
      imu_accel_valid = true;
      last_imu_ms = millis();
    }
    if (bnoValue.sensorId == SH2_GEOMAGNETIC_ROTATION_VECTOR ||
        bnoValue.sensorId == SH2_ROTATION_VECTOR) {
      float qw = bnoValue.un.rotationVector.real;
      float qx = bnoValue.un.rotationVector.i;
      float qy = bnoValue.un.rotationVector.j;
      float qz = bnoValue.un.rotationVector.k;
      // Store full quaternion for body-to-NED rotation (used by EKF9)
      imu_qw = qw; imu_qx = qx; imu_qy = qy; imu_qz = qz;
      imu_quat_valid = true;
      last_quat_ms = millis();
      float siny_cosp = 2.0f * (qw * qz + qx * qy);
      float cosy_cosp = 1.0f - 2.0f * (qy * qy + qz * qz);
      // Apply both static calibration offset and runtime auto-correction
      float new_heading = wrapAngle(atan2f(siny_cosp, cosy_cosp) +
                                    HEADING_OFFSET_RAD + heading_offset_runtime);

      uint32_t now = millis();
      float delta = heading_valid ? wrapAngle(new_heading - heading_rad) : 0.0f;
      if (heading_valid && (now - last_heading_ms) < HEADING_JUMP_MAX_DT_MS) {
        if (fabs(delta) > HEADING_JUMP_MAX_RAD) continue;
      }
      // Compute dt BEFORE updating last_heading_ms (otherwise dt is always 0)
      uint32_t dt_ms = (last_heading_ms > 0) ? (now - last_heading_ms) : 0;

      heading_rad   = new_heading;
      heading_valid = true;
      last_heading_ms  = now;
      last_heading_rad = heading_rad;

      // Derive turn rate from heading change (for inner rate loop)
      if (prev_heading_rate_ms > 0) {
        float rate_dt = (now - prev_heading_rate_ms) / 1000.0f;
        if (rate_dt > 0.01f && rate_dt < 0.5f) {
          float raw_turn_rate = wrapAngle(heading_rad - prev_heading_for_rate) / rate_dt;
          measured_turn_rate += TURN_RATE_FILTER_ALPHA * (raw_turn_rate - measured_turn_rate);
        }
      }
      prev_heading_for_rate = heading_rad;
      prev_heading_rate_ms = now;

      float delta_factor = 1.0f;
      if (HEADING_CONFIDENCE_MAX_DELTA_RAD > 0.0f)
        delta_factor = 1.0f - clampf(fabs(delta) / HEADING_CONFIDENCE_MAX_DELTA_RAD, 0.0f, 1.0f);
      float dt_factor = 1.0f;
      if (HEADING_CONFIDENCE_MAX_DT_MS > 0)
        dt_factor = 1.0f - clampf((float)dt_ms / (float)HEADING_CONFIDENCE_MAX_DT_MS, 0.0f, 1.0f);
      heading_confidence = clampf(delta_factor * dt_factor, 0.0f, 1.0f);
    }
  }
}

// =====================================================================
//  LORA
// =====================================================================
static void setupLoRa() {
  int st = radio.begin(LORA_FREQ_MHZ);
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("ERROR: LoRa init failed: %d\n", st);
    return;
  }
  radio.setOutputPower(LORA_TX_DBM);
  radio.setCRC(true);
  radio.startReceive();
  Serial.println("LoRa initialized");
}

static void pollLoRa() {
  if (!radio.available()) return;
  uint8_t buf[255];
  int len = radio.getPacketLength();
  if (len <= 0 || len > (int)sizeof(buf)) {
    radio.startReceive();
    return;
  }
  int err = radio.readData(buf, len);
  if (err == RADIOLIB_ERR_NONE) {
    uint8_t type = buf[0];
    if (type == MSG_TARGET && len == (int)sizeof(TargetPacket)) {
      TargetPacket tp;
      memcpy(&tp, buf, sizeof(tp));
      uint16_t crcCalc = crc16_ccitt((uint8_t *)&tp, sizeof(tp) - 2);
      if (crcCalc == tp.crc16) {
        target_lat     = tp.tgt_lat_e7 * 1e-7;
        target_lon     = tp.tgt_lon_e7 * 1e-7;
        target_alt_msl = tp.tgt_alt_cm / 100.0;
        targetReceived = true;
        Serial.printf("TARGET via LoRa: %.7f, %.7f, %.1f m\n",
                      target_lat, target_lon, target_alt_msl);
      }
    }
    if (type == MSG_RTK && len > 1) {
      feedRTKToGNSS(&buf[1], (size_t)(len - 1));
    }
  }
  radio.startReceive();
}

// =====================================================================
//  SERVOS
// =====================================================================
static void setServosNormalized(float left, float right) {
  if (flare_active) {
    // Flare bypass: direct command, no filter or rate limit.
    // The transient lift from a STEP brake input is what makes a flare work.
    cmdL_current = clampf(left, -1.0f, 1.0f);
    cmdR_current = clampf(right, -1.0f, 1.0f);
    // Also snap the filter state so transition out of flare is smooth
    cmdL_filtered = cmdL_current;
    cmdR_filtered = cmdR_current;
  } else {
    // Normal: low-pass filter + trim + deadband + rate limit
    cmdL_filtered += SERVO_FILTER_ALPHA * (left - cmdL_filtered);
    cmdR_filtered += SERVO_FILTER_ALPHA * (right - cmdR_filtered);
    left  = cmdL_filtered;
    right = cmdR_filtered;

    left  += SERVO_TRIM;
    right -= SERVO_TRIM;
    left  = clampf(left,  -1.0f, 1.0f);
    right = clampf(right, -1.0f, 1.0f);
    if (fabs(left)  < SERVO_DEADBAND) left  = 0.0f;
    if (fabs(right) < SERVO_DEADBAND) right = 0.0f;

    uint32_t now = millis();
    if (last_servo_update_ms > 0) {
      float dt = (now - last_servo_update_ms) / 1000.0f;
      float max_change = SERVO_MAX_RATE * dt;
      float dL = clampf(left  - cmdL_current, -max_change, max_change);
      float dR = clampf(right - cmdR_current, -max_change, max_change);
      cmdL_current += dL;
      cmdR_current += dR;
    } else {
      cmdL_current = left;
      cmdR_current = right;
    }
  }
  last_servo_update_ms = millis();

  int usL = SERVO_NEUTRAL_US + (int)(cmdL_current * SERVO_RANGE_US);
  int usR = SERVO_NEUTRAL_US + (int)(cmdR_current * SERVO_RANGE_US);
  servoL.writeMicroseconds(usL);
  servoR.writeMicroseconds(usR);
}

// =====================================================================
//  EVENT DETECTION (BUG #6 FIX: altitude backup, BUG #10 FIX: landing timer)
// =====================================================================
static bool dropDetected() {
  // ✓ FIXED: Track peak altitude so backup triggers on descent from drone altitude
  if (gnss_fix_type >= 3) {
    if (!drop_check_alt_set) {
      drop_check_alt     = fused_alt_msl;
      drop_check_alt_set = true;
    } else if (fused_alt_msl > drop_check_alt) {
      drop_check_alt = fused_alt_msl;  // continuously track peak altitude
    }
  }

  // Method 1: Accelerometer free-fall detection (primary)
  // In free-fall, accel magnitude drops near 0 (not 9.81)
  if (imu_accel_valid && (millis() - last_imu_ms) < 500) {
    float aMag = sqrt(imu_ax * imu_ax + imu_ay * imu_ay + imu_az * imu_az);
    if (aMag < 3.0f || fabs(aMag - 9.81f) > DROP_ACCEL_SPIKE) {
      drop_spike_count++;
      if (drop_spike_count >= DROP_DEBOUNCE_COUNT) {
        Serial.println("DROP DETECTED (accel)!");
        return true;
      }
    } else {
      drop_spike_count = 0;
    }
  }

  // Method 2: Altitude change detection (backup for drone drop)
  if (drop_check_alt_set && gnss_fix_type >= 3) {
    double alt_change = drop_check_alt - fused_alt_msl;
    if (alt_change > DROP_ALT_CHANGE_M) {
      Serial.println("DROP DETECTED (altitude)!");
      return true;
    }
  }

  return false;
}

// BUG #5 FIX: Stable descent with timeout
static bool descentStable() {
  if (stable_wait_start_ms == 0) stable_wait_start_ms = millis();
  uint32_t elapsed = millis() - stable_wait_start_ms;

  // Normal threshold
  if (sink_rate_filtered >= STABLE_SINK_MIN && sink_rate_filtered <= STABLE_SINK_MAX) {
    if (stableStartMs == 0) stableStartMs = millis();
    if (millis() - stableStartMs >= STABLE_HOLD_MS) {
      Serial.println("DESCENT STABLE!");
      return true;
    }
  } else {
    stableStartMs = 0;
  }

  // 15s timeout with relaxed threshold
  if (elapsed > STABLE_DESCENT_TIMEOUT_MS) {
    if (sink_rate_filtered >= STABLE_SINK_MIN_RELAXED &&
        sink_rate_filtered <= STABLE_SINK_MAX_RELAXED) {
      Serial.printf("DESCENT STABLE (timeout, relaxed, sink=%.1f)\n", sink_rate_filtered);
      return true;
    }
  }

  // 20s hard timeout — enter guidance regardless
  if (elapsed > STABLE_DESCENT_HARD_MS) {
    Serial.printf("DESCENT STABLE (hard timeout, sink=%.1f)\n", sink_rate_filtered);
    return true;
  }

  return false;
}

// BUG #10 FIX: landing timer is global, reset on state changes
static bool landingDetected() {
  if (sink_rate_filtered < 0.3) {
    if (landing_still_start == 0) landing_still_start = millis();
    if (millis() - landing_still_start > 1000) {
      Serial.println("LANDED!");
      return true;
    }
  } else {
    landing_still_start = 0;
  }
  return false;
}

// Called on every state transition to reset timers and integrators
static void onStateTransition(MissionState from, MissionState to) {
  Serial.printf("STATE: %d -> %d\n", from, to);

  // Only reset guidance integrators when the control mode truly changes.
  // Transitions between guided phases (GUIDED→FINAL_APP→TERMINAL_HOMING) share
  // the heading/crosstrack controller — resetting kills accumulated integral and
  // causes 2-4s of degraded control at critical altitudes.
  bool from_guided = (from == GUIDED_DESCENT || from == FINAL_APPROACH ||
                      from == TERMINAL_HOMING);
  bool to_guided   = (to == GUIDED_DESCENT || to == FINAL_APPROACH ||
                      to == TERMINAL_HOMING);
  if (!(from_guided && to_guided)) {
    resetGuidanceIntegrators();
  }

  landing_still_start   = 0;
  stableStartMs         = 0;
  stable_wait_start_ms  = 0;
  drop_spike_count      = 0;
}

// =====================================================================
//  TELEMETRY + SD LOGGING
// =====================================================================
static void sendTelemetry1Hz() {
  uint32_t now = millis();
  if (now - lastTelemetryMs < TELEMETRY_PERIOD_MS) return;
  lastTelemetryMs = now;

  TelemetryPacket p{};
  p.msgType          = MSG_TELEMETRY;
  p.time_ms          = now;
  p.lat_e7           = (int32_t)llround(lat * 1e7);
  p.lon_e7           = (int32_t)llround(lon * 1e7);
  double height_agl  = fused_alt_msl - target_alt_msl;
  p.height_agl_dm    = (int16_t)clampf((float)(height_agl * 10.0), -32768, 32767);
  p.pressure_hPa_x10 = (uint16_t)clampf((float)(pressure_hPa * 10.0), 0, 65535);
  p.temp_c_x10       = (int16_t)clampf((float)(temp_c * 10.0), -32768, 32767);
  p.ground_speed_cms = (uint16_t)clampf((float)(ground_speed * 100.0), 0, 65535);
  p.servo_left_x1000  = (int16_t)clampf(cmdL_current * 1000.0f, -1000, 1000);
  p.servo_right_x1000 = (int16_t)clampf(cmdR_current * 1000.0f, -1000, 1000);
  p.pred_lat_e7 = (int32_t)llround(pred_lat * 1e7);
  p.pred_lon_e7 = (int32_t)llround(pred_lon * 1e7);
  p.wind_north_cms = (int16_t)clampf((float)(wind_north * 100.0), -32768, 32767);
  p.wind_east_cms  = (int16_t)clampf((float)(wind_east  * 100.0), -32768, 32767);
  p.heading_deg_x10 = (int16_t)clampf((float)(getHeadingRad() * RAD_TO_DEG * 10.0f), -32768, 32767);
  p.heading_confidence_x1000 = (uint16_t)clampf(getHeadingConfidence() * 1000.0f, 0.0f, 1000.0f);
  p.wind_rejects       = wind_update_rejects;
  p.wind_layer_rejects = wind_layer_rejects;
  p.mission_state      = (uint8_t)state;
  p.crc16 = crc16_ccitt((uint8_t *)&p, sizeof(p) - 2);

  // Non-blocking LoRa transmit to avoid stalling the control loop
  radio.standby();
  radio.startTransmit((uint8_t *)&p, sizeof(p));
  lora_tx_pending = true;

  // SD logging
  static uint32_t last_flush_ms = 0;
  if (logFile) {
    logFile.printf(
      "%lu,%.7f,%.7f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.7f,%.7f,"
      "%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.3f,%u,%u,%d,%lu,"
      "%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%u,%u,%d\n",
      p.time_ms, lat, lon, height_agl, pressure_hPa, temp_c, ground_speed,
      cmdL_current, cmdR_current, pred_lat, pred_lon, (int)state,
      gnss_fix_type, gnss_satellites, wind_speed, predicted_error_m,
      wind_north, wind_east, getHeadingConfidence(),
      wind_update_rejects, wind_layer_rejects,
      (int)(heading_offset_runtime * 1000), gnss_h_accuracy_mm,
      ekf9.initialized ? (float)ekf9.x[EKF9_D_IDX] : 0.0f,
      ekf9.initialized ? (float)ekf9.x[EKF9_VD_IDX] : 0.0f,
      ekf9.initialized ? (float)ekf9.x[EKF9_BIAS_IDX] : 0.0f,
      ekf9.initialized ? ekf9.P[EKF9_N_IDX][EKF9_N_IDX] : 0.0f,
      ekf9.initialized ? ekf9.P[EKF9_E_IDX][EKF9_E_IDX] : 0.0f,
      ekf9.initialized ? ekf9.P[EKF9_D_IDX][EKF9_D_IDX] : 0.0f,
      ekf9.gnss_reject_count, ekf9.baro_reject_count,
      (int)ekf9.healthy);
    // Flush interval: 2s in terminal phases (data most valuable), 10s otherwise
    uint32_t flush_interval = (state >= FINAL_APPROACH) ? 2000 : 10000;
    if (now - last_flush_ms > flush_interval) {
      logFile.flush();
      last_flush_ms = now;
    }
  }
}

// Check if LoRa TX is done and return to receive mode
static void checkLoRaTxDone() {
  if (!lora_tx_pending) return;
  // After startTransmit, give it time then finishTransmit and go back to RX
  if (millis() - lastTelemetryMs > 200) {  // 200ms is plenty for a 48-byte packet
    radio.finishTransmit();
    radio.startReceive();
    lora_tx_pending = false;
  }
}

// =====================================================================
//  SETUP
// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  if (HEADING_CALIBRATION_MODE) {
    Serial.println("*** HEADING CALIBRATION MODE ***");
    Serial.println("Point CanSat exactly NORTH and read IMU heading below.");
    Serial.println("Calculate: HEADING_OFFSET_RAD = (0.0 - measured_value)");
    Serial.println("Update code, set HEADING_CALIBRATION_MODE=false, re-upload.");
    Serial.println("");
  }

  delay(2000);
  Serial.println("=============================================");
  Serial.println("  AeroTrackNow CanSat — Flight v4.6");
  Serial.println("  Autonomous Parafoil Guidance");
  Serial.println("  FAL trajectory, rate loop, dynamic flare");
  Serial.println("=============================================");

  // Hardware init
  Wire.setSDA(PIN_I2C_SDA);
  Wire.setSCL(PIN_I2C_SCL);
  Wire.begin();
  servoL.attach(PIN_SERVO_LEFT);
  servoR.attach(PIN_SERVO_RIGHT);
  setServosNormalized(0, 0);

  Serial.println("Initializing sensors...");
  setupBMP280();
  setupBNO085();
  setupGNSS();
  seedWindProfile();

  Serial.println("Initializing SD card...");
  if (SD.begin(PIN_SD_CS)) {
    logFile = SD.open("flight.csv", FILE_WRITE);
    if (logFile) {
      logFile.println("time_ms,lat,lon,height_agl,press_hPa,temp_C,gs_mps,"
                      "cmdL,cmdR,pred_lat,pred_lon,state,fix_type,sats,"
                      "wind_ms,pred_error_m,wind_n,wind_e,heading_conf,"
                      "wind_rejects,wind_layer_rejects,heading_offset_mrad,hacc_mm,"
                      "ekf_D,ekf_vD,ekf_baro_bias,P_N,P_E,P_D,"
                      "gnss_rej,baro_rej,ekf_healthy");
      logFile.flush();
      Serial.println("SD logging enabled");
    }
  } else {
    Serial.println("WARNING: SD card failed");
  }

  Serial.println("Initializing LoRa...");
  setupLoRa();

  // TARGET HANDLING
  if (USE_HARDCODED_TARGET) {
    target_lat     = HARDCODED_TARGET_LAT;
    target_lon     = HARDCODED_TARGET_LON;
    target_alt_msl = HARDCODED_TARGET_ALT;
    targetReceived = true;
    Serial.printf("TARGET (hardcoded): %.7f, %.7f, %.1f m MSL\n",
                  target_lat, target_lon, target_alt_msl);
  }

  // ✓ FIXED: Pre-flight calibration check
  bool cal_ok = true;
  if (HEADING_OFFSET_RAD == 0.0f &&
      SINK_RATE_TABLE[0] == 5.5f && SINK_RATE_TABLE[4] == 7.2f &&
      GLIDE_RATIO_TABLE[0] == 2.0f && GLIDE_RATIO_TABLE[4] == 1.4f) {
    Serial.println("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
    Serial.println("  WARNING: PLACEHOLDER CALIBRATION VALUES!");
    Serial.println("  Run drop tests and process_drops.py first!");
    Serial.println("  Guidance will be INACCURATE with defaults.");
    Serial.println("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
    cal_ok = false;
  }

  Serial.println("=============================================");
  Serial.printf("  Parafoil: %.3f m^2, %.0f g, sink=%.1f m/s\n",
                PARAFOIL_AREA_M2, SYSTEM_MASS_KG * 1000, NOMINAL_SINK_RATE);
  Serial.printf("  Heading offset: %.3f rad (%.1f deg)\n",
                HEADING_OFFSET_RAD, HEADING_OFFSET_RAD * RAD_TO_DEG);
  if (cal_ok)
    Serial.println("  Calibration: OK");
  else
    Serial.println("  Calibration: *** DEFAULTS — NOT CALIBRATED ***");
  if (targetReceived)
    Serial.println("  Target: SET — ready for drop");
  else
    Serial.println("  Target: WAITING for LoRa TargetPacket...");
  Serial.println("=============================================");

  state = BOOT;
}

// =====================================================================
//  MAIN LOOP
// =====================================================================
void loop() {
  loop_start_ms = millis();

  // EKF prediction — runs every loop for fresh state between sensor updates
  if (ekf9.initialized) {
    uint32_t now_ekf = millis();
    float dt_ekf = (ekf9.last_predict_ms > 0)
                   ? clampf((now_ekf - ekf9.last_predict_ms) / 1000.0f, 0.001f, 0.2f)
                   : 0.05f;
    if (dt_ekf >= 0.005f) {  // min 5ms between predicts (~200 Hz cap)
      ekf9.last_predict_ms = now_ekf;
      ekf9Predict(dt_ekf);
    }
  }

  // Complete any pending LoRa transmission before reading
  checkLoRaTxDone();

  // Read all sensors
  updateIMU();
  updateBMP280();
  updateGNSS();
  pollLoRa();

  // Auto heading calibration — only during early guided descent (above 100m)
  if (state == GUIDED_DESCENT && (fused_alt_msl - target_alt_msl) > 100.0) {
    updateAutoHeadingCalibration();
  }

  // Detect state transitions for cleanup
  if (state != last_state) {
    onStateTransition(last_state, state);
    last_state = state;
  }

  // State machine
  switch (state) {

    case BOOT:
      setServosNormalized(0, 0);
      if (targetReceived) {
        state = WAIT_FOR_DROP;
      }
      break;

    case WAIT_FOR_DROP:
      setServosNormalized(0, 0);
      if (dropDetected()) {
        state = WAIT_FOR_STABLE_DESCENT;
      }
      break;

    case WAIT_FOR_STABLE_DESCENT:
      setServosNormalized(0, 0);
      if (descentStable()) {
        state = GUIDED_DESCENT;
      }
      break;

    // GUIDED_DESCENT (>50m) → FINAL_APPROACH (50m) → TERMINAL_HOMING (30m) → FLARE → TERMINAL
    case GUIDED_DESCENT: {
      if (!targetReceived || !guidanceSafe()) {
        resetGuidanceIntegrators();
        setServosNormalized(0, 0);
        break;
      }
      updateApproachPlan();
      runPredictiveGuidance();
      double height_agl = fused_alt_msl - target_alt_msl;
      // Check lowest altitude first to prevent skipping states on fast descent
      if (height_agl < TERMINAL_HEIGHT_M) {
        state = TERMINAL;
        break;
      }
      // Dynamic flare trigger: time-to-impact
      {
        float tti = (sink_rate_filtered > 0.5f) ? (float)(height_agl / sink_rate_filtered) : 99.0f;
        if (tti < FLARE_TRIGGER_TIME_S || height_agl < FLARE_HEIGHT_M) {
          flare_active = true;
          state = FLARE;
          break;
        }
      }
      if (height_agl < TERMINAL_HOMING_HEIGHT_M) {
        state = TERMINAL_HOMING;
        break;
      }
      if (height_agl < FINAL_APPROACH_HEIGHT_M) {
        state = FINAL_APPROACH;
        break;
      }
      setServosNormalized(cmdL_target, cmdR_target);
      break;
    }

    // FINAL_APPROACH (50→30m): FAL cross-track + heading + feed-forward + rate loop
    case FINAL_APPROACH: {
      if (!targetReceived || !guidanceSafe()) {
        resetGuidanceIntegrators();
        setServosNormalized(0, 0);
        break;
      }
      estimateWind();
      updateApproachPlan();
      predictLandingWithPhysics();
      double height_agl = fused_alt_msl - target_alt_msl;
      float capture_r = getDynamicCaptureRadius();
      // Check lowest altitude first to prevent skipping
      if (height_agl < TERMINAL_HEIGHT_M && predicted_error_m < capture_r) {
        cmdL_target = 0.0f; cmdR_target = 0.0f;
        state = TERMINAL;
        break;
      }
      // Dynamic flare trigger
      {
        float tti = (sink_rate_filtered > 0.5f) ? (float)(height_agl / sink_rate_filtered) : 99.0f;
        if (tti < FLARE_TRIGGER_TIME_S || height_agl < FLARE_HEIGHT_M) {
          flare_active = true;
          state = FLARE;
          break;
        }
      }
      if (height_agl < TERMINAL_HOMING_HEIGHT_M) {
        state = TERMINAL_HOMING;
        break;
      }
      // FAL guidance with fallback to predictive
      if (!computeFALGuidance(height_agl)) {
        runPredictiveGuidance();
      }
      setServosNormalized(cmdL_target, cmdR_target);
      break;
    }

    // TERMINAL_HOMING (30m→flare): FAL cross-track + heading + feed-forward + rate loop
    case TERMINAL_HOMING: {
      if (!targetReceived || !guidanceSafe()) {
        resetGuidanceIntegrators();
        setServosNormalized(0, 0);
        break;
      }
      estimateWind();
      updateApproachPlan();
      predictLandingWithPhysics();
      double height_agl = fused_alt_msl - target_alt_msl;
      float capture_r = getDynamicCaptureRadius();
      if (height_agl < TERMINAL_HEIGHT_M && predicted_error_m < capture_r) {
        cmdL_target = 0.0f; cmdR_target = 0.0f;
        state = TERMINAL;
        break;
      }
      // Dynamic flare trigger: time-to-impact based
      {
        float tti = (sink_rate_filtered > 0.5f) ? (float)(height_agl / sink_rate_filtered) : 99.0f;
        if (tti < FLARE_TRIGGER_TIME_S || height_agl < FLARE_HEIGHT_M) {
          flare_active = true;
          state = FLARE;
          break;
        }
      }
      // FAL guidance (trajectory tracking with correct cross-track damping)
      if (!computeFALGuidance(height_agl)) {
        // Fallback: direct-to-target heading + predictive
        runPredictiveGuidance();
      }
      setServosNormalized(cmdL_target, cmdR_target);
      break;
    }

    // FLARE: full brake step for dynamic lift transient. Bypass rate limiter.
    case FLARE: {
      flare_active = true;
      setServosNormalized(1.0f, 1.0f);  // full symmetric brake — step input for max transient lift
      double height_agl = fused_alt_msl - target_alt_msl;
      if (height_agl < TERMINAL_HEIGHT_M) {
        flare_active = false;
        state = TERMINAL;
      }
      break;
    }

    case TERMINAL:
      flare_active = false;
      cmdL_target = 0.0f;
      cmdR_target = 0.0f;
      setServosNormalized(0, 0);
      if (landingDetected()) {
        Serial.printf("FINAL ERROR: %.2f m\n",
                      distanceMeters(lat, lon, target_lat, target_lon));
        // Aggressive SD flush on landing — capture final data
        if (logFile) logFile.flush();
        state = LANDED;
      }
      break;

    case LANDED:
      setServosNormalized(0, 0);
      break;

    default:
      setServosNormalized(0, 0);
      break;
  }

  // Status printing (1 Hz, offset from telemetry)
  static uint32_t lastPrintMs = 0;
  if (millis() - lastPrintMs > 1000) {
    lastPrintMs = millis();
    const char* state_names[] = {
      "BOOT", "WAIT_DROP", "WAIT_STABLE", "GUIDED", "FINAL_APP",
      "TERMINAL_HOME", "FLARE", "TERMINAL", "LANDED"
    };
    const char* fix_names[] = {"No fix", "Dead reck", "2D", "3D", "3D+DGNSS", "RTK Fixed"};
    const char* fix_name = (gnss_fix_type <= 5) ? fix_names[gnss_fix_type] : "??";
    Serial.printf("[%s] fix=%d(%s) sats=%d hacc=%lumm alt=%.0f sink=%.1f wind=%.1f pred_err=%.1f\n",
                  state_names[(int)state], gnss_fix_type, fix_name, gnss_satellites,
                  gnss_h_accuracy_mm, fused_alt_msl - target_alt_msl,
                  sink_rate_filtered, wind_speed, predicted_error_m);
  }

  sendTelemetry1Hz();

  uint32_t loop_time = millis() - loop_start_ms;
  if (loop_time < 50) delay(50 - loop_time);
}
