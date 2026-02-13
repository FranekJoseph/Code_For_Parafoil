// =====================================================================
// AeroTrackNow CanSat — Drop Test Data Collection Firmware
// Version: 1.0
// Purpose: Collect calibration data during drone drops.
//          NO GUIDANCE — only sensors, logging, and timed servo commands.
// =====================================================================
//
// BEFORE EACH DROP, CHANGE TEST_TYPE BELOW AND RE-UPLOAD.
//
// TEST_TYPE values:
//   0 = Free flight    — servos neutral, measures baseline sink rate & glide ratio
//   1 = Brake sweep UP — 0% → 25% → 50% → 75% → 100% symmetric brake (60s each)
//   2 = Brake sweep DN — 100% → 75% → 50% → 25% → 0% symmetric brake (60s each)
//   3 = Turn rate test — asymmetric brake: left100, right100, left50, right50
//
// =====================================================================

#include <Arduino.h>
#include <Wire.h>
#include <Servo.h>
#include <SD.h>
#include <SparkFun_u-blox_GNSS_Arduino_Library.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_BNO08x.h>
#include <RadioLib.h>

// ===================== CHANGE THIS BEFORE EACH DROP =====================
static constexpr int TEST_TYPE = 0;  // 0=free, 1=sweep_up, 2=sweep_down, 3=turn_rate
// ========================================================================

// ===================== DROP DETECTION =====================
// Primary: accelerometer detects free fall (< 3 m/s²)
// Secondary: timer fallback (if accel detection fails)
static constexpr float FREEFALL_THRESHOLD = 3.0f;      // m/s² — below this = free fall
static constexpr int FREEFALL_COUNT_NEEDED = 5;         // consecutive readings needed
static constexpr uint32_t TIMER_FALLBACK_MS = 0;         // DISABLED — rely on free-fall detection only

// ===================== DEPLOYMENT DELAY =====================
// Wait this long after drop detection for parafoil to inflate
static constexpr uint32_t DEPLOY_DELAY_MS = 5000;       // 5 seconds

// ===================== HARDWARE PINOUT =====================
// Same as flight code — DO NOT CHANGE unless hardware changes
static constexpr int PIN_GNSS_RX      = 21;   // Serial5 RX
static constexpr int PIN_GNSS_TX      = 20;   // Serial5 TX
static constexpr int PIN_I2C_SDA      = 18;
static constexpr int PIN_I2C_SCL      = 19;
static constexpr int PIN_LORA_CS      = 10;
static constexpr int PIN_LORA_DIO1    = 7;
static constexpr int PIN_LORA_RESET   = 8;
static constexpr int PIN_LORA_BUSY    = -1;   // not connected
static constexpr int PIN_SD_CS        = 23;
static constexpr int PIN_SERVO_LEFT   = 3;
static constexpr int PIN_SERVO_RIGHT  = 4;

// ===================== SERVO PARAMETERS =====================
static constexpr int SERVO_NEUTRAL_US = 1500;
static constexpr int SERVO_RANGE_US   = 300;  // ±300 µs

// ===================== LORA CONFIG =====================
static constexpr float LORA_FREQ_MHZ         = 433.0f;
static constexpr int LORA_TX_DBM             = 14;
static constexpr uint32_t TELEMETRY_PERIOD_MS = 1000;  // 1 Hz

// ===================== TELEMETRY PACKET =====================
// Same struct as flight code — ground station can decode it
#pragma pack(push, 1)
struct TelemetryPacket {
  uint8_t  msgType;                 // 0x03
  uint32_t time_ms;
  int32_t  lat_e7;
  int32_t  lon_e7;
  int16_t  height_agl_dm;          // meters * 10
  uint16_t pressure_hPa_x10;
  int16_t  temp_c_x10;
  uint16_t ground_speed_cms;
  int16_t  servo_left_x1000;
  int16_t  servo_right_x1000;
  int32_t  pred_lat_e7;            // unused in test — set to 0
  int32_t  pred_lon_e7;            // unused in test — set to 0
  int16_t  wind_north_cms;         // unused in test — set to 0
  int16_t  wind_east_cms;          // unused in test — set to 0
  int16_t  heading_deg_x10;
  uint16_t heading_confidence_x1000;
  uint16_t wind_rejects;           // unused — set to test_type
  uint16_t wind_layer_rejects;     // unused — set to test_phase
  uint8_t  mission_state;          // 0=waiting, 1=descending, 2=landed
  uint16_t crc16;
};
#pragma pack(pop)

static constexpr uint8_t MSG_RTK       = 0x02;
static constexpr uint8_t MSG_TELEMETRY = 0x03;

// ===================== STATE =====================
enum TestState : uint8_t {
  WAITING   = 0,  // On ground or ascending on drone — waiting for drop
  DESCENDING = 1, // Dropped — running test sequence
  LANDED     = 2  // On the ground after descent
};

// ===================== HARDWARE OBJECTS =====================
SFE_UBLOX_GNSS gnss;
Adafruit_BMP280 bmp;
Adafruit_BNO08x bno08x(-1);
sh2_SensorValue_t bnoValue;
SX1262 radio = new Module(PIN_LORA_CS, PIN_LORA_DIO1, PIN_LORA_RESET, PIN_LORA_BUSY);
Servo servoL, servoR;
File logFile;

// ===================== SENSOR STATE =====================
// GNSS
double lat = 0.0, lon = 0.0;
double gnss_alt_msl = 0.0;
double ground_speed = 0.0;
double gnss_track_deg = 0.0;
uint8_t gnss_fix = 0;
uint8_t gnss_sats = 0;
uint32_t gnss_hacc_mm = 9999;
uint32_t gnss_vacc_mm = 9999;
double gnss_vert_vel = 0.0;
uint32_t last_gnss_ms = 0;

// BMP280
double pressure_hPa = 0.0;
double temp_c = 0.0;
double baro_alt = 0.0;
double last_baro_alt = 0.0;
uint32_t last_baro_ms = 0;
double sink_rate_raw = 0.0;
double sink_rate_filtered = 0.0;

// Sea level pressure calibration
double sea_level_hpa = 1013.25;
bool sea_level_calibrated = false;
int sea_level_samples = 0;
double sea_level_accum = 0.0;

// BNO085
float accel_x = 0.0f, accel_y = 0.0f, accel_z = 0.0f;
float accel_mag = 0.0f;
float heading_rad = 0.0f;
float heading_conf = 0.0f;
bool heading_valid = false;
uint32_t last_heading_ms = 0;
float last_heading_rad = 0.0f;

// Servo state
float servo_cmd_L = 0.0f;   // normalized [0, 1] for test
float servo_cmd_R = 0.0f;
int servo_us_L = SERVO_NEUTRAL_US;
int servo_us_R = SERVO_NEUTRAL_US;

// Test state
TestState test_state = WAITING;
int test_phase = -1;           // -1 = no phase, 0+ = current phase
uint32_t drop_detected_ms = 0;
uint32_t sequence_start_ms = 0;
int freefall_count = 0;
uint32_t power_on_ms = 0;

// Drop altitude (recorded at moment of drop detection)
double drop_alt_msl = 0.0;

// Logging
uint32_t last_log_ms = 0;
uint32_t last_telemetry_ms = 0;
uint32_t last_flush_ms = 0;
uint32_t log_line_count = 0;

// Landing detection
int landing_count = 0;
static constexpr int LANDING_COUNT_NEEDED = 60;  // 3 seconds at 20 Hz

// ===================== CRC16-CCITT =====================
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

// ===================== HELPER =====================
static float clampf(float v, float lo, float hi) {
  return (v < lo) ? lo : (v > hi) ? hi : v;
}

// ===================== SERVO CONTROL =====================
// Direct control — NO rate limiting (we want to measure real response time)
static void setServos(float left, float right) {
  servo_cmd_L = clampf(left, 0.0f, 1.0f);
  servo_cmd_R = clampf(right, 0.0f, 1.0f);
  servo_us_L = SERVO_NEUTRAL_US + (int)(servo_cmd_L * SERVO_RANGE_US);
  servo_us_R = SERVO_NEUTRAL_US + (int)(servo_cmd_R * SERVO_RANGE_US);
  servoL.writeMicroseconds(servo_us_L);
  servoR.writeMicroseconds(servo_us_R);
}

// ===================== TEST SEQUENCES =====================
// Returns the servo commands for the current time since sequence start.
// Updates test_phase as a side effect.

static void getTestCommands(uint32_t elapsed_ms, float &cmdL, float &cmdR) {
  float elapsed_s = elapsed_ms / 1000.0f;

  switch (TEST_TYPE) {
    case 0: // FREE FLIGHT — neutral the whole time
      test_phase = 0;
      cmdL = 0.0f;
      cmdR = 0.0f;
      break;

    case 1: // BRAKE SWEEP UP: 0% → 25% → 50% → 75% → 100%
      if (elapsed_s < 60) {
        test_phase = 0; cmdL = cmdR = 0.0f;
      } else if (elapsed_s < 120) {
        test_phase = 1; cmdL = cmdR = 0.25f;
      } else if (elapsed_s < 180) {
        test_phase = 2; cmdL = cmdR = 0.50f;
      } else if (elapsed_s < 240) {
        test_phase = 3; cmdL = cmdR = 0.75f;
      } else if (elapsed_s < 300) {
        test_phase = 4; cmdL = cmdR = 1.0f;
      } else {
        test_phase = 5; cmdL = cmdR = 0.0f;  // safety neutral
      }
      break;

    case 2: // BRAKE SWEEP DOWN: 100% → 75% → 50% → 25% → 0%
      if (elapsed_s < 60) {
        test_phase = 0; cmdL = cmdR = 1.0f;
      } else if (elapsed_s < 120) {
        test_phase = 1; cmdL = cmdR = 0.75f;
      } else if (elapsed_s < 180) {
        test_phase = 2; cmdL = cmdR = 0.50f;
      } else if (elapsed_s < 240) {
        test_phase = 3; cmdL = cmdR = 0.25f;
      } else if (elapsed_s < 300) {
        test_phase = 4; cmdL = cmdR = 0.0f;
      } else {
        test_phase = 5; cmdL = cmdR = 0.0f;  // safety neutral
      }
      break;

    case 3: // TURN RATE TEST
      if (elapsed_s < 40) {
        test_phase = 0; cmdL = 1.0f; cmdR = 0.0f;       // Full left turn
      } else if (elapsed_s < 55) {
        test_phase = 1; cmdL = 0.0f; cmdR = 0.0f;       // Neutral recovery
      } else if (elapsed_s < 95) {
        test_phase = 2; cmdL = 0.0f; cmdR = 1.0f;       // Full right turn
      } else if (elapsed_s < 110) {
        test_phase = 3; cmdL = 0.0f; cmdR = 0.0f;       // Neutral recovery
      } else if (elapsed_s < 140) {
        test_phase = 4; cmdL = 0.50f; cmdR = 0.0f;      // Half left turn
      } else if (elapsed_s < 155) {
        test_phase = 5; cmdL = 0.0f; cmdR = 0.0f;       // Neutral recovery
      } else if (elapsed_s < 185) {
        test_phase = 6; cmdL = 0.0f; cmdR = 0.50f;      // Half right turn
      } else {
        test_phase = 7; cmdL = 0.0f; cmdR = 0.0f;       // Safety neutral
      }
      break;

    default:
      test_phase = 0;
      cmdL = cmdR = 0.0f;
      break;
  }
}

// ===================== SENSOR SETUP =====================

static void setupBMP280() {
  if (!bmp.begin(0x76)) {
    Serial.println("ERROR: BMP280 not found at 0x76!");
    return;
  }
  bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                  Adafruit_BMP280::SAMPLING_X2,
                  Adafruit_BMP280::SAMPLING_X16,
                  Adafruit_BMP280::FILTER_X16,
                  Adafruit_BMP280::STANDBY_MS_63);
  last_baro_ms = millis();
  Serial.println("  BMP280 OK");
}

static void setupBNO085() {
  if (!bno08x.begin_I2C(0x4A, &Wire)) {
    Serial.println("ERROR: BNO085 not found at 0x4A!");
    return;
  }
  bno08x.enableReport(SH2_GEOMAGNETIC_ROTATION_VECTOR, 20);  // 50 Hz heading
  bno08x.enableReport(SH2_ROTATION_VECTOR, 20);
  bno08x.enableReport(SH2_ACCELEROMETER, 20);                 // 50 Hz accel
  Serial.println("  BNO085 OK");
}

static void setupGNSS() {
  Serial5.begin(38400);
  if (!gnss.begin(Serial5)) {
    Serial.println("ERROR: GNSS not found on Serial5!");
    return;
  }
  gnss.setNavigationFrequency(10);  // 10 Hz
  gnss.setAutoPVT(true);
  gnss.setUART1Output(COM_TYPE_UBX);
  gnss.setUART1Input(COM_TYPE_UBX | COM_TYPE_RTCM3);
  gnss.setDGNSSConfiguration(SFE_UBLOX_DGNSS_MODE_FIXED);
  Serial.println("  GNSS OK (RTCM3 input enabled)");
}

static void setupLoRa() {
  int st = radio.begin(LORA_FREQ_MHZ);
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("ERROR: LoRa init failed (code %d)\n", st);
    return;
  }
  radio.setOutputPower(LORA_TX_DBM);
  radio.setCRC(true);
  radio.startReceive();
  Serial.println("  LoRa OK");
}

// ===================== SENSOR READING =====================

static void readBMP280() {
  pressure_hPa = bmp.readPressure() / 100.0;
  temp_c = bmp.readTemperature();

  if (sea_level_calibrated) {
    baro_alt = 44330.0 * (1.0 - pow(pressure_hPa / sea_level_hpa, 1.0 / 5.255));
  } else {
    baro_alt = bmp.readAltitude(1013.25);
  }

  // Compute sink rate at 5 Hz (every 200 ms)
  uint32_t now = millis();
  uint32_t dt_ms = now - last_baro_ms;
  if (dt_ms >= 200) {
    double dt_sec = dt_ms / 1000.0;
    sink_rate_raw = (last_baro_alt - baro_alt) / dt_sec;
    // NO CLAMPING — we want raw data for calibration
    sink_rate_filtered = sink_rate_filtered * 0.8 + sink_rate_raw * 0.2;
    last_baro_alt = baro_alt;
    last_baro_ms = now;
  }
}

static void readBNO085() {
  while (bno08x.getSensorEvent(&bnoValue)) {
    if (bnoValue.sensorId == SH2_ACCELEROMETER) {
      accel_x = bnoValue.un.accelerometer.x;
      accel_y = bnoValue.un.accelerometer.y;
      accel_z = bnoValue.un.accelerometer.z;
      accel_mag = sqrtf(accel_x * accel_x + accel_y * accel_y + accel_z * accel_z);
    }
    if (bnoValue.sensorId == SH2_GEOMAGNETIC_ROTATION_VECTOR ||
        bnoValue.sensorId == SH2_ROTATION_VECTOR) {
      float qw = bnoValue.un.rotationVector.real;
      float qx = bnoValue.un.rotationVector.i;
      float qy = bnoValue.un.rotationVector.j;
      float qz = bnoValue.un.rotationVector.k;
      float siny_cosp = 2.0f * (qw * qz + qx * qy);
      float cosy_cosp = 1.0f - 2.0f * (qy * qy + qz * qz);
      float new_heading = atan2f(siny_cosp, cosy_cosp);
      // Wrap to [0, 2*PI]
      if (new_heading < 0) new_heading += 2.0f * PI;

      uint32_t now = millis();
      if (heading_valid && last_heading_ms > 0) {
        uint32_t dt_ms = now - last_heading_ms;
        float delta = new_heading - last_heading_rad;
        // Wrap delta to [-PI, PI]
        if (delta > PI) delta -= 2.0f * PI;
        if (delta < -PI) delta += 2.0f * PI;
        float delta_factor = 1.0f - clampf(fabsf(delta) / 0.35f, 0.0f, 1.0f);
        float dt_factor = 1.0f - clampf((float)dt_ms / 300.0f, 0.0f, 1.0f);
        heading_conf = clampf(delta_factor * dt_factor, 0.0f, 1.0f);
      }
      heading_rad = new_heading;
      heading_valid = true;
      last_heading_ms = now;
      last_heading_rad = heading_rad;
    }
  }
}

static void readGNSS() {
  gnss.checkUblox();
  if (gnss.getPVT()) {
    lat = gnss.getLatitude() * 1e-7;
    lon = gnss.getLongitude() * 1e-7;
    gnss_alt_msl = gnss.getAltitudeMSL() / 1000.0;
    ground_speed = gnss.getGroundSpeed() / 1000.0;
    gnss_track_deg = gnss.getHeading() * 1e-5;
    gnss_vert_vel = gnss.getVerticalVelocity() / 1000.0;
    gnss_fix = gnss.getFixType();
    gnss_sats = gnss.getSIV();
    gnss_hacc_mm = gnss.getHorizontalAccuracy();
    gnss_vacc_mm = gnss.getVerticalAccuracy();
    last_gnss_ms = millis();

    // Calibrate sea level pressure (average first 5 fixes with 3D lock)
    if (!sea_level_calibrated && gnss_fix >= 3 && pressure_hPa > 800) {
      sea_level_accum += pressure_hPa / pow(1.0 - gnss_alt_msl / 44330.0, 5.255);
      sea_level_samples++;
      if (sea_level_samples >= 5) {
        sea_level_hpa = sea_level_accum / 5.0;
        sea_level_calibrated = true;
        Serial.printf("Baro calibrated: QNH = %.1f hPa (5-sample avg)\n", sea_level_hpa);
      }
    }
  }
}

// ===================== SD LOGGING (20 Hz) =====================

static void logToSD() {
  if (!logFile) return;

  uint32_t now = millis();
  // 20 Hz = every 50 ms
  if (now - last_log_ms < 50) return;
  last_log_ms = now;

  double height_agl = (sea_level_calibrated && drop_alt_msl > 0) ?
                      baro_alt - (drop_alt_msl - 2000.0) : baro_alt;
  // ^ rough AGL from drop point, not critical — raw alt is what matters

  logFile.printf(
    "%lu,%.2f,%.2f,%.2f,%.7f,%.7f,%.2f,%.2f,%.1f,%d,%d,%lu,%lu,%.3f,"
    "%.3f,%.3f,%.3f,%.3f,%.4f,%.3f,%.3f,%.3f,%d,%d,%d,%.2f,%.2f\n",
    now,
    pressure_hPa, temp_c, baro_alt,
    lat, lon, gnss_alt_msl, ground_speed, gnss_track_deg,
    gnss_fix, gnss_sats, gnss_hacc_mm, gnss_vacc_mm, gnss_vert_vel,
    accel_x, accel_y, accel_z, accel_mag,
    heading_rad, heading_conf,
    servo_cmd_L, servo_cmd_R,
    servo_us_L, servo_us_R,
    test_phase,
    sink_rate_raw, sink_rate_filtered
  );
  log_line_count++;

  // Flush every 10 seconds
  if (now - last_flush_ms >= 10000) {
    logFile.flush();
    last_flush_ms = now;
  }
}

// ===================== RTK CORRECTION RECEIVE =====================

static void feedRTKToGNSS(const uint8_t *data, size_t len) {
  Serial5.write(data, len);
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
  if (err == RADIOLIB_ERR_NONE && len > 1) {
    if (buf[0] == MSG_RTK) {
      feedRTKToGNSS(&buf[1], (size_t)(len - 1));
    }
  }
  radio.startReceive();
}

// ===================== LORA TELEMETRY (1 Hz) =====================

static void sendTelemetry() {
  uint32_t now = millis();
  if (now - last_telemetry_ms < TELEMETRY_PERIOD_MS) return;
  last_telemetry_ms = now;

  TelemetryPacket p{};
  p.msgType = MSG_TELEMETRY;
  p.time_ms = now;
  p.lat_e7 = (int32_t)llround(lat * 1e7);
  p.lon_e7 = (int32_t)llround(lon * 1e7);
  p.height_agl_dm = (int16_t)(baro_alt * 10.0);
  p.pressure_hPa_x10 = (uint16_t)(pressure_hPa * 10.0);
  p.temp_c_x10 = (int16_t)(temp_c * 10.0);
  p.ground_speed_cms = (uint16_t)(ground_speed * 100.0);
  p.servo_left_x1000 = (int16_t)(servo_cmd_L * 1000.0f);
  p.servo_right_x1000 = (int16_t)(servo_cmd_R * 1000.0f);
  p.pred_lat_e7 = 0;
  p.pred_lon_e7 = 0;
  p.wind_north_cms = (int16_t)gnss_fix;
  p.wind_east_cms = (int16_t)min(gnss_hacc_mm, (uint32_t)32767);
  p.heading_deg_x10 = (int16_t)(heading_rad * (180.0f / PI) * 10.0f);
  p.heading_confidence_x1000 = (uint16_t)(heading_conf * 1000.0f);
  p.wind_rejects = (uint16_t)TEST_TYPE;
  p.wind_layer_rejects = (uint16_t)test_phase;
  p.mission_state = (uint8_t)test_state;
  p.crc16 = crc16_ccitt((uint8_t *)&p, sizeof(p) - 2);

  radio.standby();
  radio.transmit((uint8_t *)&p, sizeof(p));
  radio.startReceive();
}

// ===================== DROP DETECTION =====================

static void checkDropDetection() {
  uint32_t now = millis();

  // Method 1: Free-fall detection (accel near zero)
  if (accel_mag < FREEFALL_THRESHOLD && accel_mag > 0.1f) {
    freefall_count++;
    if (freefall_count >= FREEFALL_COUNT_NEEDED) {
      drop_detected_ms = now;
      drop_alt_msl = gnss_alt_msl;
      test_state = DESCENDING;
      sequence_start_ms = now + DEPLOY_DELAY_MS;
      Serial.printf(">>> DROP DETECTED (free-fall) at %.1f m MSL\n", drop_alt_msl);
      Serial.printf(">>> Sequence starts in %lu ms\n", DEPLOY_DELAY_MS);
      return;
    }
  } else {
    freefall_count = 0;
  }

  // Method 2: Timer fallback (disabled when TIMER_FALLBACK_MS == 0)
  if (TIMER_FALLBACK_MS > 0 && now - power_on_ms >= TIMER_FALLBACK_MS) {
    drop_detected_ms = now;
    drop_alt_msl = gnss_alt_msl;
    test_state = DESCENDING;
    sequence_start_ms = now + DEPLOY_DELAY_MS;
    Serial.printf(">>> TIMER FALLBACK triggered at %.1f m MSL\n", drop_alt_msl);
    Serial.printf(">>> Sequence starts in %lu ms\n", DEPLOY_DELAY_MS);
  }
}

// ===================== LANDING DETECTION =====================

static void checkLanding() {
  // Detect landing: sink rate near zero for 3 seconds
  if (fabsf(sink_rate_filtered) < 0.5 && test_state == DESCENDING &&
      (millis() - sequence_start_ms) > 30000) {  // min 30s of descent
    landing_count++;
    if (landing_count >= LANDING_COUNT_NEEDED) {
      test_state = LANDED;
      setServos(0.0f, 0.0f);
      Serial.println(">>> LANDED — servos neutral, logging stopped");
      // Final flush
      if (logFile) {
        logFile.flush();
        logFile.close();
      }
    }
  } else {
    landing_count = 0;
  }
}

// ===================== SERIAL STATUS =====================

static void printStatus() {
  static uint32_t last_print = 0;
  uint32_t now = millis();
  if (now - last_print < 1000) return;  // 1 Hz
  last_print = now;

  const char* state_names[] = {"WAITING", "DESCENDING", "LANDED"};
  const char* test_names[] = {"FREE_FLIGHT", "SWEEP_UP", "SWEEP_DOWN", "TURN_RATE"};

  Serial.println("--------------------------------------------");
  Serial.printf("State: %s | Test: %s | Phase: %d\n",
                state_names[test_state],
                test_names[TEST_TYPE],
                test_phase);
  const char* fix_names[] = {"No fix", "Dead reck", "2D", "3D", "3D+DGNSS", "RTK Fixed"};
  const char* fix_name = (gnss_fix <= 5) ? fix_names[gnss_fix] : "Unknown";
  Serial.printf("GNSS: fix=%d(%s) sats=%d hacc=%lumm lat=%.6f lon=%.6f alt=%.1f m\n",
                gnss_fix, fix_name, gnss_sats, gnss_hacc_mm, lat, lon, gnss_alt_msl);
  Serial.printf("Baro: %.1f hPa | Alt: %.1f m | Sink: %.2f m/s (raw: %.2f)\n",
                pressure_hPa, baro_alt, sink_rate_filtered, sink_rate_raw);
  Serial.printf("IMU:  accel=%.2f m/s² | heading=%.1f° (conf=%.2f)\n",
                accel_mag, heading_rad * 180.0f / PI, heading_conf);
  Serial.printf("Servo: L=%.2f (%d us) R=%.2f (%d us)\n",
                servo_cmd_L, servo_us_L, servo_cmd_R, servo_us_R);
  Serial.printf("SD: %lu lines | QNH: %s (%.1f hPa)\n",
                log_line_count,
                sea_level_calibrated ? "OK" : "PENDING",
                sea_level_hpa);
  if (test_state == WAITING) {
    if (TIMER_FALLBACK_MS > 0) {
      uint32_t remaining = 0;
      if (TIMER_FALLBACK_MS > (now - power_on_ms)) {
        remaining = (TIMER_FALLBACK_MS - (now - power_on_ms)) / 1000;
      }
      Serial.printf("Timer fallback in: %lu s\n", remaining);
    } else {
      Serial.println("Timer fallback: DISABLED (free-fall only)");
    }
  }
  Serial.println("--------------------------------------------");
}

// ===================== SETUP =====================

void setup() {
  Serial.begin(115200);
  delay(500);
  power_on_ms = millis();

  Serial.println("=============================================");
  Serial.println("  AeroTrackNow Drop Test Firmware v1.1 (RTK)");
  Serial.println("=============================================");

  const char* test_names[] = {"FREE_FLIGHT", "SWEEP_UP", "SWEEP_DOWN", "TURN_RATE"};
  Serial.printf("  Test type: %d (%s)\n", TEST_TYPE, test_names[TEST_TYPE]);
  if (TIMER_FALLBACK_MS > 0) {
    Serial.printf("  Timer fallback: %lu s\n", TIMER_FALLBACK_MS / 1000);
  } else {
    Serial.println("  Timer fallback: DISABLED (free-fall only)");
  }
  Serial.printf("  Deploy delay: %lu ms\n", DEPLOY_DELAY_MS);
  Serial.println("---------------------------------------------");

  // I2C
  Wire.setSDA(PIN_I2C_SDA);
  Wire.setSCL(PIN_I2C_SCL);
  Wire.begin();

  // Servos — start at neutral
  servoL.attach(PIN_SERVO_LEFT);
  servoR.attach(PIN_SERVO_RIGHT);
  setServos(0.0f, 0.0f);

  // Sensors
  Serial.println("Initializing sensors...");
  setupBMP280();
  setupBNO085();
  setupGNSS();
  setupLoRa();

  // SD Card
  Serial.println("Initializing SD card...");
  if (SD.begin(PIN_SD_CS)) {
    // Create unique filename: drop_T<type>_<millis>.csv
    char filename[32];
    snprintf(filename, sizeof(filename), "drop_T%d_%lu.csv", TEST_TYPE, millis());
    logFile = SD.open(filename, FILE_WRITE);
    if (logFile) {
      logFile.println(
        "time_ms,baro_press_hPa,baro_temp_C,baro_alt_m,"
        "gnss_lat,gnss_lon,gnss_alt_m,gnss_speed_mps,gnss_track_deg,"
        "gnss_fix,gnss_sats,gnss_hacc_mm,gnss_vacc_mm,gnss_vert_vel_mps,"
        "accel_x,accel_y,accel_z,accel_mag,"
        "heading_rad,heading_conf,"
        "servo_cmd_L,servo_cmd_R,servo_us_L,servo_us_R,"
        "test_phase,sink_rate_raw,sink_rate_filtered"
      );
      logFile.flush();
      Serial.printf("  SD OK — logging to: %s\n", filename);
    } else {
      Serial.println("  ERROR: Could not create log file!");
    }
  } else {
    Serial.println("  ERROR: SD card not found!");
  }

  Serial.println("=============================================");
  Serial.println("READY — Waiting for drop detection...");
  Serial.println("  (Free-fall accel < 3.0 m/s²)");
  Serial.println("=============================================");
  Serial.println("");

  last_flush_ms = millis();
}

// ===================== MAIN LOOP =====================

void loop() {
  uint32_t loop_start = millis();

  // 1. Read all sensors
  readBNO085();
  readBMP280();
  readGNSS();

  // 1b. Receive RTK corrections from ground station
  pollLoRa();

  // 2. State-dependent logic
  switch (test_state) {
    case WAITING:
      setServos(0.0f, 0.0f);
      test_phase = -1;
      checkDropDetection();
      break;

    case DESCENDING: {
      uint32_t now = millis();
      if (now >= sequence_start_ms) {
        // Deployment delay has passed — run test sequence
        uint32_t elapsed = now - sequence_start_ms;
        float cmdL, cmdR;
        getTestCommands(elapsed, cmdL, cmdR);
        setServos(cmdL, cmdR);
      } else {
        // Still in deployment delay — servos neutral
        test_phase = -1;
        setServos(0.0f, 0.0f);
      }
      checkLanding();
      break;
    }

    case LANDED:
      // Do nothing — file already closed
      break;
  }

  // 3. Log to SD at 20 Hz
  logToSD();

  // 4. LoRa telemetry at 1 Hz
  sendTelemetry();

  // 5. Serial status at 1 Hz
  printStatus();

  // 6. Maintain 20 Hz loop (50 ms)
  uint32_t loop_time = millis() - loop_start;
  if (loop_time < 50) {
    delay(50 - loop_time);
  }
}
