/*
 * esp32_apogee_fsw.ino
 *
 * Standalone On-Board Flight Software (FSW) & Apogee Detection Firmware
 * Target MCU: NodeMCU-32S (ESP32S v1.1)
 * Sensor IMU: Adafruit 4503 (ST LSM6DS3TR-C, 6-DoF IMU)
 *
 * Executes the complete 50 Hz GNC stack on-board the ESP32:
 *   - 3-state Joseph-stabilized vertical Kalman Filter ([h, vz, b_az])
 *   - Sub-stepped (500 Hz) physical actuator state observer
 *   - 5-mode flight state machine (IDLE -> BOOST -> BURNOUT_GUARD -> ACTIVE_BRAKE -> RETRACT)
 *   - 16-step RK4 velocity-domain apogee predictor + Illinois drag inversion (w_ff)
 *   - Gain-scheduled PI trim + cubic input linearization + 50 Hz 14-bit actuator PWM
 *   - On-board apogee detection illuminating NodeMCU-32S GPIO 2 LED SOLID ON
 *
 * Wiring (I2C, 3.3V logic):
 *   NodeMCU-32S 3V3     -> Adafruit 4503 VIN   (use 3V3, NOT 5V)
 *   NodeMCU-32S GND     -> Adafruit 4503 GND
 *   NodeMCU-32S GPIO 21 -> Adafruit 4503 SDA
 *   NodeMCU-32S GPIO 22 -> Adafruit 4503 SCL
 *   NodeMCU-32S GPIO 18 -> Optional servo / linear actuator PWM signal (1000-2000 us)
 *   (Leave AD0 jumper open on Adafruit 4503 for default I2C address 0x6A)
 *
 * Serial Commands (115200 baud, newline optional):
 *   'R' -> Restart 1.5 s stationary calibration and re-arm MODE_IDLE (LED OFF)
 *   'S' -> Toggle 50 Hz FSW telemetry streaming ON/OFF
 *
 * Libraries required (Arduino Library Manager):
 *   - esp32 board package by Espressif Systems (NodeMCU-32S / ESP32 Dev Module)
 *   - Adafruit LSM6DS (with Adafruit_BusIO and Adafruit_Sensor dependencies)
 *   - Do NOT use Arduino_LSM6DS3 (Nano 33 IoT only; wrong WHO_AM_I 0x69 vs 0x6A).
 */

#include <Arduino.h>
#include <Wire.h>
#include <driver/ledc.h>
#include <Adafruit_LSM6DS3TRC.h>

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdint>

#include "airbrake_gnc_core.h"

// ============================================================================
// 1. User Configuration Switches
// ============================================================================
static constexpr bool BENCH_MODE        = true;  // true: +/-4G & bench thresholds; false: +/-16G & 5000m FAU TAC flight
static constexpr bool FLAT_BOARD_Z_UP   = true;  // true: breakout flat (+Z up -> nose +X); false: vertical (+X up)
static constexpr bool HAS_BAROMETER     = false; // Set true after wiring a BMP388/LPS25HB/MS5611 on I2C
static constexpr bool ENABLE_PWM_OUTPUT = true;  // Output 1000-2000 us 50 Hz servo/actuator PWM on PWM_PIN

static constexpr tac_gnc::AirbrakeDesign ACTIVE_DESIGN =
    tac_gnc::AirbrakeDesign::Design2Sliding;     // Design1Hinged or Design2Sliding

// ============================================================================
// 2. Hardware Pins & Timing Constants
// ============================================================================
static constexpr uint8_t  IMU_I2C_ADDR  = 0x6A;   // 0x6A default (AD0 open); 0x6B if AD0 closed
static constexpr int      I2C_SDA_PIN   = 21;
static constexpr int      I2C_SCL_PIN   = 22;
static constexpr int      LED_PIN       = 2;      // NodeMCU-32S onboard LED
static constexpr int      PWM_PIN        = 18;     // Airbrake actuator PWM GPIO
static constexpr ledc_mode_t      PWM_SPEED_MODE = LEDC_LOW_SPEED_MODE;
static constexpr ledc_timer_t     PWM_TIMER      = LEDC_TIMER_0;
static constexpr ledc_channel_t   PWM_CHANNEL    = LEDC_CHANNEL_0;
static constexpr ledc_timer_bit_t PWM_RES_BITS   = LEDC_TIMER_14_BIT;
static constexpr uint32_t         PWM_MAX_DUTY   = 16383;  // (1 << 14) - 1
static constexpr uint32_t         PWM_FREQ_HZ    = 50;     // 50 Hz servo / linear actuator period (20000 us)

static constexpr uint32_t BAUD_RATE     = 115200;
static constexpr uint32_t PERIOD_US     = 20000;  // 50 Hz FSW cadence (matches kDtFsw = 0.020 s)
static constexpr int      kCalSamples   = 75;     // 1.5 s stationary calibration @ 50 Hz
static constexpr double   kGravity      = 9.80665;

// ============================================================================
// 3. Global Firmware State
// ============================================================================
Adafruit_LSM6DS3TRC lsm6ds;

tac_gnc::RocketParams   rocket_params{};
tac_gnc::AirbrakeParams airbrake_params{};
tac_gnc::GncParams      gnc_params{};
tac_gnc::FswState       fsw_state{};

double   acc_bias[3]      = {0.0, 0.0, 0.0};
double   cal_sum[3]       = {0.0, 0.0, 0.0};
int      cal_count        = 0;
bool     calibrating      = true;
bool     stream_telemetry = true;
bool     apogee_announced = false;
uint8_t  prev_mode        = 255;
double   t_flight         = 0.04; // Hold at 0.04 s (>0.02 s arm, <t_bo_arm) until MODE_BOOST
uint32_t next_tick_us     = 0;
uint32_t last_pwm_duty    = UINT32_MAX;

// ============================================================================
// 4. Hardware Helpers
// ============================================================================
bool i2cPing(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

void mapImuAxesToBody(const float raw_in[3], double body_out[3]) {
  if (FLAT_BOARD_Z_UP) {
    // Breakout lying flat face-up: board +Z -> rocket nose-up +X
    body_out[0] = static_cast<double>(raw_in[2]);
    body_out[1] = static_cast<double>(raw_in[0]);
    body_out[2] = static_cast<double>(raw_in[1]);
  } else {
    body_out[0] = static_cast<double>(raw_in[0]);
    body_out[1] = static_cast<double>(raw_in[1]);
    body_out[2] = static_cast<double>(raw_in[2]);
  }
}

void setupActuatorPwm() {
  if (!ENABLE_PWM_OUTPUT) {
    return;
  }
  last_pwm_duty = UINT32_MAX;

  ledc_timer_config_t timer_cfg = {};
  timer_cfg.speed_mode      = PWM_SPEED_MODE;
  timer_cfg.duty_resolution = PWM_RES_BITS;
  timer_cfg.timer_num       = PWM_TIMER;
  timer_cfg.freq_hz         = PWM_FREQ_HZ;
  timer_cfg.clk_cfg         = LEDC_AUTO_CLK;
  ledc_timer_config(&timer_cfg);

  ledc_channel_config_t chan_cfg = {};
  chan_cfg.gpio_num   = PWM_PIN;
  chan_cfg.speed_mode = PWM_SPEED_MODE;
  chan_cfg.channel    = PWM_CHANNEL;
  chan_cfg.intr_type  = LEDC_INTR_DISABLE;
  chan_cfg.timer_sel  = PWM_TIMER;
  chan_cfg.duty       = 0;
  chan_cfg.hpoint     = 0;
  ledc_channel_config(&chan_cfg);
}

void writeActuatorPwmUs(double pwm_us) {
  if (!ENABLE_PWM_OUTPUT) {
    return;
  }
  const double clamped_us = std::max(1000.0, std::min(2000.0, pwm_us));
  const uint32_t duty = static_cast<uint32_t>(
      std::lround((clamped_us / 20000.0) * static_cast<double>(PWM_MAX_DUTY)));
  if (duty == last_pwm_duty) {
    return;
  }
  last_pwm_duty = duty;
  ledc_set_duty(PWM_SPEED_MODE, PWM_CHANNEL, duty);
  ledc_update_duty(PWM_SPEED_MODE, PWM_CHANNEL);
}

// Extension hook for integrating a barometric altimeter (BMP388 / LPS25HB / MS5611)
bool readBarometerAltitudeM(double& h_baro_m) {
  if (!HAS_BAROMETER) {
    return false;
  }
  // TODO: Read your barometer driver and convert pressure to MSL altitude in meters.
  // When HAS_BAROMETER = true, also keep flight gnc_params.kf_r_baro = 0.12 * 0.12.
  h_baro_m = gnc_params.altitude_pad;
  return true;
}

void beginCalibration() {
  calibrating      = true;
  cal_count        = 0;
  cal_sum[0]       = 0.0;
  cal_sum[1]       = 0.0;
  cal_sum[2]       = 0.0;
  acc_bias[0]      = 0.0;
  acc_bias[1]      = 0.0;
  acc_bias[2]      = 0.0;

  fsw_state        = tac_gnc::FswState{};
  t_flight         = 0.04;
  apogee_announced = false;
  prev_mode        = 255;

  writeActuatorPwmUs(1000.0);
  digitalWrite(LED_PIN, LOW);
  Serial.println("EVT,CALIB_START");
}

void handleSerialCommands() {
  while (Serial.available()) {
    const char c = static_cast<char>(Serial.read());
    if (c == 'R' || c == 'r') {
      beginCalibration();
    } else if (c == 'S' || c == 's') {
      stream_telemetry = !stream_telemetry;
      Serial.printf("EVT,STREAM,%d\n", stream_telemetry ? 1 : 0);
    }
  }
}

// ============================================================================
// 5. Arduino setup() & 50 Hz Deterministic loop()
// ============================================================================
void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  setupActuatorPwm();
  writeActuatorPwmUs(1000.0);

  Serial.setTxBufferSize(1024);
  Serial.begin(BAUD_RATE);
  delay(500);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000); // 400 kHz Fast-Mode I2C

  if (!lsm6ds.begin_I2C(IMU_I2C_ADDR, &Wire)) {
    Serial.println("ERR,LSM6DS3TRC_NOT_FOUND");
    while (true) {
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      delay(200);
    }
  }

  tac_gnc::makeDefaultTacRocketParams(rocket_params, airbrake_params, gnc_params);

  if (BENCH_MODE) {
    tac_gnc::applyBenchOverrides(rocket_params, gnc_params);
    lsm6ds.setAccelRange(LSM6DS_ACCEL_RANGE_4_G);
  } else {
    if (!HAS_BAROMETER) {
      // IMU-only safety fallback until a barometer is wired
      gnc_params.kf_r_baro = 1e12;
    }
    lsm6ds.setAccelRange(LSM6DS_ACCEL_RANGE_16_G);
  }

  lsm6ds.setGyroRange(LSM6DS_GYRO_RANGE_2000_DPS);
  lsm6ds.setAccelDataRate(LSM6DS_RATE_104_HZ); // 2x FSW rate for fresh samples every 20 ms
  lsm6ds.setGyroDataRate(LSM6DS_RATE_104_HZ);

  Serial.println("HDR,t_s,t_flight,ax,ay,az,gx,gy,gz,mode,h_est,vz_est,h_pred,u_cmd,pwm_us,exec_us,ok");
  beginCalibration();
  next_tick_us = micros();
}

void loop() {
  handleSerialCommands();

  const uint32_t now_us = micros();
  if (static_cast<int32_t>(now_us - next_tick_us) < 0) {
    return;
  }
  next_tick_us += PERIOD_US;

  // Catch up cleanly if a tick slipped far behind (e.g., Serial pause)
  if (static_cast<int32_t>(now_us - next_tick_us) > static_cast<int32_t>(PERIOD_US * 4)) {
    next_tick_us = now_us + PERIOD_US;
  }

  const int ok = i2cPing(IMU_I2C_ADDR) ? 1 : 0;

  sensors_event_t accel{}, gyro{}, temp{};
  lsm6ds.getEvent(&accel, &gyro, &temp);

  const float a_raw[3] = {accel.acceleration.x, accel.acceleration.y, accel.acceleration.z};
  const float g_raw[3] = {gyro.gyro.x, gyro.gyro.y, gyro.gyro.z};

  double a_body[3] = {0.0, 0.0, 0.0};
  double g_body[3] = {0.0, 0.0, 0.0};
  mapImuAxesToBody(a_raw, a_body);
  mapImuAxesToBody(g_raw, g_body);

  // 1. Stationary Calibration Window (1.5 s @ 50 Hz)
  if (calibrating) {
    if (ok == 1 && std::isfinite(a_body[0]) && std::isfinite(a_body[1]) && std::isfinite(a_body[2])) {
      cal_sum[0] += a_body[0];
      cal_sum[1] += a_body[1];
      cal_sum[2] += a_body[2];
      cal_count += 1;
    }
    if ((cal_count % 5) == 0) {
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    }
    if (cal_count >= kCalSamples) {
      const double mean_ax = cal_sum[0] / static_cast<double>(kCalSamples);
      const double mean_ay = cal_sum[1] / static_cast<double>(kCalSamples);
      const double mean_az = cal_sum[2] / static_cast<double>(kCalSamples);
      acc_bias[0] = mean_ax - kGravity;
      acc_bias[1] = mean_ay;
      acc_bias[2] = mean_az;

      calibrating = false;
      digitalWrite(LED_PIN, LOW);
      Serial.printf("EVT,CALIB_DONE,%.5f,%.5f\n", mean_ax, acc_bias[0]);
    }
    return;
  }

  // 2. Pack Bias-Corrected Body Measurements
  tac_gnc::RawSensors raw_sensors{};
  raw_sensors.h_baro = gnc_params.altitude_pad;
  double h_baro_meas = gnc_params.altitude_pad;
  if (readBarometerAltitudeM(h_baro_meas)) {
    raw_sensors.h_baro = h_baro_meas;
  }
  raw_sensors.acc_b[0]  = a_body[0] - acc_bias[0];
  raw_sensors.acc_b[1]  = a_body[1] - acc_bias[1];
  raw_sensors.acc_b[2]  = a_body[2] - acc_bias[2];
  raw_sensors.gyro_b[0] = g_body[0];
  raw_sensors.gyro_b[1] = g_body[1];
  raw_sensors.gyro_b[2] = g_body[2];

  // 3. Execute On-Board 50 Hz GNC & Apogee Prediction
  // Advance flight clock only after liftoff so burnout timeout stays disarmed on pad/desk
  if (fsw_state.initialized && fsw_state.flight_mode >= tac_gnc::MODE_BOOST) {
    t_flight += 0.020;
  }

  const uint32_t fsw_start_us = micros();
  const tac_gnc::FswOutput fsw_out = tac_gnc::stepFlightComputerGnc(
      t_flight, raw_sensors, fsw_state, gnc_params, rocket_params, airbrake_params, ACTIVE_DESIGN);
  const uint32_t exec_us = micros() - fsw_start_us;

  writeActuatorPwmUs(fsw_out.pwm_us);

  const double t_sec = static_cast<double>(now_us) * 1e-6;

  if (fsw_out.flight_mode != prev_mode) {
    Serial.printf("EVT,MODE,%.4f,%u,%s,%.4f,%.4f,%.4f\n",
                  t_sec,
                  static_cast<unsigned>(fsw_out.flight_mode),
                  tac_gnc::flightModeName(fsw_out.flight_mode),
                  fsw_out.h_est, fsw_out.vz_est, fsw_out.h_pred);
    prev_mode = fsw_out.flight_mode;
  }

  if (fsw_out.flight_mode == tac_gnc::MODE_RETRACT && !apogee_announced) {
    digitalWrite(LED_PIN, HIGH); // Solid ON indicates apogee reached on ESP32
    Serial.printf("EVT,APOGEE,%.4f,%.4f,%.4f,%.4f,%.4f,%.1f\n",
                  t_sec, fsw_out.h_est, fsw_out.vz_est, fsw_out.h_pred,
                  fsw_out.u_cmd, fsw_out.pwm_us);
    apogee_announced = true;
  }

  if (stream_telemetry) {
    Serial.printf("FSW,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%u,%.4f,%.4f,%.4f,%.4f,%.1f,%lu,%d\n",
                  t_sec,
                  t_flight,
                  raw_sensors.acc_b[0],  raw_sensors.acc_b[1],  raw_sensors.acc_b[2],
                  raw_sensors.gyro_b[0], raw_sensors.gyro_b[1], raw_sensors.gyro_b[2],
                  static_cast<unsigned>(fsw_out.flight_mode),
                  fsw_out.h_est,
                  fsw_out.vz_est,
                  fsw_out.h_pred,
                  fsw_out.u_cmd,
                  fsw_out.pwm_us,
                  static_cast<unsigned long>(exec_us),
                  ok);
  }
}
