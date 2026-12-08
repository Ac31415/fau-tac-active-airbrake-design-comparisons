/*
 * esp32_lsm6ds3trc_telemetry.ino
 *
 * 50 Hz IMU Telemetry Streamer for NodeMCU-32S (ESP32S v1.1) + Adafruit 4503 (LSM6DS3TR-C).
 * Pairs with ../scripts/run_live_hil_apogee_test.m (via flight_computer_gnc.m).
 *
 * Wiring (I2C, 3.3V logic):
 *   NodeMCU-32S 3V3     -> Adafruit 4503 VIN  (use 3V3, NOT 5V)
 *   NodeMCU-32S GND     -> Adafruit 4503 GND
 *   NodeMCU-32S GPIO 21 -> Adafruit 4503 SDA
 *   NodeMCU-32S GPIO 22 -> Adafruit 4503 SCL
 *   (Leave AD0 jumper open for default I2C address 0x6A)
 *
 * Libraries required (Arduino Library Manager):
 *   - Adafruit LSM6DS (installs Adafruit_BusIO and Adafruit_Sensor dependencies)
 *   - Do NOT use Arduino_LSM6DS3 (Nano 33 IoT only; wrong WHO_AM_I 0x69 vs 0x6A).
 */

#include <Wire.h>
#include <Adafruit_LSM6DS3TRC.h>

Adafruit_LSM6DS3TRC lsm6ds;

static constexpr uint8_t  IMU_I2C_ADDR = 0x6A;    // 0x6A default (AD0 open); 0x6B if AD0 bridged
static constexpr int      I2C_SDA_PIN  = 21;
static constexpr int      I2C_SCL_PIN  = 22;
static constexpr int      LED_PIN      = 2;       // NodeMCU-32S onboard LED (lights on apogee)
static constexpr uint32_t BAUD_RATE    = 115200;
static constexpr uint32_t PERIOD_US    = 20000;   // 50 Hz (matches dt_fsw = 0.020 s in MATLAB)

uint32_t next_tick_us = 0;

bool i2cPing(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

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

  // Bench test: +/- 4G gives higher SNR for hand lifts/tosses.
  // Flight test: comment out 4G below and uncomment 16G (chip max).
  lsm6ds.setAccelRange(LSM6DS_ACCEL_RANGE_4_G);
  // lsm6ds.setAccelRange(LSM6DS_ACCEL_RANGE_16_G);

  lsm6ds.setGyroRange(LSM6DS_GYRO_RANGE_2000_DPS);
  lsm6ds.setAccelDataRate(LSM6DS_RATE_104_HZ); // 2x FSW loop rate for fresh data every 20 ms
  lsm6ds.setGyroDataRate(LSM6DS_RATE_104_HZ);

  Serial.println("HDR,t_s,ax,ay,az,gx,gy,gz,ok");
  next_tick_us = micros();
}

void loop() {
  // Handle single-character status commands from MATLAB:
  //   'A' -> Apogee detected (LED ON)
  //   'R' -> Reset/Idle (LED OFF)
  while (Serial.available()) {
    char c = static_cast<char>(Serial.read());
    if (c == 'A') {
      digitalWrite(LED_PIN, HIGH);
    } else if (c == 'R') {
      digitalWrite(LED_PIN, LOW);
    }
  }

  uint32_t now_us = micros();
  if (static_cast<int32_t>(now_us - next_tick_us) < 0) {
    return;
  }
  next_tick_us += PERIOD_US;

  // Guard against Adafruit_LSM6DS Issue #26 (getEvent silently returns true on bus faults)
  int ok = i2cPing(IMU_I2C_ADDR) ? 1 : 0;

  sensors_event_t accel, gyro, temp;
  lsm6ds.getEvent(&accel, &gyro, &temp);

  // Outputs match MATLAB raw_sensors SI units: accel in m/s^2, gyro in rad/s
  Serial.printf("IMU,%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%d\n",
                now_us * 1e-6f,
                accel.acceleration.x, accel.acceleration.y, accel.acceleration.z,
                gyro.gyro.x,          gyro.gyro.y,          gyro.gyro.z,
                ok);
}
