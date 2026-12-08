# NodeMCU-32S + LSM6DS3TR-C Live Telemetry & Apogee Detection

Hardware and firmware setup for running **live $50\,\text{Hz}$ telemetry and real-time apogee detection** with a **NodeMCU-32S (ESP32S v1.1)** and **Adafruit 4503 (ST LSM6DS3TR-C)**.

Two operating modes are supported:
1. **Mode 1 — Standalone On-Board ESP32 Apogee FSW (`hardware/esp32_apogee_fsw/`)** *(Recommended)*: Runs the complete 3-state Kalman Filter, actuator observer, 16-step RK4 apogee predictor, nonlinear drag-inversion GNC, $50\,\text{Hz}$ PWM output, and apogee detection natively on the NodeMCU-32S, streaming telemetry over USB serial to Serial Monitor or [`scripts/run_esp32_telemetry_monitor.m`](../scripts/run_esp32_telemetry_monitor.m).
2. **Mode 2 — MATLAB-Hosted HIL (`hardware/esp32_lsm6ds3trc_telemetry/`)**: Uses the NodeMCU-32S purely as a $50\,\text{Hz}$ I2C-to-USB sensor bridge while MATLAB executes [`functions/flight_computer_gnc.m`](../functions/flight_computer_gnc.m) via [`scripts/run_live_hil_apogee_test.m`](../scripts/run_live_hil_apogee_test.m).

---

## Files in `hardware/`

| Path | Purpose |
| :--- | :--- |
| [`esp32_apogee_fsw/esp32_apogee_fsw.ino`](esp32_apogee_fsw/esp32_apogee_fsw.ino) | Standalone NodeMCU-32S Arduino firmware ($50\,\text{Hz}$ on-board FSW + `GPIO 18` PWM + `GPIO 2` LED + USB telemetry). |
| [`esp32_apogee_fsw/airbrake_gnc_core.h`](esp32_apogee_fsw/airbrake_gnc_core.h) | Portable C++17 GNC, Kalman Filter, RK4 apogee predictor, and actuator observer interface. |
| [`esp32_apogee_fsw/airbrake_gnc_core.cpp`](esp32_apogee_fsw/airbrake_gnc_core.cpp) | Portable C++17 implementation verified against [`functions/flight_computer_gnc.m`](../functions/flight_computer_gnc.m) and [`functions/airbrake_apogee_predictor.m`](../functions/airbrake_apogee_predictor.m). |
| [`tests/test_esp32_gnc_parity.cpp`](tests/test_esp32_gnc_parity.cpp) | Host C++17 numerical parity suite replaying real bench CSV logs and full-scale $5000\,\text{m}$ traces against MATLAB. |
| [`esp32_lsm6ds3trc_telemetry/esp32_lsm6ds3trc_telemetry.ino`](esp32_lsm6ds3trc_telemetry/esp32_lsm6ds3trc_telemetry.ino) | Raw $50\,\text{Hz}$ IMU streamer for Mode 2 (MATLAB-hosted HIL). |

---

## 1. Wiring (I2C + Actuator PWM, 3.3V Logic)

Connect **4 I2C jumper wires** ($< 15\,\text{cm}$ recommended for clean $400\,\text{kHz}$ I2C), plus the optional actuator PWM signal wire for Mode 1:

| NodeMCU-32S (ESP32S v1.1) | Destination Pin | Notes |
| :--- | :--- | :--- |
| **`3V3`** | Adafruit 4503 **`VIN`** | **Use `3V3`, not `5V`**, so onboard I2C pull-ups stay at ESP32-safe $3.3\,\text{V}$ logic. |
| **`GND`** | Adafruit 4503 **`GND`** | Common ground reference (also tie external servo/actuator BEC ground here if attached). |
| **`GPIO 21`** (`IO21` / `SDA`) | Adafruit 4503 **`SDA`** | Default ESP32 hardware I2C data line. |
| **`GPIO 22`** (`IO22` / `SCL`) | Adafruit 4503 **`SCL`** | Default ESP32 hardware I2C clock line. |
| **`GPIO 18`** (`IO18`) | Airbrake Servo / L16-R **PWM** *(Optional, Mode 1)* | $50\,\text{Hz}$, 16-bit $1000\text{–}2000\,\mu\text{s}$ control pulse (power servo from external $7.4\,\text{V}$ BEC, **never** from ESP32 `3V3`). |

- Leave the `AD0` jumper on the back of the Adafruit 4503 open so the I2C address stays at **`0x6A`**.
- **Axis Alignment**: If the breakout lies **flat face-up** (`+Z` pointing up), keep `FLAT_BOARD_Z_UP = true` in [`esp32_apogee_fsw/esp32_apogee_fsw.ino`](esp32_apogee_fsw/esp32_apogee_fsw.ino) (or [`scripts/run_live_hil_apogee_test.m`](../scripts/run_live_hil_apogee_test.m)) to map board `+Z` to rocket nose-up `+X` (`acc_b[0]`). Set `FLAT_BOARD_Z_UP = false` if mounted vertically with silkscreen `+X` pointing up.

---

## 2. Arduino IDE & Library Setup

1. **USB-to-Serial Driver**: Plug in the NodeMCU-32S via a data-capable micro-USB cable. Install Silicon Labs **CP210x** (or CH340, matching your board's USB bridge chip) VCP drivers if no serial port appears.
2. **ESP32 Board Package**:
   - In Arduino IDE **Settings / Preferences $\to$ Additional Boards Manager URLs**, add:
     `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
   - Install **`esp32`** by Espressif Systems via **Tools $\to$ Board $\to$ Boards Manager** (firmware supports both ESP32 Core v2.x and v3.x LEDC PWM APIs).
   - Select **Tools $\to$ Board $\to$ NodeMCU-32S** (or **ESP32 Dev Module**) and choose your USB port under **Tools $\to$ Port**.
3. **Sensor Library** (see [`sensors_library_docs/README1.md`](../sensors_library_docs/README1.md)):
   - Open **Sketch $\to$ Include Library $\to$ Manage Libraries...** and install **`Adafruit LSM6DS`** (click **Install All** to install **`Adafruit BusIO`** and **`Adafruit Unified Sensor`**).
   - **Do NOT install `Arduino_LSM6DS3`** — it is built only for Nano 33 IoT boards, locks range at $\pm 4\,g$, and fails `WHO_AM_I` (`0x69` vs. `0x6A` on the `LSM6DS3TR-C`).

---

## 3. Mode 1: Standalone On-Board Apogee Detection on NodeMCU-32S *(Recommended)*

1. Open [`esp32_apogee_fsw/esp32_apogee_fsw.ino`](esp32_apogee_fsw/esp32_apogee_fsw.ino) in Arduino IDE (`airbrake_gnc_core.h` and `airbrake_gnc_core.cpp` in the same folder compile automatically).
2. Verify top-of-file configuration switches (`BENCH_MODE = true`, `FLAT_BOARD_Z_UP = true`, `ACTIVE_DESIGN = Design2Sliding`) and click **Upload** *(hold **`BOOT`/`IO0`** briefly if upload stalls on `Connecting......`)*.
3. Keep the board **stationary on the desk for $1.5\,\text{s}$** right after reset while the ESP32 performs its 75-sample bias tare.

### Onboard Status LED (`GPIO 2`) & Serial Commands (`115200 baud`)

| `GPIO 2` LED State | Meaning on NodeMCU-32S |
| :--- | :--- |
| **Fast Blink (`200 ms`)** | `ERR,LSM6DS3TRC_NOT_FOUND` — check `3V3`/`GND`/`GPIO 21`/`GPIO 22` wiring. |
| **Calibration Blink (`100 ms`)** | Running 1.5 s stationary IMU bias calibration (`EVT,CALIB_START` $\to$ `EVT,CALIB_DONE`). |
| **OFF** | Armed in `MODE_IDLE` (0), `MODE_BOOST` (1), `MODE_BURNOUT_GUARD` (2), or `MODE_ACTIVE_BRAKE` (3). |
| **SOLID ON** | **Apogee detected natively by ESP32 (`MODE_RETRACT` / `EVT,APOGEE`)**! |

Serial Monitor commands (`115200 baud`):
- Send **`R`**: Restart 1.5 s stationary calibration, turn `GPIO 2` LED OFF, and re-arm `MODE_IDLE`.
- Send **`S`**: Toggle 50 Hz `FSW,...` CSV telemetry streaming ON/OFF (`EVT,MODE` and `EVT,APOGEE` remain enabled).

### Optional Live MATLAB Visualization & Auto-Export
Close Arduino Serial Monitor first so the port is free, then run from the repository root:
```matlab
run('scripts/run_esp32_telemetry_monitor.m');
```
MATLAB displays 4 light-themed live panels (`a_x`, `v_z`, `h_est` & `h_pred`, and `u_cmd` + `flight_mode`). Once the ESP32 detects apogee (`mode == 4`), MATLAB exports `results/esp32_apogee_<timestamp>.png`, saves `results/esp32_telemetry_log_<timestamp>.csv`, and stops cleanly while leaving the figure open and the ESP32 `GPIO 2` LED lit.

### Telemetry Packet Formats
- `EVT,MODE,<t_s>,<mode>,<name>,<h_est>,<vz_est>,<h_pred>` — Flight phase transitions (`0..4`).
- `EVT,APOGEE,<t_s>,<h_est>,<vz_est>,<h_pred>,<u_cmd>,<pwm_us>` — Emitted once at apogee detection.
- `FSW,<t_s>,<t_flight>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>,<mode>,<h_est>,<vz_est>,<h_pred>,<u_cmd>,<pwm_us>,<exec_us>,<ok>` — $50\,\text{Hz}$ telemetry record (`exec_us` reports on-board C++ GNC compute time in microseconds).

---

## 4. Mode 2: MATLAB-Hosted HIL (`esp32_lsm6ds3trc_telemetry.ino`)

If you prefer running [`functions/flight_computer_gnc.m`](../functions/flight_computer_gnc.m) directly inside MATLAB with raw ESP32 IMU packets:
1. Flash [`esp32_lsm6ds3trc_telemetry/esp32_lsm6ds3trc_telemetry.ino`](esp32_lsm6ds3trc_telemetry/esp32_lsm6ds3trc_telemetry.ino) (`115200 baud`).
2. Close Arduino Serial Monitor and run:
   ```matlab
   addpath('scripts'); addpath('functions');
   run_live_hil_apogee_test;
   ```
3. Calibration takes $1.5\,\text{s}$; lifting briskly upward (`ax > 13.0 m/s^2`) and stopping triggers `0 -> 1 -> 2 -> 3 -> 4`, lights `GPIO 2`, exports `results/live_hil_apogee_<timestamp>.png`, and saves `results/live_hil_log_<timestamp>.csv`.

---

## 5. Host Numerical Parity Verification (C++ vs. MATLAB)

To verify that [`esp32_apogee_fsw/airbrake_gnc_core.cpp`](esp32_apogee_fsw/airbrake_gnc_core.cpp) reproduces MATLAB's [`functions/flight_computer_gnc.m`](../functions/flight_computer_gnc.m) and [`functions/airbrake_apogee_predictor.m`](../functions/airbrake_apogee_predictor.m) on your workstation without needing the ESP32 connected, run from the repository root:
```bash
clang++ -std=c++17 -O2 -Wall -Wextra -Werror \
  hardware/esp32_apogee_fsw/airbrake_gnc_core.cpp \
  hardware/tests/test_esp32_gnc_parity.cpp \
  -o /tmp/test_esp32_gnc_parity && /tmp/test_esp32_gnc_parity
```

---

## 6. Path to Full Flight Hardware

1. **Wire a Barometer on I2C (`GPIO 21` / `GPIO 22`)**: Connect a BMP388 (`0x76/0x77`), LPS25HB (`0x5C/0x5D`), or MS5611 (`0x76/0x77`)—none conflict with LSM6DS3TR-C (`0x6A`)—implement `readBarometerAltitudeM()` in [`esp32_apogee_fsw/esp32_apogee_fsw.ino`](esp32_apogee_fsw/esp32_apogee_fsw.ino), and set `HAS_BAROMETER = true` (which keeps `kf_r_baro = 0.12^2`).
2. **Switch to Flight Mode (`BENCH_MODE = false`)**: Enables $\pm 16\,g$ full-scale range and loads the full FAU TAC $5000\,\text{m}$ apogee parameters automatically *(verify peak rocket acceleration stays within the LSM6DS3TR-C's $\pm 16\,g$ limit or fuse a high-G accelerometer such as the ADXL343)*.
3. **Note on IMU-Only Bench Mode**: When `HAS_BAROMETER = false`, `kf_r_baro` is set to `1e12` so pure IMU integration works over short $1\text{–}5\,\text{s}$ vertical bench motion; keep the board upright because uncompensated tilt $\theta$ creates an apparent gravity residual $g(\cos\theta - 1)$.
