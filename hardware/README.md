# Hardware-in-the-Loop (HIL) Bench Test: NodeMCU-32S + LSM6DS3TR-C

Step-by-step hardware and software setup for streaming live $50\,\text{Hz}$ 6-DOF IMU telemetry from a **NodeMCU-32S (ESP32S v1.1)** and **Adafruit 4503 (ST LSM6DS3TR-C)** into the MATLAB flight software ([`functions/flight_computer_gnc.m`](../functions/flight_computer_gnc.m)) to test live telemetry and apogee detection.

---

## Files in This Folder

- [`esp32_lsm6ds3trc_telemetry/esp32_lsm6ds3trc_telemetry.ino`](esp32_lsm6ds3trc_telemetry/esp32_lsm6ds3trc_telemetry.ino) — ESP32 Arduino firmware that polls the LSM6DS3TR-C over $400\,\text{kHz}$ I2C at $104\,\text{Hz}$, streams `IMU,t_s,ax,ay,az,gx,gy,gz,ok` packets at $50\,\text{Hz}$ ($115200\,\text{baud}$), and toggles the onboard `GPIO 2` LED on serial commands (`'A'` = apogee detected, `'R'` = reset).
- Paired MATLAB host runner: [`scripts/run_live_hil_apogee_test.m`](../scripts/run_live_hil_apogee_test.m).

---

## 1. IMU-Only Constraints vs. Full Flight Stack

[`functions/flight_computer_gnc.m`](../functions/flight_computer_gnc.m) fuses axial acceleration (`acc_b(1)`) with barometric altitude (`h_baro`). When bench testing with **only** the LSM6DS3TR-C attached:
- [`scripts/run_live_hil_apogee_test.m`](../scripts/run_live_hil_apogee_test.m) sets `gnc.kf_r_baro = 1e12` and `gnc.altitude_pad = 0.0` so the 3-state Kalman filter integrates pure IMU acceleration without being pulled down by a dummy `h_baro = 0` value—keeping [`functions/flight_computer_gnc.m`](../functions/flight_computer_gnc.m) completely unmodified.
- Keep the board **upright/level** during bench lifts, because tilting by angle $\theta$ without a barometer introduces an uncompensated gravity projection residual $g(\cos\theta - 1)$.

---

## 2. Wiring (I2C, 3.3V Logic)

Connect **4 jumper wires** ($< 15\,\text{cm}$ recommended for clean $400\,\text{kHz}$ I2C):

| NodeMCU-32S (ESP32S v1.1) | Adafruit 4503 (LSM6DS3TR-C) | Notes |
| :--- | :--- | :--- |
| **`3V3`** | **`VIN`** | **Use `3V3`, not `5V`**, so onboard I2C pull-ups stay at ESP32-safe $3.3\,\text{V}$ logic. |
| **`GND`** | **`GND`** | Common ground reference. |
| **`GPIO 21`** (`IO21` / `SDA`) | **`SDA`** | Default ESP32 hardware I2C data pin. |
| **`GPIO 22`** (`IO22` / `SCL`) | **`SCL`** | Default ESP32 hardware I2C clock pin. |

- Leave the `AD0` jumper on the back of the Adafruit 4503 open so the I2C address remains **`0x6A`**.
- **Axis orientation**: If the breakout sits **flat face-up** on a desk (`+Z` pointing up), leave `FLAT_BOARD_Z_UP = true` in [`scripts/run_live_hil_apogee_test.m`](../scripts/run_live_hil_apogee_test.m) to remap board `+Z` to rocket nose-up `acc_b(1)`. Set `FLAT_BOARD_Z_UP = false` if mounted vertically with silkscreen `+X` pointing up.

---

## 3. Arduino IDE & Library Setup

1. **USB-to-Serial Driver**: Connect via a data-capable micro-USB cable. Install Silicon Labs **CP210x** (or CH340, depending on your board's USB bridge chip) VCP drivers if no port appears.
2. **ESP32 Board Support**:
   - In Arduino IDE **Settings / Preferences $\to$ Additional Boards Manager URLs**, add:
     `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
   - Install **`esp32`** by Espressif Systems via **Tools $\to$ Board $\to$ Boards Manager**.
   - Select **Tools $\to$ Board $\to$ NodeMCU-32S** (or **ESP32 Dev Module**) and choose your USB port under **Tools $\to$ Port**.
3. **Sensor Library** (see [`sensors_library_docs/README1.md`](../sensors_library_docs/README1.md)):
   - Open **Sketch $\to$ Include Library $\to$ Manage Libraries...** and install **`Adafruit LSM6DS`** (choose **Install All** to pull in **`Adafruit BusIO`** and **`Adafruit Unified Sensor`**).
   - **Do NOT use `Arduino_LSM6DS3`** — it is written for built-in Nano 33 IoT boards, hardcodes $\pm 4\,g$, and fails `WHO_AM_I` (`0x69` vs. `0x6A` on the `LSM6DS3TR-C`).

---

## 4. Flashing & Serial Verification

1. Open [`esp32_lsm6ds3trc_telemetry/esp32_lsm6ds3trc_telemetry.ino`](esp32_lsm6ds3trc_telemetry/esp32_lsm6ds3trc_telemetry.ino) in Arduino IDE and click **Upload** (if upload stalls on `Connecting......`, hold the **`BOOT`/`IO0`** button briefly).
2. Open **Tools $\to$ Serial Monitor** at **`115200 baud`** and verify $50\,\text{Hz}$ lines arrive with trailing `,1` (`ok = 1`):
   ```text
   HDR,t_s,ax,ay,az,gx,gy,gz,ok
   IMU,1.2400,0.08120,-0.04310,9.81540,0.00120,-0.00080,0.00050,1
   ```
3. **Close Serial Monitor** before launching MATLAB so the USB serial port is released.

---

## 5. Running the MATLAB Live HIL Apogee Test

From the repository root in MATLAB:
```matlab
addpath('scripts'); addpath('functions');
run_live_hil_apogee_test;
```

### Expected Bench Verification Sequence
1. **Stationary Desk Calibration (`1.5 s`)**: Keep the board completely still while 75 samples are averaged to zero static mounting bias around $g_0 = 9.80665\,\text{m/s}^2$.
2. **Idle Check (`MODE_IDLE = 0`)**: On the desk, live plots remain flat at $a_x \approx 9.81\,\text{m/s}^2$ and $v_z = 0.00\,\text{m/s}$.
3. **Apogee Detection (`0 -> 1 -> 2 -> 3 -> 4`)**: Briskly lift the flat board straight upward (`ax > 13.0 m/s^2` triggers `MODE_BOOST`) and sharply decelerate/stop at peak height (`ax < 5.5 m/s^2` triggers `MODE_BURNOUT_GUARD` $\to$ `MODE_ACTIVE_BRAKE`). When `vz_est <= 0.15 m/s`, MATLAB declares **`MODE_RETRACT (APOGEE)`**, sends `'A'` back to illuminate the NodeMCU-32S onboard **`GPIO 2` LED**, annotates the `'Apogee'` vertical marker on all three subplots, exports the figure as `results/live_hil_apogee_<timestamp>.png`, and (with default `STOP_ON_APOGEE = true`) stops live acquisition while keeping the figure open and the LED lit.
4. **Telemetry & Figure Outputs**: Both the saved apogee plot (`results/live_hil_apogee_<timestamp>.png`) and the CSV telemetry log (`results/live_hil_log_<timestamp>.csv`, when `SAVE_CSV_LOG = true`) share the same timestamp. Closing the figure window or pressing `Ctrl+C` prior to apogee turns off the LED (`'R'`), closes the serial port, and saves the CSV log.

---

## 6. Path to Full Flight Hardware

1. **Add a Barometer on the Same I2C Bus (`GPIO 21` / `GPIO 22`)**: Connect a BMP388 (`0x76/0x77`), LPS25HB (`0x5C/0x5D`), or MS5611 (`0x76/0x77`)—none conflict with the LSM6DS3TR-C (`0x6A`)—append `h_baro` to the serial packet, and restore `gnc.kf_r_baro = 0.12^2`.
2. **Enable $\pm 16\,g$ Flight Range**: In [`esp32_lsm6ds3trc_telemetry/esp32_lsm6ds3trc_telemetry.ino`](esp32_lsm6ds3trc_telemetry/esp32_lsm6ds3trc_telemetry.ino), swap `LSM6DS_ACCEL_RANGE_4_G` to `LSM6DS_ACCEL_RANGE_16_G` (note the simulated BMI088 is $\pm 24\,g$ in [`scripts/init_airbrake_params.m`](../scripts/init_airbrake_params.m); verify peak boost acceleration does not clip $\pm 16\,g$, or pair with a high-G accelerometer such as the ADXL343).
3. **Port Autonomous C++ FSW to ESP32**: [`functions/flight_computer_gnc.m`](../functions/flight_computer_gnc.m) and [`functions/airbrake_apogee_predictor.m`](../functions/airbrake_apogee_predictor.m) use small fixed-size $3\times 3$ matrices and a 16-step scalar RK4 loop, which port directly to ESP32 C++ (`< 1\,\text{ms}` per $20\,\text{ms}$ control cycle) with `ledc` PWM output (`1000–2000\,\mu\text{s}`).
