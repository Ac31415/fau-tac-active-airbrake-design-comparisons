# Active Flight Control (Active Airbrake) 3D 6-DOF Simulation & Sub-Meter GNC

A complete MATLAB & Simulink aerospace simulation suite modeling **Active Airbrake Apogee Control** for a high-power sounding rocket with **actual COTS avionics electronics** in **full 3D 6-Degrees-of-Freedom (6-DOF)**, achieving **sub-meter apogee precision ($< 0.25\,\text{m}$ error)** across both hinged and radially sliding airbrake architectures.

---

## Key Features

1. **Full 3D 6-Degrees-of-Freedom (6-DOF) Flight Dynamics**:
   - Rigid-body translational and rotational equations of motion integrated via **4th-order Runge-Kutta (RK4)** at $500\,\text{Hz}$ ($\Delta t = 0.002\,\text{s}$) using unit quaternions (zero pitch gimbal lock).
   - Solid rocket motor mass depletion, dynamic center of gravity $x_{CG}(t)$, and time-varying principal moments of inertia $I_{xx}(t), I_{yy}(t), I_{zz}(t)$.
   - Launch-rail guidance constraints, launch-pad baseplate normal reaction support prior to liftoff ($T > mg\sin\theta_{\text{rail}}$), and sub-step parabolic vertex interpolation for exact true apogee detection.
   - Inline **US Standard Atmosphere 1976** (troposphere & stratosphere density/pressure stratification and speed of sound) with 3D power-law boundary-layer wind shear and atmospheric gusts.
   - Full 3D aerodynamics with Prandtl-Glauert, transonic, and supersonic **Mach compressibility drag rise**, normal/side force derivatives ($C_{N\alpha}, C_{Y\beta}$), pitch/yaw/roll damping ($C_{mq}, C_{nr}, C_{lp}$), and dynamic CP–CG stability margin calculation.

2. **Comparative Active Airbrake Designs**:
   - **Design 1: Downward-Opening Hinged Flaps ($0^\circ \to 90^\circ$)**:
     - Four symmetric rectangular flaps pivoting from $\theta = 0^\circ$ (flush) to $90^\circ$ (perpendicular).
     - Nonlinear cubic aerodynamic drag authority $\Delta C_D(\theta) \propto \sin^3(\theta)$ and flap center-of-pressure aerodynamic hinge moment $\tau_{\text{hinge}}(\theta)$.
     - Actuated by a **Savöx SC-1258TG** High-Torque Digital Titanium-Gear Coreless Servo modeled with 2nd-order electromechanical dynamics ($\omega_n = 52\,\text{rad/s}, \zeta = 0.72$), deadband, slew-rate limit ($750^\circ/\text{s}$), and aerodynamic hinge-load speed derating.
   - **Design 2: Radially Outward Sliding Flaps ($90^\circ$ Constant Orientation)**:
     - Parameterized solely by the maximum extended area of each individual sliding flap (`airbrakes.design2.single_flap_max_area`, currently $0.002303221\,\text{m}^2 = 3.57\,\text{in}^2$ in the active TAC rocket config). Flap width and stroke dimensions are not required by the aerodynamic or GNC models.
     - Normalized deployment fraction $u \in [0, 1]$ ($0\text{–}100\%$) with strictly linear drag authority $\Delta C_D(u) \propto u$.
     - Aerodynamic pressure on the $90^\circ$ plates generates guide-rail normal load and sliding friction: $F_{\text{friction}} = 4(\mu_{\text{rail}} F_{\text{normal}} + F_{\text{preload}})$.
     - Actuated by an **Actuonix L16-R** Micro Linear Actuator with 1st-order motor response, force-velocity derating under rail friction, and evaluation across three gearing speeds ($32\,\text{mm/s}$ nominal, $45\,\text{mm/s}$ fast, and $16\,\text{mm/s}$ slow).

3. **Sub-Meter Guidance, Navigation & Control (GNC) Architecture**:
   - **On-Pad Barometer Calibration**: Sequential Bayesian MAP static-bias tare during pre-launch `MODE_IDLE` removes initial BMP388 thermal/weather offset prior to liftoff.
   - **3-State Bias-Estimating Vertical Kalman Filter**: Joseph-stabilized discrete Kalman filter estimating $[\hat{h}, \hat{v}_z, \hat{b}_{az}]^T$ at $50\,\text{Hz}$ with phase-adaptive coast covariance, fusing BMP388 barometric altitude and BMI088 axial specific force while tracking accelerometer bias and flight-path tilt residuals online.
   - **Onboard Physical Actuator State Observer**: Sub-stepped ($500\,\text{Hz}$) electromechanical observer tracking true physical flap deflection $\hat{u}_{\text{act}}$ under aerodynamic hinge torque (Design 1) or guide-rail friction derating (Design 2), eliminating algebraic command self-feedback.
   - **Velocity-Domain RK4 Apogee Predictor & Nonlinear Drag Inversion**: 16-step RK4 coast integrator in velocity space ($dh/dv_z = -v_z / (g + k_D(h, v_z, u)v_z)$) with ISA 1976 + Mach drag tables, paired with an **Illinois Regula-Falsi / safeguarded Secant root solver** that solves $h_{\text{pred}}(w_{\text{ff}}) = h_{\text{target}}$ directly for the exact normalized feedforward drag fraction $w_{\text{ff}} \in [0, 1]$ (inversion accuracy $< 10^{-5}\,\text{m}$).
   - **Gain-Scheduled PI Trim, Wiener Regularization & Cubic Input Linearization**: Authority-span gain-scheduled PI trim ($K_p = 0.0006, K_i = 0.00015, K_d = 0$) with actuator-tracking conditional anti-windup, terminal Wiener SNR regularization, **exact cubic aerodynamic input linearization** $u_{\text{target}} = \arcsin(w_{\text{cmd}}^{1/3}\sin\theta_{\max})/\theta_{\max}$ for Design 1 (making both designs dynamically linear in drag space), slew-rate limiting ($5.0\,\text{s}^{-1}$), and low-velocity retraction below $v_z = 6.0\,\text{m/s}$.

4. **Actual COTS Avionics & Power Bus Emulation**:
   - **Flight Computer**: PJRC Teensy 4.1 (ARM Cortex-M7 @ 600 MHz) running a $50\,\text{Hz}$ discrete flight software loop with 16-bit PWM timer quantization ($1000\text{–}2000\,\mu\text{s}$) and $5\,\text{ms}$ sensor-to-PWM transport latency.
   - **Sensors**: Bosch BMP388 barometric altimeter ($50\,\text{Hz}$, $0.12\,\text{m}$ RMS noise, $0.16\,\text{Pa}$ quantization, thermal bias) and Bosch BMI088 6-DOF IMU ($\pm 24\,g$ accel, $\pm 2000^\circ/\text{s}$ gyro, noise spectral densities, and random-walk bias drift).
   - **Power Bus**: Tattu 2S $800\,\text{mAh}$ 45C LiPo battery with $45\,\text{m}\Omega$ internal resistance modeling dynamic bus voltage sag and cumulative $\text{mAh}$ consumption under actuator load.

5. **Synchronized Dual Execution Modes**:
   - **Standalone MATLAB 6-DOF Engine**: Fast batch simulator ([`functions/rocket_6dof_simulator.m`](functions/rocket_6dof_simulator.m)) and 5-scenario comparison runner ([`scripts/run_airbrake_comparison.m`](scripts/run_airbrake_comparison.m)).
   - **Native Simulink 6-DOF Model**: [`models/Rocket_Active_Airbrake_6DOF.slx`](models/Rocket_Active_Airbrake_6DOF.slx), programmatically generated from [`scripts/build_simulink_model.m`](scripts/build_simulink_model.m) and dynamically linked to [`scripts/init_airbrake_params.m`](scripts/init_airbrake_params.m) via `PreLoadFcn`.

---

## Directory Structure

```text
fau-tac-active-airbrake-design-comparisons/
├── models/
│   └── Rocket_Active_Airbrake_6DOF.slx          # Native Simulink 3D 6-DOF closed-loop model
├── scripts/
│   ├── init_airbrake_params.m                   # Active master parameter script (currently FAU TAC rocket @ 5000 m target)
│   ├── init_airbrake_params_fau_tac_old_rocket.m # Template config file for old TAC rocket (to be modified in future)
│   ├── init_airbrake_params_openrocket_example_simple_rocket.m # Config from Sim 1 of OpenRocket "A simple model rocket"
│   ├── init_airbrake_params_default_gemini.m    # Default 4-inch L-Class sounding rocket config generated by Gemini
│   ├── build_simulink_model.m                   # Programmatic Simulink model builder & parameter synchronizer
│   ├── set_airbrake_design.m                    # Helper to query or switch Design 1 vs Design 2 in Simulink
│   ├── run_airbrake_comparison.m                # 5-scenario batch comparison runner & 6-figure plot generator
│   ├── run_esp32_telemetry_monitor.m            # Live telemetry visualizer & PNG exporter for standalone ESP32 FSW
│   ├── run_live_hil_apogee_test.m               # Live ESP32 + LSM6DS3TR-C USB-serial HIL apogee test runner
│   └── test_active_airbrake_suite.m             # Automated 5-stage unit & integration verification test suite
├── hardware/
│   ├── README.md                                # Wiring, Arduino IDE setup, standalone FSW & HIL instructions
│   ├── esp32_apogee_fsw/
│   │   ├── esp32_apogee_fsw.ino                 # Standalone NodeMCU-32S 50 Hz FSW, apogee detector & 16-bit PWM
│   │   ├── airbrake_gnc_core.h                  # Portable C++17 KF, RK4 predictor & drag-inversion GNC header
│   │   └── airbrake_gnc_core.cpp                # Portable C++17 GNC implementation matching flight_computer_gnc.m
│   ├── esp32_lsm6ds3trc_telemetry/
│   │   └── esp32_lsm6ds3trc_telemetry.ino       # Raw 50 Hz IMU streamer for MATLAB-hosted HIL mode
│   └── tests/
│       └── test_esp32_gnc_parity.cpp            # Host C++17 parity test replaying bench & full-flight traces
├── functions/
│   ├── rocket_6dof_simulator.m                  # Core 3D 6-DOF RK4 rigid-body flight dynamics & FSW loop engine
│   ├── airbrake_aerodynamics_6dof.m             # 3D aerodynamics, ISA 1976 atmosphere, Mach drag & flap loads
│   ├── airbrake_apogee_predictor.m              # 16-step RK4 velocity-domain apogee predictor & drag-inversion solver
│   ├── flight_computer_gnc.m                    # Teensy 4.1 50 Hz FSW: MAP tare, 3-state KF, actuator observer & GNC
│   ├── actuator_electronics_model.m             # Savöx SC-1258TG servo, Actuonix L16-R linear actuator & 2S LiPo bus
│   └── sensor_avionics_model.m                  # Bosch BMP388 barometer & BMI088 6-DOF IMU hardware sensor emulator
├── docs/
│   └── ACTIVE_AIRBRAKE_ENGINEERING_REPORT.md    # Detailed mathematical derivations, trade-offs & GNC documentation
├── sensors_library_docs/                        # Supporting avionics sensor library research notes
└── results/                                     # Generated publication-quality comparison figures (PNG)
    ├── figure1_3d_trajectory.png
    ├── figure2_flight_dynamics.png
    ├── figure3_airbrake_kinematics.png
    ├── figure4_mechanical_loads.png
    ├── figure5_avionics_power.png
    └── figure6_pid_control.png
```

---

## Scripts & Functions Reference

### 1. Configuration Scripts (`scripts/init_airbrake_params*.m`)

All vehicle geometry, propulsion lookup tables, airbrake mechanism dimensions, COTS electronics specs, and GNC tuning parameters are defined through modular initialization scripts in [`scripts/`](scripts/):

- **[`scripts/init_airbrake_params.m`](scripts/init_airbrake_params.m)**:
  The **active master configuration script** automatically loaded by both the standalone MATLAB simulator and the Simulink model (`PreLoadFcn`). It currently contains the active **FAU TAC sounding rocket configuration** ($0.157\,\text{m}$ [$6.18\,\text{in}$] body diameter, $3.01\,\text{m}$ length, $26.344\,\text{kg}$ liftoff mass, $18.280\,\text{kg}$ dry mass, $890.0\,\text{m}$ MSL launch pad elevation, $3.88\,\text{s}$ motor burn with $9573\,\text{N}\cdot\text{s}$ total impulse, Design 2 `single_flap_max_area` $= 0.002303221\,\text{m}^2$ [$3.57\,\text{in}^2$], and target apogee `gnc.target_apogee = 5000.0` m MSL).
- **[`scripts/init_airbrake_params_fau_tac_old_rocket.m`](scripts/init_airbrake_params_fau_tac_old_rocket.m)**:
  The **template configuration file for the old TAC rocket configs** ($0.157\,\text{m}$ diameter, $26.344\,\text{kg}$ liftoff mass, $10000.0\,\text{m}$ placeholder target apogee); preserved as a baseline template to be modified in the future as updated vehicle measurements and motor profiles are finalized.
- **[`scripts/init_airbrake_params_openrocket_example_simple_rocket.m`](scripts/init_airbrake_params_openrocket_example_simple_rocket.m)**:
  Uses the rocket configuration from **Simulation 1 of the "A simple model rocket" example in OpenRocket** ($25\,\text{mm}$ diameter, $0.425\,\text{m}$ length, $0.0713\,\text{kg}$ liftoff mass, Estes solid motor thrust curve, $50.6\,\text{m}$ target apogee) for physics cross-verification against OpenRocket.
- **[`scripts/init_airbrake_params_default_gemini.m`](scripts/init_airbrake_params_default_gemini.m)**:
  Contains the original baseline configuration **made default by Gemini** (a $4\,\text{inch} / 102\,\text{mm}$ high-power sounding rocket with a Cesaroni/AeroTech L-Class motor, $10.15\,\text{kg}$ liftoff mass, Design 2 `single_flap_max_area` $= 0.00064516\,\text{m}^2$ [$1.0\,\text{in}^2$], targeting a $3000.0\,\text{m}$ MSL apogee).

### 2. Simulation, Build & Verification Scripts (`scripts/`)

- **[`scripts/run_airbrake_comparison.m`](scripts/run_airbrake_comparison.m)**:
  Main batch driver script that loads [`scripts/init_airbrake_params.m`](scripts/init_airbrake_params.m) and runs **five 6-DOF flight scenarios** under identical atmospheric/sensor random seeds (`rng(42)`):
  1. Uncontrolled clean baseline (airbrakes disabled),
  2. Design 1 (Downward Hinged Flaps $0^\circ\text{–}90^\circ$ with Savöx SC-1258TG servo),
  3. Design 2 Nominal (Radially Outward Sliding Flaps @ $32\,\text{mm/s}$),
  4. Design 2 Fast (Radially Outward Sliding Flaps @ $45\,\text{mm/s}$), and
  5. Design 2 Slow (Radially Outward Sliding Flaps @ $16\,\text{mm/s}$).
  It prints a formatted engineering comparison table (apogee, target error, peak Mach, peak hinge torque / rail friction, peak current, and battery $\text{mAh}$) and exports 6 high-resolution PNG figures (`figure1` through `figure6`) to [`results/`](results/).
- **[`scripts/build_simulink_model.m`](scripts/build_simulink_model.m)**:
  Programmatic Simulink model generator that constructs [`models/Rocket_Active_Airbrake_6DOF.slx`](models/Rocket_Active_Airbrake_6DOF.slx) from scratch. It builds the interactive **`AIRBRAKE SELECTOR`** masked block, the **`Environment_Wind_&_Propulsion`**, **`Teensy_4.1_Flight_Computer_GNC`**, **`Actuator_&_2S_LiPo_Electronics`**, and **`Rocket_3D_6DOF_Plant_&_Aero`** subsystems, embeds codegen-compatible RK4 plant and GNC MATLAB Function blocks, configures fixed-step solver settings (`ode4`, $\Delta t = 0.002\,\text{s}$), and wires the model `PreLoadFcn` to [`scripts/init_airbrake_params.m`](scripts/init_airbrake_params.m). Run this script whenever structural changes to the Simulink block diagram are needed.
- **[`scripts/set_airbrake_design.m`](scripts/set_airbrake_design.m)**:
  Convenience command-line utility to inspect or switch the active airbrake mechanism in [`models/Rocket_Active_Airbrake_6DOF.slx`](models/Rocket_Active_Airbrake_6DOF.slx) without opening dialog menus (accepts `1` / `'hinged'` or `2` / `'sliding'`, updates the masked selector block, and saves the `.slx` file if not already open).
- **[`scripts/test_active_airbrake_suite.m`](scripts/test_active_airbrake_suite.m)**:
  Automated 5-stage verification and regression test suite that validates:
  1. Parameter initialization integrity (`init_airbrake_params.m`),
  2. 16-step RK4 velocity-domain apogee predictor accuracy against dense ODE truth and Illinois drag-inversion root accuracy ($< 0.01\,\text{m}$),
  3. Design 1 closed-loop 6-DOF apogee error ($< 1.0\,\text{m}$),
  4. Design 2 closed-loop 6-DOF apogee error across all three actuator speeds ($32, 45, 16\,\text{mm/s}$, each $< 1.0\,\text{m}$), and
  5. End-to-end Simulink model execution (`Rocket_Active_Airbrake_6DOF.slx`) for both Design 1 and Design 2 ($< 1.0\,\text{m}$ error).
- **[`scripts/run_live_hil_apogee_test.m`](scripts/run_live_hil_apogee_test.m)**:
  Live Hardware-in-the-Loop (HIL) USB-serial test runner connecting a **NodeMCU-32S (ESP32S v1.1)** and **Adafruit 4503 (LSM6DS3TR-C)** IMU directly to [`functions/flight_computer_gnc.m`](functions/flight_computer_gnc.m) at $50\,\text{Hz}$. Performs stationary desk bias calibration, temporarily sets `gnc.kf_r_baro = 1e12` for IMU-only operation, applies configurable bench-scale thresholds (`BENCH_MODE = true`), plots live axial acceleration, KF vertical velocity, and RK4 predicted apogee, illuminates the ESP32 onboard LED (`GPIO 2`), exports the annotated figure to [`results/`](results/) (`live_hil_apogee_*.png`), and automatically stops acquisition upon apogee detection (`STOP_ON_APOGEE = true`) while logging CSV telemetry.
- **[`scripts/run_esp32_telemetry_monitor.m`](scripts/run_esp32_telemetry_monitor.m)**:
  Companion USB-serial telemetry visualizer and exporter for the **standalone on-board ESP32 firmware** ([`hardware/esp32_apogee_fsw/esp32_apogee_fsw.ino`](hardware/esp32_apogee_fsw/esp32_apogee_fsw.ino)). Plots 4 live light-themed channels streamed from the NodeMCU-32S (`a_x`, `v_z`, `h_est` & `h_pred`, and `u_cmd` / `flight_mode`), exports `results/esp32_apogee_*.png` and `results/esp32_telemetry_log_*.csv`, and stops cleanly once the ESP32 confirms apogee (`mode == 4`).

### 3. Embedded ESP32 Flight Software & Hardware Docs (`hardware/`)

- **[`hardware/esp32_apogee_fsw/esp32_apogee_fsw.ino`](hardware/esp32_apogee_fsw/esp32_apogee_fsw.ino)** & **[`airbrake_gnc_core.h`](hardware/esp32_apogee_fsw/airbrake_gnc_core.h) / [`airbrake_gnc_core.cpp`](hardware/esp32_apogee_fsw/airbrake_gnc_core.cpp)**:
  Standalone NodeMCU-32S firmware running the complete $50\,\text{Hz}$ GNC stack natively on-board (1.5 s stationary calibration, 3-state Joseph-stabilized KF, 500 Hz sub-stepped actuator observer, 16-step RK4 apogee predictor + Illinois drag inversion, 16-bit `GPIO 18` PWM output, `GPIO 2` apogee LED, and `FSW,...`/`EVT,...` USB-serial telemetry).
- **[`hardware/tests/test_esp32_gnc_parity.cpp`](hardware/tests/test_esp32_gnc_parity.cpp)**:
  Host C++17 numerical parity test suite verifying [`hardware/esp32_apogee_fsw/airbrake_gnc_core.cpp`](hardware/esp32_apogee_fsw/airbrake_gnc_core.cpp) against MATLAB unit predictions, recorded bench CSV runs, and full-scale $5000\,\text{m}$ flights.
- **[`hardware/esp32_lsm6ds3trc_telemetry/esp32_lsm6ds3trc_telemetry.ino`](hardware/esp32_lsm6ds3trc_telemetry/esp32_lsm6ds3trc_telemetry.ino)**:
  Arduino firmware for the NodeMCU-32S reading the Adafruit 4503 (`LSM6DS3TR-C`) over $400\,\text{kHz}$ I2C (`GPIO 21`/`22`, address `0x6A`) with bus-health pinging and streaming $50\,\text{Hz}$ SI telemetry (`IMU,t_s,ax,ay,az,gx,gy,gz,ok`) to [`scripts/run_live_hil_apogee_test.m`](scripts/run_live_hil_apogee_test.m).
- **[`hardware/README.md`](hardware/README.md)**:
  Step-by-step wiring diagram (`GPIO 21/22` I2C + `GPIO 18` PWM), Arduino IDE / `Adafruit LSM6DS` library setup, LED status codes, standalone ESP32 vs. HIL usage, and host C++ parity verification commands.

### 4. Core Physics, Avionics & GNC Functions (`functions/`)

- **[`functions/rocket_6dof_simulator.m`](functions/rocket_6dof_simulator.m)**:
  Standalone 3D 6-DOF rigid-body flight simulation engine. Integrates the 13-element state vector $[\mathbf{r}_{\text{NED}}^T, \mathbf{V}_b^T, \mathbf{q}^T, \boldsymbol{\omega}_b^T]^T$ at $500\,\text{Hz}$ via **RK4** (`rocket_rhs_6dof`), interpolates solid-motor thrust and time-varying mass/CG/inertia properties, enforces launch-pad baseplate support and launch-rail directional constraints, invokes the $50\,\text{Hz}$ discrete sensor/FSW loop with PWM transport latency, computes sub-step interpolated apogee altitude, and returns a complete telemetry `log` struct.
- **[`functions/airbrake_aerodynamics_6dof.m`](functions/airbrake_aerodynamics_6dof.m)**:
  3D aerodynamic force, moment, and mechanical load model. Computes US Standard Atmosphere 1976 air density, pressure, temperature, and speed of sound (`isa_atmosphere`), relative airspeed vector under 3D boundary-layer wind shear and gusts, angle of attack $\alpha$ and sideslip $\beta$, Mach compressibility drag multipliers (Prandtl-Glauert subsonic, transonic wave drag rise, supersonic decay), Design 1 ($\Delta C_D \propto \sin^3\theta$ and flap hinge torque $\tau_{\text{hinge}}$) vs Design 2 ($\Delta C_D \propto A_{\text{single\_max}} u$ and guide-rail sliding friction $F_{\text{friction}}$) increments, and full body-frame forces $\mathbf{F}_{\text{aero},b}$ and moments $\mathbf{M}_{\text{aero},b}$.
- **[`functions/airbrake_apogee_predictor.m`](functions/airbrake_apogee_predictor.m)**:
  High-precision coast apogee predictor and nonlinear drag-inversion engine called by [`functions/flight_computer_gnc.m`](functions/flight_computer_gnc.m). Integrates $dh/dv_z = -v_z / (g(h) + k_D(h, v_z, u)v_z)$ from current vertical speed $\hat{v}_z$ down to $0$ using a **16-step RK4 velocity-domain scheme** (`integrate_coast_rk4`) that accounts for ISA 1976 density stratification, Mach drag rise, and the low-velocity retraction cutoff ($v_{z,\text{cut}} = 6.0\,\text{m/s}$). Also runs a safeguarded **Illinois Regula-Falsi / Secant solver** returning `[h_pred_curr, w_ff, h_pred_min, h_pred_max]`.
- **[`functions/flight_computer_gnc.m`](functions/flight_computer_gnc.m)**:
  Emulates the $50\,\text{Hz}$ flight software running on the PJRC Teensy 4.1 (`gnc_state` persistent struct). Implements:
  - Sequential Bayesian MAP barometer pad-elevation tare during `MODE_IDLE`,
  - Joseph-stabilized **3-state vertical Kalman Filter** (`[h; vz; b_az]`) with boost-to-coast adaptive process noise,
  - Sub-stepped **onboard physical actuator observer** (`update_actuator_observer`) modeling real servo/linear-actuator motion under aerodynamic load,
  - 5-state flight mode machine (`MODE_IDLE` $\to$ `MODE_BOOST` $\to$ `MODE_COAST_GUARD` $\to$ `MODE_ACTIVE_BRAKE` $\to$ `MODE_RECOVERY`),
  - Feedforward drag inversion ($w_{\text{ff}}$) + authority-span gain-scheduled PI trim + Wiener terminal SNR regularization + **cubic aerodynamic input linearization** for Design 1 + slew-rate limiting + 16-bit PWM quantization.
- **[`functions/actuator_electronics_model.m`](functions/actuator_electronics_model.m)**:
  Hardware electromechanical actuator and power-bus model updated at the $500\,\text{Hz}$ plant rate. Simulates either **Design 1's Savöx SC-1258TG digital servo** (2nd-order angular dynamics, $0.25^\circ$ deadband, hinge-torque speed derating, stall protection) or **Design 2's Actuonix L16-R micro linear actuator** (1st-order speed dynamics, guide-rail friction force-speed derating across $16/32/45\,\text{mm/s}$ gearing), along with instantaneous actuator + avionics current draw and **2S LiPo battery voltage sag** ($V_{\text{bus}} = V_{\text{oc}} - I_{\text{total}} R_{\text{int}}$).
- **[`functions/sensor_avionics_model.m`](functions/sensor_avionics_model.m)**:
  COTS avionics sensor emulator generating realistic noisy measurements from true 6-DOF vehicle states for the **Bosch BMP388 barometric altimeter** ($50\,\text{Hz}$ pressure quantization, thermal drift, Gaussian altitude noise, and barometric altitude inversion) and **Bosch BMI088 6-DOF IMU** ($\pm 24\,g$ accelerometer specific force and $\pm 2000^\circ/\text{s}$ gyroscope angular rates with white noise spectral density, initial turn-on bias, and random-walk drift).

---

## Quick Start Guide

### 1. Run Complete 5-Scenario Comparison (MATLAB Command Window)
```matlab
addpath('scripts'); addpath('functions');
run_airbrake_comparison;
```
With the active FAU TAC rocket configuration ($h_{\text{target}} = 5000.0\,\text{m}$ MSL), this executes:
1. **Baseline Uncontrolled Rocket** (overshoots to $5519.38\,\text{m}$, $+519.38\,\text{m}$ error)
2. **Design 1** (Downward Hinged Flaps $0^\circ\text{–}90^\circ$ with Savöx SC-1258TG servo)
3. **Design 2 Nominal** (Radially Outward Sliding Flaps @ $32\,\text{mm/s}$)
4. **Design 2 Fast** (Radially Outward Sliding Flaps @ $45\,\text{mm/s}$)
5. **Design 2 Slow** (Radially Outward Sliding Flaps @ $16\,\text{mm/s}$)

And saves 6 publication-quality figures to [`results/`](results/).

### 2. Run the Simulink Model
```matlab
addpath('scripts'); addpath('functions');
open_system('models/Rocket_Active_Airbrake_6DOF.slx');
sim_out = sim('Rocket_Active_Airbrake_6DOF');
```
- **Switching Airbrake Designs**:
  - **Method A (Interactive Dialog)**: Double-click the light-blue **`AIRBRAKE SELECTOR`** block on the top-left of the Simulink canvas and select from the dropdown:
    - *Design 1: Downward Hinged Flaps (0 - 90 deg, Savox SC-1258TG)*
    - *Design 2: Radially Outward Sliding Flaps (90 deg, Actuonix L16-R)*
  - **Method B (MATLAB Command Shortcut)**:
    ```matlab
    set_airbrake_design(1);  % Switch to Design 1 (Hinged)
    set_airbrake_design(2);  % Switch to Design 2 (Sliding)
    set_airbrake_design;     % Query current active design
    ```
- **Rebuilding the Simulink Model After Script Edits**:
  ```matlab
  run('scripts/build_simulink_model.m');
  ```

### 3. Run Automated Verification Test Suite
```matlab
addpath('scripts'); addpath('functions');
test_active_airbrake_suite;
```
Runs all 5 automated verification checks (parameters, RK4 predictor & drag inversion, Design 1 6-DOF, Design 2 multi-speed 6-DOF, and Simulink Design 1 & 2 closed-loop accuracy).

### 4. Standalone On-Board Apogee Detection on NodeMCU-32S
Flash [`hardware/esp32_apogee_fsw/esp32_apogee_fsw.ino`](hardware/esp32_apogee_fsw/esp32_apogee_fsw.ino) to a **NodeMCU-32S** wired to an **Adafruit 4503 (LSM6DS3TR-C)** (see [`hardware/README.md`](hardware/README.md)). Keep it flat and stationary for 1.5 s while the LED blinks during calibration, then lift upward and stop—the ESP32 executes the full 50 Hz GNC stack on-board and turns `GPIO 2` LED **SOLID ON** at apogee. Close Arduino Serial Monitor to view and auto-export live ESP32 plots in MATLAB:
```matlab
run('scripts/run_esp32_telemetry_monitor.m');
```

### 5. Run Live MATLAB-Hosted HIL IMU Apogee Test
Flash [`hardware/esp32_lsm6ds3trc_telemetry/esp32_lsm6ds3trc_telemetry.ino`](hardware/esp32_lsm6ds3trc_telemetry/esp32_lsm6ds3trc_telemetry.ino) to the **NodeMCU-32S**, close Arduino Serial Monitor, then run in MATLAB:
```matlab
addpath('scripts'); addpath('functions');
run_live_hil_apogee_test;
```
After the 1.5 s stationary calibration, lifting the board upward and stopping triggers the `IDLE -> BOOST -> BURNOUT_GUARD -> ACTIVE_BRAKE -> RETRACT (APOGEE)` transitions in real time inside MATLAB, saves `results/live_hil_apogee_*.png` and CSV telemetry, and stops acquisition while leaving the figure open.

---

## Comparative Performance Summary

Results below correspond to the active FAU TAC sounding rocket configuration in [`scripts/init_airbrake_params.m`](scripts/init_airbrake_params.m) targeting **$5000.00\,\text{m}$ MSL** ($890.0\,\text{m}$ launch site elevation, $26.344\,\text{kg}$ liftoff mass):

| Configuration | Apogee Achieved | Error from Target ($5000.00\,\text{m}$) | Peak Mach | Peak Mechanical Load | Peak Current | Battery Energy |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Baseline (No Brakes)** | **5519.38 m** | **+519.38 m** (+10.39%) | 0.94 | N/A | 0.27 A | 2.54 mAh |
| **Design 1 (Hinged 0–90°)** | **4999.86 m** | **-0.14 m** (-0.003%) | 0.94 | **3.17 N·m** (Hinge torque) | **3.78 A** | 10.32 mAh |
| **Design 2 (Sliding 32 mm/s)** | **4999.82 m** | **-0.18 m** (-0.004%) | 0.94 | **25.8 N** (Rail friction) | **0.78 A** | 3.54 mAh |
| **Design 2 (Sliding 45 mm/s)** | **4999.89 m** | **-0.11 m** (-0.002%) | 0.94 | **26.2 N** (Rail friction) | **0.78 A** | 3.53 mAh |
| **Design 2 (Sliding 16 mm/s)** | **4999.90 m** | **-0.10 m** (-0.002%) | 0.94 | **25.0 N** (Rail friction) | **0.77 A** | 3.61 mAh |

### Simulink Model Verification ([`models/Rocket_Active_Airbrake_6DOF.slx`](models/Rocket_Active_Airbrake_6DOF.slx))
- **Design 1 (Hinged Flaps)**: Apogee = **$4999.97\,\text{m}$** (Error: **$-0.03\,\text{m}$** / **$-0.0005\%$**).
- **Design 2 (Sliding Flaps)**: Apogee = **$4999.98\,\text{m}$** (Error: **$-0.02\,\text{m}$** / **$-0.0005\%$**).

For complete mathematical derivations of the 6-DOF equations of motion, aerodynamic load models, 3-state Kalman filter, velocity-domain RK4 predictor, and nonlinear drag-inversion controller, see [`docs/ACTIVE_AIRBRAKE_ENGINEERING_REPORT.md`](docs/ACTIVE_AIRBRAKE_ENGINEERING_REPORT.md).
