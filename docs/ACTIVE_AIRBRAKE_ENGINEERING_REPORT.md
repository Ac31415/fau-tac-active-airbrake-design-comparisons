# 3D 6-DOF Active Airbrake Flight Simulation & Sub-Meter GNC Engineering Report
**Avionics Modeling, Mechanism Trade-Offs, Nonlinear Drag-Inversion Control, and Simulink Implementation**

---

## 1. Executive Summary

This simulation and control architecture models active flight control for the **FAU TAC high-power sounding rocket** ($0.157\,\text{m}$ diameter, $3.01\,\text{m}$ length, $26.344\,\text{kg}$ liftoff mass, $890.0\,\text{m}$ MSL launch elevation) equipped with active airbrakes targeting a precise apogee of **$5,000.0\,\text{m}$ MSL ($16,404\,\text{ft}$)**.

The simulation suite models:
1. **Full 3D 6-Degrees-of-Freedom (6-DOF) Flight Dynamics**:
   - **4th-order Runge-Kutta (RK4)** quaternion rigid-body state integration at $500\,\text{Hz}$ ($\Delta t = 0.002\,\text{s}$), inline US Standard Atmosphere 1976 stratification (troposphere & stratosphere), Prandtl-Glauert / transonic / supersonic Mach compressibility drag rise, launch-rail & launch-pad normal support constraints, 3D boundary-layer wind shear, and sub-step apogee vertex interpolation.
2. **Actual Commercial-Off-The-Shelf (COTS) Electronics**:
   - **Flight Computer**: PJRC Teensy 4.1 (ARM Cortex-M7 @ 600 MHz, $50\,\text{Hz}$ discrete FSW loop, 16-bit PWM timer quantization, $5\,\text{ms}$ transport latency).
   - **Barometric Altimeter**: Bosch BMP388 ($50\,\text{Hz}$ ODR, $0.12\,\text{m}$ RMS altitude noise, $0.16\,\text{Pa}$ quantization, thermal bias drift).
   - **6-DOF IMU**: Bosch BMI088 ($\pm 24\,g$ accelerometer, $\pm 2000^\circ/\text{s}$ gyroscope, noise spectral densities, and random-walk bias drift).
   - **Power Bus**: Tattu 2S $800\,\text{mAh}$ 45C LiPo battery with internal resistance ($45\,\text{m}\Omega$) predicting dynamic bus voltage sag under peak actuator loads.
3. **Dual Mechanism Design & Actuator Trade-Off**:
   - **Design 1 (Downward Hinged Flaps)**: 4 symmetric rectangular flaps pivoting from $0^\circ$ (flush) to $90^\circ$ (perpendicular), actuated by a central **Savöx SC-1258TG** high-torque digital coreless titanium-gear servo subject to nonlinear cubic drag ($\Delta C_D \propto \sin^3\theta$) and aerodynamic hinge moments ($\tau_{\text{hinge}}$).
   - **Design 2 (Radially Outward Sliding Flaps)**: 4 symmetric plates oriented perpendicular ($90^\circ$) to the flow, parameterized solely by the maximum extended area of each individual sliding flap (`airbrakes.design2.single_flap_max_area` $= 0.002303221\,\text{m}^2 = 3.57\,\text{in}^2$ in the active TAC rocket config; $0.00064516\,\text{m}^2 = 1.0\,\text{in}^2$ in the default/OpenRocket templates), actuated by an **Actuonix L16-R** micro linear actuator across variable sliding speeds ($16\,\text{mm/s}$, $32\,\text{mm/s}$, and $45\,\text{mm/s}$) subject to aerodynamic normal loads and guide-rail sliding friction ($F_{\text{friction}}$).
4. **Sub-Meter Guidance, Navigation, and Control (GNC)**:
   - Sequential Bayesian MAP on-pad barometer tare + Joseph-stabilized **3-state bias-estimating vertical Kalman Filter** ($[\hat{h}, \hat{v}_z, \hat{b}_{az}]^T$).
   - Sub-stepped ($500\,\text{Hz}$) **onboard physical actuator state observer** tracking load-derated physical flap deployment $\hat{u}_{\text{act}}$.
   - **16-step RK4 velocity-domain ballistic apogee predictor** paired with an **Illinois Regula-Falsi / Secant nonlinear drag-inversion solver** computing exact feedforward drag fraction $w_{\text{ff}} \in [0, 1]$.
   - **Authority-span gain-scheduled PI trim**, Wiener terminal SNR regularization, and **exact cubic aerodynamic input linearization** for Design 1, achieving **$< 0.20\,\text{m}$ apogee error** across all MATLAB and Simulink test cases.

Both the **standalone 6-DOF MATLAB simulation engine** ([`functions/rocket_6dof_simulator.m`](../functions/rocket_6dof_simulator.m)) and the **native MATLAB Simulink model** ([`models/Rocket_Active_Airbrake_6DOF.slx`](../models/Rocket_Active_Airbrake_6DOF.slx)) share identical physics and GNC formulations.

---

## 2. 3D 6-Degrees-of-Freedom (6-DOF) Dynamics Formulation

### 2.1 State Vector & Reference Frames
The vehicle state vector $\mathbf{x} \in \mathbb{R}^{13}$ is defined in the Earth-fixed North-East-Down (NED) frame and Rocket Body frame:
$$\mathbf{x} = \begin{bmatrix} \mathbf{r}_{\text{NED}}^T & \mathbf{V}_b^T & \mathbf{q}^T & \boldsymbol{\omega}_b^T \end{bmatrix}^T$$
- $\mathbf{r}_{\text{NED}} = [X_N, Y_E, Z_D]^T$: Position in NED frame, initialized on the launch pad at $Z_D(0) = -h_{\text{pad}}$. Altitude MSL is $h = -Z_D$.
- $\mathbf{V}_b = [u, v, w]^T$: Linear velocity in Rocket Body frame (axial $u$, right lateral $v$, normal down $w$).
- $\mathbf{q} = [q_0, q_1, q_2, q_3]^T$: Unit quaternion representing orientation from NED to Body frame ($\|\mathbf{q}\| = 1$).
- $\boldsymbol{\omega}_b = [p, q, r]^T$: Body angular rates (roll $p$, pitch $q$, yaw $r$).

### 2.2 Direction Cosine Matrix (DCM)
The rotation matrix $\mathbf{C}_{b/e}$ mapping vectors from NED to Body is:
$$\mathbf{C}_{b/e} = \begin{bmatrix}
q_0^2 + q_1^2 - q_2^2 - q_3^2 & 2(q_1 q_2 + q_0 q_3) & 2(q_1 q_3 - q_0 q_2) \\
2(q_1 q_2 - q_0 q_3) & q_0^2 - q_1^2 + q_2^2 - q_3^2 & 2(q_2 q_3 + q_0 q_1) \\
2(q_1 q_3 + q_0 q_2) & 2(q_2 q_3 - q_0 q_1) & q_0^2 - q_1^2 - q_2^2 + q_3^2
\end{bmatrix}$$
The inertial velocity is $\mathbf{V}_{\text{NED}} = \mathbf{C}_{b/e}^T \mathbf{V}_b$.

### 2.3 Equations of Motion & RK4 Integration
The continuous-time derivative $\dot{\mathbf{x}} = f(t, \mathbf{x}, u_{\text{act}})$ is integrated at $500\,\text{Hz}$ ($\Delta t = 0.002\,\text{s}$) via classical 4-stage **Runge-Kutta (RK4)** with unit-quaternion renormalization after each step:
1. **Kinematics (Position Rate)**:
   $$\dot{\mathbf{r}}_{\text{NED}} = \mathbf{C}_{b/e}^T \mathbf{V}_b$$
2. **Attitude Kinematics (Quaternion Rate)**:
   $$\dot{\mathbf{q}} = \frac{1}{2} \boldsymbol{\Omega}_b \mathbf{q} = \frac{1}{2} \begin{bmatrix}
   0 & -p & -q & -r \\
   p & 0 & r & -q \\
   q & -r & 0 & p \\
   r & q & -p & 0
   \end{bmatrix} \begin{bmatrix} q_0 \\ q_1 \\ q_2 \\ q_3 \end{bmatrix}$$
3. **Translational Dynamics (Newton-Euler)**:
   $$m(t) \left( \dot{\mathbf{V}}_b + \boldsymbol{\omega}_b \times \mathbf{V}_b \right) = \mathbf{F}_{\text{aero},b} + \mathbf{F}_{\text{thrust},b} + \mathbf{C}_{b/e} \begin{bmatrix} 0 \\ 0 \\ m(t) g(h) \end{bmatrix}$$
   While constrained to the launch rail ($s_{\text{rail}} \le L_{\text{rail}}$), lateral body accelerations and angular rates are zeroed, and prior to liftoff ($s_{\text{rail}} \le 0$ and $\dot{u} < 0$), the launch-pad baseplate normal reaction prevents downward sinking during motor ignition buildup.
4. **Rotational Dynamics**:
   $$\mathbf{I}(t) \dot{\boldsymbol{\omega}}_b + \boldsymbol{\omega}_b \times (\mathbf{I}(t) \boldsymbol{\omega}_b) = \mathbf{M}_{\text{aero},b}$$

---

## 3. Airbrake Mechanism Physics & Aerodynamic Models

Total axial drag includes Mach compressibility scaling $f_M(M)$ (Prandtl-Glauert subsonic rise for $0.4 < M \le 0.85$, transonic wave-drag ramp for $0.85 < M \le 1.2$, and supersonic decay for $M > 1.2$):
$$C_D(M, u) = C_{D0,\text{clean}} \, f_M(M) + \Delta C_{D,\text{brakes}}(u) \, f_{M,\text{flap}}(M)$$

### 3.1 Design 1: Downward-Opening Pivoting Flaps
- **Geometry**: $N_f = 4$ rectangular flaps hinged at their forward edge ($W = 38\,\text{mm}$, $L = 60\,\text{mm}$).
- **Deployment Angle**: $\theta = u \cdot \theta_{\max} \in [0^\circ, 90^\circ]$.
- **Projected Area & Cubic Drag Law**:
  $$A_{\text{proj}}(\theta) = N_f W L \sin(\theta), \qquad \Delta C_D(\theta) = C_{D,\text{flap},90} \frac{N_f W L}{A_{\text{ref}}} \sin^3(\theta)$$
- **Aerodynamic Normal Load & Servo Hinge Torque**:
  $$F_{\text{norm}}(\theta) = q_\infty C_{D,\text{flap},90} (W L) \sin(\theta), \qquad \tau_{\text{hinge}}(\theta) = F_{\text{norm}}(\theta) \, r_{\text{cp}} \sin(\theta)$$
  Total torque reflected to the central digital servo through pushrod linkage advantage $\eta_{\text{link}} = 1.25$:
  $$\tau_{\text{servo,load}} = \frac{N_f \, \tau_{\text{hinge}}(\theta)}{\eta_{\text{link}}}$$

### 3.2 Design 2: Radially Outward Sliding Flaps
- **Area-Only Parameterization**: 4 flat plates fixed at $90^\circ$ to the body, parameterized purely by the maximum extended area of a single flap $A_{\text{single\_max}}$ (`airbrakes.design2.single_flap_max_area` $= 0.002303221\,\text{m}^2 = 3.57\,\text{in}^2$ in [`scripts/init_airbrake_params.m`](../scripts/init_airbrake_params.m)). Explicit flap width or stroke dimensions are not needed for aerodynamic drag or friction calculations.
- **Deployment Fraction**: Normalized extension $u \in [0, 1]$ ($0\text{–}100\%$).
- **Projected Area & Strictly Linear Drag Law**:
  $$A_{\text{proj}}(u) = N_f \, A_{\text{single\_max}} \, u, \qquad \Delta C_D(u) = C_{D,\text{plate}} \frac{N_f \, A_{\text{single\_max}} \, u}{A_{\text{ref}}}$$
- **Aerodynamic Normal Force & Guide-Rail Friction**:
  $$F_{\text{normal}}(u) = q_\infty C_{D,\text{plate}} (A_{\text{single\_max}} u), \qquad F_{\text{rail,friction}} = N_f \left(\mu_{\text{rail}} F_{\text{normal}}(u) + F_{\text{preload}}\right)$$

---

## 4. Avionics Hardware & Electronics Modeling

### 4.1 Flight Computer: PJRC Teensy 4.1
- **MCU**: ARM Cortex-M7 @ 600 MHz; discrete control rate $f_s = 50\,\text{Hz}$ ($T_s = 0.020\,\text{s}$).
- **PWM Output**: 16-bit timer ($1000\,\mu\text{s} \to 2000\,\mu\text{s}$ over $0\text{–}100\%$ command) at $200\,\text{Hz}$ with $5\,\text{ms}$ sensor-to-PWM transport delay.

### 4.2 Sensors ([`functions/sensor_avionics_model.m`](../functions/sensor_avionics_model.m))
1. **Bosch BMP388 Precision Barometer**: $50\,\text{Hz}$ ODR, $0.16\,\text{Pa}$ pressure quantization, $0.12\,\text{m}$ RMS Gaussian noise, and $0.50\,\text{m}$ static thermal offset.
2. **Bosch BMI088 6-DOF IMU**: $\pm 24\,g$ accelerometer ($160\,\mu g/\sqrt{\text{Hz}}$ noise density + bias random walk) and $\pm 2000^\circ/\text{s}$ gyroscope ($0.014^\circ/\text{s}/\sqrt{\text{Hz}}$ noise density + bias random walk).

### 4.3 Actuators & Power Bus ([`functions/actuator_electronics_model.m`](../functions/actuator_electronics_model.m))
1. **Design 1 Servo (Savöx SC-1258TG)**: $7.4\,\text{V}$ nominal, $\tau_{\text{stall}} = 1.47\,\text{N}\cdot\text{m}$, $\dot{\theta}_{\max,0} = 750^\circ/\text{s}$, 2nd-order dynamics ($\omega_n = 52\,\text{rad/s}, \zeta = 0.72$), $0.25^\circ$ deadband, and torque-dependent speed derating.
2. **Design 2 Linear Actuator (Actuonix L16-R)**: $7.4\,\text{V}$ nominal, $F_{\text{stall}} = 50.0\,\text{N}$, 1st-order motor lag ($\tau = 0.030\,\text{s}$), evaluated at unloaded max speeds of $32\,\text{mm/s}$ (nominal), $45\,\text{mm/s}$ (fast), and $16\,\text{mm/s}$ (slow) with rail-friction force-velocity derating.
3. **Power Bus (Tattu 2S 800mAh 45C LiPo)**: Open-circuit $8.40\,\text{V}$ full charge, $R_{\text{int}} = 45\,\text{m}\Omega$, dynamic bus voltage $V_{\text{bus}}(t) = V_{\text{oc}}(t) - I_{\text{total}}(t) R_{\text{int}}$.

---

## 5. Sub-Meter Guidance, Navigation, and Control (GNC) Architecture

Implemented in [`functions/flight_computer_gnc.m`](../functions/flight_computer_gnc.m) and [`functions/airbrake_apogee_predictor.m`](../functions/airbrake_apogee_predictor.m):

### 5.1 Pre-Launch Bayesian MAP Barometer Tare
While on the rail in `MODE_IDLE`, sequential Bayesian updates estimate the static BMP388 bias $\hat{b}_{\text{baro}}$ relative to the known pad elevation $h_{\text{pad}}$, zeroing atmospheric/thermal offset before motor ignition.

### 5.2 Joseph-Stabilized 3-State Bias-Estimating Vertical Kalman Filter
At $50\,\text{Hz}$, the navigation filter estimates altitude, vertical climb rate, and effective vertical accelerometer bias (capturing IMU bias plus small off-vertical flight-path angle $\cos\theta \approx 1 - \theta^2/2$ projection residuals):
$$\hat{\mathbf{x}}_k = \begin{bmatrix} \hat{h} \\ \hat{v}_z \\ \hat{b}_{az} \end{bmatrix}_k, \qquad \mathbf{F} = \begin{bmatrix} 1 & T_s & -\tfrac{1}{2}T_s^2 \\ 0 & 1 & -T_s \\ 0 & 0 & 1 \end{bmatrix}, \qquad \mathbf{B} = \begin{bmatrix} \tfrac{1}{2}T_s^2 \\ T_s \\ 0 \end{bmatrix}$$
During coast (`MODE_COAST_GUARD` and `MODE_ACTIVE_BRAKE`), process noise variances are tightened ($q_{\text{acc,coast}} = 0.04\,(\text{m/s}^2)^2$) and covariance updates use the symmetric positive-definite Joseph form $\mathbf{P}_k = (\mathbf{I} - \mathbf{K}_k \mathbf{H})\mathbf{P}_{k|k-1}(\mathbf{I} - \mathbf{K}_k \mathbf{H})^T + \mathbf{K}_k R \mathbf{K}_k^T$.

### 5.3 Onboard Physical Actuator State Observer
To prevent algebraic self-feedback oscillation between commanded $u_{\text{cmd}}$ and real physical flap position $u_{\text{actual}}$, the FCU sub-steps ($10 \times 2\,\text{ms}$) a lightweight electromechanical observer modeling the Savöx 2nd-order servo under estimated hinge torque (Design 1) or the Actuonix L16-R linear actuator under estimated rail friction (Design 2), yielding $\hat{u}_{\text{act}}$.

### 5.4 Velocity-Domain 16-Step RK4 Apogee Predictor & Illinois Drag Inversion
Transforming the vertical coast ODE from time $t$ to vertical velocity $v_z$ eliminates stopping-time horizon sensitivity:
$$\frac{dh}{dv_z} = -\frac{v_z}{g(h) + \frac{\rho(h)\, C_D(M(h, v_z), w)\, A_{\text{ref}}}{2 m_{\text{dry}}} v_z^2}$$
Integrating in two segments—active braking $[v_z, v_{z,\text{cut}}]$ at drag fraction $w \in [0, 1]$ and retracted terminal coast $[v_{z,\text{cut}}, 0]$ at $w = 0$ ($v_{z,\text{cut}} = 6.0\,\text{m/s}$)—via 16-step RK4 evaluates $h_{\text{pred}}(w)$ to $< 5\,\text{mm}$ against dense ODE truth. An **Illinois Regula-Falsi / safeguarded Secant root solver** then solves:
$$h_{\text{pred}}(w_{\text{ff}}) - h_{\text{target}} = 0 \implies w_{\text{ff}} \in [0, 1]$$
in $\le 7$ iterations to $< 10^{-5}\,\text{m}$ precision, automatically establishing bumpless feedforward deployment the instant `MODE_ACTIVE_BRAKE` engages.

### 5.5 Gain-Scheduled PI Trim, Wiener Regularization & Cubic Input Linearization
1. **Normalized Drag-Space Command**:
   $$e_k = h_{\text{pred}}(\hat{u}_{\text{act}}) - h_{\text{target}}, \qquad \gamma_{\text{span}} = \text{clamp}\!\left(\frac{200}{\max(h_{\text{pred}}(0) - h_{\text{pred}}(1),\, 8)}, 0.5, 8.0\right)$$
   $$w_{\text{raw}} = w_{\text{ff}} + \gamma_{\text{span}} K_p e_k + I_k$$
   where $K_p = 0.0006\,\text{m}^{-1}$, $K_i = 0.00015\,(\text{m}\cdot\text{s})^{-1}$, $K_d = 0$, and $I_k$ uses conditional anti-windup gated on both output saturation and actuator tracking proximity ($|u_{\text{prev}} - \hat{u}_{\text{act}}| < 0.03$).
2. **Terminal Wiener SNR Regularization**: As remaining drag authority $\Delta h_{\text{span}} = h_{\text{pred}}(0) - h_{\text{pred}}(1) \to 0$ near apogee, noisy command jitter is blended toward the previous drag state via $\alpha_{\text{snr}} = \Delta h_{\text{span}}^2 / (\Delta h_{\text{span}}^2 + \sigma_{\text{reg}}^2)$.
3. **Exact Aerodynamic Input Linearization**:
   - **Design 1 (Hinged $\sin^3\theta$ law)**:
     $$u_{\text{target}} = \frac{\arcsin\!\left(w_{\text{cmd}}^{1/3} \sin\theta_{\max}\right)}{\theta_{\max}}$$
   - **Design 2 (Sliding linear area law)**:
     $$u_{\text{target}} = w_{\text{cmd}}$$
   Followed by slew-rate limiting ($|\Delta u| \le 5.0 \, T_s = 0.10/\text{cycle}$) and full retraction once $\hat{v}_z \le 6.0\,\text{m/s}$.

---

## 6. Comparative Simulation Results

Evaluated on the active FAU TAC sounding rocket configuration ([`scripts/init_airbrake_params.m`](../scripts/init_airbrake_params.m), target apogee **$5,000.00\,\text{m}$ MSL**, launch pad $890.0\,\text{m}$ MSL):

| Configuration | Apogee Achieved | Error from Target ($5000.00\,\text{m}$) | Peak Mach | Peak Mechanical Load | Peak Current | Battery Energy Consumed |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Baseline (No Brakes)** | **5519.38 m** | **+519.38 m** (+10.39%) | 0.94 | N/A | 0.27 A | 2.54 mAh |
| **Design 1 (Hinged 0–90°)** | **4999.86 m** | **-0.14 m** (-0.003%) | 0.94 | **3.17 N·m** (Servo torque) | **3.78 A** | 10.32 mAh |
| **Design 2 (Sliding 32 mm/s)** | **4999.82 m** | **-0.18 m** (-0.004%) | 0.94 | **25.8 N** (Rail friction) | **0.78 A** | 3.54 mAh |
| **Design 2 (Sliding 45 mm/s)** | **4999.89 m** | **-0.11 m** (-0.002%) | 0.94 | **26.2 N** (Rail friction) | **0.78 A** | 3.53 mAh |
| **Design 2 (Sliding 16 mm/s)** | **4999.90 m** | **-0.10 m** (-0.002%) | 0.94 | **25.0 N** (Rail friction) | **0.77 A** | 3.61 mAh |

### Simulink Model Verification ([`models/Rocket_Active_Airbrake_6DOF.slx`](../models/Rocket_Active_Airbrake_6DOF.slx))
- **Design 1 (Hinged Flaps)**: Apogee = **$4,999.97\,\text{m}$** (Error: **$-0.03\,\text{m}$** / **$-0.0005\%$**).
- **Design 2 (Sliding Flaps)**: Apogee = **$4,999.98\,\text{m}$** (Error: **$-0.02\,\text{m}$** / **$-0.0005\%$**).

---

## 7. Key Engineering Insights & Trade-Offs

1. **Sub-Meter Precision Across Both Designs via Input Linearization & Drag Inversion**:
   - Previously, Design 1 suffered from severe gain variation due to its $\Delta C_D \propto \sin^3(\theta)$ aerodynamic law (deadzone below $25^\circ$, steep surge above $60^\circ$). Solving the control problem in normalized drag fraction $w \in [0, 1]$ via Illinois Regula-Falsi drag inversion and applying exact inverse-sine-cube input linearization makes Design 1 dynamically identical to Design 2's linear area law, bringing **both designs within $0.18\,\text{m}$ ($< 0.004\%$) of target apogee**.
2. **Mechanical Load & Power Bus Stress**:
   - **Design 1**: Aerodynamic hinge torque reaches $3.17\,\text{N}\cdot\text{m}$ across the 4 flaps, pushing the Savöx SC-1258TG servo to $3.78\,\text{A}$ peak current draw and $10.32\,\text{mAh}$ energy usage ($2.9\times$ Design 2).
   - **Design 2**: Guide-rail friction peaks at $25.0\text{–}26.2\,\text{N}$—roughly half of the Actuonix L16-R's $50\,\text{N}$ stall rating—keeping peak current below $0.78\,\text{A}$ and battery draw around $3.54\,\text{mAh}$ with negligible voltage sag.
3. **Insensitivity to Linear Actuator Speed ($16\text{–}45\,\text{mm/s}$)**:
   - Because nonlinear feedforward drag inversion immediately commands the near-exact equilibrium drag fraction upon entering `MODE_ACTIVE_BRAKE` and the onboard actuator observer compensates for finite stroke transit time, even the slowest high-force gearing ($16\,\text{mm/s}$) achieves **$-0.10\,\text{m}$** apogee error over the $\sim 25\,\text{s}$ coast phase while offering higher mechanical stall margin.

---

## 8. Codebase Architecture Summary

| File | Role in Simulation Suite |
| :--- | :--- |
| [`scripts/init_airbrake_params.m`](../scripts/init_airbrake_params.m) | Active master parameter script loaded by MATLAB and Simulink (FAU TAC rocket, $5000\,\text{m}$ target). |
| [`scripts/init_airbrake_params_fau_tac_old_rocket.m`](../scripts/init_airbrake_params_fau_tac_old_rocket.m) | Template configuration file for the old TAC rocket configs (for future parameter updates). |
| [`scripts/init_airbrake_params_openrocket_example_simple_rocket.m`](../scripts/init_airbrake_params_openrocket_example_simple_rocket.m) | OpenRocket *"A simple model rocket"* (Sim 1) verification configuration. |
| [`scripts/init_airbrake_params_default_gemini.m`](../scripts/init_airbrake_params_default_gemini.m) | Original Gemini default 4-inch L-Class rocket configuration ($3000\,\text{m}$ target). |
| [`scripts/run_airbrake_comparison.m`](../scripts/run_airbrake_comparison.m) | Runs all 5 scenarios in batch, prints comparison metrics, and exports 6 PNG plots to [`results/`](../results/). |
| [`scripts/build_simulink_model.m`](../scripts/build_simulink_model.m) | Programmatically builds and synchronizes [`models/Rocket_Active_Airbrake_6DOF.slx`](../models/Rocket_Active_Airbrake_6DOF.slx). |
| [`scripts/set_airbrake_design.m`](../scripts/set_airbrake_design.m) | CLI helper to query or toggle Design 1 vs Design 2 in the Simulink model. |
| [`scripts/test_active_airbrake_suite.m`](../scripts/test_active_airbrake_suite.m) | Automated 5-stage unit and closed-loop verification test suite (`< 1.0 m` pass threshold). |
| [`functions/rocket_6dof_simulator.m`](../functions/rocket_6dof_simulator.m) | Core $500\,\text{Hz}$ RK4 3D 6-DOF rigid-body simulator and $50\,\text{Hz}$ FSW loop coordinator. |
| [`functions/airbrake_aerodynamics_6dof.m`](../functions/airbrake_aerodynamics_6dof.m) | ISA 1976 atmosphere, Mach drag rise, 3D aero forces/moments, hinge torque & rail friction. |
| [`functions/airbrake_apogee_predictor.m`](../functions/airbrake_apogee_predictor.m) | 16-step RK4 velocity-domain coast predictor and Illinois Regula-Falsi drag-inversion solver. |
| [`functions/flight_computer_gnc.m`](../functions/flight_computer_gnc.m) | Teensy 4.1 $50\,\text{Hz}$ FSW: MAP baro tare, 3-state KF, actuator observer, PI trim & cubic linearization. |
| [`functions/actuator_electronics_model.m`](../functions/actuator_electronics_model.m) | Savöx SC-1258TG servo, Actuonix L16-R linear actuator, and 2S LiPo voltage-sag model. |
| [`functions/sensor_avionics_model.m`](../functions/sensor_avionics_model.m) | Bosch BMP388 barometric altimeter and Bosch BMI088 6-DOF IMU hardware sensor emulator. |
