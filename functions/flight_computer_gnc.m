function [fsw_out, fsw_state] = flight_computer_gnc(t, raw_sensors, fsw_state, gnc, rocket, airbrakes, design_type)
% FLIGHT_COMPUTER_GNC Emulates Teensy 4.1 flight computer executing at 50 Hz.
% Includes on-pad Bayesian barometric tare, 3-state bias-estimating vertical
% Kalman Filter fusion, onboard physical actuator observer, flight phase state
% machine, 16-step RK4 apogee prediction, exact nonlinear drag-inversion
% feedforward, cubic aerodynamic input linearization, and gain-scheduled PID trim.
%
% Inputs:
%   t           - Current time (s)
%   raw_sensors - Sensor measurements struct:
%                   .h_baro  - BMP388 barometric altitude (m)
%                   .acc_b   - BMI088 3-axis accelerometer [ax; ay; az] (m/s^2)
%                   .gyro_b  - BMI088 3-axis gyro [p; q; r] (rad/s)
%   fsw_state   - Persistent flight software state struct (KF, PID, state machine)
%   gnc         - GNC parameter configuration
%   rocket      - Rocket parameters
%   airbrakes   - Airbrake configuration
%   design_type - 'design1_hinged' or 'design2_sliding'
%
% Outputs:
%   fsw_out     - Output commands struct (u_cmd, pwm_us, flight_mode, h_pred, etc.)
%   fsw_state   - Updated persistent state struct

dt_fsw = 0.020; % 50 Hz execution period
g0     = 9.80665;

% Mode enumerations
MODE_IDLE          = 0;
MODE_BOOST         = 1;
MODE_BURNOUT_GUARD = 2;
MODE_ACTIVE_BRAKE  = 3;
MODE_RETRACT       = 4;

ax_meas = raw_sensors.acc_b(1);

% Initialize FSW state if first run
if isempty(fsw_state) || ~isfield(fsw_state, 'initialized') || ~fsw_state.initialized
    fsw_state = struct();
    fsw_state.initialized       = true;
    fsw_state.flight_mode       = MODE_IDLE;
    fsw_state.t_burnout         = 0.0;
    fsw_state.brake_initialized = false;
    
    % On-pad barometer static bias tare state
    fsw_state.pad_baro_sum      = 0.0;
    fsw_state.pad_baro_count    = 0;
    fsw_state.baro_offset       = 0.0;
    
    if isfield(gnc, 'altitude_pad') && ~isempty(gnc.altitude_pad) && abs(ax_meas - g0) < 3.0
        fsw_state.pad_baro_sum   = raw_sensors.h_baro;
        fsw_state.pad_baro_count = 1;
        sigma_b0_sq = 0.25^2;
        fsw_state.baro_offset = (sigma_b0_sq / (sigma_b0_sq + gnc.kf_r_baro)) * ...
                                (raw_sensors.h_baro - gnc.altitude_pad);
        h_init = gnc.altitude_pad;
    else
        h_init = raw_sensors.h_baro;
    end
    
    % 3-State Kalman Filter: [altitude h (m); vertical velocity vz (m/s); accel bias b_az (m/s^2)]
    fsw_state.kf_x              = [h_init; 0.0; 0.0];
    fsw_state.kf_P              = diag([0.04, 0.25, 0.04]);
    
    % Onboard physical actuator observer state
    fsw_state.act_est           = [0.0; 0.0];
    fsw_state.u_act_est         = 0.0;
    
    % Nonlinear feedforward + PID controller persistent state
    fsw_state.pid_integral      = 0.0;
    fsw_state.pid_prev_err      = 0.0;
    fsw_state.pid_prev_d        = 0.0;
    fsw_state.u_prev            = 0.0;
    fsw_state.h_pred_filtered   = h_init;
    fsw_state.w_ff_filtered     = 0.0;
elseif fsw_state.flight_mode == MODE_IDLE && t <= 0.50 && abs(ax_meas - g0) < 2.5
    % Refine MAP barometer tare while stationary on the launch pad prior to liftoff
    if isfield(gnc, 'altitude_pad') && ~isempty(gnc.altitude_pad)
        fsw_state.pad_baro_sum   = fsw_state.pad_baro_sum + raw_sensors.h_baro;
        fsw_state.pad_baro_count = fsw_state.pad_baro_count + 1;
        N_pad = fsw_state.pad_baro_count;
        sigma_b0_sq = 0.25^2;
        fsw_state.baro_offset = (sigma_b0_sq / (sigma_b0_sq + gnc.kf_r_baro / N_pad)) * ...
                                ((fsw_state.pad_baro_sum / N_pad) - gnc.altitude_pad);
    end
end

% 1. Sensor Fusion: 3-State Bias-Estimating Vertical Kalman Filter
az_raw = ax_meas - g0;
y_meas = raw_sensors.h_baro - fsw_state.baro_offset;

A_kf = [1.0, dt_fsw, -0.5 * dt_fsw^2;
        0.0, 1.0,    -dt_fsw;
        0.0, 0.0,     1.0];
B_kf = [0.5 * dt_fsw^2; dt_fsw; 0.0];
H_kf = [1.0, 0.0, 0.0];

% Phase-adaptive process noise: tight acceleration covariance during thrust-free coast
if fsw_state.flight_mode >= MODE_ACTIVE_BRAKE
    q_acc  = 0.05;  % Smooth aerodynamic coast acceleration variance (m/s^2)^2
    q_bias = 0.004; % Slow bias + flight-path projection drift rate
else
    q_acc  = gnc.kf_q_acc;
    q_bias = 0.010;
end

Q_kf = [0.25 * dt_fsw^4 * q_acc, 0.5 * dt_fsw^3 * q_acc, 0.0;
        0.5  * dt_fsw^3 * q_acc, dt_fsw^2 * q_acc,       0.0;
        0.0,                     0.0,                    q_bias * dt_fsw];
R_kf = gnc.kf_r_baro;

% Predict step
x_pred = A_kf * fsw_state.kf_x + B_kf * az_raw;
P_pred = A_kf * fsw_state.kf_P * A_kf' + Q_kf;

% Update step with calibrated BMP388 barometer measurement
innov = y_meas - H_kf * x_pred;
S_kf  = H_kf * P_pred * H_kf' + R_kf;
K_kf  = (P_pred * H_kf') / S_kf;

fsw_state.kf_x = x_pred + K_kf * innov;
I_KH = eye(3) - K_kf * H_kf;
fsw_state.kf_P = I_KH * P_pred * I_KH' + (K_kf * R_kf * K_kf'); % Joseph stabilized covariance

% Keep velocity clamped to zero while confirmed stationary on pad
if fsw_state.flight_mode == MODE_IDLE && abs(ax_meas - g0) < 2.0
    fsw_state.kf_x(2) = 0.0;
end

h_est  = fsw_state.kf_x(1);
vz_est = fsw_state.kf_x(2);

% Estimate ambient air density at estimated altitude (US Standard Atmosphere 1976)
rho_est = isa_density_fast(h_est);

% 2. Onboard Physical Actuator State Observer (tracks actual flap position under aero load)
q_inf_est = 0.5 * rho_est * max(0.0, vz_est)^2;
[fsw_state.act_est, fsw_state.u_act_est] = update_actuator_observer(...
    fsw_state.act_est, fsw_state.u_prev, design_type, q_inf_est, gnc, airbrakes, dt_fsw);

% 3. Flight Phase State Machine
switch fsw_state.flight_mode
    case MODE_IDLE
        if t > 0.02 && (ax_meas > 13.0 || vz_est > 5.0)
            fsw_state.flight_mode = MODE_BOOST;
        end
        fsw_state.h_pred_filtered = h_est;
        u_cmd = 0.0;
        
    case MODE_BOOST
        % Universal motor burnout detection (supports both short-burn and high-power motors)
        t_bo_arm = min(gnc.burnout_time_min, 0.70 * rocket.t_burn);
        if (t >= t_bo_arm && ax_meas < gnc.burnout_acc_thresh) || (t >= rocket.t_burn + 0.06)
            fsw_state.flight_mode = MODE_BURNOUT_GUARD;
            fsw_state.t_burnout = t;
        end
        fsw_state.h_pred_filtered = airbrake_apogee_predictor(...
            h_est, vz_est, rocket.m_dry, rho_est, rocket, airbrakes, ...
            design_type, 0.0, [], gnc.min_control_vel_z);
        u_cmd = 0.0;
        
    case MODE_BURNOUT_GUARD
        % Guard delay to allow burnout shock and nozzle pressure equilibration to pass
        if (t - fsw_state.t_burnout) >= (gnc.guard_delay_s - 1e-9)
            fsw_state.flight_mode = MODE_ACTIVE_BRAKE;
            fsw_state.brake_initialized = false;
        end
        fsw_state.h_pred_filtered = airbrake_apogee_predictor(...
            h_est, vz_est, rocket.m_dry, rho_est, rocket, airbrakes, ...
            design_type, 0.0, [], gnc.min_control_vel_z);
        u_cmd = 0.0;
        
    case MODE_ACTIVE_BRAKE
        % Check for apogee approach or low velocity retraction cutoff
        if vz_est <= gnc.min_control_vel_z || vz_est <= gnc.apogee_detect_vel
            if ~fsw_state.brake_initialized
                fsw_state.h_pred_filtered = airbrake_apogee_predictor(...
                    h_est, vz_est, rocket.m_dry, rho_est, rocket, airbrakes, ...
                    design_type, 0.0, [], gnc.min_control_vel_z);
            end
            fsw_state.flight_mode = MODE_RETRACT;
            u_cmd = 0.0;
            fsw_state.u_prev = 0.0;
        else
            % 1. High-precision 16-step RK4 apogee prediction at actual observed flap state
            %    + exact nonlinear drag-inversion feedforward w_ff in [0, 1]
            [h_pred_raw, h_pred_clean, h_pred_full, w_ff] = airbrake_apogee_predictor(...
                h_est, vz_est, rocket.m_dry, rho_est, rocket, airbrakes, ...
                design_type, fsw_state.u_act_est, gnc.target_apogee, gnc.min_control_vel_z);
            
            % Bumpless initialization on first active braking step (eliminates derivative kick)
            if ~fsw_state.brake_initialized
                fsw_state.h_pred_filtered   = h_pred_raw;
                fsw_state.w_ff_filtered     = w_ff;
                fsw_state.pid_prev_err      = h_pred_raw - gnc.target_apogee;
                fsw_state.pid_prev_d        = 0.0;
                fsw_state.pid_integral      = 0.0;
                fsw_state.brake_initialized = true;
            end
            
            % Low-latency smoothing filter with terminal Wiener SNR regularization
            % Prevents barometer noise from causing useless actuator chatter when remaining
            % drag authority (h_pred_clean - h_pred_full) shrinks below sensor noise near apogee
            dH_auth = max(0.0, h_pred_clean - h_pred_full);
            snr_w   = (dH_auth^2) / (dH_auth^2 + 0.50^2);
            alpha_pred = 0.40;
            fsw_state.h_pred_filtered = (1.0 - alpha_pred) * fsw_state.h_pred_filtered + alpha_pred * h_pred_raw;
            fsw_state.w_ff_filtered   = (1.0 - alpha_pred * snr_w) * fsw_state.w_ff_filtered + (alpha_pred * snr_w) * w_ff;
            h_pred = fsw_state.h_pred_filtered;
            
            % Apogee tracking error at observed physical flap state
            if h_pred_clean <= gnc.target_apogee && fsw_state.u_act_est < 1e-3
                err = h_pred_clean - gnc.target_apogee;
            else
                err = h_pred - gnc.target_apogee;
            end
            
            % 2. Gain-Scheduled PID Trim around Exact Feedforward w_ff
            % Remaining drag authority span normalizes sensitivity across coast
            dH_span = max(20.0, h_pred_clean - h_pred_full);
            span_scale = min(3.0, 200.0 / dH_span);
            
            Kp_eff = gnc.pid.Kp * span_scale;
            Ki_eff = gnc.pid.Ki * span_scale;
            Kd_eff = gnc.pid.Kd * span_scale;
            N_filt = gnc.pid.N_filter;
            
            P_term = Kp_eff * err;
            
            d_err  = (err - fsw_state.pid_prev_err) / dt_fsw;
            D_term = (Kd_eff * N_filt * d_err + fsw_state.pid_prev_d) / (1.0 + N_filt * dt_fsw);
            fsw_state.pid_prev_d   = D_term;
            fsw_state.pid_prev_err = err;
            
            % Actuator-tracking conditional anti-windup:
            % Only integrate steady trim error when physical actuator has caught up to command
            is_actuator_settled = abs(fsw_state.u_prev - fsw_state.u_act_est) < 0.03;
            if is_actuator_settled
                tentative_I = fsw_state.pid_integral + Ki_eff * err * dt_fsw;
            else
                % Gentle bleed prevents stale integral offset during large slews
                tentative_I = 0.98 * fsw_state.pid_integral;
            end
            tentative_I = max(-0.15, min(0.15, tentative_I));
            
            w_unclamped = fsw_state.w_ff_filtered + P_term + tentative_I + D_term;
            if w_unclamped >= gnc.pid.out_max
                if err < 0.0 && is_actuator_settled
                    fsw_state.pid_integral = tentative_I;
                end
                w_cmd = gnc.pid.out_max;
            elseif w_unclamped <= gnc.pid.out_min
                if err > 0.0 && is_actuator_settled
                    fsw_state.pid_integral = tentative_I;
                end
                w_cmd = gnc.pid.out_min;
            else
                fsw_state.pid_integral = tentative_I;
                w_cmd = w_unclamped;
            end
            
            % 3. Exact Aerodynamic Input Linearization (maps normalized drag w_cmd -> actuator u_target)
            if strcmpi(design_type, 'design1_hinged')
                % Invert dCD(u) / dCD_max = sin^3(u * theta_max)
                theta_max_rad = airbrakes.design1.max_angle_deg * (pi / 180.0);
                s_max_sin = sin(theta_max_rad);
                sin_target = min(1.0, max(0.0, (w_cmd^(1.0 / 3.0)) * s_max_sin));
                u_target = asin(sin_target) / max(1e-6, theta_max_rad);
            else
                % Design 2 projected area is linear in normalized extension u
                u_target = w_cmd;
            end
            
            % 4. Slew Rate Limiter
            max_du = gnc.pid.slew_rate_lim * dt_fsw;
            du = max(-max_du, min(max_du, u_target - fsw_state.u_prev));
            u_cmd = max(0.0, min(1.0, fsw_state.u_prev + du));
            fsw_state.u_prev = u_cmd;
        end
        
    case MODE_RETRACT
        % Retracted to 0% to safely deploy drogue / main parachutes
        u_cmd = 0.0;
        fsw_state.u_prev = 0.0;
        
    otherwise
        u_cmd = 0.0;
end

% 4. Generate Hardware PWM Pulse Width (1000 - 2000 us)
pwm_us = 1000.0 + u_cmd * 1000.0;

% Pack Diagnostic and Output Structure
fsw_out = struct();
fsw_out.u_cmd          = u_cmd;
fsw_out.pwm_us         = pwm_us;
fsw_out.flight_mode    = fsw_state.flight_mode;
fsw_out.h_est          = h_est;
fsw_out.vz_est         = vz_est;
fsw_out.h_pred         = fsw_state.h_pred_filtered;
fsw_out.err            = fsw_state.pid_prev_err;
fsw_out.integral       = fsw_state.pid_integral;

end

%% Helper: Fast US Standard Atmosphere 1976 Air Density
function rho = isa_density_fast(h)
    h_c = max(0.0, min(47000.0, h));
    g0_isa = 9.80665;
    R_isa  = 287.0531;
    if h_c <= 11000.0
        T = 288.15 - 0.0065 * h_c;
        P = 101325.0 * (T / 288.15)^(g0_isa / (R_isa * 0.0065));
    elseif h_c <= 20000.0
        T = 216.65;
        P = 22632.06 * exp(-g0_isa * (h_c - 11000.0) / (R_isa * 216.65));
    else
        T = 216.65 + 0.001 * (h_c - 20000.0);
        P = 5474.889 * (T / 216.65)^(-g0_isa / (R_isa * 0.001));
    end
    rho = P / (R_isa * T);
end

%% Helper: Onboard Physical Actuator State Observer (Sub-stepped at 500 Hz)
function [act_state, u_act_est] = update_actuator_observer(act_state, cmd_frac, design_type, q_inf_est, gnc, airbrakes, dt_fsw)
    N_sub  = 10;
    dt_sub = dt_fsw / N_sub;
    cmd_frac = max(0.0, min(1.0, cmd_frac));
    
    if strcmpi(design_type, 'design1_hinged')
        % Servo parameters (from gnc.servo if provided, else COTS defaults)
        if isfield(gnc, 'servo')
            wn           = gnc.servo.wn;
            zeta         = gnc.servo.zeta;
            omega_max    = gnc.servo.no_load_speed * (pi / 180.0);
            stall_torque = gnc.servo.stall_torque;
            deadband_rad = gnc.servo.deadband_deg * (pi / 180.0);
        else
            wn           = 52.0;
            zeta         = 0.72;
            omega_max    = 750.0 * (pi / 180.0);
            stall_torque = 1.47;
            deadband_rad = 0.25 * (pi / 180.0);
        end
        theta_max    = airbrakes.design1.max_angle_deg * (pi / 180.0);
        theta_target = cmd_frac * theta_max;
        A_single     = airbrakes.design1.flap_width * airbrakes.design1.flap_length;
        
        for i = 1:N_sub
            theta     = act_state(1);
            theta_dot = act_state(2);
            
            F_norm   = q_inf_est * airbrakes.design1.CD_flap_90 * sin(theta) * A_single;
            tau_load = (airbrakes.num_flaps * F_norm * airbrakes.design1.r_cp_flap * sin(theta)) / airbrakes.design1.link_ratio;
            
            pos_err = theta_target - theta;
            if abs(pos_err) < deadband_rad
                pos_err = 0.0;
            end
            
            if theta_dot > 0.0 && tau_load >= stall_torque
                derate = 0.0;
            elseif theta_dot > 0.0
                derate = max(0.1, 1.0 - tau_load / stall_torque);
            else
                derate = 1.0;
            end
            eff_w_max = omega_max * derate;
            
            theta_ddot = (wn^2) * pos_err - 2.0 * zeta * wn * theta_dot;
            pred_dot   = theta_dot + theta_ddot * dt_sub;
            if abs(pred_dot) > eff_w_max
                pred_dot   = sign(pred_dot) * eff_w_max;
                theta_ddot = (pred_dot - theta_dot) / dt_sub;
            end
            if (theta <= 0.0 && theta_ddot < 0.0) || (theta >= theta_max && theta_ddot > 0.0)
                theta_ddot = 0.0;
                theta_dot  = 0.0;
            end
            act_state = act_state + [theta_dot; theta_ddot] * dt_sub;
            act_state(1) = max(0.0, min(theta_max, act_state(1)));
        end
        u_act_est = max(0.0, min(1.0, act_state(1) / max(1e-6, theta_max)));
        
    else
        % Linear actuator parameters
        if isfield(gnc, 'act_speed_nominal') && ~isempty(gnc.act_speed_nominal)
            v_nom = gnc.act_speed_nominal;
        elseif isfield(gnc, 'linear_actuator')
            v_nom = gnc.linear_actuator.max_speed_nominal;
        else
            v_nom = 0.032;
        end
        if isfield(airbrakes.design2, 'max_stroke') && ~isempty(airbrakes.design2.max_stroke)
            s_max = airbrakes.design2.max_stroke;
        elseif isfield(gnc, 'linear_actuator') && isfield(gnc.linear_actuator, 'stroke_m')
            s_max = gnc.linear_actuator.stroke_m;
        else
            s_max = 0.035;
        end
        if isfield(gnc, 'linear_actuator')
            F_stall = gnc.linear_actuator.stall_force;
            tau_act = gnc.linear_actuator.tau;
        else
            F_stall = 50.0;
            tau_act = 0.030;
        end
        
        if isfield(airbrakes.design2, 'single_flap_max_area')
            A_single_max = airbrakes.design2.single_flap_max_area;
        elseif isfield(airbrakes.design2, 'single_area')
            A_single_max = airbrakes.design2.single_area;
        elseif isfield(airbrakes, 'single_area')
            A_single_max = airbrakes.single_area;
        elseif isfield(airbrakes.design2, 'total_area')
            A_single_max = airbrakes.design2.total_area / airbrakes.num_flaps;
        else
            A_single_max = 0.00064516;
        end
        
        s_target = cmd_frac * s_max;
        for i = 1:N_sub
            s     = act_state(1);
            s_dot = act_state(2);
            u_f   = max(0.0, min(1.0, s / s_max));
            
            F_norm = q_inf_est * airbrakes.design2.CD_plate * (A_single_max * u_f);
            F_load = airbrakes.num_flaps * (airbrakes.design2.mu_rail * F_norm + airbrakes.design2.rail_preload);
            
            if s_dot > 0.0 && F_load >= F_stall
                v_derate = 0.0;
            elseif s_dot > 0.0
                v_derate = max(0.1, 1.0 - F_load / F_stall);
            else
                v_derate = max(0.2, 1.0 - 0.5 * (F_load / F_stall));
            end
            v_max_eff = v_nom * v_derate;
            v_cmd = max(-v_max_eff, min(v_max_eff, (s_target - s) / 0.05));
            s_ddot = (v_cmd - s_dot) / tau_act;
            
            if (s <= 0.0 && s_ddot < 0.0) || (s >= s_max && s_ddot > 0.0)
                s_ddot = 0.0;
                s_dot  = 0.0;
            end
            act_state = act_state + [s_dot; s_ddot] * dt_sub;
            act_state(1) = max(0.0, min(s_max, act_state(1)));
        end
        u_act_est = max(0.0, min(1.0, act_state(1) / s_max));
    end
end
