%% live_hil_apogee_test.m
    clear; clc; close all;
    addpath('scripts'); addpath('functions');

    % 1. Load your existing simulation & GNC parameters
    init_airbrake_params;
    
    % 2. Configure bench-test overrides (keep flight_computer_gnc.m unchanged!)
    BENCH_MODE       = true;   % true = hand-lift/toss bench test; false = full-scale flight thresholds
    FLAT_BOARD_Z_UP  = true;   % true if Adafruit 4503 lies flat (+Z up); false if mounted vertically (+X up)
    DESIGN_TYPE      = 'design2_sliding'; % or 'design1_hinged'

    gnc.kf_r_baro    = 1e12;   % Disable baro pull since only IMU is connected right now
    gnc.altitude_pad = 0.0;    % Measure AGL height above desk (m)

    if BENCH_MODE
        % Bench-scale state-machine thresholds (flight defaults expect -5 m/s^2 aero drag & > 6 m/s coast)
        rocket.t_burn          = 0.50; % Max boost duration before timeout (s)
        gnc.burnout_time_min   = 0.12; % Arm burnout after 120 ms of upward push
        gnc.burnout_acc_thresh = 5.5;  % Free-fall / deceleration drop below 5.5 m/s^2 triggers burnout
        gnc.guard_delay_s      = 0.04; % 2 ticks (40 ms) guard delay
        gnc.min_control_vel_z  = 0.15; % Trigger MODE_RETRACT (Apogee) when vz <= 0.15 m/s
        gnc.apogee_detect_vel  = 0.15;
        gnc.target_apogee      = 0.60; % Bench target apogee (m) to also see u_cmd respond
    end

    % 3. Open USB Serial Port (check available ports with serialportlist("available"))
    ports = serialportlist("available");
    disp("Available serial ports:"); disp(ports);
    PORT_NAME = ports(end);    % Replace with exact port, e.g. "/dev/cu.SLAB_USBtoUART" or "COM4"

    sp = serialport(PORT_NAME, 115200, "Timeout", 2);
    configureTerminator(sp, "LF");
    cleanupObj = onCleanup(@() clear('sp'));
    flush(sp);
    writeline(sp, "R");        % Ensure ESP32 apogee LED is OFF

    % 4. Stationary Desk Bias Calibration (1.5 seconds = 75 samples @ 50 Hz)
    fprintf("Keep IMU completely still on desk for 1.5 s calibration...\n");
    cal_acc = zeros(75, 3);
    cal_n   = 0;
    while cal_n < 75
        line = strtrim(readline(sp));
        if startsWith(line, "IMU,")
            vals = str2double(split(extractAfter(line, "IMU,"), ","));
            if numel(vals) == 8 && vals(8) == 1 && all(isfinite(vals))
                a_raw = vals(2:4);
                if FLAT_BOARD_Z_UP
                    a_body = [a_raw(3); a_raw(1); a_raw(2)]; % Map +Z -> nose-up +X
                else
                    a_body = a_raw;
                end
                cal_n = cal_n + 1;
                cal_acc(cal_n, :) = a_body.';
            end
        end
    end
    g0 = 9.80665;
    acc_bias = mean(cal_acc, 1).' - [g0; 0; 0];
    fprintf("Calibration done! Resting axial accel = %.3f m/s^2 (bias = %+.3f m/s^2)\n", ...
            mean(cal_acc(:,1)), acc_bias(1));
    fprintf("READY: Lift/push the IMU briskly upward (>1.35 g) and stop/release to test apogee detection.\n");

    % 5. Live Telemetry Plot Setup
    fig = figure('Name', 'ESP32 + LSM6DS3TR-C Live GNC & Apogee Detection', 'Color', 'w');
    subplot(3,1,1); h_ax = animatedline('Color','b','LineWidth',1.2); grid on;
    ylabel('a_x (m/s^2)'); title('Live Axial Acceleration (Nose-Up)');
    yline(13.0, '--r', 'Launch >13'); yline(gnc.burnout_acc_thresh, '--m', 'Burnout');

    subplot(3,1,2); h_vz = animatedline('Color',[0 0.6 0],'LineWidth',1.2); grid on;
    ylabel('v_z (m/s)'); title('3-State KF Vertical Velocity');
    yline(gnc.apogee_detect_vel, '--r', 'Apogee Threshold');

    subplot(3,1,3);
    h_alt  = animatedline('Color','k','LineWidth',1.2,'DisplayName','h_{est}');
    h_pred = animatedline('Color','r','LineStyle','--','LineWidth',1.2,'DisplayName','h_{pred}');
    grid on; ylabel('Height (m)'); xlabel('Elapsed Time (s)'); legend('Location','northwest');
    title('Estimated Height & RK4 Predicted Apogee');

    % 6. Real-Time 50 Hz GNC Loop
    fsw_state   = [];
    t_flight    = 0.04;    % Hold at 0.04 s (>0.02 s arm, <t_bo_arm) until MODE_BOOST triggers
    t0_wall     = [];
    apogee_sent = false;
    mode_names  = {'IDLE','BOOST','BURNOUT_GUARD','ACTIVE_BRAKE','RETRACT (APOGEE)'};
    prev_mode   = -1;

    while ishandle(fig)
        line = strtrim(readline(sp));
        if ~startsWith(line, "IMU,"), continue; end
        vals = str2double(split(extractAfter(line, "IMU,"), ","));
        if numel(vals) ~= 8 || vals(8) ~= 1 || any(~isfinite(vals)), continue; end

        if isempty(t0_wall), t0_wall = vals(1); end
        t_plot = vals(1) - t0_wall;

        a_raw = vals(2:4);
        g_raw = vals(5:7);
        if FLAT_BOARD_Z_UP
            acc_b  = [a_raw(3); a_raw(1); a_raw(2)] - acc_bias;
            gyro_b = [g_raw(3); g_raw(1); g_raw(2)];
        else
            acc_b  = a_raw - acc_bias;
            gyro_b = g_raw;
        end

        raw_sensors.h_baro = gnc.altitude_pad; % Ignored because kf_r_baro = 1e12
        raw_sensors.acc_b  = acc_b;
        raw_sensors.gyro_b = gyro_b;

        % Advance flight timer only after liftoff so burnout timeout doesn't trip on the desk
        if ~isempty(fsw_state) && fsw_state.flight_mode >= 1
            t_flight = t_flight + 0.020;
        end

        % Run your exact flight software GNC function
        [fsw_out, fsw_state] = flight_computer_gnc(t_flight, raw_sensors, fsw_state, ...
                                                   gnc, rocket, airbrakes, DESIGN_TYPE);

        % Log mode transitions and trigger onboard ESP32 LED on apogee
        if fsw_out.flight_mode ~= prev_mode
            fprintf("[t=%.2fs] Mode -> %d: %s | ax=%.2f | vz=%.2f m/s | h=%.2f m | h_pred=%.2f m\n", ...
                t_plot, fsw_out.flight_mode, mode_names{fsw_out.flight_mode + 1}, ...
                acc_b(1), fsw_out.vz_est, fsw_out.h_est, fsw_out.h_pred);
            prev_mode = fsw_out.flight_mode;
        end

        if fsw_out.flight_mode == 4 && ~apogee_sent
            writeline(sp, "A"); % Light NodeMCU-32S onboard GPIO 2 LED
            fprintf(">>> APOGEE DETECTED at h_est = %.3f m, u_cmd = %.2f (PWM %.0f us) <<<\n", ...
                fsw_out.h_est, fsw_out.u_cmd, fsw_out.pwm_us);
            apogee_sent = true;
        end

        addpoints(h_ax,   t_plot, acc_b(1));
        addpoints(h_vz,   t_plot, fsw_out.vz_est);
        addpoints(h_alt,  t_plot, fsw_out.h_est);
        addpoints(h_pred, t_plot, fsw_out.h_pred);
        drawnow limitrate;
    end
