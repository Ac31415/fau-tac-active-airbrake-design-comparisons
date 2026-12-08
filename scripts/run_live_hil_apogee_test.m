%% run_live_hil_apogee_test.m
% Live Hardware-in-the-Loop (HIL) Telemetry & Apogee Detection Runner
% Streams 50 Hz 6-DOF IMU packets over USB serial from a NodeMCU-32S
% (ESP32S v1.1) + Adafruit 4503 (LSM6DS3TR-C) running
% hardware/esp32_lsm6ds3trc_telemetry/esp32_lsm6ds3trc_telemetry.ino
% directly into functions/flight_computer_gnc.m without modifying FSW code.

clear; clc; close all;

%% 1. User-Configurable Switches
PORT_NAME       = "";                % Empty "" auto-selects last available port; or e.g. "/dev/cu.SLAB_USBtoUART" / "COM4"
BAUD_RATE       = 115200;            % Must match esp32_lsm6ds3trc_telemetry.ino BAUD_RATE
BENCH_MODE      = true;              % true = hand-lift/toss bench test; false = full-scale flight thresholds
FLAT_BOARD_Z_UP = true;              % true = Adafruit 4503 flat face-up (+Z up); false = vertical (+X nose-up)
DESIGN_TYPE     = 'design2_sliding'; % 'design1_hinged' or 'design2_sliding'
STOP_ON_APOGEE  = true;              % true = stop streaming & save figure once apogee is detected
SAVE_CSV_LOG    = true;              % Save live telemetry & GNC outputs to results/ when stopped

%% 2. Resolve Paths & Load Existing Vehicle / GNC Parameters
this_file = mfilename('fullpath');
if ~isempty(this_file)
    repo_root = fileparts(fileparts(this_file));
else
    repo_root = pwd;
end
addpath(fullfile(repo_root, 'scripts'));
addpath(fullfile(repo_root, 'functions'));

init_airbrake_params;

% Apply IMU-only and bench/flight configuration overrides
[gnc, rocket, R_board_to_body] = configure_hil_overrides(gnc, rocket, BENCH_MODE, FLAT_BOARD_Z_UP);

%% 3. Open USB Serial Connection & Optional CSV Log
avail_ports = serialportlist("available");
if isempty(avail_ports)
    error('run_live_hil_apogee_test:NoSerialPorts', ...
        ['No serial ports detected. Check USB data cable connection and CP210x/CH340 driver, ', ...
         'and close Arduino Serial Monitor if it is open.']);
end

disp("Available serial ports:");
disp(avail_ports);

selected_port = select_serial_port(avail_ports, PORT_NAME);
fprintf("Connecting to %s at %d baud...\n", selected_port, BAUD_RATE);

sp = serialport(selected_port, BAUD_RATE, "Timeout", 3);
configureTerminator(sp, "LF");

run_stamp = string(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
[log_fid, csv_path] = open_hil_csv_log(SAVE_CSV_LOG, repo_root, run_stamp);
cleanupObj = onCleanup(@() hil_cleanup(sp, log_fid, csv_path));

flush(sp);
writeline(sp, "R"); % Ensure ESP32 apogee LED starts OFF

%% 4. Stationary Desk Bias Calibration (1.5 s = 75 samples @ 50 Hz)
fprintf("Keep IMU completely stationary for 1.5 s bias calibration...\n");
n_cal   = 75;
cal_acc = zeros(n_cal, 3);
cal_idx = 0;

while cal_idx < n_cal
    [valid, ~, a_body, ~] = parse_imu_packet(readline(sp), R_board_to_body);
    if ~valid
        continue;
    end
    cal_idx = cal_idx + 1;
    cal_acc(cal_idx, :) = a_body.';
end

g0 = 9.80665;
acc_bias = mean(cal_acc, 1).' - [g0; 0.0; 0.0];
fprintf("Calibration complete! Mean resting axial accel = %.3f m/s^2 (bias removed = %+.3f m/s^2)\n", ...
    mean(cal_acc(:, 1)), acc_bias(1));
fprintf("READY: Lift/push the IMU briskly upward (>1.35 g) and stop/release to trigger apogee detection.\n");
fprintf("       Close the figure window or press Ctrl+C to stop early.\n");

%% 5. Live 3-Panel Telemetry Plot Setup
fig = figure('Name', 'ESP32 + LSM6DS3TR-C Live GNC & Apogee Detection', 'Color', 'w');

ax1 = subplot(3, 1, 1);
h_ax = animatedline('Color', [0.00 0.45 0.74], 'LineWidth', 1.3);
grid on;
ylabel('a_x (m/s^2)');
title('Live Axial Acceleration (Nose-Up)');
yline(13.0, '--r', 'Launch > 13.0');
yline(gnc.burnout_acc_thresh, '--m', sprintf('Burnout < %.1f', gnc.burnout_acc_thresh));

ax2 = subplot(3, 1, 2);
h_vz = animatedline('Color', [0.13 0.55 0.13], 'LineWidth', 1.3);
grid on;
ylabel('v_z (m/s)');
title('3-State Kalman Filter Vertical Velocity');
yline(gnc.apogee_detect_vel, '--r', sprintf('Apogee <= %.2f', gnc.apogee_detect_vel));

ax3 = subplot(3, 1, 3);
h_alt  = animatedline('Color', 'k', 'LineWidth', 1.3, 'DisplayName', 'h_{est}');
h_pred = animatedline('Color', [0.85 0.20 0.20], 'LineStyle', '--', 'LineWidth', 1.2, 'DisplayName', 'h_{pred}');
grid on;
ylabel('Height (m)');
xlabel('Elapsed Time (s)');
legend('Location', 'northwest');
title('Estimated Height & RK4 Predicted Apogee');

ax_handles = [ax1, ax2, ax3];

%% 6. Real-Time 50 Hz GNC Loop
fsw_state   = [];
t_flight    = 0.04; % Hold at 0.04 s (>0.02 s arm, <t_bo_arm) until MODE_BOOST triggers
t0_wall     = [];
apogee_sent = false;
mode_names  = {'IDLE', 'BOOST', 'BURNOUT_GUARD', 'ACTIVE_BRAKE', 'RETRACT (APOGEE)'};
prev_mode   = -1;

while ishandle(fig)
    [valid, t_esp, a_body, g_body] = parse_imu_packet(readline(sp), R_board_to_body);
    if ~valid
        continue;
    end

    if isempty(t0_wall)
        t0_wall = t_esp;
    end
    t_plot = t_esp - t0_wall;

    acc_b  = a_body - acc_bias;
    gyro_b = g_body;

    raw_sensors = struct();
    raw_sensors.h_baro = gnc.altitude_pad; % Ignored while gnc.kf_r_baro = 1e12
    raw_sensors.acc_b  = acc_b;
    raw_sensors.gyro_b = gyro_b;

    % Advance flight clock only after liftoff so burnout timeout never fires on desk
    if ~isempty(fsw_state) && fsw_state.flight_mode >= 1
        t_flight = t_flight + 0.020;
    end

    [fsw_out, fsw_state] = flight_computer_gnc(t_flight, raw_sensors, fsw_state, ...
        gnc, rocket, airbrakes, DESIGN_TYPE);

    if fsw_out.flight_mode ~= prev_mode
        fprintf("[t=%.2fs] Mode -> %d: %s | ax=%.2f m/s^2 | vz=%.2f m/s | h=%.2f m | h_pred=%.2f m\n", ...
            t_plot, fsw_out.flight_mode, mode_names{fsw_out.flight_mode + 1}, ...
            acc_b(1), fsw_out.vz_est, fsw_out.h_est, fsw_out.h_pred);
        prev_mode = fsw_out.flight_mode;
    end

    if log_fid > 0
        fprintf(log_fid, '%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%d,%.4f,%.4f,%.4f,%.4f,%.1f\n', ...
            t_plot, t_flight, acc_b(1), acc_b(2), acc_b(3), ...
            gyro_b(1), gyro_b(2), gyro_b(3), fsw_out.flight_mode, ...
            fsw_out.h_est, fsw_out.vz_est, fsw_out.h_pred, fsw_out.u_cmd, fsw_out.pwm_us);
    end

    addpoints(h_ax,   t_plot, acc_b(1));
    addpoints(h_vz,   t_plot, fsw_out.vz_est);
    addpoints(h_alt,  t_plot, fsw_out.h_est);
    addpoints(h_pred, t_plot, fsw_out.h_pred);

    if fsw_out.flight_mode == 4 && ~apogee_sent
        writeline(sp, "A"); % Light NodeMCU-32S onboard GPIO 2 LED
        fprintf(">>> APOGEE DETECTED at h_est = %.3f m, u_cmd = %.2f (PWM %.0f us) <<<\n", ...
            fsw_out.h_est, fsw_out.u_cmd, fsw_out.pwm_us);
        save_apogee_figure(fig, repo_root, run_stamp, t_plot, ax_handles);
        apogee_sent = true;

        if should_stop_on_apogee(STOP_ON_APOGEE)
            % Close serialport directly so hil_cleanup leaves ESP32 apogee LED ON
            delete(sp);
            fprintf("Apogee detected — stopped live HIL acquisition (figure remains open).\n");
            break;
        end
    end

    drawnow limitrate;
end

clear('cleanupObj');

%% Local Helper Functions
function [gnc, rocket, R_map] = configure_hil_overrides(gnc, rocket, bench_mode, flat_z_up)
    % Configure IMU-only KF and optional bench-scale state machine thresholds.
    gnc.kf_r_baro    = 1e12;
    gnc.altitude_pad = 0.0;

    if bench_mode
        rocket.t_burn          = 0.50; % Max boost duration before timeout (s)
        gnc.burnout_time_min   = 0.12; % Arm burnout detection after 120 ms of upward push
        gnc.burnout_acc_thresh = 5.5;  % Release/deceleration threshold (m/s^2)
        gnc.guard_delay_s      = 0.04; % 2 ticks (40 ms) coast guard delay
        gnc.min_control_vel_z  = 0.15; % Declare apogee/retract when vz <= 0.15 m/s
        gnc.apogee_detect_vel  = 0.15;
        gnc.target_apogee      = 0.60; % Bench target apogee (m)
    end

    if flat_z_up
        R_map = [0, 0, 1; 1, 0, 0; 0, 1, 0]; % Map board +Z -> nose-up +X
    else
        R_map = eye(3);
    end
end

function tf = should_stop_on_apogee(stop_flag)
    % Return logical flag controlling loop termination upon apogee detection.
    tf = logical(stop_flag);
end

function port_out = select_serial_port(avail_ports, port_name)
    % Choose explicit serial port or default to the last enumerated device.
    if strlength(string(port_name)) == 0
        port_out = avail_ports(end);
    else
        port_out = string(port_name);
    end
end

function [log_fid, csv_path] = open_hil_csv_log(save_enabled, repo_root, run_stamp)
    % Open a timestamped CSV telemetry log file in results/ when enabled.
    if ~save_enabled
        log_fid  = -1;
        csv_path = "";
        return;
    end
    results_dir = fullfile(repo_root, 'results');
    if ~exist(results_dir, 'dir')
        mkdir(results_dir);
    end
    csv_path = fullfile(results_dir, sprintf('live_hil_log_%s.csv', run_stamp));
    log_fid = fopen(csv_path, 'w');
    if log_fid > 0
        fprintf(log_fid, 't_wall_s,t_flight_s,ax_mps2,ay_mps2,az_mps2,gx_rps,gy_rps,gz_rps,flight_mode,h_est_m,vz_est_mps,h_pred_m,u_cmd,pwm_us\n');
    end
end

function save_apogee_figure(fig, repo_root, run_stamp, t_apogee, ax_handles)
    % Annotate apogee time, flush plot rendering, and export figure to results/.
    for k = 1:numel(ax_handles)
        xline(ax_handles(k), t_apogee, '--k', 'Apogee', ...
            'LineWidth', 1.2, 'HandleVisibility', 'off');
    end
    drawnow;

    results_dir = fullfile(repo_root, 'results');
    if ~exist(results_dir, 'dir')
        mkdir(results_dir);
    end
    png_path = fullfile(results_dir, sprintf('live_hil_apogee_%s.png', run_stamp));
    if exist('exportgraphics', 'file')
        exportgraphics(fig, png_path, 'Resolution', 150);
    else
        saveas(fig, png_path);
    end
    fprintf("Saved apogee figure to %s\n", png_path);
end

function [valid, t_esp, a_body, g_body] = parse_imu_packet(raw_line, R_map)
    % Parse and axis-align one CSV packet from esp32_lsm6ds3trc_telemetry.ino.
    valid  = false;
    t_esp  = 0.0;
    a_body = zeros(3, 1);
    g_body = zeros(3, 1);

    raw_line = strtrim(string(raw_line));
    if startsWith(raw_line, "ERR,")
        error('run_live_hil_apogee_test:ImuInitFailed', ...
            'ESP32 reported %s. Check 3V3/GND/SDA(21)/SCL(22) wiring.', raw_line);
    end
    if ~startsWith(raw_line, "IMU,")
        return;
    end

    vals = str2double(split(extractAfter(raw_line, "IMU,"), ","));
    if numel(vals) ~= 8 || vals(8) ~= 1 || any(~isfinite(vals))
        return;
    end

    valid  = true;
    t_esp  = vals(1);
    a_body = R_map * vals(2:4);
    g_body = R_map * vals(5:7);
end

function hil_cleanup(sp, log_fid, csv_path)
    % Release CSV handle and serialport cleanly on exit or interruption.
    if ~isempty(log_fid) && log_fid > 2 && ~isempty(fopen(log_fid))
        fclose(log_fid);
        if strlength(string(csv_path)) > 0
            fprintf("Saved live HIL CSV log to %s\n", csv_path);
        end
    end
    if ~isempty(sp) && isvalid(sp)
        try
            writeline(sp, "R");
        catch
        end
        delete(sp);
    end
end
