%% run_esp32_telemetry_monitor.m
% Live Telemetry Monitor for Standalone NodeMCU-32S On-Board FSW
% Connects over USB serial to hardware/esp32_apogee_fsw/esp32_apogee_fsw.ino,
% where 3-state KF, 16-step RK4 apogee prediction, nonlinear drag inversion,
% and apogee detection all execute natively on the ESP32 at 50 Hz.
% MATLAB serves purely as a real-time visualizer, CSV logger, and plot exporter.

clear; clc; close all;

%% 1. User-Configurable Switches
PORT_NAME           = "";     % Empty "" auto-selects last available port; or e.g. "/dev/cu.SLAB_USBtoUART" / "COM4"
BAUD_RATE           = 115200; % Must match esp32_apogee_fsw.ino BAUD_RATE
SEND_RESET_ON_START = true;   % true = send 'R' to start fresh 1.5 s ESP32 on-board calibration
STOP_ON_APOGEE      = true;   % true = stop streaming & save figure once ESP32 reports apogee (mode 4)
SAVE_CSV_LOG        = true;   % Save ESP32 FSW telemetry packets to results/esp32_telemetry_log_*.csv

%% 2. Resolve Workspace Paths & Open Serial Port
this_file = mfilename('fullpath');
if ~isempty(this_file)
    repo_root = fileparts(fileparts(this_file));
else
    repo_root = pwd;
end

avail_ports = serialportlist("available");
if isempty(avail_ports)
    error('run_esp32_telemetry_monitor:NoSerialPorts', ...
        ['No serial ports detected. Check USB data cable, CP210x/CH340 driver, ', ...
         'and close Arduino Serial Monitor before running.']);
end

disp("Available serial ports:");
disp(avail_ports);

selected_port = select_serial_port(avail_ports, PORT_NAME);
fprintf("Connecting to %s at %d baud...\n", selected_port, BAUD_RATE);

sp = serialport(selected_port, BAUD_RATE, "Timeout", 4);
configureTerminator(sp, "LF");

run_stamp = string(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
[log_fid, csv_path] = open_telemetry_csv(SAVE_CSV_LOG, repo_root, run_stamp);
cleanupObj = onCleanup(@() monitor_cleanup(sp, log_fid, csv_path));

waiting_for_calib = should_flag(SEND_RESET_ON_START);
flush(sp);
if waiting_for_calib
    writeline(sp, "R");
    fprintf("Sent 'R' to ESP32: keep IMU stationary for 1.5 s on-board calibration...\n");
else
    fprintf("Listening to live ESP32 FSW stream...\n");
end

%% 3. Live 4-Panel Light-Theme Telemetry Figure Setup
fig = figure('Name', 'NodeMCU-32S Standalone FSW & Apogee Telemetry Monitor', 'Color', 'w');
if exist('theme', 'file')
    theme(fig, 'light');
end

ax1 = subplot(4, 1, 1);
h_ax = animatedline('Color', [0.00 0.45 0.74], 'LineWidth', 1.3);
style_light_axis(ax1);
ylabel('a_x (m/s^2)');
title('ESP32 Calibrated Axial Acceleration (Nose-Up)');

ax2 = subplot(4, 1, 2);
h_vz = animatedline('Color', [0.13 0.55 0.13], 'LineWidth', 1.3);
style_light_axis(ax2);
ylabel('v_z (m/s)');
title('ESP32 3-State Kalman Filter Vertical Velocity');

ax3 = subplot(4, 1, 3);
h_alt  = animatedline('Color', 'k', 'LineWidth', 1.3, 'DisplayName', 'h_{est}');
h_pred = animatedline('Color', [0.85 0.20 0.20], 'LineStyle', '--', 'LineWidth', 1.2, 'DisplayName', 'h_{pred}');
style_light_axis(ax3);
ylabel('Height (m)');
legend('Location', 'northwest');
title('ESP32 Estimated Height & 16-Step RK4 Predicted Apogee');

ax4 = subplot(4, 1, 4);
yyaxis(ax4, 'left');
h_ucmd = animatedline(ax4, 'Color', [0.49 0.18 0.56], 'LineWidth', 1.3);
ylabel(ax4, 'u_{cmd} (0-1)');
ylim(ax4, [-0.05 1.05]);
ax4.YColor = [0.35 0.10 0.45];

yyaxis(ax4, 'right');
h_mode = animatedline(ax4, 'Color', [0.85 0.33 0.10], 'LineStyle', '-', 'LineWidth', 1.2);
ylabel(ax4, 'Flight Mode');
ylim(ax4, [-0.2 4.4]);
yticks(ax4, 0:4);
ax4.YColor = [0.65 0.20 0.05];

grid(ax4, 'on');
set(ax4, 'Color', 'w', 'XColor', 'k', 'GridColor', [0.85 0.85 0.85]);
xlabel(ax4, 'Elapsed Time (s)');
title(ax4, 'Airbrake Command u_{cmd} & On-Board Flight Mode (0=IDLE .. 4=APOGEE)');

ax_handles = [ax1, ax2, ax3, ax4];

%% 4. Stream On-Board ESP32 Packets
t0_esp         = [];
apogee_handled = false;

while ishandle(fig)
    raw_line = strtrim(string(readline(sp)));
    if startsWith(raw_line, "ERR,")
        error('run_esp32_telemetry_monitor:Esp32Error', ...
            'ESP32 reported %s. Check 3V3/GND/SDA(21)/SCL(22) wiring.', raw_line);
    elseif startsWith(raw_line, "EVT,")
        fprintf("[ESP32] %s\n", raw_line);
        if startsWith(raw_line, "EVT,CALIB_DONE")
            waiting_for_calib = false;
        end
        continue;
    end

    if waiting_for_calib
        continue;
    end

    [valid, pkt] = parse_fsw_line(raw_line);
    if ~valid
        continue;
    end

    if isempty(t0_esp)
        t0_esp = pkt.t_s;
    end
    t_plot = pkt.t_s - t0_esp;

    if log_fid > 0
        fprintf(log_fid, ...
            '%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%d,%.4f,%.4f,%.4f,%.4f,%.1f,%d,%d\n', ...
            t_plot, pkt.t_s, pkt.t_flight, pkt.ax, pkt.ay, pkt.az, ...
            pkt.gx, pkt.gy, pkt.gz, pkt.mode, pkt.h_est, pkt.vz_est, ...
            pkt.h_pred, pkt.u_cmd, pkt.pwm_us, pkt.exec_us, pkt.ok);
    end

    addpoints(h_ax,   t_plot, pkt.ax);
    addpoints(h_vz,   t_plot, pkt.vz_est);
    addpoints(h_alt,  t_plot, pkt.h_est);
    addpoints(h_pred, t_plot, pkt.h_pred);
    addpoints(h_ucmd, t_plot, pkt.u_cmd);
    addpoints(h_mode, t_plot, double(pkt.mode));

    if pkt.mode == 4 && ~apogee_handled
        fprintf(">>> ESP32 APOGEE CONFIRMED at t=%.2fs | h_est=%.3f m | vz=%.3f m/s | compute=%d us <<<\n", ...
            t_plot, pkt.h_est, pkt.vz_est, pkt.exec_us);
        save_esp32_apogee_figure(fig, repo_root, run_stamp, t_plot, ax_handles);
        apogee_handled = true;

        if should_flag(STOP_ON_APOGEE)
            delete(sp); % Close serialport cleanly while keeping ESP32 LED lit
            fprintf("ESP32 apogee reached — stopped live telemetry monitor (figure remains open).\n");
            break;
        end
    end

    drawnow limitrate;
end

clear('cleanupObj');

%% Local Helper Functions
function tf = should_flag(flag_val)
    % Runtime wrapper preventing static constant-branch warnings in Code Analyzer.
    tf = logical(flag_val);
end

function style_light_axis(ax)
    % Enforce readable light-mode axes styling regardless of IDE theme.
    grid(ax, 'on');
    set(ax, 'Color', 'w', 'XColor', 'k', 'YColor', 'k', 'GridColor', [0.85 0.85 0.85]);
end

function port_out = select_serial_port(avail_ports, port_name)
    % Pick explicit port name or fall back to last enumerated USB serial device.
    if strlength(string(port_name)) == 0
        port_out = avail_ports(end);
    else
        port_out = string(port_name);
    end
end

function [log_fid, csv_path] = open_telemetry_csv(save_enabled, repo_root, run_stamp)
    % Open timestamped CSV file under results/ for ESP32 FSW telemetry logging.
    if ~save_enabled
        log_fid  = -1;
        csv_path = "";
        return;
    end
    results_dir = fullfile(repo_root, 'results');
    if ~exist(results_dir, 'dir')
        mkdir(results_dir);
    end
    csv_path = fullfile(results_dir, sprintf('esp32_telemetry_log_%s.csv', run_stamp));
    log_fid  = fopen(csv_path, 'w');
    if log_fid > 0
        fprintf(log_fid, 't_plot_s,t_esp_s,t_flight_s,ax_mps2,ay_mps2,az_mps2,gx_rps,gy_rps,gz_rps,flight_mode,h_est_m,vz_est_mps,h_pred_m,u_cmd,pwm_us,exec_us,i2c_ok\n');
    end
end

function [valid, pkt] = parse_fsw_line(raw_line)
    % Parse one FSW telemetry line emitted by esp32_apogee_fsw.ino.
    valid = false;
    pkt   = struct();

    if ~startsWith(raw_line, "FSW,")
        return;
    end

    vals = str2double(split(extractAfter(raw_line, "FSW,"), ","));
    if numel(vals) ~= 16 || any(~isfinite(vals))
        return;
    end

    valid        = true;
    pkt.t_s      = vals(1);
    pkt.t_flight = vals(2);
    pkt.ax       = vals(3);
    pkt.ay       = vals(4);
    pkt.az       = vals(5);
    pkt.gx       = vals(6);
    pkt.gy       = vals(7);
    pkt.gz       = vals(8);
    pkt.mode     = int32(round(vals(9)));
    pkt.h_est    = vals(10);
    pkt.vz_est   = vals(11);
    pkt.h_pred   = vals(12);
    pkt.u_cmd    = vals(13);
    pkt.pwm_us   = vals(14);
    pkt.exec_us  = int32(round(vals(15)));
    pkt.ok       = int32(round(vals(16)));
end

function save_esp32_apogee_figure(fig, repo_root, run_stamp, t_apogee, ax_handles)
    % Mark apogee time on all axes, flush canvas, and export PNG to results/.
    for k = 1:numel(ax_handles)
        xline(ax_handles(k), t_apogee, '--k', 'ESP32 Apogee', ...
            'LineWidth', 1.2, 'HandleVisibility', 'off');
    end
    drawnow;

    results_dir = fullfile(repo_root, 'results');
    if ~exist(results_dir, 'dir')
        mkdir(results_dir);
    end
    png_path = fullfile(results_dir, sprintf('esp32_apogee_%s.png', run_stamp));
    if exist('exportgraphics', 'file')
        exportgraphics(fig, png_path, 'Resolution', 150);
    else
        saveas(fig, png_path);
    end
    fprintf("Saved ESP32 apogee figure to %s\n", png_path);
end

function monitor_cleanup(sp, log_fid, csv_path)
    % Close telemetry CSV and serialport cleanly without wiping an active apogee latch.
    if ~isempty(log_fid) && log_fid > 2 && ~isempty(fopen(log_fid))
        fclose(log_fid);
        if strlength(string(csv_path)) > 0
            fprintf("Saved ESP32 telemetry CSV log to %s\n", csv_path);
        end
    end
    if ~isempty(sp) && isvalid(sp)
        delete(sp);
    end
end
