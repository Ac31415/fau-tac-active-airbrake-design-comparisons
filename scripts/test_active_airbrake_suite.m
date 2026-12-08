%% test_active_airbrake_suite.m
% Automated test and verification suite for 6-DOF Active Airbrake Simulation.
% Tests parameter loading, standalone 6-DOF engine, apogee targeting accuracy,
% variable sliding speeds, and Simulink model compilation and simulation.
%
% Copyright (c) 2026 Aerospace Systems Laboratory

clear; clc;
fprintf('=========================================================================\n');
fprintf('   RUNNING 6-DOF ACTIVE AIRBRAKE SIMULATION TEST SUITE                  \n');
fprintf('=========================================================================\n\n');

proj_root = fileparts(fileparts(mfilename('fullpath')));
if isempty(proj_root), proj_root = pwd; end
addpath(fullfile(proj_root, 'scripts'));
addpath(fullfile(proj_root, 'functions'));
addpath(fullfile(proj_root, 'models'));

test_results = struct('name', {}, 'passed', {}, 'details', {});

%% Test 1: Parameter Initialization
try
    init_airbrake_params;
    assert(exist('sim_params', 'var') && exist('rocket', 'var') && ...
           exist('airbrakes', 'var') && exist('electronics', 'var') && exist('gnc', 'var'), ...
           'Master structs not found');
    test_results(end+1) = struct('name', 'Parameter Initialization', 'passed', true, ...
        'details', sprintf('Target: %d m, Liftoff Mass: %.2f kg', gnc.target_apogee, rocket.m_liftoff));
    fprintf(' [PASS] Test 1: Parameter Initialization\n');
catch ME
    test_results(end+1) = struct('name', 'Parameter Initialization', 'passed', false, 'details', ME.message);
    fprintf(' [FAIL] Test 1: Parameter Initialization (%s)\n', ME.message);
end

%% Test 2: Apogee Predictor Convergence & Drag Inversion
try
    % Test 16-step RK4 predictor & secant drag-inversion solver at h = 1500m, vz = 250 m/s
    h_test = 1500; vz_test = 250; m_test = rocket.m_dry; rho_test = 1.05;
    [~, h_clean, h_full] = airbrake_apogee_predictor(h_test, vz_test, m_test, rho_test, rocket, airbrakes, 'design2_sliding', 0.5);
    h_mid_tgt = 0.5 * (h_clean + h_full);
    [h_pred, ~, ~, w_ff] = airbrake_apogee_predictor(h_test, vz_test, m_test, rho_test, rocket, airbrakes, 'design2_sliding', 0.5, h_mid_tgt, gnc.min_control_vel_z);
    [h_inv_chk, ~, ~] = airbrake_apogee_predictor(h_test, vz_test, m_test, rho_test, rocket, airbrakes, 'design2_sliding', w_ff, h_mid_tgt, gnc.min_control_vel_z);
    assert(h_clean > h_pred && h_pred > h_full, 'Predictor drag ordering violated');
    assert(abs(h_inv_chk - h_mid_tgt) < 1e-2, sprintf('Drag inversion error: %.4f m', abs(h_inv_chk - h_mid_tgt)));
    test_results(end+1) = struct('name', 'Apogee Predictor & Inversion', 'passed', true, ...
        'details', sprintf('Clean: %.1f m, Full: %.1f m, InvErr: %.4f m', h_clean, h_full, abs(h_inv_chk - h_mid_tgt)));
    fprintf(' [PASS] Test 2: Apogee Predictor & Drag-Inversion Consistency\n');
catch ME
    test_results(end+1) = struct('name', 'Apogee Predictor & Inversion', 'passed', false, 'details', ME.message);
    fprintf(' [FAIL] Test 2: Apogee Predictor & Drag-Inversion Consistency (%s)\n', ME.message);
end

%% Test 3: Standalone 6-DOF Simulator (Design 1 - Hinged Flap, < 1.0 m Error)
try
    sim_d1 = rocket_6dof_simulator('design1_hinged', true);
    err_d1 = abs(sim_d1.h_apogee - sim_d1.target_apogee);
    assert(err_d1 < 1.0, sprintf('Design 1 apogee error exceeds 1.0 m: %.3f m', err_d1));
    test_results(end+1) = struct('name', '6-DOF Engine (Design 1)', 'passed', true, ...
        'details', sprintf('Apogee: %.2f m (Error: %+.3f m < 1.0 m)', sim_d1.h_apogee, sim_d1.apogee_error));
    fprintf(' [PASS] Test 3: 6-DOF Engine Design 1 (Hinged Flaps, < 1.0 m Error)\n');
catch ME
    test_results(end+1) = struct('name', '6-DOF Engine (Design 1)', 'passed', false, 'details', ME.message);
    fprintf(' [FAIL] Test 3: 6-DOF Engine Design 1 (%s)\n', ME.message);
end

%% Test 4: Standalone 6-DOF Simulator (Design 2 - Nominal/Fast/Slow Sliding Flaps, < 1.0 m Error)
try
    sim_d2_nom  = rocket_6dof_simulator('design2_sliding', true, 0.032);
    sim_d2_fast = rocket_6dof_simulator('design2_sliding', true, 0.045);
    sim_d2_slow = rocket_6dof_simulator('design2_sliding', true, 0.016);
    err_nom  = abs(sim_d2_nom.apogee_error);
    err_fast = abs(sim_d2_fast.apogee_error);
    err_slow = abs(sim_d2_slow.apogee_error);
    assert(err_nom < 1.0 && err_fast < 1.0 && err_slow < 1.0, ...
        sprintf('Design 2 apogee error exceeds 1.0 m (Nom: %.3f, Fast: %.3f, Slow: %.3f m)', err_nom, err_fast, err_slow));
    test_results(end+1) = struct('name', '6-DOF Engine (Design 2 All)', 'passed', true, ...
        'details', sprintf('32mm/s:%+.2fm, 45mm/s:%+.2fm, 16mm/s:%+.2fm', ...
        sim_d2_nom.apogee_error, sim_d2_fast.apogee_error, sim_d2_slow.apogee_error));
    fprintf(' [PASS] Test 4: 6-DOF Engine Design 2 (32, 45, 16 mm/s, All < 1.0 m Error)\n');
catch ME
    test_results(end+1) = struct('name', '6-DOF Engine (Design 2 All)', 'passed', false, 'details', ME.message);
    fprintf(' [FAIL] Test 4: 6-DOF Engine Design 2 (%s)\n', ME.message);
end

%% Test 5: Simulink Model Simulation (Design 1 & Design 2, < 1.0 m Error)
try
    model_name = 'Rocket_Active_Airbrake_6DOF';
    if ~bdIsLoaded(model_name)
        load_system(model_name);
    end
    
    % Test Design 1
    set_param([model_name, '/Design_Mode_Select'], 'Value', '1');
    sim_out1 = sim(model_name);
    alt_out1 = sim_out1.yout{1}.Values.Data;
    max_alt1 = max(alt_out1);
    err_slx1 = max_alt1 - gnc.target_apogee;
    
    % Test Design 2
    set_param([model_name, '/Design_Mode_Select'], 'Value', '2');
    sim_out2 = sim(model_name);
    alt_out2 = sim_out2.yout{1}.Values.Data;
    max_alt2 = max(alt_out2);
    err_slx2 = max_alt2 - gnc.target_apogee;
    
    % Reset to masked selector expression
    set_param([model_name, '/Design_Mode_Select'], 'Value', 'val_internal');
    save_system(model_name);
    
    assert(abs(err_slx1) < 1.0 && abs(err_slx2) < 1.0, ...
        sprintf('Simulink apogee error exceeds 1.0 m (D1: %+.3f m, D2: %+.3f m)', err_slx1, err_slx2));
    
    test_results(end+1) = struct('name', 'Simulink Model Execution', 'passed', true, ...
        'details', sprintf('D1: %.2f m (%+.3f m), D2: %.2f m (%+.3f m)', max_alt1, err_slx1, max_alt2, err_slx2));
    fprintf(' [PASS] Test 5: Simulink Model Execution (Both Designs < 1.0 m Error)\n');
catch ME
    test_results(end+1) = struct('name', 'Simulink Model Execution', 'passed', false, 'details', ME.message);
    fprintf(' [FAIL] Test 5: Simulink Model Execution (%s)\n', ME.message);
end

%% Print Summary
fprintf('\n=========================================================================\n');
fprintf('                           TEST SUITE SUMMARY                            \n');
fprintf('=========================================================================\n');
all_passed = true;
for i = 1:length(test_results)
    tr = test_results(i);
    status = 'PASS';
    if ~tr.passed
        status = 'FAIL';
        all_passed = false;
    end
    fprintf(' [%s] %-28s : %s\n', status, tr.name, tr.details);
end
fprintf('=========================================================================\n');
if all_passed
    fprintf('==> ALL TESTS PASSED! Simulation suite is fully verified and ready.\n\n');
else
    fprintf('==> SOME TESTS FAILED. Review errors above.\n\n');
end
