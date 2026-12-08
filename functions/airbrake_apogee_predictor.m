function [h_pred, h_pred_clean, h_pred_full, w_ff] = airbrake_apogee_predictor(h_curr, vz_curr, m_curr, rho_curr, rocket, airbrakes, design_type, u_cmd, target_apogee, vz_retract)
% AIRBRAKE_APOGEE_PREDICTOR High-precision 16-step RK4-in-velocity ballistic
% apogee predictor and exact nonlinear drag-inversion solver.
%
% Inputs:
%   h_curr        - Current altitude above sea level (m)
%   vz_curr       - Current vertical velocity (m/s)
%   m_curr        - Current rocket dry mass (kg)
%   rho_curr      - Current ambient air density (kg/m^3)
%   rocket        - Rocket parameters structure
%   airbrakes     - Airbrakes parameters structure
%   design_type   - 'design1_hinged' or 'design2_sliding'
%   u_cmd         - Current/candidate brake deployment fraction [0, 1]
%   target_apogee - (Optional) Target apogee MSL (m) to solve feedforward w_ff
%   vz_retract    - (Optional) Vertical velocity cutoff for retraction (m/s)
%
% Outputs:
%   h_pred        - Predicted apogee at deployment level u_cmd (m)
%   h_pred_clean  - Predicted apogee if airbrakes are completely closed (u=0)
%   h_pred_full   - Predicted apogee if airbrakes are completely open (u=1)
%   w_ff          - Normalized drag command w in [0, 1] solving h_pred(w) = target_apogee
%
% Physics Formulation:
%   Transforms the coast-phase vertical ODE from time domain t to velocity domain vz:
%     dh/dt  = vz
%     dvz/dt = -g - k_D(h, vz, u) * vz
%   => dh/dvz = -vz / (g + k_D(h, vz, u) * vz)
%   Integrates over exact fixed interval vz in [vz_curr, 0] via 16-step RK4,
%   incorporating full US Standard Atmosphere 1976 stratification, Mach
%   compressibility drag rise (Prandtl-Glauert / transonic / supersonic),
%   and terminal retraction below vz_retract.

if nargin < 10 || isempty(vz_retract)
    vz_retract = 6.0;
end

% If descending or effectively at apogee, predicted apogee is current altitude
if vz_curr <= 0.05
    g = 9.80665;
    dh_rem = max(0.0, vz_curr)^2 / (2.0 * g);
    h_pred       = h_curr + dh_rem;
    h_pred_clean = h_pred;
    h_pred_full  = h_pred;
    w_ff         = 0.0;
    return;
end

% Anchor ISA density profile to rho_curr at h_curr
[~, rho_isa_0] = isa_atmos_fast(h_curr);
if nargin >= 4 && ~isempty(rho_curr) && rho_curr > 0
    rho_scale = rho_curr / max(1e-6, rho_isa_0);
else
    rho_scale = 1.0;
end

% Drag increments for current u_cmd, clean (u=0), and full (u=1)
dCD_current = compute_delta_CD(u_cmd, design_type, rocket, airbrakes);
dCD_clean   = 0.0;
dCD_full    = compute_delta_CD(1.0, design_type, rocket, airbrakes);

% Integrate exact coast trajectories via 16-step RK4 in vz
h_pred       = integrate_coast_rk4(h_curr, vz_curr, m_curr, rho_scale, rocket, dCD_current, vz_retract);
h_pred_clean = integrate_coast_rk4(h_curr, vz_curr, m_curr, rho_scale, rocket, dCD_clean,   vz_retract);
h_pred_full  = integrate_coast_rk4(h_curr, vz_curr, m_curr, rho_scale, rocket, dCD_full,    vz_retract);

% Solve exact nonlinear feedforward normalized drag fraction w_ff in [0, 1]
w_ff = 0.0;
if nargin >= 9 && ~isempty(target_apogee) && nargout >= 4
    if h_pred_clean <= target_apogee
        w_ff = 0.0;
    elseif h_pred_full >= target_apogee || dCD_full <= 1e-9
        w_ff = 1.0;
    else
        % Illinois Regula-Falsi / Safeguarded Secant on monotone convex h_pred(w)
        w_lo = 0.0;
        f_lo = h_pred_clean - target_apogee; % > 0
        s_lo = f_lo;
        w_hi = 1.0;
        f_hi = h_pred_full - target_apogee;  % < 0
        s_hi = f_hi;
        prev_side = 0;
        
        for iter = 1:8
            % Secant step within bracket [w_lo, w_hi]
            denom = s_lo - s_hi;
            if abs(denom) < 1e-12
                w_mid = 0.5 * (w_lo + w_hi);
            else
                w_sec = w_lo + s_lo * (w_hi - w_lo) / denom;
                % Keep strictly inside bracket with 2% margin safeguard
                margin = 0.02 * (w_hi - w_lo);
                w_mid = max(w_lo + margin, min(w_hi - margin, w_sec));
            end
            
            h_mid = integrate_coast_rk4(h_curr, vz_curr, m_curr, rho_scale, rocket, w_mid * dCD_full, vz_retract);
            f_mid = h_mid - target_apogee;
            
            if abs(f_mid) < 1e-5
                w_lo = w_mid; f_lo = f_mid;
                w_hi = w_mid; f_hi = f_mid;
                break;
            elseif f_mid > 0.0
                w_lo = w_mid;
                f_lo = f_mid;
                s_lo = f_mid;
                if prev_side == 1
                    s_hi = 0.5 * s_hi; % Illinois anti-stagnation on repeated side
                else
                    s_hi = f_hi;
                end
                prev_side = 1;
            else
                w_hi = w_mid;
                f_hi = f_mid;
                s_hi = f_mid;
                if prev_side == -1
                    s_lo = 0.5 * s_lo; % Illinois anti-stagnation on repeated side
                else
                    s_lo = f_lo;
                end
                prev_side = -1;
            end
        end
        
        if abs(f_lo - f_hi) > 1e-12
            w_ff = max(0.0, min(1.0, w_lo + f_lo * (w_hi - w_lo) / (f_lo - f_hi)));
        else
            w_ff = 0.5 * (w_lo + w_hi);
        end
    end
end

end

%% Fast 16-Step RK4 Coast Integrator in Velocity Domain
function h_apogee = integrate_coast_rk4(h0, vz0, m, rho_scale, rocket, dCD_brake, vz_retract)
    N_steps = 16;
    dvz = -vz0 / N_steps;
    h  = h0;
    vz = vz0;
    A_ref = rocket.A_ref;
    CD0   = rocket.CD0_clean;
    
    for i = 1:N_steps
        k1 = dh_dvz_rhs(vz,              h,                 m, rho_scale, A_ref, CD0, dCD_brake, vz_retract);
        k2 = dh_dvz_rhs(vz + 0.5 * dvz,  h + 0.5 * dvz * k1, m, rho_scale, A_ref, CD0, dCD_brake, vz_retract);
        k3 = dh_dvz_rhs(vz + 0.5 * dvz,  h + 0.5 * dvz * k2, m, rho_scale, A_ref, CD0, dCD_brake, vz_retract);
        k4 = dh_dvz_rhs(vz + dvz,        h + dvz * k3,       m, rho_scale, A_ref, CD0, dCD_brake, vz_retract);
        
        h  = h + (dvz / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
        vz = vz + dvz;
    end
    h_apogee = h;
end

function dh_dvz = dh_dvz_rhs(vz, h, m, rho_scale, A_ref, CD0, dCD_brake, vz_retract)
    g = 9.80665;
    if vz <= 0.0
        dh_dvz = 0.0;
        return;
    end
    [a_sound, rho_isa] = isa_atmos_fast(h);
    rho = rho_scale * rho_isa;
    Mach = vz / a_sound;
    
    % Compressibility drag rise matching 6-DOF aerodynamics
    if Mach < 0.8
        CD_comp = CD0 / sqrt(max(0.1, 1.0 - Mach^2));
    elseif Mach <= 1.1
        CD_comp = CD0 * (1.0 + 2.2 * ((Mach - 0.8) / 0.3)^2);
    else
        CD_comp = CD0 * (1.6 / sqrt(max(0.1, Mach^2 - 1.0)));
    end
    
    if vz > vz_retract
        CD_tot = CD_comp + dCD_brake;
    else
        CD_tot = CD_comp;
    end
    
    k_D = (0.5 * rho * vz * A_ref * CD_tot) / m;
    dh_dvz = -vz / (g + k_D * vz);
end

function [a_sound, rho] = isa_atmos_fast(h)
    h_c = max(0.0, min(47000.0, h));
    if h_c <= 11000.0
        T = 288.15 - 0.0065 * h_c;
        P = 101325.0 * (T / 288.15)^5.255877;
    elseif h_c <= 20000.0
        T = 216.65;
        P = 22632.06 * exp(-9.80665 * (h_c - 11000.0) / (287.0531 * 216.65));
    else
        T = 216.65 + 0.001 * (h_c - 20000.0);
        P = 5474.889 * (T / 216.65)^(-9.80665 / (287.0531 * 0.001));
    end
    rho = P / (287.0531 * T);
    a_sound = sqrt(1.4 * 287.0531 * T);
end

function dCD = compute_delta_CD(u, design_type, rocket, airbrakes)
    u = max(0.0, min(1.0, u));
    A_ref = rocket.A_ref;
    
    switch lower(design_type)
        case 'design1_hinged'
            theta_rad = (u * airbrakes.design1.max_angle_deg) * (pi / 180.0);
            A_proj = airbrakes.design1.total_area * sin(theta_rad);
            CD_flap = airbrakes.design1.CD_flap_90 * (sin(theta_rad)^2);
            dCD = CD_flap * (A_proj / A_ref);
            
        case 'design2_sliding'
            if isfield(airbrakes.design2, 'total_area')
                A_total = airbrakes.design2.total_area;
            elseif isfield(airbrakes.design2, 'single_flap_max_area')
                A_total = airbrakes.num_flaps * airbrakes.design2.single_flap_max_area;
            elseif isfield(airbrakes.design2, 'single_area')
                A_total = airbrakes.num_flaps * airbrakes.design2.single_area;
            elseif isfield(airbrakes, 'single_area')
                A_total = airbrakes.num_flaps * airbrakes.single_area;
            else
                A_total = airbrakes.num_flaps * 0.00064516;
            end
            A_proj = A_total * u;
            CD_plate = airbrakes.design2.CD_plate;
            dCD = CD_plate * (A_proj / A_ref);
            
        otherwise
            dCD = 0.0;
    end
end
