#include "airbrake_gnc_core.h"

#include <algorithm>
#include <cmath>

namespace tac_gnc {

namespace {

constexpr double kPi      = 3.14159265358979323846;
constexpr double kGravity = 9.80665;
constexpr double kDtFsw   = 0.020; // 50 Hz execution period

inline double clampVal(double x, double lo, double hi) {
    return std::max(lo, std::min(hi, x));
}

inline double fastTropospherePower(double x) {
    // Evaluates x^5.255877 = x^5 * exp(0.255877 * ln(x)) in pure double multiplications,
    // avoiding slow software std::pow() inside ESP32 RK4 loops (< 2.1e-10 relative error).
    const double w    = (x - 1.0) / (x + 1.0);
    const double w2   = w * w;
    const double ln_x = 2.0 * w * (1.0 + w2 * ((1.0 / 3.0) + w2 * ((1.0 / 5.0)
                          + w2 * ((1.0 / 7.0) + w2 * (1.0 / 9.0)))));
    const double e     = 0.255877 * ln_x;
    const double exp_e = 1.0 + e * (1.0 + e * (0.5 + e * ((1.0 / 6.0)
                         + e * ((1.0 / 24.0) + e * (1.0 / 120.0)))));
    const double x2    = x * x;
    return (x2 * x2 * x) * exp_e;
}

double computeDeltaCd(
    double u,
    AirbrakeDesign design_type,
    const RocketParams& rocket,
    const AirbrakeParams& airbrakes)
{
    const double u_c   = clampVal(u, 0.0, 1.0);
    const double A_ref = rocket.A_ref;

    if (design_type == AirbrakeDesign::Design1Hinged) {
        const double theta_rad = (u_c * airbrakes.d1_max_angle_deg) * (kPi / 180.0);
        const double s_th      = std::sin(theta_rad);
        const double A_proj    = airbrakes.d1_total_area * s_th;
        const double CD_flap   = airbrakes.d1_CD_flap_90 * (s_th * s_th);
        return CD_flap * (A_proj / A_ref);
    }

    const double A_total = airbrakes.d2_total_area > 0.0
        ? airbrakes.d2_total_area
        : static_cast<double>(airbrakes.num_flaps) * airbrakes.d2_single_flap_max_area;
    const double A_proj = A_total * u_c;
    return airbrakes.d2_CD_plate * (A_proj / A_ref);
}

double dhDvzRhs(
    double vz,
    double h,
    double m,
    double rho_scale,
    double A_ref,
    double CD0,
    double dCD_brake,
    double vz_retract)
{
    if (vz <= 0.0) {
        return 0.0;
    }
    double a_sound = 0.0;
    double rho_isa = 0.0;
    isaAtmosFast(h, a_sound, rho_isa);
    const double rho  = rho_scale * rho_isa;
    const double Mach = vz / a_sound;

    double CD_comp = 0.0;
    if (Mach < 0.8) {
        CD_comp = CD0 / std::sqrt(std::max(0.1, 1.0 - Mach * Mach));
    } else if (Mach <= 1.1) {
        const double t_m = (Mach - 0.8) / 0.3;
        CD_comp = CD0 * (1.0 + 2.2 * t_m * t_m);
    } else {
        CD_comp = CD0 * (1.6 / std::sqrt(std::max(0.1, Mach * Mach - 1.0)));
    }

    const double CD_tot = (vz > vz_retract) ? (CD_comp + dCD_brake) : CD_comp;
    const double k_D    = (0.5 * rho * vz * A_ref * CD_tot) / m;
    return -vz / (kGravity + k_D * vz);
}

double integrateCoastRk4(
    double h0,
    double vz0,
    double m,
    double rho_scale,
    const RocketParams& rocket,
    double dCD_brake,
    double vz_retract)
{
    constexpr int kSteps = 16;
    const double dvz   = -vz0 / static_cast<double>(kSteps);
    double h           = h0;
    double vz          = vz0;
    const double A_ref = rocket.A_ref;
    const double CD0   = rocket.CD0_clean;

    for (int i = 0; i < kSteps; ++i) {
        const double k1 = dhDvzRhs(vz,             h,                  m, rho_scale, A_ref, CD0, dCD_brake, vz_retract);
        const double k2 = dhDvzRhs(vz + 0.5 * dvz, h + 0.5 * dvz * k1, m, rho_scale, A_ref, CD0, dCD_brake, vz_retract);
        const double k3 = dhDvzRhs(vz + 0.5 * dvz, h + 0.5 * dvz * k2, m, rho_scale, A_ref, CD0, dCD_brake, vz_retract);
        const double k4 = dhDvzRhs(vz + dvz,       h + dvz * k3,       m, rho_scale, A_ref, CD0, dCD_brake, vz_retract);

        h  += (dvz / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
        vz += dvz;
    }
    return h;
}

} // namespace

void makeDefaultTacRocketParams(RocketParams& rocket, AirbrakeParams& airbrakes, GncParams& gnc) {
    // Active FAU TAC sounding rocket configuration from scripts/init_airbrake_params.m
    rocket.diameter  = 0.157;
    rocket.A_ref     = 0.25 * kPi * rocket.diameter * rocket.diameter;
    rocket.m_dry     = 18.280;
    rocket.t_burn    = 3.88;
    rocket.CD0_clean = 0.078;

    airbrakes.num_flaps               = 4;
    airbrakes.d1_flap_width           = 0.038;
    airbrakes.d1_flap_length          = 0.060;
    airbrakes.d1_max_angle_deg        = 90.0;
    airbrakes.d1_total_area           = airbrakes.num_flaps * airbrakes.d1_flap_width * airbrakes.d1_flap_length;
    airbrakes.d1_CD_flap_90           = 1.25;
    airbrakes.d1_r_cp_flap            = 0.028;
    airbrakes.d1_link_ratio           = 1.25;
    airbrakes.d2_single_flap_max_area = 0.002303221;
    airbrakes.d2_total_area           = airbrakes.num_flaps * airbrakes.d2_single_flap_max_area;
    airbrakes.d2_CD_plate             = 1.28;
    airbrakes.d2_mu_rail              = 0.20;
    airbrakes.d2_rail_preload         = 2.0;
    airbrakes.d2_has_max_stroke       = false;
    airbrakes.d2_max_stroke           = 0.035;

    gnc.target_apogee      = 5000.0;
    gnc.altitude_pad       = 890.0;
    gnc.has_altitude_pad   = true;
    gnc.burnout_acc_thresh = -5.0;
    gnc.burnout_time_min   = 2.80;
    gnc.guard_delay_s      = 0.20;
    gnc.min_control_vel_z  = 6.0;
    gnc.apogee_detect_vel  = 2.0;
    gnc.kf_q_acc           = 2.5;
    gnc.kf_r_baro          = 0.12 * 0.12;

    gnc.servo.wn                = 52.0;
    gnc.servo.zeta              = 0.72;
    gnc.servo.no_load_speed_dps = 750.0;
    gnc.servo.stall_torque      = 1.47;
    gnc.servo.deadband_deg      = 0.25;

    gnc.linear_actuator.max_speed_nominal = 0.032;
    gnc.linear_actuator.stroke_m          = 0.035;
    gnc.linear_actuator.stall_force       = 50.0;
    gnc.linear_actuator.tau               = 0.030;

    gnc.pid.Kp            = 0.0006;
    gnc.pid.Ki            = 0.00015;
    gnc.pid.Kd            = 0.0;
    gnc.pid.N_filter      = 15.0;
    gnc.pid.out_min       = 0.0;
    gnc.pid.out_max       = 1.0;
    gnc.pid.slew_rate_lim = 5.0;
}

void applyBenchOverrides(RocketParams& rocket, GncParams& gnc) {
    // Matches scripts/run_live_hil_apogee_test.m BENCH_MODE = true
    gnc.kf_r_baro          = 1e12;
    gnc.altitude_pad       = 0.0;
    gnc.has_altitude_pad   = true;
    rocket.t_burn          = 0.50;
    gnc.burnout_time_min   = 0.12;
    gnc.burnout_acc_thresh = 5.5;
    gnc.guard_delay_s      = 0.04;
    gnc.min_control_vel_z  = 0.15;
    gnc.apogee_detect_vel  = 0.15;
    gnc.target_apogee      = 0.60;
}

void isaAtmosFast(double h, double& a_sound, double& rho) {
    const double h_c = clampVal(h, 0.0, 47000.0);
    double T = 0.0;
    double P = 0.0;
    if (h_c <= 11000.0) {
        T = 288.15 - 0.0065 * h_c;
        P = 101325.0 * fastTropospherePower(T / 288.15);
    } else if (h_c <= 20000.0) {
        T = 216.65;
        P = 22632.06 * std::exp(-kGravity * (h_c - 11000.0) / (287.0531 * 216.65));
    } else {
        T = 216.65 + 0.001 * (h_c - 20000.0);
        P = 5474.889 * std::pow(T / 216.65, -kGravity / (287.0531 * 0.001));
    }
    rho     = P / (287.0531 * T);
    a_sound = std::sqrt(1.4 * 287.0531 * T);
}

double isaDensityFast(double h) {
    const double h_c = clampVal(h, 0.0, 47000.0);
    constexpr double R_isa = 287.0531;
    double T = 0.0;
    double P = 0.0;
    if (h_c <= 11000.0) {
        T = 288.15 - 0.0065 * h_c;
        P = 101325.0 * fastTropospherePower(T / 288.15);
    } else if (h_c <= 20000.0) {
        T = 216.65;
        P = 22632.06 * std::exp(-kGravity * (h_c - 11000.0) / (R_isa * 216.65));
    } else {
        T = 216.65 + 0.001 * (h_c - 20000.0);
        P = 5474.889 * std::pow(T / 216.65, -kGravity / (R_isa * 0.001));
    }
    return P / (R_isa * T);
}

double predictApogeeCleanRk4(
    double h_curr,
    double vz_curr,
    double m_curr,
    double rho_curr,
    const RocketParams& rocket,
    double vz_retract)
{
    if (vz_curr <= 0.05) {
        const double v_pos = std::max(0.0, vz_curr);
        return h_curr + (v_pos * v_pos) / (2.0 * kGravity);
    }
    double a_isa_0   = 0.0;
    double rho_isa_0 = 0.0;
    isaAtmosFast(h_curr, a_isa_0, rho_isa_0);
    const double rho_scale = (rho_curr > 0.0) ? (rho_curr / std::max(1e-6, rho_isa_0)) : 1.0;
    return integrateCoastRk4(h_curr, vz_curr, m_curr, rho_scale, rocket, 0.0, vz_retract);
}

ApogeePrediction predictApogeeAndDragInversion(
    double h_curr,
    double vz_curr,
    double m_curr,
    double rho_curr,
    const RocketParams& rocket,
    const AirbrakeParams& airbrakes,
    AirbrakeDesign design_type,
    double u_cmd,
    double target_apogee,
    double vz_retract)
{
    ApogeePrediction out{};

    if (vz_curr <= 0.05) {
        const double v_pos  = std::max(0.0, vz_curr);
        const double dh_rem = (v_pos * v_pos) / (2.0 * kGravity);
        out.h_pred          = h_curr + dh_rem;
        out.h_pred_clean    = out.h_pred;
        out.h_pred_full     = out.h_pred;
        out.w_ff            = 0.0;
        return out;
    }

    double a_isa_0   = 0.0;
    double rho_isa_0 = 0.0;
    isaAtmosFast(h_curr, a_isa_0, rho_isa_0);
    const double rho_scale = (rho_curr > 0.0) ? (rho_curr / std::max(1e-6, rho_isa_0)) : 1.0;

    const double dCD_current = computeDeltaCd(u_cmd, design_type, rocket, airbrakes);
    const double dCD_clean   = 0.0;
    const double dCD_full    = computeDeltaCd(1.0, design_type, rocket, airbrakes);

    out.h_pred       = integrateCoastRk4(h_curr, vz_curr, m_curr, rho_scale, rocket, dCD_current, vz_retract);
    out.h_pred_clean = integrateCoastRk4(h_curr, vz_curr, m_curr, rho_scale, rocket, dCD_clean,   vz_retract);
    out.h_pred_full  = integrateCoastRk4(h_curr, vz_curr, m_curr, rho_scale, rocket, dCD_full,    vz_retract);

    if (out.h_pred_clean <= target_apogee) {
        out.w_ff = 0.0;
    } else if (out.h_pred_full >= target_apogee || dCD_full <= 1e-9) {
        out.w_ff = 1.0;
    } else {
        double w_lo     = 0.0;
        double f_lo     = out.h_pred_clean - target_apogee;
        double s_lo     = f_lo;
        double w_hi     = 1.0;
        double f_hi     = out.h_pred_full - target_apogee;
        double s_hi     = f_hi;
        int    prev_side = 0;

        for (int iter = 0; iter < 8; ++iter) {
            const double denom = s_lo - s_hi;
            double w_mid = 0.0;
            if (std::abs(denom) < 1e-12) {
                w_mid = 0.5 * (w_lo + w_hi);
            } else {
                const double w_sec  = w_lo + s_lo * (w_hi - w_lo) / denom;
                const double margin = 0.02 * (w_hi - w_lo);
                w_mid = clampVal(w_sec, w_lo + margin, w_hi - margin);
            }

            const double h_mid = integrateCoastRk4(h_curr, vz_curr, m_curr, rho_scale, rocket, w_mid * dCD_full, vz_retract);
            const double f_mid = h_mid - target_apogee;

            if (std::abs(f_mid) < 1e-5) {
                w_lo = w_mid; f_lo = f_mid;
                w_hi = w_mid; f_hi = f_mid;
                break;
            } else if (f_mid > 0.0) {
                w_lo = w_mid;
                f_lo = f_mid;
                s_lo = f_mid;
                if (prev_side == 1) {
                    s_hi *= 0.5;
                } else {
                    s_hi = f_hi;
                }
                prev_side = 1;
            } else {
                w_hi = w_mid;
                f_hi = f_mid;
                s_hi = f_mid;
                if (prev_side == -1) {
                    s_lo *= 0.5;
                } else {
                    s_lo = f_lo;
                }
                prev_side = -1;
            }
        }

        if (std::abs(f_lo - f_hi) > 1e-12) {
            out.w_ff = clampVal(w_lo + f_lo * (w_hi - w_lo) / (f_lo - f_hi), 0.0, 1.0);
        } else {
            out.w_ff = 0.5 * (w_lo + w_hi);
        }
    }

    return out;
}

void updateActuatorObserver(
    double act_state[2],
    double& u_act_est,
    double cmd_frac,
    AirbrakeDesign design_type,
    double q_inf_est,
    const GncParams& gnc,
    const AirbrakeParams& airbrakes,
    double dt_fsw)
{
    constexpr int kSub = 10;
    const double dt_sub = dt_fsw / static_cast<double>(kSub);
    const double cmd    = clampVal(cmd_frac, 0.0, 1.0);

    if (design_type == AirbrakeDesign::Design1Hinged) {
        const double wn           = gnc.servo.wn;
        const double zeta         = gnc.servo.zeta;
        const double omega_max    = gnc.servo.no_load_speed_dps * (kPi / 180.0);
        const double stall_torque = gnc.servo.stall_torque;
        const double deadband_rad = gnc.servo.deadband_deg * (kPi / 180.0);
        const double theta_max    = airbrakes.d1_max_angle_deg * (kPi / 180.0);
        const double theta_target = cmd * theta_max;
        const double A_single     = airbrakes.d1_flap_width * airbrakes.d1_flap_length;

        for (int i = 0; i < kSub; ++i) {
            const double theta     = act_state[0];
            double       theta_dot = act_state[1];

            const double s_th     = std::sin(theta);
            const double F_norm   = q_inf_est * airbrakes.d1_CD_flap_90 * s_th * A_single;
            const double tau_load = (static_cast<double>(airbrakes.num_flaps) * F_norm * airbrakes.d1_r_cp_flap * s_th)
                                    / airbrakes.d1_link_ratio;

            double pos_err = theta_target - theta;
            if (std::abs(pos_err) < deadband_rad) {
                pos_err = 0.0;
            }

            double derate = 1.0;
            if (theta_dot > 0.0 && tau_load >= stall_torque) {
                derate = 0.0;
            } else if (theta_dot > 0.0) {
                derate = std::max(0.1, 1.0 - tau_load / stall_torque);
            }
            const double eff_w_max = omega_max * derate;

            double theta_ddot = (wn * wn) * pos_err - 2.0 * zeta * wn * theta_dot;
            double pred_dot   = theta_dot + theta_ddot * dt_sub;
            bool   clamped    = false;
            if (std::abs(pred_dot) > eff_w_max) {
                const double sgn = (pred_dot > 0.0) ? 1.0 : -1.0;
                pred_dot   = sgn * eff_w_max;
                theta_ddot = (pred_dot - theta_dot) / dt_sub;
                clamped    = true;
            }
            if ((theta <= 0.0 && theta_ddot < 0.0) || (theta >= theta_max && theta_ddot > 0.0)) {
                theta_ddot = 0.0;
                theta_dot  = 0.0;
                pred_dot   = 0.0;
                clamped    = true;
            }
            act_state[0] = clampVal(theta + theta_dot * dt_sub, 0.0, theta_max);
            act_state[1] = clamped ? pred_dot : (theta_dot + theta_ddot * dt_sub);
        }
        u_act_est = clampVal(act_state[0] / std::max(1e-6, theta_max), 0.0, 1.0);
        return;
    }

    const double v_nom   = gnc.linear_actuator.max_speed_nominal;
    const double s_max   = airbrakes.d2_has_max_stroke ? airbrakes.d2_max_stroke : gnc.linear_actuator.stroke_m;
    const double F_stall = gnc.linear_actuator.stall_force;
    const double tau_act = gnc.linear_actuator.tau;

    const double A_single_max = airbrakes.d2_single_flap_max_area > 0.0
        ? airbrakes.d2_single_flap_max_area
        : (airbrakes.d2_total_area / static_cast<double>(airbrakes.num_flaps));

    const double s_target = cmd * s_max;
    for (int i = 0; i < kSub; ++i) {
        const double s     = act_state[0];
        double       s_dot = act_state[1];
        const double u_f   = clampVal(s / s_max, 0.0, 1.0);

        const double F_norm = q_inf_est * airbrakes.d2_CD_plate * (A_single_max * u_f);
        const double F_load = static_cast<double>(airbrakes.num_flaps)
                              * (airbrakes.d2_mu_rail * F_norm + airbrakes.d2_rail_preload);

        double v_derate = 1.0;
        if (s_dot > 0.0 && F_load >= F_stall) {
            v_derate = 0.0;
        } else if (s_dot > 0.0) {
            v_derate = std::max(0.1, 1.0 - F_load / F_stall);
        } else {
            v_derate = std::max(0.2, 1.0 - 0.5 * (F_load / F_stall));
        }
        const double v_max_eff = v_nom * v_derate;
        const double v_cmd     = clampVal((s_target - s) / 0.05, -v_max_eff, v_max_eff);
        double       s_ddot    = (v_cmd - s_dot) / tau_act;

        if ((s <= 0.0 && s_ddot < 0.0) || (s >= s_max && s_ddot > 0.0)) {
            s_ddot = 0.0;
            s_dot  = 0.0;
        }
        act_state[0] = clampVal(s + s_dot * dt_sub, 0.0, s_max);
        act_state[1] = s_dot + s_ddot * dt_sub;
    }
    u_act_est = clampVal(act_state[0] / s_max, 0.0, 1.0);
}

FswOutput stepFlightComputerGnc(
    double t,
    const RawSensors& raw_sensors,
    FswState& fsw_state,
    const GncParams& gnc,
    const RocketParams& rocket,
    const AirbrakeParams& airbrakes,
    AirbrakeDesign design_type)
{
    const double ax_meas = raw_sensors.acc_b[0];

    if (!fsw_state.initialized) {
        fsw_state = FswState{};
        fsw_state.initialized = true;
        fsw_state.flight_mode = MODE_IDLE;

        double h_init = raw_sensors.h_baro;
        if (gnc.has_altitude_pad && std::abs(ax_meas - kGravity) < 3.0) {
            fsw_state.pad_baro_sum   = raw_sensors.h_baro;
            fsw_state.pad_baro_count = 1;
            constexpr double sigma_b0_sq = 0.25 * 0.25;
            fsw_state.baro_offset = (sigma_b0_sq / (sigma_b0_sq + gnc.kf_r_baro))
                                    * (raw_sensors.h_baro - gnc.altitude_pad);
            h_init = gnc.altitude_pad;
        }

        fsw_state.kf_x[0] = h_init;
        fsw_state.kf_x[1] = 0.0;
        fsw_state.kf_x[2] = 0.0;

        fsw_state.kf_P[0][0] = 0.04;
        fsw_state.kf_P[1][1] = 0.25;
        fsw_state.kf_P[2][2] = 0.04;

        fsw_state.h_pred_filtered = h_init;
    } else if (fsw_state.flight_mode == MODE_IDLE && t <= 0.50 && std::abs(ax_meas - kGravity) < 2.5) {
        if (gnc.has_altitude_pad) {
            fsw_state.pad_baro_sum += raw_sensors.h_baro;
            fsw_state.pad_baro_count += 1;
            const double N_pad       = static_cast<double>(fsw_state.pad_baro_count);
            constexpr double sigma_b0_sq = 0.25 * 0.25;
            fsw_state.baro_offset = (sigma_b0_sq / (sigma_b0_sq + gnc.kf_r_baro / N_pad))
                                    * ((fsw_state.pad_baro_sum / N_pad) - gnc.altitude_pad);
        }
    }

    // 1. Sensor Fusion: 3-State Bias-Estimating Vertical Kalman Filter
    const double az_raw = ax_meas - kGravity;
    const double y_meas = raw_sensors.h_baro - fsw_state.baro_offset;

    const double A_kf[3][3] = {
        {1.0, kDtFsw, -0.5 * kDtFsw * kDtFsw},
        {0.0, 1.0,    -kDtFsw},
        {0.0, 0.0,     1.0}
    };
    const double B_kf[3] = {0.5 * kDtFsw * kDtFsw, kDtFsw, 0.0};

    double q_acc  = gnc.kf_q_acc;
    double q_bias = 0.010;
    if (fsw_state.flight_mode >= MODE_ACTIVE_BRAKE) {
        q_acc  = 0.05;
        q_bias = 0.004;
    }

    const double dt2 = kDtFsw * kDtFsw;
    const double dt3 = dt2 * kDtFsw;
    const double dt4 = dt2 * dt2;

    const double Q_kf[3][3] = {
        {0.25 * dt4 * q_acc, 0.5 * dt3 * q_acc, 0.0},
        {0.5  * dt3 * q_acc, dt2 * q_acc,       0.0},
        {0.0,                0.0,               q_bias * kDtFsw}
    };
    const double R_kf = gnc.kf_r_baro;

    // Predict x_pred = A_kf * kf_x + B_kf * az_raw
    double x_pred[3] = {0.0, 0.0, 0.0};
    for (int i = 0; i < 3; ++i) {
        x_pred[i] = B_kf[i] * az_raw;
        for (int j = 0; j < 3; ++j) {
            x_pred[i] += A_kf[i][j] * fsw_state.kf_x[j];
        }
    }

    // Predict P_pred = A_kf * kf_P * A_kf' + Q_kf
    double AP[3][3] = {};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            double s = 0.0;
            for (int k = 0; k < 3; ++k) {
                s += A_kf[i][k] * fsw_state.kf_P[k][j];
            }
            AP[i][j] = s;
        }
    }
    double P_pred[3][3] = {};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            double s = Q_kf[i][j];
            for (int k = 0; k < 3; ++k) {
                s += AP[i][k] * A_kf[j][k];
            }
            P_pred[i][j] = s;
        }
    }

    // Update step with H_kf = [1, 0, 0]
    const double innov = y_meas - x_pred[0];
    const double S_kf  = P_pred[0][0] + R_kf;
    const double K_kf[3] = {
        P_pred[0][0] / S_kf,
        P_pred[1][0] / S_kf,
        P_pred[2][0] / S_kf
    };

    for (int i = 0; i < 3; ++i) {
        fsw_state.kf_x[i] = x_pred[i] + K_kf[i] * innov;
    }

    // Joseph-stabilized covariance: P = (I - K*H) * P_pred * (I - K*H)' + K * R * K'
    const double I_KH[3][3] = {
        {1.0 - K_kf[0], 0.0, 0.0},
        {     -K_kf[1], 1.0, 0.0},
        {     -K_kf[2], 0.0, 1.0}
    };
    double IKHP[3][3] = {};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            double s = 0.0;
            for (int k = 0; k < 3; ++k) {
                s += I_KH[i][k] * P_pred[k][j];
            }
            IKHP[i][j] = s;
        }
    }
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            double s = K_kf[i] * R_kf * K_kf[j];
            for (int k = 0; k < 3; ++k) {
                s += IKHP[i][k] * I_KH[j][k];
            }
            fsw_state.kf_P[i][j] = s;
        }
    }

    if (fsw_state.flight_mode == MODE_IDLE && std::abs(ax_meas - kGravity) < 2.0) {
        fsw_state.kf_x[1] = 0.0;
    }

    const double h_est   = fsw_state.kf_x[0];
    const double vz_est  = fsw_state.kf_x[1];
    const double rho_est = isaDensityFast(h_est);

    // 2. Onboard Physical Actuator State Observer
    const double vz_pos    = std::max(0.0, vz_est);
    const double q_inf_est = 0.5 * rho_est * vz_pos * vz_pos;
    updateActuatorObserver(
        fsw_state.act_est, fsw_state.u_act_est,
        fsw_state.u_prev, design_type, q_inf_est, gnc, airbrakes, kDtFsw);

    // 3. Flight Phase State Machine
    double u_cmd = 0.0;
    switch (fsw_state.flight_mode) {
        case MODE_IDLE:
            if (t > 0.02 && (ax_meas > 13.0 || vz_est > 5.0)) {
                fsw_state.flight_mode = MODE_BOOST;
            }
            fsw_state.h_pred_filtered = h_est;
            u_cmd = 0.0;
            break;

        case MODE_BOOST: {
            const double t_bo_arm = std::min(gnc.burnout_time_min, 0.70 * rocket.t_burn);
            if ((t >= t_bo_arm && ax_meas < gnc.burnout_acc_thresh) || (t >= rocket.t_burn + 0.06)) {
                fsw_state.flight_mode = MODE_BURNOUT_GUARD;
                fsw_state.t_burnout   = t;
            }
            fsw_state.h_pred_filtered = predictApogeeCleanRk4(
                h_est, vz_est, rocket.m_dry, rho_est, rocket, gnc.min_control_vel_z);
            u_cmd = 0.0;
            break;
        }

        case MODE_BURNOUT_GUARD:
            if ((t - fsw_state.t_burnout) >= (gnc.guard_delay_s - 1e-9)) {
                fsw_state.flight_mode       = MODE_ACTIVE_BRAKE;
                fsw_state.brake_initialized = false;
            }
            fsw_state.h_pred_filtered = predictApogeeCleanRk4(
                h_est, vz_est, rocket.m_dry, rho_est, rocket, gnc.min_control_vel_z);
            u_cmd = 0.0;
            break;

        case MODE_ACTIVE_BRAKE:
            if (vz_est <= gnc.min_control_vel_z || vz_est <= gnc.apogee_detect_vel) {
                if (!fsw_state.brake_initialized) {
                    fsw_state.h_pred_filtered = predictApogeeCleanRk4(
                        h_est, vz_est, rocket.m_dry, rho_est, rocket, gnc.min_control_vel_z);
                }
                fsw_state.flight_mode = MODE_RETRACT;
                u_cmd                 = 0.0;
                fsw_state.u_prev      = 0.0;
            } else {
                const ApogeePrediction pred = predictApogeeAndDragInversion(
                    h_est, vz_est, rocket.m_dry, rho_est, rocket, airbrakes,
                    design_type, fsw_state.u_act_est, gnc.target_apogee, gnc.min_control_vel_z);

                if (!fsw_state.brake_initialized) {
                    fsw_state.h_pred_filtered   = pred.h_pred;
                    fsw_state.w_ff_filtered     = pred.w_ff;
                    fsw_state.pid_prev_err      = pred.h_pred - gnc.target_apogee;
                    fsw_state.pid_prev_d        = 0.0;
                    fsw_state.pid_integral      = 0.0;
                    fsw_state.brake_initialized = true;
                }

                const double dH_auth   = std::max(0.0, pred.h_pred_clean - pred.h_pred_full);
                const double snr_w     = (dH_auth * dH_auth) / (dH_auth * dH_auth + 0.25);
                constexpr double alpha_pred = 0.40;
                fsw_state.h_pred_filtered = (1.0 - alpha_pred) * fsw_state.h_pred_filtered
                                            + alpha_pred * pred.h_pred;
                fsw_state.w_ff_filtered   = (1.0 - alpha_pred * snr_w) * fsw_state.w_ff_filtered
                                            + (alpha_pred * snr_w) * pred.w_ff;
                const double h_pred = fsw_state.h_pred_filtered;

                double err = 0.0;
                if (pred.h_pred_clean <= gnc.target_apogee && fsw_state.u_act_est < 1e-3) {
                    err = pred.h_pred_clean - gnc.target_apogee;
                } else {
                    err = h_pred - gnc.target_apogee;
                }

                const double dH_span    = std::max(20.0, pred.h_pred_clean - pred.h_pred_full);
                const double span_scale = std::min(3.0, 200.0 / dH_span);

                const double Kp_eff = gnc.pid.Kp * span_scale;
                const double Ki_eff = gnc.pid.Ki * span_scale;
                const double Kd_eff = gnc.pid.Kd * span_scale;
                const double N_filt = gnc.pid.N_filter;

                const double P_term = Kp_eff * err;

                const double d_err  = (err - fsw_state.pid_prev_err) / kDtFsw;
                const double D_term = (Kd_eff * N_filt * d_err + fsw_state.pid_prev_d) / (1.0 + N_filt * kDtFsw);
                fsw_state.pid_prev_d   = D_term;
                fsw_state.pid_prev_err = err;

                const bool is_actuator_settled = std::abs(fsw_state.u_prev - fsw_state.u_act_est) < 0.03;
                double tentative_I = 0.0;
                if (is_actuator_settled) {
                    tentative_I = fsw_state.pid_integral + Ki_eff * err * kDtFsw;
                } else {
                    tentative_I = 0.98 * fsw_state.pid_integral;
                }
                tentative_I = clampVal(tentative_I, -0.15, 0.15);

                const double w_unclamped = fsw_state.w_ff_filtered + P_term + tentative_I + D_term;
                double w_cmd = 0.0;
                if (w_unclamped >= gnc.pid.out_max) {
                    if (err < 0.0 && is_actuator_settled) {
                        fsw_state.pid_integral = tentative_I;
                    }
                    w_cmd = gnc.pid.out_max;
                } else if (w_unclamped <= gnc.pid.out_min) {
                    if (err > 0.0 && is_actuator_settled) {
                        fsw_state.pid_integral = tentative_I;
                    }
                    w_cmd = gnc.pid.out_min;
                } else {
                    fsw_state.pid_integral = tentative_I;
                    w_cmd                  = w_unclamped;
                }

                double u_target = w_cmd;
                if (design_type == AirbrakeDesign::Design1Hinged) {
                    const double theta_max_rad = airbrakes.d1_max_angle_deg * (kPi / 180.0);
                    const double s_max_sin     = std::sin(theta_max_rad);
                    const double sin_target    = clampVal(std::cbrt(std::max(0.0, w_cmd)) * s_max_sin, 0.0, 1.0);
                    u_target = std::asin(sin_target) / std::max(1e-6, theta_max_rad);
                }

                const double max_du = gnc.pid.slew_rate_lim * kDtFsw;
                const double du     = clampVal(u_target - fsw_state.u_prev, -max_du, max_du);
                u_cmd               = clampVal(fsw_state.u_prev + du, 0.0, 1.0);
                fsw_state.u_prev    = u_cmd;
            }
            break;

        case MODE_RETRACT:
        default:
            u_cmd            = 0.0;
            fsw_state.u_prev = 0.0;
            break;
    }

    FswOutput out{};
    out.u_cmd       = u_cmd;
    out.pwm_us      = 1000.0 + u_cmd * 1000.0;
    out.flight_mode = fsw_state.flight_mode;
    out.h_est       = h_est;
    out.vz_est      = vz_est;
    out.h_pred      = fsw_state.h_pred_filtered;
    out.err         = fsw_state.pid_prev_err;
    out.integral    = fsw_state.pid_integral;
    return out;
}

const char* flightModeName(uint8_t mode) {
    switch (mode) {
        case MODE_IDLE:          return "IDLE";
        case MODE_BOOST:         return "BOOST";
        case MODE_BURNOUT_GUARD: return "BURNOUT_GUARD";
        case MODE_ACTIVE_BRAKE:  return "ACTIVE_BRAKE";
        case MODE_RETRACT:       return "RETRACT_APOGEE";
        default:                 return "UNKNOWN";
    }
}

} // namespace tac_gnc
