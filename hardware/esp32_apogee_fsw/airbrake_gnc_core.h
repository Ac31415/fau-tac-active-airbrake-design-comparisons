#ifndef AIRBRAKE_GNC_CORE_H
#define AIRBRAKE_GNC_CORE_H

#include <cstdint>

namespace tac_gnc {

enum class AirbrakeDesign : uint8_t {
    Design1Hinged  = 1,
    Design2Sliding = 2
};

enum FlightMode : uint8_t {
    MODE_IDLE          = 0,
    MODE_BOOST         = 1,
    MODE_BURNOUT_GUARD = 2,
    MODE_ACTIVE_BRAKE  = 3,
    MODE_RETRACT       = 4
};

struct RocketParams {
    double diameter;
    double A_ref;
    double m_dry;
    double t_burn;
    double CD0_clean;
};

struct AirbrakeParams {
    int num_flaps;
    // Design 1 (Downward-opening pivoting flaps)
    double d1_flap_width;
    double d1_flap_length;
    double d1_max_angle_deg;
    double d1_total_area;
    double d1_CD_flap_90;
    double d1_r_cp_flap;
    double d1_link_ratio;
    // Design 2 (Radially outward sliding flaps)
    double d2_single_flap_max_area;
    double d2_total_area;
    double d2_CD_plate;
    double d2_mu_rail;
    double d2_rail_preload;
    bool   d2_has_max_stroke;
    double d2_max_stroke;
};

struct ServoParams {
    double wn;
    double zeta;
    double no_load_speed_dps;
    double stall_torque;
    double deadband_deg;
};

struct LinearActuatorParams {
    double max_speed_nominal;
    double stroke_m;
    double stall_force;
    double tau;
};

struct PidParams {
    double Kp;
    double Ki;
    double Kd;
    double N_filter;
    double out_min;
    double out_max;
    double slew_rate_lim;
};

struct GncParams {
    double target_apogee;
    double altitude_pad;
    bool   has_altitude_pad;

    double burnout_acc_thresh;
    double burnout_time_min;
    double guard_delay_s;
    double min_control_vel_z;
    double apogee_detect_vel;

    double kf_q_acc;
    double kf_r_baro;

    ServoParams          servo;
    LinearActuatorParams linear_actuator;
    PidParams            pid;
};

struct RawSensors {
    double h_baro;
    double acc_b[3];
    double gyro_b[3];
};

struct FswState {
    bool    initialized       = false;
    uint8_t flight_mode       = MODE_IDLE;
    double  t_burnout         = 0.0;
    bool    brake_initialized = false;

    double  pad_baro_sum      = 0.0;
    int     pad_baro_count    = 0;
    double  baro_offset       = 0.0;

    // 3-State Kalman Filter: [altitude h (m); vertical velocity vz (m/s); accel bias b_az (m/s^2)]
    double  kf_x[3]           = {0.0, 0.0, 0.0};
    double  kf_P[3][3]        = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};

    // Onboard physical actuator state observer
    double  act_est[2]        = {0.0, 0.0};
    double  u_act_est         = 0.0;

    // Nonlinear feedforward + PI trim state
    double  pid_integral      = 0.0;
    double  pid_prev_err      = 0.0;
    double  pid_prev_d        = 0.0;
    double  u_prev            = 0.0;
    double  h_pred_filtered   = 0.0;
    double  w_ff_filtered     = 0.0;
};

struct FswOutput {
    double  u_cmd       = 0.0;
    double  pwm_us      = 1000.0;
    uint8_t flight_mode = MODE_IDLE;
    double  h_est       = 0.0;
    double  vz_est      = 0.0;
    double  h_pred      = 0.0;
    double  err         = 0.0;
    double  integral    = 0.0;
};

struct ApogeePrediction {
    double h_pred;
    double h_pred_clean;
    double h_pred_full;
    double w_ff;
};

// Factory helpers matching scripts/init_airbrake_params.m & scripts/run_live_hil_apogee_test.m
void makeDefaultTacRocketParams(RocketParams& rocket, AirbrakeParams& airbrakes, GncParams& gnc);
void applyBenchOverrides(RocketParams& rocket, GncParams& gnc);

// US Standard Atmosphere 1976 helpers
void isaAtmosFast(double h, double& a_sound, double& rho);
double isaDensityFast(double h);

// Single-pass 16-step RK4 velocity-domain clean ballistic apogee predictor
double predictApogeeCleanRk4(
    double h_curr,
    double vz_curr,
    double m_curr,
    double rho_curr,
    const RocketParams& rocket,
    double vz_retract = 6.0);

// 16-step RK4 velocity-domain apogee predictor + Illinois drag inversion solver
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
    double vz_retract = 6.0);

// Onboard physical actuator observer (sub-stepped at 500 Hz)
void updateActuatorObserver(
    double act_state[2],
    double& u_act_est,
    double cmd_frac,
    AirbrakeDesign design_type,
    double q_inf_est,
    const GncParams& gnc,
    const AirbrakeParams& airbrakes,
    double dt_fsw);

// 50 Hz Flight Computer GNC step (exact port of functions/flight_computer_gnc.m)
FswOutput stepFlightComputerGnc(
    double t,
    const RawSensors& raw_sensors,
    FswState& fsw_state,
    const GncParams& gnc,
    const RocketParams& rocket,
    const AirbrakeParams& airbrakes,
    AirbrakeDesign design_type);

const char* flightModeName(uint8_t mode);

} // namespace tac_gnc

#endif // AIRBRAKE_GNC_CORE_H
