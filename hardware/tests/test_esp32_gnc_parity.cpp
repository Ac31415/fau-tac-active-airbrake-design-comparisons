#include "../esp32_apogee_fsw/airbrake_gnc_core.h"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

bool parseCsvDoubles(const std::string& line, std::vector<double>& vals) {
    vals.clear();
    std::stringstream ss(line);
    std::string item;
    while (std::getline(ss, item, ',')) {
        char* end_ptr = nullptr;
        const double v = std::strtod(item.c_str(), &end_ptr);
        if (end_ptr == item.c_str()) {
            return false;
        }
        vals.push_back(v);
    }
    return !vals.empty();
}

void runUnitTests() {
    using namespace tac_gnc;

    RocketParams rocket{};
    AirbrakeParams airbrakes{};
    GncParams gnc{};
    makeDefaultTacRocketParams(rocket, airbrakes, gnc);

    // 1. ISA 1976 check across troposphere and lower stratosphere
    double a0 = 0.0, rho0 = 0.0;
    isaAtmosFast(0.0, a0, rho0);
    if (std::abs(rho0 - 1.2250) > 1e-3 || std::abs(a0 - 340.294) > 0.1) {
        std::cerr << "[FAIL] ISA sea level mismatch: rho0=" << rho0 << " a0=" << a0 << "\n";
        std::exit(1);
    }

    double a15 = 0.0, rho15 = 0.0;
    isaAtmosFast(15000.0, a15, rho15);
    if (std::abs(rho15 - isaDensityFast(15000.0)) > 1e-9) {
        std::cerr << "[FAIL] isaAtmosFast vs isaDensityFast mismatch\n";
        std::exit(1);
    }

    // 2. Predictor & Illinois drag inversion verification for both designs
    const AirbrakeDesign designs[2] = {AirbrakeDesign::Design1Hinged, AirbrakeDesign::Design2Sliding};
    for (AirbrakeDesign d : designs) {
        double a_mid = 0.0, rho_mid = 0.0;
        isaAtmosFast(2200.0, a_mid, rho_mid);
        const ApogeePrediction p = predictApogeeAndDragInversion(
            2200.0, 265.0, rocket.m_dry, rho_mid, rocket, airbrakes, d, 0.5, gnc.target_apogee, gnc.min_control_vel_z);

        if (!(p.h_pred_clean > gnc.target_apogee && p.h_pred_full < gnc.target_apogee)) {
            std::cerr << "[FAIL] Predictor bracket unexpected for design " << static_cast<int>(d)
                      << " clean=" << p.h_pred_clean << " full=" << p.h_pred_full << "\n";
            std::exit(1);
        }

        double u_equiv = p.w_ff;
        if (d == AirbrakeDesign::Design1Hinged) {
            constexpr double kPi = 3.14159265358979323846;
            const double th_max  = airbrakes.d1_max_angle_deg * (kPi / 180.0);
            u_equiv = std::asin(std::min(1.0, std::cbrt(p.w_ff) * std::sin(th_max))) / th_max;
        }
        const ApogeePrediction check = predictApogeeAndDragInversion(
            2200.0, 265.0, rocket.m_dry, rho_mid, rocket, airbrakes, d, u_equiv, gnc.target_apogee, gnc.min_control_vel_z);

        const double inv_err = std::abs(check.h_pred - gnc.target_apogee);
        if (inv_err > 1e-4) {
            std::cerr << "[FAIL] Drag inversion error " << inv_err << " m for design " << static_cast<int>(d) << "\n";
            std::exit(1);
        }
        std::cout << "[PASS] Unit Predictor & Drag Inversion (Design " << static_cast<int>(d)
                  << "): w_ff=" << p.w_ff << ", u_equiv=" << u_equiv << ", inv_err=" << inv_err << " m\n";
    }
}

void replayBenchCsv(const std::string& path) {
    using namespace tac_gnc;

    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        std::cerr << "[FAIL] Could not open bench CSV: " << path << "\n";
        std::exit(1);
    }

    std::string line;
    std::getline(ifs, line); // skip header

    RocketParams rocket{};
    AirbrakeParams airbrakes{};
    GncParams gnc{};
    makeDefaultTacRocketParams(rocket, airbrakes, gnc);
    applyBenchOverrides(rocket, gnc);

    FswState state{};
    std::vector<double> v;

    size_t rows = 0;
    bool saw_apogee = false;
    double t_flight = 0.04;
    double max_h_err = 0.0;
    double max_vz_err = 0.0;
    double max_hp_err = 0.0;
    double max_u_err = 0.0;

    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        if (!parseCsvDoubles(line, v) || v.size() < 14) {
            std::cerr << "[FAIL] Bad CSV row in " << path << "\n";
            std::exit(1);
        }

        // Columns: t_wall_s,t_flight_s,ax,ay,az,gx,gy,gz,flight_mode,h_est,vz_est,h_pred,u_cmd,pwm_us
        if (state.initialized && state.flight_mode >= MODE_BOOST) {
            t_flight += 0.020;
        }
        if (std::abs(t_flight - v[1]) > 1e-4) {
            std::cerr << "[FAIL] Simulated t_flight drift vs CSV in " << path << "\n";
            std::exit(1);
        }
        const RawSensors rs      = {gnc.altitude_pad, {v[2], v[3], v[4]}, {v[5], v[6], v[7]}};
        const int    ref_mode    = static_cast<int>(std::llround(v[8]));
        const double ref_h       = v[9];
        const double ref_vz      = v[10];
        const double ref_h_pred  = v[11];
        const double ref_u       = v[12];

        const FswOutput out = stepFlightComputerGnc(
            t_flight, rs, state, gnc, rocket, airbrakes, AirbrakeDesign::Design2Sliding);

        if (static_cast<int>(out.flight_mode) != ref_mode) {
            std::cerr << "[FAIL] Mode mismatch in " << path << " row " << rows
                      << ": cpp=" << static_cast<int>(out.flight_mode) << " matlab=" << ref_mode << "\n";
            std::exit(1);
        }
        if (ref_mode == MODE_RETRACT) {
            saw_apogee = true;
        }

        max_h_err  = std::max(max_h_err,  std::abs(out.h_est  - ref_h));
        max_vz_err = std::max(max_vz_err, std::abs(out.vz_est - ref_vz));
        if (ref_h_pred > 0.0) {
            max_hp_err = std::max(max_hp_err, std::abs(out.h_pred - ref_h_pred));
        }
        if (out.flight_mode >= MODE_BOOST && out.vz_est > 0.05 && out.h_pred < out.h_est - 0.005) {
            std::cerr << "[FAIL] Expected live h_pred >= h_est during ascent in " << path
                      << " row " << rows << ": h_est=" << out.h_est << " h_pred=" << out.h_pred << "\n";
            std::exit(1);
        }
        max_u_err  = std::max(max_u_err,  std::abs(out.u_cmd  - ref_u));
        ++rows;
    }

    if (rows == 0 || !saw_apogee || max_h_err > 5e-4 || max_vz_err > 5e-4 || max_hp_err > 5e-4 || max_u_err > 5e-4) {
        std::cerr << "[FAIL] Bench CSV parity failed for " << path
                  << " rows=" << rows << " apogee=" << saw_apogee
                  << " max_h=" << max_h_err << " max_vz=" << max_vz_err
                  << " max_hp=" << max_hp_err << " max_u=" << max_u_err << "\n";
        std::exit(1);
    }

    std::cout << "[PASS] Bench CSV Parity (" << path << ", " << rows << " rows, apogee detected): "
              << "max|dh|=" << max_h_err << " m, max|dvz|=" << max_vz_err
              << " m/s, max|dhp|=" << max_hp_err << " m, max|du|=" << max_u_err << "\n";
}

void verifyLiveEsp32Log(const std::string& path) {
    using namespace tac_gnc;

    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        std::cerr << "[FAIL] Could not open ESP32 telemetry CSV: " << path << "\n";
        std::exit(1);
    }

    std::string line;
    std::getline(ifs, line); // skip header

    RocketParams rocket{};
    AirbrakeParams airbrakes{};
    GncParams gnc{};
    makeDefaultTacRocketParams(rocket, airbrakes, gnc);
    applyBenchOverrides(rocket, gnc);

    FswState state{};
    std::vector<double> v;

    size_t rows = 0;
    size_t boost_plus_rows = 0;
    bool saw_apogee = false;
    double t_flight = 0.04;
    double max_hp = 0.0;
    double apogee_hp = 0.0;

    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        if (!parseCsvDoubles(line, v) || v.size() < 17) {
            std::cerr << "[FAIL] Bad ESP32 CSV row in " << path << "\n";
            std::exit(1);
        }

        // Columns: t_plot_s,t_esp_s,t_flight_s,ax,ay,az,gx,gy,gz,flight_mode,h_est,vz_est,h_pred,u_cmd,pwm_us,exec_us,i2c_ok
        if (state.initialized && state.flight_mode >= MODE_BOOST) {
            t_flight += 0.020;
        }
        const RawSensors rs = {gnc.altitude_pad, {v[3], v[4], v[5]}, {v[6], v[7], v[8]}};
        const FswOutput out = stepFlightComputerGnc(
            t_flight, rs, state, gnc, rocket, airbrakes, AirbrakeDesign::Design2Sliding);

        if (out.flight_mode >= MODE_BOOST) {
            ++boost_plus_rows;
            if (out.vz_est > 0.05 && out.h_pred < out.h_est - 0.005) {
                std::cerr << "[FAIL] Zero/stale h_pred on ascent in " << path << " row " << rows
                          << ": h_est=" << out.h_est << " h_pred=" << out.h_pred << "\n";
                std::exit(1);
            }
            if (out.h_pred <= 0.0) {
                std::cerr << "[FAIL] Non-positive h_pred in mode " << static_cast<int>(out.flight_mode)
                          << " of " << path << "\n";
                std::exit(1);
            }
            max_hp = std::max(max_hp, out.h_pred);
        }
        if (out.flight_mode == MODE_RETRACT && !saw_apogee) {
            saw_apogee = true;
            apogee_hp = out.h_pred;
        }
        ++rows;
    }

    if (rows == 0 || boost_plus_rows == 0 || !saw_apogee || apogee_hp <= 0.06) {
        std::cerr << "[FAIL] Live ESP32 replay validation failed for " << path
                  << " apogee=" << saw_apogee << " apogee_hp=" << apogee_hp << "\n";
        std::exit(1);
    }

    std::cout << "[PASS] Live ESP32 Bench Log Replay (" << path << ", " << rows
              << " rows, " << boost_plus_rows << " ascent+apogee ticks): max h_pred="
              << max_hp << " m, apogee h_pred=" << apogee_hp << " m\n";
}

void replayFullFlightCsv(const std::string& path, const std::string& design_str) {
    using namespace tac_gnc;

    AirbrakeDesign design = AirbrakeDesign::Design2Sliding;
    if (design_str == "design1") {
        design = AirbrakeDesign::Design1Hinged;
    } else if (design_str != "design2") {
        std::cerr << "[FAIL] Unknown design argument: " << design_str << "\n";
        std::exit(1);
    }

    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        std::cerr << "[FAIL] Could not open full-flight CSV: " << path << "\n";
        std::exit(1);
    }

    std::string line;
    std::getline(ifs, line); // skip header

    RocketParams rocket{};
    AirbrakeParams airbrakes{};
    GncParams gnc{};
    makeDefaultTacRocketParams(rocket, airbrakes, gnc);

    FswState state{};
    std::vector<double> v;

    size_t rows = 0;
    double max_h_err = 0.0;
    double max_vz_err = 0.0;
    double max_hp_err = 0.0;
    double max_u_err = 0.0;
    double max_pwm_err = 0.0;

    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        if (!parseCsvDoubles(line, v) || v.size() < 14) {
            std::cerr << "[FAIL] Bad full-flight CSV row\n";
            std::exit(1);
        }

        // Columns: t,h_baro,ax,ay,az,gx,gy,gz,mode,h_est,vz_est,h_pred,u_cmd,pwm_us
        const double t_sec      = v[0];
        const RawSensors rs     = {v[1], {v[2], v[3], v[4]}, {v[5], v[6], v[7]}};
        const int    ref_mode   = static_cast<int>(std::llround(v[8]));
        const double ref_h      = v[9];
        const double ref_vz     = v[10];
        const double ref_h_pred = v[11];
        const double ref_u      = v[12];
        const double ref_pwm    = v[13];

        const FswOutput out = stepFlightComputerGnc(t_sec, rs, state, gnc, rocket, airbrakes, design);
        if (static_cast<int>(out.flight_mode) != ref_mode) {
            std::cerr << "[FAIL] Full-flight mode mismatch at t=" << t_sec
                      << " cpp=" << static_cast<int>(out.flight_mode) << " matlab=" << ref_mode << "\n";
            std::exit(1);
        }

        max_h_err   = std::max(max_h_err,   std::abs(out.h_est  - ref_h));
        max_vz_err  = std::max(max_vz_err,  std::abs(out.vz_est - ref_vz));
        max_hp_err  = std::max(max_hp_err,  std::abs(out.h_pred - ref_h_pred));
        max_u_err   = std::max(max_u_err,   std::abs(out.u_cmd  - ref_u));
        max_pwm_err = std::max(max_pwm_err, std::abs(out.pwm_us - ref_pwm));
        ++rows;
    }

    if (rows == 0 || max_h_err > 1e-3 || max_vz_err > 1e-3 || max_hp_err > 1e-3 || max_u_err > 1e-3) {
        std::cerr << "[FAIL] Full-flight parity failed (" << design_str << "): "
                  << "max_h=" << max_h_err << " max_vz=" << max_vz_err
                  << " max_hp=" << max_hp_err << " max_u=" << max_u_err << "\n";
        std::exit(1);
    }

    std::cout << std::scientific << std::setprecision(3)
              << "[PASS] Full-Flight 5000m Parity (" << design_str << ", " << rows << " rows): "
              << "max|dh|=" << max_h_err << " m, max|dvz|=" << max_vz_err
              << " m/s, max|dhp|=" << max_hp_err << " m, max|du|=" << max_u_err
              << ", max|dpwm|=" << max_pwm_err << " us\n";
}

} // namespace

int main(int argc, char** argv) {
    if (argc == 4 && std::string(argv[1]) == "--full-flight") {
        replayFullFlightCsv(argv[2], argv[3]);
        return 0;
    }

    runUnitTests();

    if (argc > 1) {
        for (int i = 1; i < argc; ++i) {
            replayBenchCsv(argv[i]);
        }
    } else {
        replayBenchCsv("results/live_hil_log_20261207_231100.csv");
        replayBenchCsv("results/live_hil_log_20261204_211821.csv");
        verifyLiveEsp32Log("results/esp32_telemetry_log_20261208_045020.csv");
    }
    return 0;
}
