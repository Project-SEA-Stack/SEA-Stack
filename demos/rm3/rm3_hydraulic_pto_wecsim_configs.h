// Parameter sets of the RM3 hydraulic PTO used by the WEC-Sim comparison
// programs (demo_rm3_hydraulic_pto_wecsim_replay and _matched), and the
// command-line options that select and override them.
//
// --config selects a set; every value can then be overridden by its option.
//
//   v1         The original ideal-rectifier circuit, set explicitly here:
//              ideal rectifier, no chamber states, accumulators starting
//              empty, limits acting as an ideal make-up supply (oil is created
//              or removed at the bounds, so it is not a closed circuit and the
//              results are not physical), with the WEC-Sim RM3_cHydraulic_PTO
//              values where that model has the parameter. It is the negative
//              control. It does NOT follow the library default, which is the
//              ideal rectifier with kConserveVolume. This is the default of
//              --config.
//   matched    The WEC-Sim RM3_cHydraulic_PTO case (WEC-Sim_Applications
//              PTO-Sim/RM3/RM3_cHydraulic_PTO/wecSimInputFile.m): compressible
//              chambers with 35 m oil columns, the four orifice check valves,
//              and accumulators that follow the WEC-Sim pressure curve from a
//              valid state (see "Accumulator reserve" below). Oil is conserved.
//   realistic  The same equations with values chosen for a device that could
//              be built: a 4 m stroke, check valves with a small pressure
//              drop, accumulators that start partly full, a motor sized for
//              the delivered flow, and a generator whose braking torque rises
//              with speed and is never negative. Oil is conserved. The basis
//              of each value is given in RealisticDefaults() below.
//
// Accumulator reserve. The WEC-Sim accumulator is a gas spring about its
// initial state with no end stop: p = p0 (V0 / (V0 - dV))^1.4 for any
// transferred volume dV, so its "oil volume" goes negative. The same curve is
// given by a larger shell that starts partly full. Options here describe the
// initial state: gas volume V0 at pressure p0, with an oil reserve V_res under
// the gas. The library parameters follow as
//   total_volume       = V0 + V_res
//   precharge_pressure = p0 (V0 / (V0 + V_res))^gamma
//   initial_oil_volume = V_res
// With V_res = 0 these are V0, p0 and 0, the v1 set.

#ifndef SEASTACK_DEMOS_RM3_HYDRAULIC_PTO_WECSIM_CONFIGS_H
#define SEASTACK_DEMOS_RM3_HYDRAULIC_PTO_WECSIM_CONFIGS_H

#include <seastack/control/pi_controller.h>
#include <seastack/pto/hydraulic/rectified_hydraulic_pto.h>

#include <cmath>
#include <cstdio>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>

namespace rm3_hydraulic {

constexpr double kPiValue = 3.14159265358979323846;
constexpr double kPsiToPa = 6894.75;  // conversion used by the WEC-Sim input file

// Command-line options of the form "--name value".
class Options {
  public:
    Options(int argc, char* argv[]) {
        if (argc % 2 == 0) throw std::runtime_error("option without a value");
        for (int i = 1; i + 1 < argc; i += 2) {
            std::string key = argv[i];
            if (key.rfind("--", 0) != 0) throw std::runtime_error("expected --name value, got: " + key);
            values_[key.substr(2)] = argv[i + 1];
        }
    }
    std::string Text(const std::string& name, const std::string& fallback) {
        used_[name] = values_.count(name) ? values_[name] : fallback;
        return used_[name];
    }
    double Number(const std::string& name, double fallback) {
        char buffer[64];
        std::snprintf(buffer, sizeof(buffer), "%.17g", fallback);
        return std::stod(Text(name, buffer));
    }
    // Every option read so far with the value in effect.
    void Print(std::ostream& os) const {
        for (const auto& [name, value] : used_) os << "  " << name << " = " << value << "\n";
    }
    void RejectUnknown() const {
        for (const auto& [name, value] : values_) {
            if (!used_.count(name)) throw std::runtime_error("unknown option --" + name);
        }
    }

  private:
    std::map<std::string, std::string> values_;
    std::map<std::string, std::string> used_;
};

// Default values of one parameter set, in the units of the options.
struct PtoDefaults {
    std::string bridge = "ideal";         // ideal | chambers
    std::string limit_policy = "makeup";  // makeup | conserve
    double piston_area = 0.0378;          // m^2
    // Chambers and valves (bridge = chambers only).
    double dead_volume_a = 0.0, dead_volume_b = 0.0;  // m^3, chamber oil volume at zero displacement
    double bulk_modulus = 0.0;                        // Pa
    double chamber_pressure_a = 0.0, chamber_pressure_b = 0.0;  // Pa, initial
    double valve_cd = 0.0, valve_area_max = 0.0, valve_area_min = 0.0;  // -, m^2, m^2
    double valve_p_min = 0.0, valve_p_max = 0.0;      // Pa, opening range
    double oil_density = 0.0, valve_k1 = 0.0;         // kg/m^3, 1/Pa
    // Accumulators: initial state (see the file header).
    double hp_gas_volume = 8.5, lp_gas_volume = 8.5;  // m^3
    double hp_pressure = 2784.7 * kPsiToPa;           // Pa
    double lp_pressure = 1392.4 * kPsiToPa;           // Pa
    double hp_reserve = 0.0, lp_reserve = 0.0;        // m^3
    double gamma = 1.4;
    // Motor, shaft, controller.
    double motor_cc_per_rev = 120.0;
    double mech_efficiency = 0.85, vol_efficiency = 0.90;
    double generator_inertia = 0.8;  // kg m^2
    double generator_damping = 0.8;  // N m s/rad
    double kp = 7.2, ki = 20.0;      // N m s/rad, N m/rad
    double setpoint_rpm = 1000.0;
    double torque_min = 0.0, torque_max = 1000.0;  // N m
    int substeps = 20;
    double velocity_smoothing = 0.01;  // m/s (ideal rectifier only)
};

// v1: ideal rectifier + ideal make-up + empty accumulators (WEC-Sim gas
// volumes and pressures, no oil reserve), with the WEC-Sim values where the
// model has the parameter. The bridge and the limit policy are set here
// explicitly so that this negative control cannot follow the library default
// (ideal rectifier + conserve volume), whatever the PtoDefaults members say.
inline PtoDefaults V1Defaults() {
    PtoDefaults d;
    d.bridge = "ideal";
    d.limit_policy = "makeup";
    d.hp_reserve = 0.0;
    d.lp_reserve = 0.0;
    return d;
}

// WEC-Sim RM3_cHydraulic_PTO (wecSimInputFile.m lines 44 to 93).
inline PtoDefaults MatchedDefaults() {
    PtoDefaults d;
    d.bridge = "chambers";
    d.limit_policy = "conserve";
    // xi_piston = 35 m and pistonStroke = 70 m: 35 m of oil each side, 0.0378 * 35 = 1.323 m^3.
    d.dead_volume_a = 0.0378 * 35.0;
    d.dead_volume_b = 0.0378 * (70.0 - 35.0);
    d.bulk_modulus = 1.86e9;
    d.chamber_pressure_a = 2.1333e7;
    d.chamber_pressure_b = 2.1333e7;
    d.valve_cd = 0.61;
    d.valve_area_max = 0.002;
    d.valve_area_min = 1e-8;
    d.valve_p_min = 0.0;
    d.valve_p_max = 1.5e6;
    d.oil_density = 850.0;
    d.valve_k1 = 200.0;
    // Reserves: the largest oil deficit of the WEC-Sim runs made so far is
    // 0.46 m^3 (HP, start-up of the small-wave cases) and 5.38 m^3 (LP, the
    // 1800 s PM 4 m / 10 s case); the existing irregular run needs 0.09 and
    // 1.16 m^3. The defaults add about 20 % (LP) and a factor of two (HP).
    d.hp_reserve = 1.0;
    d.lp_reserve = 6.5;
    return d;
}

// A buildable device with the RM3 piston area. Values marked [judgement] are
// engineering choices, not data; the others follow from the stated basis.
inline PtoDefaults RealisticDefaults() {
    PtoDefaults d;
    d.bridge = "chambers";
    d.limit_policy = "conserve";
    // Cylinder: the relative heave of the reference runs stays within about
    // +-1.4 m, so a +-2 m stroke [judgement]. Chamber oil volume at mid stroke
    // = 0.0378 m^2 * 2 m swept + 0.010 m^3 of ports and lines [judgement].
    d.dead_volume_a = 0.0378 * 2.0 + 0.010;
    d.dead_volume_b = 0.0378 * 2.0 + 0.010;
    // Mineral oil without entrained air (the reference value). Effective
    // values in service are lower, about 1.0e9 to 1.6e9 Pa [judgement: kept].
    d.bulk_modulus = 1.86e9;
    // Check valves: sharp-edged orifice Cd 0.61. Area for about 0.2 MPa drop at
    // the peak flow of 0.0378 m^2 * 1 m/s: Q / (Cd sqrt(2 dp / rho)) = 2.9e-3,
    // rounded to 3e-3 m^2. Opening from 0.02 MPa (cracking) to 0.2 MPa (fully
    // open) [judgement]. Closed-valve leakage area and the square-root
    // smoothing are the reference values (leak ratio 3e-6, no visible effect).
    d.valve_cd = 0.61;
    d.valve_area_max = 3.0e-3;
    d.valve_area_min = 1e-8;
    d.valve_p_min = 0.02e6;
    d.valve_p_max = 0.2e6;
    d.oil_density = 850.0;
    d.valve_k1 = 200.0;
    // HP accumulator: 0.6 m^3 shell precharged to 4.01 MPa, started with
    // 0.15 m^3 of oil (gas 0.45 m^3 at 6.0 MPa). At 15 MPa it holds 0.37 m^3
    // of oil, at 25 MPa 0.44 m^3; one wave pulse of about 0.016 m^3 changes
    // the pressure by about 10 % at 15 MPa. The initial oil covers what the
    // motor draws while the waves build up (about 0.06 m^3 with the 100 s
    // ramp of the reference case). A gas compression ratio of about 6 at
    // 25 MPa implies piston-type accumulators [judgement on size, precharge
    // and initial oil].
    d.hp_gas_volume = 0.45;
    d.hp_pressure = 6.0e6;
    d.hp_reserve = 0.15;
    // LP accumulator: 0.8 m^3 shell precharged to 0.51 MPa, started with
    // 0.50 m^3 of oil (gas 0.30 m^3 at 2.0 MPa). It supplies the oil that the
    // HP side stores: with HP at 25 MPa it still holds 0.21 m^3 at 0.78 MPa,
    // and it cannot be emptied before the HP shell is full [judgement].
    d.lp_gas_volume = 0.30;
    d.lp_pressure = 2.0e6;
    d.lp_reserve = 0.50;
    // Chambers start at the mean of the two accumulator pressures (zero force,
    // all four valves shut).
    d.chamber_pressure_a = 4.0e6;
    d.chamber_pressure_b = 4.0e6;
    // Motor: 500 cm^3/rev, so that the delivered flow of about 8 L/s in the
    // irregular reference sea state (0.0378 m^2 * mean |v| of 0.22 m/s)
    // passes at about 900 rev/min and the 14 L/s of the regular 2.5 m / 8 s
    // wave at about 1600 rev/min [judgement]. Efficiencies are the reference
    // values.
    d.motor_cc_per_rev = 500.0;
    // Shaft: inertia of the shipped demo; friction and windage of about 1 kW
    // at 900 rev/min, B = 0.1 N m s/rad [judgement].
    d.generator_inertia = 2.0;
    d.generator_damping = 0.1;
    // Generator: braking torque proportional to speed, T = kp * omega, never
    // negative (PIController with zero setpoint and zero integral gain). The
    // motor flow then rises with the pressure difference, dp = R Q with
    // R = (B + kp) eta_v / (D^2 eta_m), so the circuit has a steady state for
    // any delivered flow. kp gives dp = 15 MPa at Q = 8 L/s:
    // B + kp = 15e6 * (500e-6 / 2 pi)^2 * 0.85 / (0.90 * 8e-3) = 11.21
    // [judgement on the control law and on the design pressure]. Torque
    // limit 3000 N m (about 400 kW at 1300 rev/min).
    d.kp = 11.11;
    d.ki = 0.0;
    d.setpoint_rpm = 0.0;
    d.torque_min = 0.0;
    d.torque_max = 3000.0;
    return d;
}

struct PtoSettings {
    std::string config;
    // Every field of this set is assigned in ReadPtoSettings, including the
    // bridge model and the accumulator limit policy (from the named set or
    // --bridge / --limit_policy); nothing is taken from the library defaults.
    seastack::pto::RectifiedHydraulicPTOParams pto{};
    seastack::control::PIControllerParams controller{};
};

inline seastack::pto::AccumulatorParams AccumulatorFromInitialState(double gas_volume, double pressure,
                                                                    double reserve, double gamma) {
    seastack::pto::AccumulatorParams a{};
    a.gamma = gamma;
    if (reserve == 0.0) {
        a.total_volume = gas_volume;
        a.precharge_pressure = pressure;
    } else {
        a.total_volume = gas_volume + reserve;
        a.precharge_pressure = pressure * std::pow(gas_volume / (gas_volume + reserve), gamma);
        a.initial_oil_volume = reserve;
    }
    return a;
}

// Reads the PTO options. `torque_max_v1` is the default generator torque limit
// of the v1 and matched sets (the two programs differ in it).
inline PtoSettings ReadPtoSettings(Options& o, double torque_max_v1) {
    PtoSettings s;
    s.config = o.Text("config", "v1");
    PtoDefaults d;
    if (s.config == "v1") {
        d = V1Defaults();
        d.torque_max = torque_max_v1;
    } else if (s.config == "matched") {
        d = MatchedDefaults();
        d.torque_max = torque_max_v1;
    } else if (s.config == "realistic") {
        d = RealisticDefaults();
    } else {
        throw std::runtime_error("unknown --config (v1, matched, realistic): " + s.config);
    }

    const std::string bridge = o.Text("bridge", d.bridge);
    if (bridge == "ideal") {
        s.pto.bridge_model = seastack::pto::BridgeModel::kIdealRectifier;
    } else if (bridge == "chambers") {
        s.pto.bridge_model = seastack::pto::BridgeModel::kCompressibleChambers;
    } else {
        throw std::runtime_error("unknown --bridge (ideal, chambers): " + bridge);
    }
    const std::string policy = o.Text("limit_policy", d.limit_policy);
    if (policy == "makeup") {
        s.pto.accumulator_limit_policy = seastack::pto::AccumulatorLimitPolicy::kIdealMakeUp;
    } else if (policy == "conserve") {
        s.pto.accumulator_limit_policy = seastack::pto::AccumulatorLimitPolicy::kConserveVolume;
    } else {
        throw std::runtime_error("unknown --limit_policy (makeup, conserve): " + policy);
    }

    s.pto.cylinder.piston_area = o.Number("piston_area", d.piston_area);  // m^2
    s.pto.cylinder.dead_volume_a = o.Number("dead_volume_a", d.dead_volume_a);  // m^3
    s.pto.cylinder.dead_volume_b = o.Number("dead_volume_b", d.dead_volume_b);  // m^3
    s.pto.cylinder.bulk_modulus = o.Number("bulk_modulus", d.bulk_modulus);     // Pa
    s.pto.initial_chamber_pressure_a = o.Number("chamber_pressure_a", d.chamber_pressure_a);  // Pa
    s.pto.initial_chamber_pressure_b = o.Number("chamber_pressure_b", d.chamber_pressure_b);  // Pa
    s.pto.check_valve.discharge_coefficient = o.Number("valve_cd", d.valve_cd);
    s.pto.check_valve.max_area = o.Number("valve_area_max", d.valve_area_max);  // m^2
    s.pto.check_valve.min_area = o.Number("valve_area_min", d.valve_area_min);  // m^2
    s.pto.check_valve.opening_pressure_min = o.Number("valve_p_min", d.valve_p_min);  // Pa
    s.pto.check_valve.opening_pressure_max = o.Number("valve_p_max", d.valve_p_max);  // Pa
    s.pto.check_valve.oil_density = o.Number("oil_density", d.oil_density);  // kg/m^3
    s.pto.check_valve.sqrt_smoothing = o.Number("valve_k1", d.valve_k1);     // 1/Pa

    // Accumulators: initial gas volume and pressure, and the oil reserve under the gas.
    // --accumulator_volume sets both gas volumes (the earlier option name).
    const double both = o.Number("accumulator_volume", 0.0);
    const double hp_gas = o.Number("hp_gas_volume", both > 0.0 ? both : d.hp_gas_volume);  // m^3
    const double lp_gas = o.Number("lp_gas_volume", both > 0.0 ? both : d.lp_gas_volume);  // m^3
    const double hp_pressure = o.Number("hp_precharge", d.hp_pressure);  // Pa, at the initial state
    const double lp_pressure = o.Number("lp_precharge", d.lp_pressure);  // Pa, at the initial state
    const double hp_reserve = o.Number("hp_reserve", d.hp_reserve);      // m^3
    const double lp_reserve = o.Number("lp_reserve", d.lp_reserve);      // m^3
    const double gamma = o.Number("gamma", d.gamma);
    s.pto.hp_accumulator = AccumulatorFromInitialState(hp_gas, hp_pressure, hp_reserve, gamma);
    s.pto.lp_accumulator = AccumulatorFromInitialState(lp_gas, lp_pressure, lp_reserve, gamma);

    // WEC-Sim gives the displacement in cm^3/rev; SEA-Stack uses m^3/rad.
    s.pto.motor.displacement = o.Number("motor_displacement_cc_per_rev", d.motor_cc_per_rev) / (1.0e6 * 2.0 * kPiValue);
    s.pto.motor.mech_efficiency = o.Number("mech_efficiency", d.mech_efficiency);
    s.pto.motor.vol_efficiency = o.Number("vol_efficiency", d.vol_efficiency);
    s.pto.generator_inertia = o.Number("generator_inertia", d.generator_inertia);  // kg m^2
    s.pto.generator_damping = o.Number("generator_damping", d.generator_damping);  // N m s/rad
    s.pto.num_substeps = static_cast<int>(o.Number("substeps", d.substeps));
    s.pto.velocity_smoothing = o.Number("velocity_smoothing", d.velocity_smoothing);  // m/s
    s.controller.kp = o.Number("kp", d.kp);  // N m s/rad
    s.controller.ki = o.Number("ki", d.ki);  // N m/rad
    s.controller.setpoint = o.Number("setpoint_rpm", d.setpoint_rpm) * 2.0 * kPiValue / 60.0;  // rad/s
    s.controller.output_min = o.Number("torque_min", d.torque_min);  // N m
    s.controller.output_max = o.Number("torque_max", d.torque_max);  // N m
    return s;
}

inline void PrintDerived(const PtoSettings& s) {
    std::printf("  (derived) motor displacement = %.17g m^3/rad\n", s.pto.motor.displacement);
    std::printf("  (derived) speed setpoint = %.17g rad/s\n", s.controller.setpoint);
    std::printf("  (derived) HP accumulator: total_volume %.17g m^3, precharge_pressure %.17g Pa, "
                "initial_oil_volume %.17g m^3\n",
                s.pto.hp_accumulator.total_volume, s.pto.hp_accumulator.precharge_pressure,
                s.pto.hp_accumulator.initial_oil_volume);
    std::printf("  (derived) LP accumulator: total_volume %.17g m^3, precharge_pressure %.17g Pa, "
                "initial_oil_volume %.17g m^3\n",
                s.pto.lp_accumulator.total_volume, s.pto.lp_accumulator.precharge_pressure,
                s.pto.lp_accumulator.initial_oil_volume);
}

// Diagnostics columns added to the CSV outputs after the v1 columns.
inline const char* ExtraHeader() {
    return "p_A,p_B,q_a_hp,q_b_hp,q_lp_b,q_lp_a,P_valve,E_valve,motor_flow,"
           "V_makeup_hp,V_makeup_lp,E_makeup,V_blocked,t_floor";
}

inline void PrintExtra(FILE* out, const seastack::pto::PTODiagnostics& d) {
    std::fprintf(out, ",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g",
                 d.chamber_pressure_a, d.chamber_pressure_b, d.valve_flow_a_to_hp, d.valve_flow_b_to_hp,
                 d.valve_flow_lp_to_b, d.valve_flow_lp_to_a, d.valve_throttling_power,
                 d.valve_throttling_energy, d.motor_flow, d.hp_makeup_volume, d.lp_makeup_volume,
                 d.makeup_energy, d.blocked_volume, d.chamber_floor_time);
}

}  // namespace rm3_hydraulic

#endif  // SEASTACK_DEMOS_RM3_HYDRAULIC_PTO_WECSIM_CONFIGS_H
