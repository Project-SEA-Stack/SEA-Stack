// Compressible-chamber bridge of the hydraulic PTO, the accumulator oil
// reserve, and the accumulator limit policies.
//
// Reference values marked "WEC-Sim sample" are samples of the signals logged
// by the WEC-Sim PTO-Sim case RM3_cHydraulic_PTO (WEC-Sim 0753b2e,
// WEC-Sim_Applications d53d4d4, irregular PM Hs 2.5 m / Tp 8 s, seed 1, 400 s,
// step 0.01 s, shipped settings), printed with 17 significant digits. The
// valve values marked "traced" were computed from the traced block equations
// with the parameters of that case.

#include <seastack/pto/hydraulic/hydraulic_accumulator.h>
#include <seastack/pto/hydraulic/hydraulic_cylinder.h>
#include <seastack/pto/hydraulic/orifice_check_valve.h>
#include <seastack/pto/hydraulic/rectified_hydraulic_pto.h>

#include "test_macros.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

using namespace seastack::pto;

static constexpr double kPi = 3.14159265358979323846;
static constexpr double kPsiToPa = 6894.75;

static TestResults test_results;

// ── Parameter sets ──────────────────────────────────────────────────

// Check valves of the WEC-Sim case (wecSimInputFile.m lines 55 to 66).
static OrificeCheckValveParams wecsim_valve() {
    OrificeCheckValveParams v{};
    v.discharge_coefficient = 0.61;
    v.max_area = 0.002;
    v.min_area = 1e-8;
    v.opening_pressure_min = 0.0;
    v.opening_pressure_max = 1.5e6;
    v.oil_density = 850.0;
    v.sqrt_smoothing = 200.0;
    return v;
}

// Cylinder of the WEC-Sim case: 35 m of oil each side of the piston.
static HydraulicCylinderParams wecsim_cylinder() {
    HydraulicCylinderParams c{};
    c.piston_area = 0.0378;
    c.dead_volume_a = 0.0378 * 35.0;
    c.dead_volume_b = 0.0378 * (70.0 - 35.0);
    c.bulk_modulus = 1.86e9;
    return c;
}

// Accumulator that follows p0 (V0 / (V0 - dV))^gamma from a valid state: a
// shell of V0 + reserve that starts with `reserve` of oil.
static AccumulatorParams accumulator_with_reserve(double v0, double p0, double reserve) {
    AccumulatorParams a{};
    a.gamma = 1.4;
    a.total_volume = v0 + reserve;
    a.precharge_pressure = p0 * std::pow(v0 / (v0 + reserve), a.gamma);
    a.initial_oil_volume = reserve;
    return a;
}

// The WEC-Sim case as a chamber-bridge parameter set with oil reserves.
static RectifiedHydraulicPTOParams matched_params() {
    RectifiedHydraulicPTOParams p{};
    p.bridge_model = BridgeModel::kCompressibleChambers;
    p.accumulator_limit_policy = AccumulatorLimitPolicy::kConserveVolume;
    p.cylinder = wecsim_cylinder();
    p.check_valve = wecsim_valve();
    p.initial_chamber_pressure_a = 2.1333e7;
    p.initial_chamber_pressure_b = 2.1333e7;
    p.hp_accumulator = accumulator_with_reserve(8.5, 2784.7 * kPsiToPa, 1.0);
    p.lp_accumulator = accumulator_with_reserve(8.5, 1392.4 * kPsiToPa, 6.5);
    p.motor.displacement = 120.0e-6 / (2.0 * kPi);  // m^3/rad
    p.motor.mech_efficiency = 0.85;
    p.motor.vol_efficiency = 0.90;
    p.generator_inertia = 0.8;
    p.generator_damping = 0.8;
    p.num_substeps = 20;
    return p;
}

// The device data of the v1 model: WEC-Sim sizes, accumulators that start
// empty (no oil reserve), no chamber data. Circuit/model choice from `p`.
static RectifiedHydraulicPTOParams with_v1_device(RectifiedHydraulicPTOParams p) {
    p.cylinder.piston_area = 0.0378;
    p.hp_accumulator = AccumulatorParams{8.5, 2784.7 * kPsiToPa, 1.4};
    p.lp_accumulator = AccumulatorParams{8.5, 1392.4 * kPsiToPa, 1.4};
    p.motor.displacement = 120.0e-6 / (2.0 * kPi);
    p.motor.mech_efficiency = 0.85;
    p.motor.vol_efficiency = 0.90;
    p.generator_inertia = 0.8;
    p.generator_damping = 0.8;
    p.num_substeps = 20;
    return p;
}

// The v1 model: ideal rectifier + ideal make-up (explicit; it is not the
// library default any more) with accumulators starting empty.
static RectifiedHydraulicPTOParams v1_params() {
    return with_v1_device(IdealRectifierMakeUpParams());
}

template <typename Make>
static void expect_rejected(Make make, const std::string& field, const std::string& label) {
    std::string message;
    try {
        make();
    } catch (const std::invalid_argument& e) {
        message = e.what();
    }
    TEST_ASSERT(message.find(field) != std::string::npos,
                label + " rejected, naming " + field + " (message: '" + message + "')");
}

static bool near_rel(double a, double b, double rel) {
    return std::abs(a - b) <= rel * std::max(std::abs(a), std::abs(b));
}

// ── Orifice check valve ─────────────────────────────────────────────

static void test_valve_law_traced_values() {
    OrificeCheckValve valve(wecsim_valve());

    // Opening gain of the case: 8.137e-6 1/Pa (to the digits quoted in the trace).
    TEST_NEAR(valve.opening_gain(), 8.137e-6, 5e-10, "Opening gain k2 of the WEC-Sim case");

    // Q(dp) from the traced equations (traced).
    const double dp[] = {-1.0e7, -1.0e6, -1.0e3, 0.0, 1.0e3, 1.0e6, 1.0e7};
    const double q[] = {9.356972863937919e-07, 2.958934878425804e-07, 1.856289655874798e-08, 0.0,
                        1.886747327235994e-08, 0.058183765851214875, 0.18713945727875836};
    for (int i = 0; i < 7; ++i) {
        TEST_ASSERT(near_rel(valve.Flow(dp[i]), q[i], 1e-12), "Valve flow equals the traced value");
    }

    // Property of the law: a closed valve passes a small forward flow, never a reverse one.
    TEST_ASSERT(valve.Flow(-1.0e7) > 0.0, "Flow at negative dp is positive (leak of the law)");
    TEST_ASSERT(valve.Flow(-1.0e7) < 1e-5 * valve.Flow(1.0e7), "Leak is below 1e-5 of the open flow");

    // Opening area: 2 Amin at pMin, Amax well above pMax.
    TEST_ASSERT(near_rel(valve.OpeningArea(0.0), 2e-8, 1e-9), "Opening area at pMin is 2 Amin");
    TEST_ASSERT(near_rel(valve.OpeningArea(1.0e7), 0.002, 1e-9), "Opening area above pMax is Amax");
    std::cout << "  valve_law_traced_values: passed\n";
}

static void test_valve_derivative() {
    OrificeCheckValve valve(wecsim_valve());
    for (double dp : {-5.0e6, -2.0e5, 5.0e4, 4.0e5, 7.5e5, 1.1e6, 2.0e6, 1.5e7}) {
        const double h = 10.0;  // Pa
        const double numeric = (valve.Flow(dp + h) - valve.Flow(dp - h)) / (2.0 * h);
        TEST_ASSERT(near_rel(valve.FlowDerivative(dp), numeric, 1e-6),
                    "Valve flow derivative equals the centred difference");
    }
    TEST_ASSERT(valve.FlowDerivative(7.5e5) > 0.0, "Flow rises with dp while the valve opens");
    std::cout << "  valve_derivative: passed\n";
}

static void test_valve_invalid_params() {
    auto with = [](auto edit) {
        return [edit] {
            auto v = wecsim_valve();
            edit(v);
            OrificeCheckValve valve(v);
        };
    };
    expect_rejected(with([](auto& v) { v.discharge_coefficient = 0.0; }), "discharge_coefficient", "zero Cd");
    expect_rejected(with([](auto& v) { v.min_area = 0.0; }), "min_area", "zero Amin");
    expect_rejected(with([](auto& v) { v.max_area = 2e-8; }), "max_area", "Amax not above 3 Amin");
    expect_rejected(with([](auto& v) { v.opening_pressure_max = 0.0; }), "opening_pressure_max", "zero pMax");
    expect_rejected(with([](auto& v) { v.opening_pressure_min = 2.0e6; }), "opening_pressure_max",
                    "pMax below pMin");
    expect_rejected(with([](auto& v) { v.oil_density = -1.0; }), "oil_density", "negative density");
    expect_rejected(with([](auto& v) { v.sqrt_smoothing = 0.0; }), "sqrt_smoothing", "zero k1");
    std::cout << "  valve_invalid_params: passed\n";
}

// One logged WEC-Sim sample and the chamber pressures of the next sample.
struct WecSimSample {
    double x, v;                    // relative displacement [m] and velocity [m/s]
    double p_a, p_b, p_hp, p_lp;    // [Pa]
    double q_a, q_b, q_hp, q_lp;    // valve block node flows [m^3/s], positive into the node
    double p_a_next, p_b_next;      // chamber pressures one step (0.01 s) later [Pa]
};

// WEC-Sim samples at t = 150, 234.56, 310 and 399.99 s.
static const WecSimSample kSamples[] = {
    {-0.0014813065943157901, -0.25462203573026859, 8340155.9569844017, 21261834.817111168,
     20584423.251676828, 8990617.2103979886, 0.0078843226244223984, -0.011435950535439767,
     0.01143802244381564, -0.0078863945327982705, 8315688.9198909411, 21236369.628176793},
    {-0.17212011281308895, 0.020415793067635826, 8140057.1183545869, 22168114.859086901,
     21744539.855583537, 8563980.2767398283, 0.00018918140589604696, -0.00018803500461213782,
     0.0001902177526377131, -0.00019136415392162224, 8153500.2378697069, 22154555.064072464},
    {0.13023970140701421, 0.09400774100128767, 22787596.848170482, 7817432.7319060285,
     22186401.948839817, 8418703.3116901871, -0.0037400177269774505, 0.0037444875957657977,
     0.0037422609765878074, -0.0037467308453761547, 22784964.705026794, 7820107.9672740707},
    {-0.82565011179731818, 0.48455316514748775, 24099943.871314343, 7418134.6739069633,
     23521686.126451384, 8032095.974941249, -0.0025907282857872975, 0.0045664851718313958,
     0.0025931017641493107, -0.004568858650193409, 24315931.188789513, 7220159.0502661653},
};

static void test_bridge_against_wecsim_samples() {
    CheckValveBridge bridge(wecsim_valve());
    for (const auto& s : kSamples) {
        const BridgeFlows q = bridge.Flows(s.p_a, s.p_b, s.p_hp, s.p_lp);
        TEST_ASSERT(near_rel(q.IntoChamberA(), s.q_a, 1e-12), "Bridge flow into chamber A (WEC-Sim sample)");
        TEST_ASSERT(near_rel(q.IntoChamberB(), s.q_b, 1e-12), "Bridge flow into chamber B (WEC-Sim sample)");
        TEST_ASSERT(near_rel(q.IntoHp(), s.q_hp, 1e-12), "Bridge flow into HP (WEC-Sim sample)");
        TEST_ASSERT(near_rel(q.IntoLp(), s.q_lp, 1e-12), "Bridge flow into LP (WEC-Sim sample)");
        const double sum = q.IntoChamberA() + q.IntoChamberB() + q.IntoHp() + q.IntoLp();
        TEST_NEAR(sum, 0.0, 1e-17, "Bridge node flows sum to zero");
        TEST_ASSERT(CheckValveBridge::ThrottlingPower(q, s.p_a, s.p_b, s.p_hp, s.p_lp) > 0.0,
                    "Throttling power is positive");
    }
    std::cout << "  bridge_against_wecsim_samples: passed\n";
}

// ── Cylinder chambers ───────────────────────────────────────────────

static void test_chamber_geometry_and_rates() {
    HydraulicCylinder cyl(wecsim_cylinder());
    TEST_ASSERT(cyl.HasChambers(), "Chamber data present");
    TEST_NEAR(cyl.ChamberVolumeA(0.0), 1.323, 1e-12, "Chamber A volume at x = 0");
    TEST_NEAR(cyl.ChamberVolumeB(0.0), 1.323, 1e-12, "Chamber B volume at x = 0");
    TEST_NEAR(cyl.ChamberVolumeA(1.0), 1.323 - 0.0378, 1e-12, "Positive x shrinks chamber A");
    TEST_NEAR(cyl.ChamberVolumeB(1.0), 1.323 + 0.0378, 1e-12, "Positive x grows chamber B");

    // With no valve flow a positive velocity raises p_A and lowers p_B.
    const double rate_a = cyl.ChamberPressureRateA(0.0, 0.5, 0.0);
    const double rate_b = cyl.ChamberPressureRateB(0.0, 0.5, 0.0);
    TEST_ASSERT(near_rel(rate_a, 1.86e9 / 1.323 * 0.0378 * 0.5, 1e-13), "dp_A/dt = beta A v / V_A");
    TEST_ASSERT(near_rel(rate_b, -1.86e9 / 1.323 * 0.0378 * 0.5, 1e-13), "dp_B/dt = -beta A v / V_B");
    // Inflow raises the pressure of its chamber.
    TEST_ASSERT(cyl.ChamberPressureRateA(0.0, 0.0, 1e-3) > 0.0, "Inflow raises p_A");
    TEST_ASSERT(cyl.ChamberPressureRateB(0.0, 0.0, 1e-3) > 0.0, "Inflow raises p_B");

    HydraulicCylinder plain(HydraulicCylinderParams{0.05});
    TEST_ASSERT(!plain.HasChambers(), "No chamber data by default");
    std::cout << "  chamber_geometry_and_rates: passed\n";
}

// The rate expressions close the WEC-Sim chamber update: the block advances
// its two pressures by forward Euler at the model step, p[k+1] = p[k] + dt rate[k].
static void test_chamber_one_step_update() {
    HydraulicCylinder cyl(wecsim_cylinder());
    const double dt = 0.01;
    for (const auto& s : kSamples) {
        const double p_a = s.p_a + dt * cyl.ChamberPressureRateA(s.x, s.v, s.q_a);
        const double p_b = s.p_b + dt * cyl.ChamberPressureRateB(s.x, s.v, s.q_b);
        TEST_ASSERT(near_rel(p_a, s.p_a_next, 1e-12), "Chamber A one-step update (WEC-Sim sample)");
        TEST_ASSERT(near_rel(p_b, s.p_b_next, 1e-12), "Chamber B one-step update (WEC-Sim sample)");
    }
    std::cout << "  chamber_one_step_update: passed\n";
}

static void test_cylinder_chamber_invalid() {
    auto make = [](double a, double b, double beta) {
        return [=] { HydraulicCylinder c(HydraulicCylinderParams{0.0378, a, b, beta}); };
    };
    expect_rejected(make(1.0, 1.0, 0.0), "bulk_modulus", "dead volumes without bulk modulus");
    expect_rejected(make(0.0, 1.0, 1.86e9), "dead_volume_a", "bulk modulus without dead_volume_a");
    expect_rejected(make(1.0, 0.0, 1.86e9), "dead_volume_b", "bulk modulus without dead_volume_b");
    expect_rejected(make(-1.0, 1.0, 1.86e9), "dead_volume_a", "negative dead_volume_a");
    expect_rejected(make(1.0, 1.0, std::numeric_limits<double>::quiet_NaN()), "bulk_modulus", "NaN bulk modulus");

    // A displacement beyond the oil column of a chamber has no pressure rate.
    HydraulicCylinder cyl(wecsim_cylinder());
    bool thrown_a = false, thrown_b = false;
    try {
        cyl.ChamberPressureRateA(35.0, 0.0, 0.0);
    } catch (const std::domain_error&) {
        thrown_a = true;
    }
    try {
        cyl.ChamberPressureRateB(-35.5, 0.0, 0.0);
    } catch (const std::domain_error&) {
        thrown_b = true;
    }
    TEST_ASSERT(thrown_a, "Empty chamber A rejected");
    TEST_ASSERT(thrown_b, "Empty chamber B rejected");
    std::cout << "  cylinder_chamber_invalid: passed\n";
}

// ── Accumulator initial oil ─────────────────────────────────────────

static void test_accumulator_initial_oil() {
    AccumulatorParams plain{8.5, 9.6e6, 1.4};
    TEST_NEAR(plain.initial_oil_volume, 0.0, 0.0, "initial_oil_volume defaults to zero");
    HydraulicAccumulator empty(plain);
    TEST_NEAR(empty.OilVolume(), 0.0, 0.0, "Accumulator starts empty by default");

    // Example of the diagnosis: LP gas 8.5 m^3 at 9.600 MPa with a 3 m^3
    // reserve is an 11.5 m^3 shell precharged to 6.29 MPa.
    const double v0 = 8.5, p0 = 1392.4 * kPsiToPa, reserve = 3.0;
    const AccumulatorParams params = accumulator_with_reserve(v0, p0, reserve);
    TEST_NEAR(params.total_volume, 11.5, 1e-12, "Shell volume with reserve");
    TEST_NEAR(params.precharge_pressure / 1e6, 6.29, 0.005, "Precharge of the equivalent shell [MPa]");
    HydraulicAccumulator acc(params);
    TEST_NEAR(acc.OilVolume(), reserve, 0.0, "Accumulator starts with the reserve");
    TEST_ASSERT(near_rel(acc.Pressure(), p0, 1e-14), "Initial pressure is p0");

    // Same pressure as the gas spring p0 (V0 / (V0 - dV))^1.4, including the
    // transferred volumes at which the unbounded law has negative oil.
    for (double dv : {-2.9, -1.155, -0.0876, 0.0, 0.6, 1.2}) {
        const double expected = p0 * std::pow(v0 / (v0 - dv), 1.4);
        acc.SetOilVolume(reserve + dv);
        TEST_NEAR(acc.OilVolume(), reserve + dv, 1e-15, "Reserve covers the transferred volume");
        TEST_ASSERT(near_rel(acc.Pressure(), expected, 1e-13), "Pressure equals the gas-spring curve");
    }
    // The reserve has an end: the state never goes below zero oil.
    acc.SetOilVolume(reserve - 3.5);
    TEST_NEAR(acc.OilVolume(), 0.0, 0.0, "Oil volume bounded at zero when the reserve is used up");

    auto make = [](double initial) {
        return [=] { HydraulicAccumulator a(AccumulatorParams{0.01, 10e6, 1.4, initial}); };
    };
    expect_rejected(make(-1e-6), "initial_oil_volume", "negative initial oil");
    expect_rejected(make(0.00995), "initial_oil_volume", "initial oil above 0.99 V");
    expect_rejected(make(std::numeric_limits<double>::quiet_NaN()), "initial_oil_volume", "NaN initial oil");
    std::cout << "  accumulator_initial_oil: passed\n";
}

// ── F2: chamber parameters with the ideal rectifier ─────────────────

static void expect_pto_rejected(const RectifiedHydraulicPTOParams& params, const std::string& field) {
    std::string message;
    try {
        RectifiedHydraulicPTO pto(params);
    } catch (const std::invalid_argument& e) {
        message = e.what();
    }
    TEST_ASSERT(message.find(field) != std::string::npos,
                "invalid " + field + " rejected at construction (message: '" + message + "')");
}

static void test_unused_parameters_rejected() {
    auto with = [](RectifiedHydraulicPTOParams p, auto edit) {
        edit(p);
        return p;
    };
    // Ideal rectifier: chamber and valve data would have no effect.
    auto chamber_data = [](auto& p) { p.cylinder = wecsim_cylinder(); };
    expect_pto_rejected(with(v1_params(), chamber_data), "dead_volume_a");
    expect_pto_rejected(with(v1_params(), [](auto& p) { p.initial_chamber_pressure_a = 2.0e7; }),
                        "initial_chamber_pressure_a");
    expect_pto_rejected(with(v1_params(), [](auto& p) { p.initial_chamber_pressure_b = 2.0e7; }),
                        "initial_chamber_pressure_b");
    expect_pto_rejected(with(v1_params(), [](auto& p) { p.check_valve.max_area = 0.002; }), "check_valve.max_area");
    expect_pto_rejected(with(v1_params(), [](auto& p) { p.check_valve.oil_density = 850.0; }),
                        "check_valve.oil_density");
    // A partial chamber set is rejected by the cylinder itself.
    expect_pto_rejected(with(v1_params(), [](auto& p) { p.cylinder.bulk_modulus = 1.86e9; }), "dead_volume_a");
    expect_pto_rejected(with(v1_params(), [](auto& p) { p.cylinder.dead_volume_b = 1.0; }), "dead_volume_a");

    // Chamber bridge: its data is required.
    expect_pto_rejected(with(matched_params(), [](auto& p) { p.cylinder = HydraulicCylinderParams{0.0378}; }),
                        "bulk_modulus");
    expect_pto_rejected(with(matched_params(), [](auto& p) { p.initial_chamber_pressure_a = 0.0; }),
                        "initial_chamber_pressure_a");
    expect_pto_rejected(with(matched_params(), [](auto& p) { p.check_valve = OrificeCheckValveParams{}; }),
                        "discharge_coefficient");

    // The message says why.
    std::string message;
    try {
        RectifiedHydraulicPTO pto(with(v1_params(), chamber_data));
    } catch (const std::invalid_argument& e) {
        message = e.what();
    }
    TEST_ASSERT(message.find("kIdealRectifier") != std::string::npos,
                "Message names the bridge model (message: '" + message + "')");
    std::cout << "  unused_parameters_rejected: passed\n";
}

// ── F1: accumulator limits ──────────────────────────────────────────

// The v1 update of 46cc14b on the component classes: independent clamped
// accumulator updates, forward Euler, no controller.
struct V1Reference {
    HydraulicAccumulator hp, lp;
    HydraulicMotor motor;
    double area, inertia, damping, eps, speed = 0.0;
    int substeps;
    explicit V1Reference(const RectifiedHydraulicPTOParams& p)
        : hp(p.hp_accumulator), lp(p.lp_accumulator), motor(p.motor), area(p.cylinder.piston_area),
          inertia(p.generator_inertia), damping(p.generator_damping), eps(p.velocity_smoothing),
          substeps(p.num_substeps) {}
    double Step(double v, double dt) {
        const double sign = v / std::sqrt(v * v + eps * eps);
        const double dt_sub = dt / substeps;
        for (int i = 0; i < substeps; ++i) {
            const double q_rect = area * v * sign;
            const double q_motor = motor.ComputeFlow(speed);
            hp.SetOilVolume(hp.OilVolume() + (q_rect - q_motor) * dt_sub);
            lp.SetOilVolume(lp.OilVolume() + (q_motor - q_rect) * dt_sub);
            const double torque = motor.ComputeTorque(hp.Pressure() - lp.Pressure());
            speed += (torque - damping * speed) / inertia * dt_sub;
            if (speed < 0.0) speed = 0.0;
        }
        return -sign * (hp.Pressure() - lp.Pressure()) * area;
    }
};

static double wave_velocity(double t) { return 0.6 * std::sin(2.0 * kPi * t / 8.0); }           // [m/s]
static double wave_displacement(double t) { return -0.6 * 8.0 / (2.0 * kPi) * std::cos(2.0 * kPi * t / 8.0); }  // [m]

// Explicit make-up policy: the states are those of v1, and what the clamps add is reported.
static void test_makeup_is_measured_and_v1_unchanged() {
    // Largest difference from the reference and the reference's peak magnitude over the run.
    struct Deviation {
        double max_diff = 0.0, peak = 0.0;
        void Add(double value, double reference_value) {
            max_diff = std::max(max_diff, std::abs(value - reference_value));
            peak = std::max(peak, std::abs(reference_value));
        }
        // A quantity that is always zero in the reference must be exactly zero.
        bool Within(double relative_tolerance) const { return max_diff <= relative_tolerance * peak; }
    };
    const auto params = v1_params();
    RectifiedHydraulicPTO pto(params);
    V1Reference reference(params);
    const double dt = 0.01;
    Deviation force_dev, hp_dev, lp_dev, speed_dev;
    bool nonnegative = true;
    PTODiagnostics d{};
    pto.ComputeForce(0.0, wave_velocity(0.0), 0.0);
    double t_previous = 0.0;
    for (int i = 1; i <= 4000; ++i) {
        const double t = i * dt;
        const double force = pto.ComputeForce(0.0, wave_velocity(t), t);
        // The class takes its step from the time difference of successive calls.
        const double expected = reference.Step(wave_velocity(t), t - t_previous);
        t_previous = t;
        d = pto.GetDiagnostics();
        force_dev.Add(force, expected);
        hp_dev.Add(d.hp_oil_volume, reference.hp.OilVolume());
        lp_dev.Add(d.lp_oil_volume, reference.lp.OilVolume());
        speed_dev.Add(d.motor_speed, reference.speed);
        nonnegative = nonnegative && d.hp_oil_volume >= 0.0 && d.lp_oil_volume >= 0.0;
    }
    // FMA contraction (e.g. Apple clang on arm64) of the reference's one-expression oil update leaves
    // roundoff differences (one ULP of the oil volume), so each quantity is compared to 1e-12 of its own peak.
    const double rel_tol = 1e-12;
    TEST_ASSERT(force_dev.Within(rel_tol), "v1 force matches the 46cc14b update to 1e-12 relative");
    TEST_ASSERT(hp_dev.Within(rel_tol) && lp_dev.Within(rel_tol) && speed_dev.Within(rel_tol),
                "v1 states match the 46cc14b update to 1e-12 relative");
    TEST_ASSERT(nonnegative, "Oil volumes never negative");

    // With accumulators that start empty the LP side is at its lower bound
    // from the first stroke: the oil it cannot give appears in the circuit.
    const double created = d.hp_oil_volume + d.lp_oil_volume;  // initial sum is zero
    TEST_ASSERT(created > 0.1, "v1 circuit gains oil at the LP bound");
    TEST_ASSERT(near_rel(d.hp_makeup_volume + d.lp_makeup_volume, created, 1e-9),
                "Make-up volume equals the oil gained");
    TEST_ASSERT(d.lp_makeup_volume > 0.0, "Make-up is at the LP bound");
    TEST_ASSERT(d.makeup_energy > 0.0, "Make-up energy is reported");
    TEST_ASSERT(near_rel(d.makeup_energy, params.lp_accumulator.precharge_pressure * d.lp_makeup_volume +
                                              params.hp_accumulator.precharge_pressure * d.hp_makeup_volume,
                         1e-9),
                "Make-up energy is p dV at the bounds");
    TEST_NEAR(d.blocked_volume, 0.0, 0.0, "No blocked volume under the make-up policy");
    std::cout << "  makeup_is_measured_and_v1_unchanged: passed (make-up " << created << " m^3, "
              << d.makeup_energy / 1e6 << " MJ in 40 s; largest difference from the 46cc14b update: force "
              << force_dev.max_diff << " N, HP oil " << hp_dev.max_diff << " m^3, LP oil " << lp_dev.max_diff
              << " m^3, motor speed " << speed_dev.max_diff << " rad/s)\n";
}

// The defaults and the named presets. A bare RectifiedHydraulicPTOParams is the
// ideal rectifier with a closed circuit (kConserveVolume); the make-up policy,
// which creates oil at the accumulator bounds, must be asked for.
static void test_defaults_and_presets() {
    const RectifiedHydraulicPTOParams bare{};
    TEST_ASSERT(bare.bridge_model == BridgeModel::kIdealRectifier, "Bare params: ideal rectifier");
    TEST_ASSERT(bare.accumulator_limit_policy == AccumulatorLimitPolicy::kConserveVolume,
                "Bare params: conserve volume, not make-up");
    TEST_NEAR(bare.hp_accumulator.initial_oil_volume, 0.0, 0.0, "Bare params: accumulators start empty");

    const auto conserve = IdealRectifierConserveVolumeParams();
    TEST_ASSERT(conserve.bridge_model == BridgeModel::kIdealRectifier &&
                    conserve.accumulator_limit_policy == AccumulatorLimitPolicy::kConserveVolume,
                "Conserve preset: ideal rectifier + conserve volume");
    const auto makeup = IdealRectifierMakeUpParams();
    TEST_ASSERT(makeup.bridge_model == BridgeModel::kIdealRectifier &&
                    makeup.accumulator_limit_policy == AccumulatorLimitPolicy::kIdealMakeUp,
                "Make-up preset: ideal rectifier + make-up");
    const auto chambers = CompressibleChambersConserveVolumeParams();
    TEST_ASSERT(chambers.bridge_model == BridgeModel::kCompressibleChambers &&
                    chambers.accumulator_limit_policy == AccumulatorLimitPolicy::kConserveVolume,
                "Chamber preset: compressible chambers + conserve volume");

    // The presets set the circuit choice only: no device data.
    TEST_NEAR(conserve.cylinder.piston_area, 0.0, 0.0, "Presets carry no cylinder data");
    TEST_NEAR(makeup.hp_accumulator.total_volume, 0.0, 0.0, "Presets carry no accumulator data");
    TEST_NEAR(chambers.motor.displacement, 0.0, 0.0, "Presets carry no motor data");

    // The chamber preset still needs the chamber and valve data; with the data it builds.
    expect_rejected([&] { RectifiedHydraulicPTO pto(with_v1_device(chambers)); }, "bulk_modulus",
                    "Chamber preset without chamber data");
    {
        auto p = matched_params();
        const auto from_preset = CompressibleChambersConserveVolumeParams();
        TEST_ASSERT(p.bridge_model == from_preset.bridge_model &&
                        p.accumulator_limit_policy == from_preset.accumulator_limit_policy,
                    "Matched test data uses the chamber preset's circuit choice");
    }
    // Ideal rectifier with chamber data is still rejected for every preset.
    for (auto base : {RectifiedHydraulicPTOParams{}, conserve, makeup}) {
        auto p = with_v1_device(base);
        p.cylinder.dead_volume_a = 1.0;
        expect_rejected([&] { RectifiedHydraulicPTO pto(p); }, "dead_volume_a",
                        "Chamber data with the ideal rectifier");
    }

    // The v1-sized device with empty accumulators under the new default: no
    // oil is created. Run side by side with the conserve preset (identical)
    // and with make-up (which invents oil).
    RectifiedHydraulicPTO by_default(with_v1_device(RectifiedHydraulicPTOParams{}));
    RectifiedHydraulicPTO by_preset(with_v1_device(conserve));
    RectifiedHydraulicPTO by_makeup(v1_params());
    double max_force_diff = 0.0, max_oil = 0.0;
    PTODiagnostics d{};
    by_default.ComputeForce(0.0, wave_velocity(0.0), 0.0);
    by_preset.ComputeForce(0.0, wave_velocity(0.0), 0.0);
    by_makeup.ComputeForce(0.0, wave_velocity(0.0), 0.0);
    for (int i = 1; i <= 4000; ++i) {
        const double t = i * 0.01;
        const double f_default = by_default.ComputeForce(0.0, wave_velocity(t), t);
        const double f_preset = by_preset.ComputeForce(0.0, wave_velocity(t), t);
        by_makeup.ComputeForce(0.0, wave_velocity(t), t);
        max_force_diff = std::max(max_force_diff, std::abs(f_default - f_preset));
        d = by_default.GetDiagnostics();
        max_oil = std::max(max_oil, d.hp_oil_volume + d.lp_oil_volume);
    }
    TEST_NEAR(max_force_diff, 0.0, 0.0, "Bare default equals the conserve preset");
    TEST_NEAR(d.hp_makeup_volume, 0.0, 0.0, "Default: no HP make-up oil");
    TEST_NEAR(d.lp_makeup_volume, 0.0, 0.0, "Default: no LP make-up oil");
    TEST_NEAR(d.makeup_energy, 0.0, 0.0, "Default: no make-up energy");
    TEST_ASSERT(max_oil <= 0.0, "Default: HP + LP oil never rises above its initial value of zero");
    TEST_ASSERT(d.blocked_volume > 0.05, "Default: the oil that an empty circuit cannot supply is reported as blocked");
    const auto dm = by_makeup.GetDiagnostics();
    TEST_ASSERT(dm.hp_oil_volume + dm.lp_oil_volume > 0.1 && dm.lp_makeup_volume > 0.0,
                "Explicit make-up preset still invents oil with the same empty device");
    std::cout << "  defaults_and_presets: passed (default blocked " << d.blocked_volume
              << " m^3, make-up preset created " << dm.hp_oil_volume + dm.lp_oil_volume << " m^3)\n";
}

// Conserving policy with the ideal rectifier: HP + LP oil is constant.
static void test_conserving_policy_ideal_rectifier() {
    // (a) Accumulators that start empty have no oil to move: nothing is
    // pumped, the shortfall is reported, and no oil is created.
    {
        auto params = v1_params();
        params.accumulator_limit_policy = AccumulatorLimitPolicy::kConserveVolume;
        RectifiedHydraulicPTO pto(params);
        double t = 0.0;
        bool at_zero = true;
        for (int i = 0; i <= 1000; ++i, t += 0.01) {
            pto.ComputeForce(0.0, wave_velocity(t), t);
            const auto d = pto.GetDiagnostics();
            at_zero = at_zero && d.hp_oil_volume == 0.0 && d.lp_oil_volume == 0.0;
        }
        const auto d = pto.GetDiagnostics();
        TEST_ASSERT(at_zero, "No oil appears in an empty circuit");
        TEST_ASSERT(d.blocked_volume > 0.05, "Blocked volume reported");
        TEST_NEAR(d.hp_makeup_volume + d.lp_makeup_volume, 0.0, 0.0, "No make-up under the conserving policy");
        TEST_NEAR(d.hp_pressure, params.hp_accumulator.precharge_pressure, 1e-6, "HP stays at precharge");
    }
    // (b) With a reserve the circuit pumps, and HP + LP oil stays constant.
    {
        auto params = v1_params();
        params.accumulator_limit_policy = AccumulatorLimitPolicy::kConserveVolume;
        params.hp_accumulator = accumulator_with_reserve(8.5, 2784.7 * kPsiToPa, 1.0);
        params.lp_accumulator = accumulator_with_reserve(8.5, 1392.4 * kPsiToPa, 6.5);
        RectifiedHydraulicPTO pto(params);
        double t = 0.0, max_drift = 0.0;
        bool nonnegative = true;
        for (int i = 0; i <= 4000; ++i, t += 0.01) {
            pto.ComputeForce(0.0, wave_velocity(t), t);
            const auto d = pto.GetDiagnostics();
            max_drift = std::max(max_drift, std::abs(d.hp_oil_volume + d.lp_oil_volume - 7.5));
            nonnegative = nonnegative && d.hp_oil_volume >= 0.0 && d.lp_oil_volume >= 0.0;
        }
        const auto d = pto.GetDiagnostics();
        // 80000 transfers of about 1e-5 m^3 between volumes of order 1 to 7 m^3.
        std::cout << "    HP + LP oil drift with a reserve: " << max_drift << " m^3\n";
        TEST_ASSERT(max_drift < 1e-10, "HP + LP oil constant to round-off");
        TEST_ASSERT(nonnegative, "Oil volumes never negative");
        TEST_ASSERT(d.hp_oil_volume > 1.05, "HP accumulator charges from the LP reserve");
        TEST_NEAR(d.blocked_volume, 0.0, 0.0, "Nothing blocked while the reserve lasts");
        TEST_NEAR(d.hp_makeup_volume + d.lp_makeup_volume, 0.0, 0.0, "No make-up");
        TEST_NEAR(d.makeup_energy, 0.0, 0.0, "No make-up energy");
    }
    // (c) A small reserve runs out: the pump is starved, oil is still conserved.
    {
        auto params = v1_params();
        params.accumulator_limit_policy = AccumulatorLimitPolicy::kConserveVolume;
        params.lp_accumulator = accumulator_with_reserve(8.5, 1392.4 * kPsiToPa, 0.02);
        RectifiedHydraulicPTO pto(params);
        double t = 0.0, max_drift = 0.0, min_lp = 1.0;
        for (int i = 0; i <= 4000; ++i, t += 0.01) {
            pto.ComputeForce(0.0, wave_velocity(t), t);
            const auto d = pto.GetDiagnostics();
            max_drift = std::max(max_drift, std::abs(d.hp_oil_volume + d.lp_oil_volume - 0.02));
            min_lp = std::min(min_lp, d.lp_oil_volume);
        }
        const auto d = pto.GetDiagnostics();
        std::cout << "    HP + LP oil drift with an exhausted reserve: " << max_drift << " m^3\n";
        TEST_ASSERT(max_drift < 1e-13, "HP + LP oil constant when the reserve runs out");
        TEST_ASSERT(min_lp >= 0.0, "LP oil never negative");
        TEST_ASSERT(d.blocked_volume > 0.1, "Starved volume reported");
        TEST_ASSERT(d.motor_speed > 0.0 && std::isfinite(d.motor_speed), "Motor runs on the oil that circulates");
    }
    std::cout << "  conserving_policy_ideal_rectifier: passed\n";
}

// A starved motor delivers no shaft power: with the HP accumulator empty and
// no pumping, the motor does not start although HP - LP > 0.
static void test_starved_motor_has_no_torque() {
    auto params = v1_params();
    params.accumulator_limit_policy = AccumulatorLimitPolicy::kConserveVolume;
    params.lp_accumulator = accumulator_with_reserve(8.5, 1392.4 * kPsiToPa, 1.0);
    RectifiedHydraulicPTO pto(params);
    double t = 0.0;
    for (int i = 0; i <= 500; ++i, t += 0.01) pto.ComputeForce(0.0, 0.0, t);
    const auto d = pto.GetDiagnostics();
    TEST_ASSERT(d.hp_pressure > d.lp_pressure, "Pressure difference present");
    TEST_NEAR(d.hp_oil_volume, 0.0, 0.0, "HP accumulator empty");
    TEST_ASSERT(d.motor_speed < 1e-3, "Motor does not run without oil flow");
    TEST_NEAR(d.motor_flow, 0.0, 1e-9, "No motor flow delivered");
    std::cout << "  starved_motor_has_no_torque: passed\n";
}

// ── Chamber bridge assembly ─────────────────────────────────────────

struct ChamberRun {
    PTODiagnostics last{};
    double absorbed = 0.0;         // integral of -F v [J]
    double chamber_inflow = 0.0;   // net oil volume into the two chambers [m^3]
    double hp_inflow = 0.0;        // volume through the two HP-side valves [m^3]
    double max_flow_reversal = 0.0;
    bool finite = true, nonnegative_oil = true;
    std::vector<double> force, hp_flow;
};

static ChamberRun run_chamber(const RectifiedHydraulicPTOParams& params, double duration, double dt) {
    RectifiedHydraulicPTO pto(params);
    ChamberRun r;
    const long steps = std::lround(duration / dt);
    pto.ComputeForce(wave_displacement(0.0), wave_velocity(0.0), 0.0);
    for (long i = 1; i <= steps; ++i) {
        const double t = i * dt;
        const double v = wave_velocity(t);
        const double force = pto.ComputeForce(wave_displacement(t), v, t);
        const auto d = pto.GetDiagnostics();
        r.absorbed += -force * v * dt;
        r.chamber_inflow += (-d.valve_flow_a_to_hp + d.valve_flow_lp_to_a - d.valve_flow_b_to_hp +
                             d.valve_flow_lp_to_b) * dt;
        r.hp_inflow += d.flow_rate * dt;
        r.finite = r.finite && std::isfinite(force) && std::isfinite(d.chamber_pressure_a) &&
                   std::isfinite(d.chamber_pressure_b) && std::isfinite(d.hp_pressure);
        r.nonnegative_oil = r.nonnegative_oil && d.hp_oil_volume >= 0.0 && d.lp_oil_volume >= 0.0;
        r.force.push_back(force);
        r.hp_flow.push_back(d.flow_rate);
        r.last = d;
    }
    return r;
}

static void test_chamber_force_and_diagnostics() {
    const auto params = matched_params();
    RectifiedHydraulicPTO pto(params);
    // Equal initial chamber pressures: no force at the first call.
    TEST_NEAR(pto.ComputeForce(0.0, 0.0, 0.0), 0.0, 0.0, "No force with equal chamber pressures");
    // A positive velocity compresses chamber A: the force opposes it.
    double t = 0.0, x = 0.0;
    for (int i = 0; i < 20; ++i) {
        t += 0.01;
        x += 0.5 * 0.01;
        pto.ComputeForce(x, 0.5, t);
    }
    auto d = pto.GetDiagnostics();
    // (Both chambers start above the HP pressure in this case and vent to it,
    // so p_A is compared with p_B, not with its initial value.)
    TEST_ASSERT(d.chamber_pressure_a > d.chamber_pressure_b, "Positive velocity leaves p_A above p_B");
    TEST_ASSERT(d.cylinder_force < 0.0, "Chamber force opposes positive velocity");
    TEST_ASSERT(near_rel(d.cylinder_force, -(d.chamber_pressure_a - d.chamber_pressure_b) * 0.0378, 1e-14),
                "F = -(p_A - p_B) A");
    // Oil spring with the valves shut (chamber pressures between LP and HP):
    // beta A^2 (1/V_A + 1/V_B) = 4.018 MN/m at mid stroke, so 10 mm give 40.18 kN.
    auto shut = params;
    shut.initial_chamber_pressure_a = 15.0e6;
    shut.initial_chamber_pressure_b = 15.0e6;
    RectifiedHydraulicPTO spring(shut);
    spring.ComputeForce(0.0, 1.0, 0.0);
    const double spring_force = spring.ComputeForce(0.01, 1.0, 0.01);  // 1 m/s for 0.01 s
    const double stiffness = 1.86e9 * 0.0378 * 0.0378 * (2.0 / 1.323);
    TEST_ASSERT(near_rel(spring_force, -stiffness * 0.01, 2e-3), "Oil spring of 4.018 MN/m with the valves shut");
    // Repeated call at the same time returns the cached force and leaves the state.
    const double f1 = pto.ComputeForce(x, 0.5, t);
    const double f2 = pto.ComputeForce(x + 1.0, -3.0, t);
    TEST_NEAR(f1, f2, 0.0, "Cached force at a repeated time (chamber bridge)");
    TEST_NEAR(pto.GetDiagnostics().chamber_pressure_a, d.chamber_pressure_a, 0.0, "State unchanged by a repeated call");

    // A displacement that empties a chamber is rejected.
    bool thrown = false;
    try {
        pto.ComputeForce(36.0, 0.0, t + 0.01);
    } catch (const std::domain_error&) {
        thrown = true;
    }
    TEST_ASSERT(thrown, "Displacement beyond the oil column rejected");
    std::cout << "  chamber_force_and_diagnostics: passed\n";
}

// Oil accounting of the chamber bridge under the conserving policy: the
// accumulators change only by what passes the valves and the motor.
static void test_chamber_volume_conservation() {
    const auto params = matched_params();
    const double initial_oil = params.hp_accumulator.initial_oil_volume + params.lp_accumulator.initial_oil_volume;
    const ChamberRun r = run_chamber(params, 40.0, 0.01);
    const auto& d = r.last;
    TEST_ASSERT(r.finite, "Chamber run finite");
    TEST_ASSERT(r.nonnegative_oil, "Oil volumes never negative");
    // HP + LP oil + net oil taken up by the chambers = initial oil.
    const double balance = d.hp_oil_volume + d.lp_oil_volume + r.chamber_inflow - initial_oil;
    TEST_ASSERT(std::abs(balance) < 1e-12, "Accumulator oil changes only by the net flow into the chambers");
    TEST_ASSERT(std::abs(r.chamber_inflow) < 0.05, "Net chamber uptake is the oil compression only");
    TEST_NEAR(d.hp_makeup_volume, 0.0, 0.0, "No HP make-up");
    TEST_NEAR(d.lp_makeup_volume, 0.0, 0.0, "No LP make-up");
    TEST_NEAR(d.makeup_energy, 0.0, 0.0, "No make-up energy");
    TEST_NEAR(d.blocked_volume, 0.0, 0.0, "Nothing blocked");
    TEST_NEAR(d.chamber_floor_time, 0.0, 0.0, "Chamber pressures stay above the floor");
    // Compressibility: less than the swept volume reaches the HP side.
    const double swept = 0.0378 * 0.6 * (2.0 / kPi) * 40.0;  // A * mean |v| * T
    TEST_ASSERT(r.hp_inflow > 0.0 && r.hp_inflow < swept, "Delivered volume below the swept volume");
    // Energy: valves dissipate part of the absorbed energy, never more than it.
    TEST_ASSERT(r.absorbed > 0.0, "Energy absorbed");
    TEST_ASSERT(d.valve_throttling_energy > 0.0 && d.valve_throttling_energy < r.absorbed,
                "Valve throttling is a part of the absorbed energy");
    std::cout << "  chamber_volume_conservation: passed (delivered/swept " << r.hp_inflow / swept
              << ", throttling/absorbed " << d.valve_throttling_energy / r.absorbed << ", oil balance "
              << balance << " m^3)\n";
}

// The same motion under the make-up policy with accumulators that start
// empty: oil is added at the bounds and the amount is reported.
static void test_chamber_makeup_is_measured() {
    auto params = matched_params();
    params.accumulator_limit_policy = AccumulatorLimitPolicy::kIdealMakeUp;
    params.hp_accumulator = AccumulatorParams{8.5, 2784.7 * kPsiToPa, 1.4};
    params.lp_accumulator = AccumulatorParams{8.5, 1392.4 * kPsiToPa, 1.4};
    const ChamberRun r = run_chamber(params, 40.0, 0.01);
    const auto& d = r.last;
    const double makeup = d.hp_makeup_volume + d.lp_makeup_volume;
    TEST_ASSERT(makeup > 0.01, "Make-up reported with accumulators that start empty");
    const double balance = d.hp_oil_volume + d.lp_oil_volume + r.chamber_inflow - makeup;
    TEST_ASSERT(std::abs(balance) < 1e-12, "Oil balance closes with the reported make-up");
    TEST_ASSERT(r.nonnegative_oil, "Oil volumes never negative");
    std::cout << "  chamber_makeup_is_measured: passed (make-up " << makeup << " m^3)\n";
}

// When the LP reserve runs out under the conserving policy the valves are
// starved: nothing is created, the shortfall is reported.
static void test_chamber_reserve_exhausted() {
    auto params = matched_params();
    params.lp_accumulator = accumulator_with_reserve(8.5, 1392.4 * kPsiToPa, 0.01);
    const double initial_oil = params.hp_accumulator.initial_oil_volume + params.lp_accumulator.initial_oil_volume;
    const ChamberRun r = run_chamber(params, 40.0, 0.01);
    const auto& d = r.last;
    TEST_ASSERT(r.finite, "Run finite with an exhausted reserve");
    TEST_ASSERT(r.nonnegative_oil, "Oil volumes never negative");
    TEST_ASSERT(d.blocked_volume > 0.0, "Shortfall reported");
    TEST_NEAR(d.hp_makeup_volume + d.lp_makeup_volume, 0.0, 0.0, "No make-up");
    const double balance = d.hp_oil_volume + d.lp_oil_volume + r.chamber_inflow - initial_oil;
    TEST_ASSERT(std::abs(balance) < 1e-12, "Oil balance closes with an exhausted reserve");
    TEST_ASSERT(d.chamber_pressure_a >= 0.0 && d.chamber_pressure_b >= 0.0, "Chamber pressures not below the floor");
    std::cout << "  chamber_reserve_exhausted: passed (blocked " << d.blocked_volume << " m^3, floor time "
              << d.chamber_floor_time << " s)\n";
}

// Stability: the chamber and valve pair is stiff. With one sub-step per call
// the explicit index h (beta / V) dQ/dp is far above 2 for a short chamber,
// and the valve flow must still be free of step-to-step alternation.
static void test_chamber_integration_is_stable() {
    auto params = matched_params();
    params.cylinder.dead_volume_a = 0.0378 * 2.0;  // 2 m oil columns: 17.5 times stiffer than the reference
    params.cylinder.dead_volume_b = 0.0378 * 2.0;
    params.num_substeps = 1;
    const ChamberRun coarse = run_chamber(params, 16.0, 0.01);
    params.num_substeps = 40;
    const ChamberRun fine = run_chamber(params, 16.0, 0.01);

    // Explicit index at the peak of the valve opening for these values.
    OrificeCheckValve valve(params.check_valve);
    const double index = 0.01 * 1.86e9 / params.cylinder.dead_volume_a * valve.FlowDerivative(0.75e6);
    TEST_ASSERT(index > 20.0, "Case is far outside the explicit stability limit");

    // Alternation: count sign changes of the step-to-step change of the HP inflow
    // while a valve is passing flow. A smooth pulse has two per half cycle.
    int alternations = 0;
    for (size_t k = 2; k < coarse.hp_flow.size(); ++k) {
        const double d1 = coarse.hp_flow[k - 1] - coarse.hp_flow[k - 2];
        const double d2 = coarse.hp_flow[k] - coarse.hp_flow[k - 1];
        if (coarse.hp_flow[k] > 1e-3 && d1 * d2 < 0.0) ++alternations;
    }
    TEST_ASSERT(alternations <= 8, "No step-to-step alternation of the valve flow (" +
                                       std::to_string(alternations) + " sign changes in 4 pulses)");
    const double peak = *std::max_element(coarse.hp_flow.begin(), coarse.hp_flow.end());
    TEST_ASSERT(peak < 1.02 * 0.0378 * 0.6, "Valve flow bounded by the piston flow");
    TEST_ASSERT(near_rel(coarse.absorbed, fine.absorbed, 0.02), "One sub-step within 2 % of 40 sub-steps (energy)");
    TEST_ASSERT(near_rel(coarse.hp_inflow, fine.hp_inflow, 0.02), "One sub-step within 2 % of 40 sub-steps (volume)");
    std::cout << "  chamber_integration_is_stable: passed (explicit index " << index << ", absorbed "
              << coarse.absorbed / 1e6 << " vs " << fine.absorbed / 1e6 << " MJ)\n";
}

// Convergence with the number of sub-steps (first-order scheme).
static void test_chamber_substep_convergence() {
    auto params = matched_params();
    double previous = 0.0, previous_error = 0.0;
    params.num_substeps = 320;
    const double reference = run_chamber(params, 16.0, 0.01).absorbed;
    bool decreasing = true;
    for (int n : {5, 20, 80}) {
        params.num_substeps = n;
        const double absorbed = run_chamber(params, 16.0, 0.01).absorbed;
        const double error = std::abs(absorbed - reference) / reference;
        std::cout << "    " << n << " sub-steps: absorbed " << absorbed / 1e6 << " MJ, difference from 320: "
                  << error << "\n";
        if (previous != 0.0) decreasing = decreasing && error < previous_error;
        previous = absorbed;
        previous_error = error;
    }
    TEST_ASSERT(decreasing, "Difference from the 320 sub-step result falls with the number of sub-steps");
    TEST_ASSERT(previous_error < 2e-3, "80 sub-steps within 0.2 % of 320 sub-steps");
    std::cout << "  chamber_substep_convergence: passed\n";
}

// Limit: with very stiff oil and wide-open valves the chamber bridge tends
// to the ideal rectifier (v1 equations) with the same accumulators.
static void test_chamber_tends_to_ideal_rectifier() {
    auto ideal = v1_params();
    ideal.accumulator_limit_policy = AccumulatorLimitPolicy::kConserveVolume;
    ideal.hp_accumulator = accumulator_with_reserve(8.5, 2784.7 * kPsiToPa, 1.0);
    ideal.lp_accumulator = accumulator_with_reserve(8.5, 1392.4 * kPsiToPa, 6.5);
    ideal.velocity_smoothing = 1e-4;  // m/s: a sharp rectifier, as the limit of the valves

    const double dt = 0.01, duration = 40.0;
    RectifiedHydraulicPTO pto(ideal);
    double absorbed_ideal = 0.0;
    pto.ComputeForce(0.0, wave_velocity(0.0), 0.0);
    for (long i = 1; i <= std::lround(duration / dt); ++i) {
        const double t = i * dt;
        absorbed_ideal += -pto.ComputeForce(0.0, wave_velocity(t), t) * wave_velocity(t) * dt;
    }
    const auto d_ideal = pto.GetDiagnostics();

    // Oil columns of 35 m (the reference case) and 2 m (the motion amplitude
    // is 0.76 m), then 2 m with 100 times the bulk modulus, each with valves
    // that open fully by 20 kPa.
    struct Case { double column, bulk_factor; };
    double previous_difference = 1.0;
    bool monotonic = true;
    double last_difference = 1.0, last_hp_difference = 1.0;
    for (const Case c : {Case{35.0, 1.0}, Case{2.0, 1.0}, Case{2.0, 100.0}}) {
        auto params = matched_params();
        params.cylinder.dead_volume_a = 0.0378 * c.column;
        params.cylinder.dead_volume_b = 0.0378 * c.column;
        params.cylinder.bulk_modulus = 1.86e9 * c.bulk_factor;
        params.check_valve.max_area = 0.05;
        params.check_valve.opening_pressure_min = 1.0e3;
        params.check_valve.opening_pressure_max = 2.0e4;
        const ChamberRun r = run_chamber(params, duration, dt);
        const double difference = std::abs(r.absorbed - absorbed_ideal) / absorbed_ideal;
        const double hp_difference = std::abs(r.last.hp_oil_volume - d_ideal.hp_oil_volume) /
                                     (d_ideal.hp_oil_volume - 1.0);
        std::cout << "    oil column " << c.column << " m, bulk modulus x" << c.bulk_factor << ": absorbed "
                  << r.absorbed / 1e6 << " MJ (ideal rectifier " << absorbed_ideal / 1e6 << "), difference "
                  << difference << "; HP oil gained difference " << hp_difference << "\n";
        monotonic = monotonic && difference < previous_difference;
        previous_difference = difference;
        last_difference = difference;
        last_hp_difference = hp_difference;
        TEST_ASSERT(r.finite, "Stiff chamber run finite");
    }
    TEST_ASSERT(monotonic, "Difference from the ideal rectifier falls as the oil spring stiffens");
    TEST_ASSERT(last_difference < 0.01, "Absorbed energy within 1 % of the ideal rectifier in the stiff limit");
    TEST_ASSERT(last_hp_difference < 0.01, "HP oil gained within 1 % of the ideal rectifier in the stiff limit");
    std::cout << "  chamber_tends_to_ideal_rectifier: passed\n";
}

// ── Main ───────────────────────────────────────────────────────────

int main() {
    std::cout << "test_hydraulic_chamber_bridge:\n";

    test_valve_law_traced_values();
    test_valve_derivative();
    test_valve_invalid_params();
    test_bridge_against_wecsim_samples();

    test_chamber_geometry_and_rates();
    test_chamber_one_step_update();
    test_cylinder_chamber_invalid();

    test_accumulator_initial_oil();

    test_unused_parameters_rejected();

    test_defaults_and_presets();
    test_makeup_is_measured_and_v1_unchanged();
    test_conserving_policy_ideal_rectifier();
    test_starved_motor_has_no_torque();

    test_chamber_force_and_diagnostics();
    test_chamber_volume_conservation();
    test_chamber_makeup_is_measured();
    test_chamber_reserve_exhausted();
    test_chamber_integration_is_stable();
    test_chamber_substep_convergence();
    test_chamber_tends_to_ideal_rectifier();

    test_results.Summary();
    return test_results.failed > 0 ? 1 : 0;
}
