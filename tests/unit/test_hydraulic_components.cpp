#include <seastack/pto/hydraulic/hydraulic_cylinder.h>
#include <seastack/pto/hydraulic/hydraulic_accumulator.h>
#include <seastack/pto/hydraulic/hydraulic_motor.h>

#include "test_macros.h"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

using namespace seastack::pto;

static constexpr double kTol = 1e-10;

static TestResults test_results;

// ── HydraulicCylinder ──────────────────────────────────────────────

static void test_cylinder_flow() {
    HydraulicCylinderParams p{};
    p.piston_area = 0.05;  // m^2
    HydraulicCylinder cyl(p);

    TEST_NEAR(cyl.ComputeFlow(1.0), 0.05, kTol, "Cylinder flow at v=1");
    TEST_NEAR(cyl.ComputeFlow(-2.0), -0.10, kTol, "Cylinder flow at v=-2");
    TEST_NEAR(cyl.ComputeFlow(0.0), 0.0, kTol, "Cylinder flow at v=0");
    std::cout << "  cylinder_flow: passed\n";
}

static void test_cylinder_force() {
    HydraulicCylinderParams p{};
    p.piston_area = 0.05;
    HydraulicCylinder cyl(p);

    // F = (P_a - P_b) * A_p
    TEST_NEAR(cyl.ComputeForce(20e6, 10e6), 500000.0, kTol,
              "Cylinder force positive dp");
    TEST_NEAR(cyl.ComputeForce(10e6, 20e6), -500000.0, kTol,
              "Cylinder force negative dp");
    TEST_NEAR(cyl.ComputeForce(15e6, 15e6), 0.0, kTol,
              "Cylinder force zero dp");
    std::cout << "  cylinder_force: passed\n";
}

static void test_cylinder_accessor() {
    HydraulicCylinderParams p{};
    p.piston_area = 0.0378;
    HydraulicCylinder cyl(p);
    TEST_NEAR(cyl.piston_area(), 0.0378, kTol, "Piston area getter");
    std::cout << "  cylinder_accessor: passed\n";
}

// ── HydraulicAccumulator ───────────────────────────────────────────

static void test_accumulator_precharge() {
    AccumulatorParams p{};
    p.total_volume = 0.01;        // 10 L
    p.precharge_pressure = 10e6;  // 10 MPa
    p.gamma = 1.4;
    HydraulicAccumulator acc(p);

    // At precharge (oil_volume = 0), pressure = P_0
    TEST_NEAR(acc.OilVolume(), 0.0, kTol, "Oil volume at precharge");
    TEST_NEAR(acc.Pressure(), 10e6, kTol, "Pressure at precharge");
    std::cout << "  accumulator_precharge: passed\n";
}

static void test_accumulator_pressure_volume() {
    AccumulatorParams p{};
    p.total_volume = 0.01;
    p.precharge_pressure = 10e6;
    p.gamma = 1.4;
    HydraulicAccumulator acc(p);

    // Add some oil: V_gas shrinks, pressure rises
    // P = P_0 * (V_total / V_gas)^gamma
    double oil = 0.005;  // half the volume
    acc.SetOilVolume(oil);
    TEST_NEAR(acc.OilVolume(), oil, kTol, "Oil volume after set");

    double v_gas = p.total_volume - oil;
    double expected_p = p.precharge_pressure * std::pow(p.total_volume / v_gas, p.gamma);
    TEST_NEAR(acc.Pressure(), expected_p, 1.0, "Pressure after adding oil");

    // PressureForOilVolume should give the same result
    TEST_NEAR(acc.PressureForOilVolume(oil), expected_p, 1.0,
              "PressureForOilVolume matches Pressure");
    std::cout << "  accumulator_pressure_volume: passed\n";
}

static void test_accumulator_polytropic_invariant() {
    // Verify P * V_gas^gamma = const for several oil volumes
    AccumulatorParams p{};
    p.total_volume = 0.0085;
    p.precharge_pressure = 19.2e6;
    p.gamma = 1.4;
    HydraulicAccumulator acc(p);

    double pv_ref = p.precharge_pressure * std::pow(p.total_volume, p.gamma);
    double pv_tol = 1e-10 * pv_ref;

    double test_volumes[] = {0.0, 0.001, 0.003, 0.005, 0.007};
    for (double v_oil : test_volumes) {
        double pressure = acc.PressureForOilVolume(v_oil);
        double v_gas = p.total_volume - v_oil;
        double pv = pressure * std::pow(v_gas, p.gamma);
        TEST_NEAR(pv, pv_ref, pv_tol, "Polytropic invariant P*V^gamma");
    }
    std::cout << "  accumulator_polytropic_invariant: passed\n";
}

static void test_accumulator_clamping() {
    AccumulatorParams p{};
    p.total_volume = 0.01;
    p.precharge_pressure = 10e6;
    p.gamma = 1.4;
    HydraulicAccumulator acc(p);

    // Negative oil volume should be clamped to 0
    acc.SetOilVolume(-1.0);
    TEST_NEAR(acc.OilVolume(), 0.0, kTol, "Negative oil volume clamped to 0");

    // Excessive oil volume should be clamped to MaxOilVolume
    acc.SetOilVolume(100.0);
    TEST_NEAR(acc.OilVolume(), acc.MaxOilVolume(), kTol,
              "Excessive oil volume clamped to max");
    TEST_ASSERT(acc.OilVolume() < p.total_volume,
                "Clamped oil volume less than total volume");
    std::cout << "  accumulator_clamping: passed\n";
}

/// Constructs with `make()` and checks for std::invalid_argument naming `field`.
template <typename Make>
static void expect_rejected(Make make, const std::string& field, const std::string& label) {
    std::string message;
    try {
        make();
    } catch (const std::invalid_argument& e) {
        message = e.what();
    }
    TEST_ASSERT(message.find(field) != std::string::npos, label + " rejected, naming " + field +
                                                              " (message: '" + message + "')");
}

static void test_accumulator_invalid_params() {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    auto make = [](double volume, double precharge, double gamma) {
        return [=] { HydraulicAccumulator acc(AccumulatorParams{volume, precharge, gamma}); };
    };
    expect_rejected(make(-1.0, 10e6, 1.4), "total_volume", "negative total_volume");
    expect_rejected(make(nan, 10e6, 1.4), "total_volume", "NaN total_volume");
    expect_rejected(make(0.01, 0.0, 1.4), "precharge_pressure", "zero precharge_pressure");
    expect_rejected(make(0.01, inf, 1.4), "precharge_pressure", "infinite precharge_pressure");
    expect_rejected(make(0.01, 10e6, 0.0), "gamma", "zero gamma");
    std::cout << "  accumulator_invalid_params: passed\n";
}

// ── HydraulicMotor ─────────────────────────────────────────────────

static void test_motor_flow() {
    HydraulicMotorParams p{};
    p.displacement = 2e-5;     // m^3/rad
    p.mech_efficiency = 0.85;
    p.vol_efficiency = 0.90;
    HydraulicMotor motor(p);

    // Motor draws more than its geometric flow: Q = D_m * omega / eta_vol
    double omega = 100.0;  // rad/s
    double expected = 2e-5 * 100.0 / 0.90;
    TEST_NEAR(motor.ComputeFlow(omega), expected, kTol, "Motor flow at omega=100");

    // Zero speed -> zero flow
    TEST_NEAR(motor.ComputeFlow(0.0), 0.0, kTol, "Motor flow at omega=0");
    std::cout << "  motor_flow: passed\n";
}

static void test_motor_torque() {
    HydraulicMotorParams p{};
    p.displacement = 2e-5;
    p.mech_efficiency = 0.85;
    p.vol_efficiency = 0.90;
    HydraulicMotor motor(p);

    // T = D_m * delta_P * eta_mech
    double dp = 10e6;  // 10 MPa
    double expected = 2e-5 * 10e6 * 0.85;
    TEST_NEAR(motor.ComputeTorque(dp), expected, kTol, "Motor torque at dp=10 MPa");

    // Zero pressure -> zero torque
    TEST_NEAR(motor.ComputeTorque(0.0), 0.0, kTol, "Motor torque at dp=0");
    std::cout << "  motor_torque: passed\n";
}

// Volumetric and mechanical efficiency definitions for a motor (ISO 4391):
// eta_vol = D_m * omega / Q and eta_mech = T / (D_m * delta_P).
static void test_motor_efficiency_definitions() {
    // Point from the v1.1.0 review: 0.001 m^3/rad, 100 rad/s, 10 MPa, 0.95 / 0.90.
    HydraulicMotor motor({1.0e-3, 0.95, 0.90});
    const double omega = 100.0;
    const double dp = 10.0e6;
    const double fluid_power = dp * motor.ComputeFlow(omega);
    const double shaft_power = motor.ComputeTorque(dp) * omega;
    TEST_NEAR(fluid_power / 1.0e6, 1.0 / 0.9, 1e-12, "Hydraulic input 1.11111 MW");
    TEST_NEAR(shaft_power / 1.0e3, 950.0, 1e-9, "Shaft output 950 kW");
    TEST_NEAR(shaft_power / fluid_power, 0.855, 1e-12, "Overall efficiency 0.855");

    HydraulicMotor ideal({1.0e-3, 1.0, 1.0});
    TEST_NEAR(ideal.ComputeTorque(dp) * omega, dp * ideal.ComputeFlow(omega), 1e-6,
              "Ideal motor: shaft power equals hydraulic power");
    TEST_NEAR(motor.ComputeFlow(0.0), 0.0, kTol, "No flow at rest");
    TEST_NEAR(motor.ComputeTorque(0.0), 0.0, kTol, "No torque without pressure difference");
    std::cout << "  motor_efficiency_definitions: passed\n";
}

// Over a grid of efficiencies and operating points the hydraulic input is the
// shaft output plus leakage and friction losses, each non-negative.
static void test_motor_loss_grid() {
    const double d = 2.0e-5;
    int points = 0;
    for (double eta_v : {0.25, 0.5, 0.75, 0.9, 1.0}) {
        for (double eta_m : {0.25, 0.5, 0.75, 0.9, 1.0}) {
            HydraulicMotor motor({d, eta_m, eta_v});
            for (double omega : {1.0, 100.0, 1000.0}) {
                for (double dp : {1.0e5, 1.0e7, 4.0e7}) {
                    const double q = motor.ComputeFlow(omega);
                    const double t = motor.ComputeTorque(dp);
                    const double fluid = dp * q;
                    const double shaft = t * omega;
                    const double leakage = dp * (q - d * omega);   // volumetric loss
                    const double friction = (d * dp - t) * omega;  // mechanical loss
                    // FMA contraction (e.g. Apple clang on arm64) leaves roundoff residues where a loss is exactly zero.
                    const double loss_tol = 1e-12 * fluid;
                    TEST_ASSERT(leakage >= -loss_tol && friction >= -loss_tol, "Losses are non-negative");
                    TEST_ASSERT(std::abs(fluid - shaft - leakage - friction) <= 1e-12 * fluid,
                                "Power balance closes to roundoff");
                    TEST_ASSERT(std::abs(shaft / fluid - eta_v * eta_m) <= 1e-12,
                                "Overall efficiency equals eta_vol * eta_mech");
                    ++points;
                }
            }
        }
    }
    std::cout << "  motor_loss_grid: passed (" << points << " operating points)\n";
}

static void test_motor_invalid_params() {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    auto make = [](double d, double eta_m, double eta_v) {
        return [=] { HydraulicMotor motor(HydraulicMotorParams{d, eta_m, eta_v}); };
    };
    expect_rejected(make(0.0, 0.9, 0.9), "displacement", "zero displacement");
    expect_rejected(make(nan, 0.9, 0.9), "displacement", "NaN displacement");
    expect_rejected(make(1e-5, 0.0, 0.9), "mech_efficiency", "zero mech_efficiency");
    expect_rejected(make(1e-5, 1.5, 0.9), "mech_efficiency", "mech_efficiency above 1");
    expect_rejected(make(1e-5, 0.9, 0.0), "vol_efficiency", "zero vol_efficiency");
    expect_rejected(make(1e-5, 0.9, 1.1), "vol_efficiency", "vol_efficiency above 1");
    expect_rejected(make(1e-5, 0.9, nan), "vol_efficiency", "NaN vol_efficiency");
    HydraulicMotor unity({1e-5, 1.0, 1.0});  // the ideal machine is valid
    std::cout << "  motor_invalid_params: passed\n";
}

static void test_cylinder_invalid_params() {
    expect_rejected([] { HydraulicCylinder c(HydraulicCylinderParams{0.0}); }, "piston_area",
                    "zero piston_area");
    expect_rejected([] { HydraulicCylinder c(HydraulicCylinderParams{-0.01}); }, "piston_area",
                    "negative piston_area");
    std::cout << "  cylinder_invalid_params: passed\n";
}

static void test_motor_accessor() {
    HydraulicMotorParams p{};
    p.displacement = 1.91e-5;
    p.mech_efficiency = 0.85;
    p.vol_efficiency = 0.90;
    HydraulicMotor motor(p);
    TEST_NEAR(motor.displacement(), 1.91e-5, kTol, "Motor displacement getter");
    std::cout << "  motor_accessor: passed\n";
}

// ── Main ───────────────────────────────────────────────────────────

int main() {
    std::cout << "test_hydraulic_components:\n";

    test_cylinder_flow();
    test_cylinder_force();
    test_cylinder_accessor();
    test_cylinder_invalid_params();

    test_accumulator_precharge();
    test_accumulator_pressure_volume();
    test_accumulator_polytropic_invariant();
    test_accumulator_clamping();
    test_accumulator_invalid_params();

    test_motor_flow();
    test_motor_torque();
    test_motor_accessor();
    test_motor_efficiency_definitions();
    test_motor_loss_grid();
    test_motor_invalid_params();

    test_results.Summary();
    return test_results.failed > 0 ? 1 : 0;
}
