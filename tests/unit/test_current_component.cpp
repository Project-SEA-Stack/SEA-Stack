/*********************************************************************
 * @file  test_current_component.cpp
 * @brief Steady current drag correction: force function, component and
 *        hydrodynamics.current YAML parsing (Chrono-free, HDF5-free).
 *
 * Expected values are written out by hand, not with the formulas under
 * test: 1/2 * 1025 * 1.0 * 30 m^2 * (1 m/s)^2 = 15,375 N.
 *********************************************************************/

#include <seastack/hydro/config/hydro_config.h>
#include <seastack/hydro/config/yaml_parser.h>
#include <seastack/hydro/force_components/current_component.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace seastack::hydro;

namespace {

int g_failures = 0;

void Check(bool condition, const std::string& message) {
    std::cout << (condition ? "  ok: " : "  FAIL: ") << message << "\n";
    if (!condition) {
        ++g_failures;
    }
}

bool Near(double a, double b, double tol = 1e-6) { return std::abs(a - b) <= tol; }

constexpr double kRho = 1025.0;
constexpr double kHalfRhoCdA = 15375.0;  // 1/2 * 1025 * 1.0 * 30

CurrentParameters OneBody(double speed, double direction_deg, double ramp = 0.0, int index = 0) {
    CurrentParameters p;
    p.speed = speed;
    p.direction_deg = direction_deg;
    p.ramp_duration = ramp;
    p.rho = kRho;
    p.bodies.push_back({index, 1.0, 30.0});
    return p;
}

Eigen::Vector3d ComponentForce(const CurrentParameters& p, const Eigen::Vector3d& v, double t = 100.0) {
    CurrentComponent c(p);
    SystemState state;
    state.bodies.resize(1);
    state.bodies[0].linear_velocity = v;
    BodyForces forces(1);
    c.Compute(state, t, forces);
    return forces[0].force;
}

void TestHandCheck() {
    std::cout << "Hand check (A = 30 m^2, Cd = 1, U = 1 m/s toward 30 deg, body at rest)\n";
    const Eigen::Vector3d f = ComponentForce(OneBody(1.0, 30.0), Eigen::Vector3d::Zero());
    Check(Near(f.norm(), 15375.0, 1e-6), "|F| = 15,375 N");
    Check(Near(f.x(), 13315.1406, 1e-3), "Fx = 15,375 cos 30 = 13,315.14 N");
    Check(Near(f.y(), 7687.5, 1e-6), "Fy = 7,687.5 N");
    Check(f.z() == 0.0, "Fz = 0");
}

void TestDirectionSweep() {
    std::cout << "Direction sweep: toward 0/90/180/270 deg pushes +x/+y/-x/-y\n";
    const auto f0 = ComponentForce(OneBody(1.0, 0.0), Eigen::Vector3d::Zero());
    const auto f90 = ComponentForce(OneBody(1.0, 90.0), Eigen::Vector3d::Zero());
    const auto f180 = ComponentForce(OneBody(1.0, 180.0), Eigen::Vector3d::Zero());
    const auto f270 = ComponentForce(OneBody(1.0, 270.0), Eigen::Vector3d::Zero());
    Check(Near(f0.x(), kHalfRhoCdA) && Near(f0.y(), 0.0, 1e-9), "0 deg -> +x");
    Check(Near(f90.y(), kHalfRhoCdA) && Near(f90.x(), 0.0, 1e-9), "90 deg -> +y");
    Check(Near(f180.x(), -kHalfRhoCdA) && Near(f180.y(), 0.0, 1e-9), "180 deg -> -x");
    Check(Near(f270.y(), -kHalfRhoCdA) && Near(f270.x(), 0.0, 1e-9), "270 deg -> -y");
}

void TestZeroCurrentIsExactlyZero() {
    std::cout << "No current: zero force for any body motion (option B)\n";
    const Eigen::Vector3d v(0.7, -1.3, 0.4);
    const auto f = ComponentForce(OneBody(0.0, 45.0), v);
    Check(f.x() == 0.0 && f.y() == 0.0 && f.z() == 0.0, "speed 0 -> F = 0 exactly");
    const auto f_ramp0 = ComponentForce(OneBody(2.0, 45.0, 20.0), v, 0.0);
    Check(f_ramp0.x() == 0.0 && f_ramp0.y() == 0.0, "t = 0 with a ramp -> F = 0 exactly");
}

void TestScaling() {
    std::cout << "Scaling and reversal (body at rest)\n";
    const auto f1 = ComponentForce(OneBody(1.0, 30.0), Eigen::Vector3d::Zero());
    const auto f2 = ComponentForce(OneBody(2.0, 30.0), Eigen::Vector3d::Zero());
    const auto frev = ComponentForce(OneBody(1.0, 210.0), Eigen::Vector3d::Zero());
    Check(Near(f2.norm(), 4.0 * f1.norm(), 1e-6), "doubling speed gives 4x force");
    Check((frev + f1).norm() < 1e-6, "reversing direction flips the force");
}

void TestRelativeVelocity() {
    std::cout << "Relative velocity\n";
    // Body moving with the current at v = u = (1, 0): D(0) - D(-u) = +15,375 N in x,
    // which cancels the existing still-water drag D(-v) = -15,375 N.
    const auto f_with = ComponentForce(OneBody(1.0, 0.0), Eigen::Vector3d(1.0, 0.0, 0.0));
    Check(Near(f_with.x(), 15375.0), "v = u: correction +15,375 N cancels D(-v)");
    // Against the current, v = (-1, 0): D(2) - D(1) = 15375 * (4 - 1) = 46,125 N.
    const auto f_against = ComponentForce(OneBody(1.0, 0.0), Eigen::Vector3d(-1.0, 0.0, 0.0));
    Check(Near(f_against.x(), 46125.0), "v = -u: correction 46,125 N");
    // Heave velocity does not enter the horizontal drag.
    const auto f_heave = ComponentForce(OneBody(1.0, 0.0), Eigen::Vector3d(0.0, 0.0, 3.0));
    Check(Near(f_heave.x(), 15375.0) && f_heave.z() == 0.0, "vertical body velocity ignored");
}

void TestRamp() {
    std::cout << "Half-cosine ramp\n";
    Check(CurrentRampFactor(0.0, 20.0) == 0.0, "factor 0 at t = 0");
    Check(Near(CurrentRampFactor(10.0, 20.0), 0.5, 1e-12), "factor 0.5 at t = T/2");
    Check(CurrentRampFactor(20.0, 20.0) == 1.0 && CurrentRampFactor(50.0, 20.0) == 1.0, "factor 1 for t >= T");
    Check(CurrentRampFactor(0.0, 0.0) == 1.0, "no ramp -> factor 1");
    const auto f_half = ComponentForce(OneBody(1.0, 0.0, 20.0), Eigen::Vector3d::Zero(), 10.0);
    Check(Near(f_half.x(), 15375.0 * 0.25), "ramp scales speed: F(T/2) = F/4");
}

void TestComponentAccumulates() {
    std::cout << "Component adds to the selected body only\n";
    CurrentComponent c(OneBody(1.0, 0.0, 0.0, 1));
    SystemState state;
    state.bodies.resize(2);
    BodyForces forces(2);
    forces[0].force = Eigen::Vector3d(1, 2, 3);
    forces[1].force = Eigen::Vector3d(10, 0, 0);
    forces[1].moment = Eigen::Vector3d(4, 5, 6);
    c.Compute(state, 100.0, forces);
    Check(forces[0].force == Eigen::Vector3d(1, 2, 3), "body 0 untouched");
    Check(Near(forces[1].force.x(), 10.0 + 15375.0), "body 1 force accumulated");
    Check(forces[1].moment == Eigen::Vector3d(4, 5, 6), "moment untouched (force at CG)");
    Check(c.Type() == HydroComponentType::kCurrent, "type is kCurrent");
}

void TestPerBodySpeed() {
    std::cout << "Per-body speed overrides the block speed\n";
    CurrentParameters p = OneBody(1.0, 0.0);   // body 0 uses the block speed
    p.bodies.push_back({1, 1.0, 30.0, 0.5});   // body 1: its own 0.5 m/s
    CurrentComponent c(p);
    SystemState state;
    state.bodies.resize(2);
    BodyForces forces(2);
    c.Compute(state, 100.0, forces);
    Check(Near(forces[0].force.x(), 15375.0), "body without speed uses block speed (15,375 N)");
    Check(Near(forces[1].force.x(), 15375.0 * 0.25), "body with speed 0.5 m/s gets 15,375 / 4 N");
}

void TestValidation() {
    std::cout << "Invalid parameters are rejected\n";
    auto throws = [](CurrentParameters p) {
        try {
            CurrentComponent c(std::move(p));
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    auto p = OneBody(1.0, 0.0);
    p.rho = 0.0;
    Check(throws(p), "rho = 0");
    p = OneBody(-1.0, 0.0);
    Check(throws(p), "negative speed");
    p = OneBody(1.0, 0.0);
    p.bodies[0].area = 0.0;
    Check(throws(p), "zero area");
    p = OneBody(1.0, 0.0);
    p.bodies.push_back(p.bodies[0]);
    Check(throws(p), "duplicate body");
}

std::string WriteTemp(const std::string& text, const std::string& name) {
    const auto path = std::filesystem::temp_directory_path() / ("seastack_current_" + name + ".yaml");
    std::ofstream(path) << text;
    return path.string();
}

const char* kBodies = R"(hydrodynamics:
  bodies:
    - name: body1
      h5_file: dummy.h5
    - name: body2
      h5_file: dummy.h5
)";

std::string YamlWithCurrent(const std::string& current) {
    return std::string(kBodies) + R"(  waves:
    type: regular
    height: 1.0
    period: 8.0
    direction: 90
)" + current + R"(  divergence:
    max_velocity: 40.0
)";
}

bool ParseThrows(const std::string& yaml, const std::string& name) {
    const auto path = WriteTemp(yaml, name);
    bool threw = false;
    try {
        ReadHydroYAML(path);
    } catch (const std::runtime_error&) {
        threw = true;
    }
    std::filesystem::remove(path);
    return threw;
}

void TestYaml() {
    std::cout << "hydrodynamics.current YAML\n";
    const std::string block = R"(  current:
    speed: 1.5
    direction: 30   # toward, CCW from +x
    ramp_duration: 20
    bodies:
      - name: body2
        cd: 0.8
        area: 12.5
)";
    const auto path = WriteTemp(YamlWithCurrent(block), "ok");
    const auto data = ReadHydroYAML(path);
    std::filesystem::remove(path);
    Check(data.current.enabled, "block present -> enabled");
    Check(data.current.speed == 1.5 && data.current.direction_deg == 30.0 && data.current.ramp_duration == 20.0,
          "speed, direction, ramp_duration");
    Check(data.current.bodies.size() == 1 && data.current.bodies[0].name == "body2" &&
              data.current.bodies[0].cd == 0.8 && data.current.bodies[0].area == 12.5,
          "body name, cd, area");
    Check(data.waves.direction == 90.0, "current.direction does not overwrite waves.direction");
    Check(data.bodies.size() == 2, "hydro bodies unchanged");
    Check(data.divergence.has_max_velocity && data.divergence.max_velocity == 40.0,
          "section after current still parsed");

    const auto none_path = WriteTemp(YamlWithCurrent(""), "none");
    const auto none = ReadHydroYAML(none_path);
    std::filesystem::remove(none_path);
    Check(!none.current.enabled, "no block -> disabled");

    Check(ParseThrows(YamlWithCurrent("  current:\n    speed: 1\n    bodies:\n      - name: body1\n"
                                      "        cd: 1\n        area: 3\n"), "nodir"),
          "missing direction rejected");
    Check(ParseThrows(YamlWithCurrent("  current:\n    speed: 1\n    direction: 0\n    velocity: 2\n"
                                      "    bodies:\n      - name: body1\n        cd: 1\n        area: 3\n"),
                      "unknown"),
          "unknown key rejected");
    Check(ParseThrows(YamlWithCurrent("  current:\n    speed: 1\n    direction: 0\n    bodies:\n"
                                      "      - name: body1\n        cd: 1\n"), "noarea"),
          "missing area rejected");

    const std::string per_body = R"(  current:
    direction: 240
    bodies:
      - name: body1
        cd: 1.0
        area: 0.22
        speed: 0.88
      - name: body2
        cd: 1.0
        area: 0.46
        speed: 0.5
)";
    const auto pb_path = WriteTemp(YamlWithCurrent(per_body), "per_body");
    const auto pb = ReadHydroYAML(pb_path);
    std::filesystem::remove(pb_path);
    Check(pb.current.bodies.size() == 2 && pb.current.bodies[0].speed == 0.88 && pb.current.bodies[1].speed == 0.5,
          "per-body speeds parsed; block speed optional when every body has one");
    Check(ParseThrows(YamlWithCurrent("  current:\n    direction: 0\n    bodies:\n      - name: body1\n"
                                      "        cd: 1\n        area: 3\n        speed: 0.5\n      - name: body2\n"
                                      "        cd: 1\n        area: 3\n"), "partial_speed"),
          "no block speed and a body without speed rejected");
}

}  // namespace

int main() {
    try {
        TestHandCheck();
        TestDirectionSweep();
        TestZeroCurrentIsExactlyZero();
        TestScaling();
        TestRelativeVelocity();
        TestRamp();
        TestComponentAccumulates();
        TestPerBodySpeed();
        TestValidation();
        TestYaml();
    } catch (const std::exception& e) {
        std::cerr << "Unexpected exception: " << e.what() << "\n";
        return 1;
    }
    std::cout << (g_failures == 0 ? "All current tests passed\n" : "Current tests FAILED\n");
    return g_failures == 0 ? 0 : 1;
}
