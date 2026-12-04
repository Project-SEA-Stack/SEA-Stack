// Prescribed-input replay of the SEA-Stack hydraulic PTO against signals logged
// by a WEC-Sim PTO-Sim run (WEC-Sim_Applications PTO-Sim/RM3/RM3_cHydraulic_PTO).
//
// No multibody or hydrodynamic model is involved. A CSV of WEC-Sim signals is
// read and fed to the library classes; the result is written to a CSV with 17
// significant digits for comparison outside this program.
//
// Parameter sets (--config v1 | matched | realistic) and the options that
// override them are in rm3_hydraulic_pto_wecsim_configs.h.
//
// Modes (--mode):
//   motor                 HydraulicMotor::ComputeFlow / ComputeTorque evaluated at the
//                         WEC-Sim motor pressure difference and shaft speed.
//   accumulator           HydraulicAccumulator driven by the WEC-Sim accumulator flow
//                         rates, V[k+1] = V[k] + Q[k] dt (forward Euler, the rule of the
//                         PTO-Sim discrete-time integrator). The bounded state of the
//                         class and the pressure law at the unbounded volume are both
//                         written. With an oil reserve (--config matched) the bounded
//                         state follows the WEC-Sim curve while the reserve lasts.
//   valve_law             CheckValveBridge::Flows evaluated at the WEC-Sim chamber and
//                         accumulator pressures.
//   chamber_step          One forward-Euler step of the chamber pressures from each
//                         WEC-Sim sample with HydraulicCylinder::ChamberPressureRateA/B
//                         and the WEC-Sim valve flows: p[k] + dt * rate[k], to compare
//                         with the WEC-Sim p[k+1]. Forward Euler at the output step is
//                         the PTO-Sim rule; it is used here only to check the rate
//                         expressions, and is not the rule RectifiedHydraulicPTO uses.
//   pto                   RectifiedHydraulicPTO with a PIController, driven by the
//                         WEC-Sim relative displacement and velocity through
//                         ComputeForce().
//   pto_tracked_speed     RectifiedHydraulicPTO with the PI controller replaced by a
//                         device that makes the shaft follow the WEC-Sim motor speed
//                         (see SpeedTrackingController), to isolate the hydraulic
//                         side from the generator and controller.
//   replica               The same sequence of operations as the v1 path of
//                         RectifiedHydraulicPTO::AdvanceState (ideal rectifier, clamped
//                         accumulators), assembled here from the library component
//                         classes. Its only purpose is to show that the assembly below
//                         reproduces mode "pto" before it is used with a prescribed
//                         motor speed. --config v1 only.
//   pto_prescribed_speed  The assembly of mode "replica" with the shaft equation
//                         removed: the motor speed is taken from the WEC-Sim signal.
//                         During the step ending at sample k the motor speed of sample
//                         k-1 is held. --config v1 only.
//
// Input columns (header names): time [s], rel_pos [m], rel_vel [m/s], motor_dp [Pa],
// motor_speed_rpm [rev/min], hp_flow [m^3/s], lp_flow [m^3/s], p_A, p_B, p_hp, p_lp [Pa],
// q_valve_A, q_valve_B [m^3/s]. Flows are positive into the accumulator or chamber.
// Only the columns a mode needs must be present.
//
// Sign conventions: the PTO force returned by ComputeForce() opposes positive
// relative velocity; absorbed power is -F * v. rel_pos is the relative
// displacement from the initial position; positive rel_pos shrinks chamber A.

#include "rm3_hydraulic_pto_wecsim_configs.h"

#include <seastack/control/pi_controller.h>
#include <seastack/pto/hydraulic/hydraulic_accumulator.h>
#include <seastack/pto/hydraulic/hydraulic_cylinder.h>
#include <seastack/pto/hydraulic/hydraulic_motor.h>
#include <seastack/pto/hydraulic/orifice_check_valve.h>
#include <seastack/pto/hydraulic/rectified_hydraulic_pto.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using rm3_hydraulic::Options;
using rm3_hydraulic::PtoSettings;

constexpr double kPi = rm3_hydraulic::kPiValue;

using Table = std::map<std::string, std::vector<double>>;

// Reads a comma-separated file with one header line of column names.
Table ReadCsv(const std::string& path) {
    std::ifstream in(path);
    if (!in.is_open()) throw std::runtime_error("cannot open input file: " + path);
    std::string line;
    if (!std::getline(in, line)) throw std::runtime_error("empty input file: " + path);
    if (!line.empty() && line.back() == '\r') line.pop_back();
    std::vector<std::string> names;
    {
        std::stringstream header(line);
        std::string name;
        while (std::getline(header, name, ',')) names.push_back(name);
    }
    std::vector<std::vector<double>> columns(names.size());
    while (std::getline(in, line)) {
        if (line.empty() || line == "\r") continue;
        std::stringstream row(line);
        std::string cell;
        size_t i = 0;
        while (std::getline(row, cell, ',') && i < names.size()) {
            columns[i].push_back(std::stod(cell));
            ++i;
        }
        if (i != names.size()) throw std::runtime_error("short row in input file: " + path);
    }
    Table table;
    for (size_t i = 0; i < names.size(); ++i) table[names[i]] = std::move(columns[i]);
    return table;
}

const std::vector<double>& Column(const Table& table, const std::string& name) {
    auto it = table.find(name);
    if (it == table.end()) throw std::runtime_error("input file has no column '" + name + "'");
    return it->second;
}

FILE* OpenOutput(const std::string& path) {
    FILE* out = std::fopen(path.c_str(), "w");
    if (!out) throw std::runtime_error("cannot open output file: " + path);
    return out;
}

void RunMotor(const Table& in, const PtoSettings& s, const std::string& out_path) {
    const auto& time = Column(in, "time");
    const auto& dp = Column(in, "motor_dp");
    const auto& rpm = Column(in, "motor_speed_rpm");
    seastack::pto::HydraulicMotor motor(s.pto.motor);
    FILE* out = OpenOutput(out_path);
    std::fprintf(out, "time,omega,flow_rate,torque\n");
    for (size_t k = 0; k < time.size(); ++k) {
        const double omega = rpm[k] * 2.0 * kPi / 60.0;  // rad/s
        std::fprintf(out, "%.17g,%.17g,%.17g,%.17g\n", time[k], omega, motor.ComputeFlow(omega),
                     motor.ComputeTorque(dp[k]));
    }
    std::fclose(out);
}

void RunAccumulator(const Table& in, const PtoSettings& s, const std::string& out_path) {
    const auto& time = Column(in, "time");
    const auto& hp_flow = Column(in, "hp_flow");
    const auto& lp_flow = Column(in, "lp_flow");
    seastack::pto::HydraulicAccumulator hp(s.pto.hp_accumulator);
    seastack::pto::HydraulicAccumulator lp(s.pto.lp_accumulator);
    // Volumes integrated without the bounds [m^3], from the initial oil volume.
    double hp_free = hp.OilVolume(), lp_free = lp.OilVolume();
    FILE* out = OpenOutput(out_path);
    std::fprintf(out, "time,hp_oil,hp_pressure,hp_oil_unclamped,hp_pressure_unclamped,"
                      "lp_oil,lp_pressure,lp_oil_unclamped,lp_pressure_unclamped\n");
    for (size_t k = 0; k < time.size(); ++k) {
        std::fprintf(out, "%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", time[k], hp.OilVolume(),
                     hp.Pressure(), hp_free, hp.PressureForOilVolume(hp_free), lp.OilVolume(), lp.Pressure(),
                     lp_free, lp.PressureForOilVolume(lp_free));
        if (k + 1 < time.size()) {
            const double dt = time[k + 1] - time[k];
            hp.SetOilVolume(hp.OilVolume() + hp_flow[k] * dt);
            lp.SetOilVolume(lp.OilVolume() + lp_flow[k] * dt);
            hp_free += hp_flow[k] * dt;
            lp_free += lp_flow[k] * dt;
        }
    }
    std::fclose(out);
}

// Valve law: the four bridge flows at the logged pressures, as node sums in the
// WEC-Sim output convention (A, B chambers; C = HP, D = LP; positive into the node).
void RunValveLaw(const Table& in, const PtoSettings& s, const std::string& out_path) {
    const auto& time = Column(in, "time");
    const auto& p_a = Column(in, "p_A");
    const auto& p_b = Column(in, "p_B");
    const auto& p_hp = Column(in, "p_hp");
    const auto& p_lp = Column(in, "p_lp");
    seastack::pto::CheckValveBridge bridge(s.pto.check_valve);
    FILE* out = OpenOutput(out_path);
    std::fprintf(out, "time,q1_a_hp,q2_b_hp,q3_lp_b,q4_lp_a,q_valve_A,q_valve_B,q_valve_C,q_valve_D\n");
    for (size_t k = 0; k < time.size(); ++k) {
        const auto q = bridge.Flows(p_a[k], p_b[k], p_hp[k], p_lp[k]);
        std::fprintf(out, "%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", time[k], q.a_to_hp, q.b_to_hp,
                     q.lp_to_b, q.lp_to_a, q.IntoChamberA(), q.IntoChamberB(), q.IntoHp(), q.IntoLp());
    }
    std::fclose(out);
    std::printf("  (derived) valve opening gain k2 = %.17g 1/Pa\n", bridge.valve().opening_gain());
}

// Chamber rate expressions: p[k] + dt * rate(x[k], v[k], Q[k]) for each logged sample.
// Row k holds the prediction for sample k (from sample k-1); row 0 holds the logged values.
void RunChamberStep(const Table& in, const PtoSettings& s, const std::string& out_path) {
    const auto& time = Column(in, "time");
    const auto& x = Column(in, "rel_pos");
    const auto& v = Column(in, "rel_vel");
    const auto& p_a = Column(in, "p_A");
    const auto& p_b = Column(in, "p_B");
    const auto& q_a = Column(in, "q_valve_A");
    const auto& q_b = Column(in, "q_valve_B");
    seastack::pto::HydraulicCylinder cylinder(s.pto.cylinder);
    if (!cylinder.HasChambers()) throw std::runtime_error("mode chamber_step needs chamber data (--config matched)");
    FILE* out = OpenOutput(out_path);
    std::fprintf(out, "time,p_A_step,p_B_step,rate_A,rate_B\n");
    for (size_t k = 0; k < time.size(); ++k) {
        double a = p_a[k], b = p_b[k];
        if (k > 0) {
            const double dt = time[k] - time[k - 1];
            a = p_a[k - 1] + dt * cylinder.ChamberPressureRateA(x[k - 1], v[k - 1], q_a[k - 1]);
            b = p_b[k - 1] + dt * cylinder.ChamberPressureRateB(x[k - 1], v[k - 1], q_b[k - 1]);
        }
        std::fprintf(out, "%.17g,%.17g,%.17g,%.17g,%.17g\n", time[k], a, b,
                     cylinder.ChamberPressureRateA(x[k], v[k], q_a[k]),
                     cylinder.ChamberPressureRateB(x[k], v[k], q_b[k]));
    }
    std::fclose(out);
}

const char* kPtoHeader =
    "time,rel_vel,F_pto,P_hp,P_lp,V_hp_oil,V_lp_oil,motor_speed,T_motor,T_gen,flow_rate,"
    "ctrl_error,ctrl_integral";

// Relative displacement column, or zeros if the input has none (the ideal
// rectifier does not use the displacement).
std::vector<double> DisplacementColumn(const Table& in, const PtoSettings& s, size_t rows) {
    if (in.count("rel_pos")) return Column(in, "rel_pos");
    if (s.pto.bridge_model == seastack::pto::BridgeModel::kCompressibleChambers) {
        throw std::runtime_error("the chamber bridge needs the input column 'rel_pos'");
    }
    return std::vector<double>(rows, 0.0);
}

void RunPto(const Table& in, const PtoSettings& s, const std::string& out_path) {
    const auto& time = Column(in, "time");
    const auto& velocity = Column(in, "rel_vel");
    const auto displacement = DisplacementColumn(in, s, time.size());
    auto controller = std::make_shared<seastack::control::PIController>(s.controller);
    seastack::pto::RectifiedHydraulicPTO pto(s.pto, controller);
    FILE* out = OpenOutput(out_path);
    std::fprintf(out, "%s,rel_pos,%s\n", kPtoHeader, rm3_hydraulic::ExtraHeader());
    for (size_t k = 0; k < time.size(); ++k) {
        const double force = pto.ComputeForce(displacement[k], velocity[k], time[k]);
        const auto d = pto.GetDiagnostics();
        std::fprintf(out, "%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g",
                     time[k], velocity[k], force, d.hp_pressure, d.lp_pressure, d.hp_oil_volume, d.lp_oil_volume,
                     d.motor_speed, d.motor_torque, d.generator_torque, d.flow_rate, controller->last_error(),
                     controller->integral(), displacement[k]);
        rm3_hydraulic::PrintExtra(out, d);
        std::fputc('\n', out);
    }
    std::fclose(out);
}

// Replay device, not a generator model: returns the shaft torque that takes
// the motor speed to the logged speed of the sample being stepped to, so that
// RectifiedHydraulicPTO can be run with a prescribed motor speed without
// changing the class. From J dw/dt = T_motor - T_gen - B w with T_motor and
// B w taken at the start of the step:
//   T_gen = T_motor - B w - J (w_target - w) / dt.
// The speed then moves linearly from the logged value of the previous sample
// to that of the current one within the step. The torque it returns can have
// either sign and has no physical meaning; generator quantities of such a run
// are not results.
class SpeedTrackingController : public seastack::control::IController {
  public:
    SpeedTrackingController(std::vector<double> time, std::vector<double> target_speed, double inertia,
                            double damping)
        : time_(std::move(time)), target_(std::move(target_speed)), inertia_(inertia), damping_(damping) {}

    void SetPto(const seastack::pto::RectifiedHydraulicPTO* pto) { pto_ = pto; }

    // Called once per step, with the motor speed at the start of the step and
    // the time at its end.
    double Compute(double measurement, double time) override {
        while (index_ + 1 < time_.size() && time_[index_] < time - 1e-12) ++index_;
        const double dt = time - previous_time_;
        previous_time_ = time;
        last_error_ = measurement - target_[index_ > 0 ? index_ - 1 : 0];
        if (!(dt > 0.0) || pto_ == nullptr) return 0.0;
        const double motor_torque = pto_->GetDiagnostics().motor_torque;
        return motor_torque - damping_ * measurement - inertia_ * (target_[index_] - measurement) / dt;
    }

    // Speed at the start of the step minus the logged speed of that sample [rad/s].
    double last_error() const { return last_error_; }

  private:
    std::vector<double> time_, target_;
    double inertia_, damping_;
    const seastack::pto::RectifiedHydraulicPTO* pto_ = nullptr;
    size_t index_ = 0;
    double previous_time_ = 0.0;
    double last_error_ = 0.0;
};

void RunPtoTrackedSpeed(const Table& in, const PtoSettings& s, const std::string& out_path) {
    const auto& time = Column(in, "time");
    const auto& velocity = Column(in, "rel_vel");
    const auto& rpm = Column(in, "motor_speed_rpm");
    const auto displacement = DisplacementColumn(in, s, time.size());
    std::vector<double> target(rpm.size());
    for (size_t k = 0; k < rpm.size(); ++k) target[k] = rpm[k] * 2.0 * kPi / 60.0;  // rad/s
    auto controller = std::make_shared<SpeedTrackingController>(time, target, s.pto.generator_inertia,
                                                                s.pto.generator_damping);
    seastack::pto::RectifiedHydraulicPTO pto(s.pto, controller);
    controller->SetPto(&pto);
    FILE* out = OpenOutput(out_path);
    std::fprintf(out, "%s,rel_pos,%s\n", kPtoHeader, rm3_hydraulic::ExtraHeader());
    for (size_t k = 0; k < time.size(); ++k) {
        const double force = pto.ComputeForce(displacement[k], velocity[k], time[k]);
        const auto d = pto.GetDiagnostics();
        // ctrl_error: speed tracking error at the start of the step; ctrl_integral: not used (0).
        std::fprintf(out, "%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g",
                     time[k], velocity[k], force, d.hp_pressure, d.lp_pressure, d.hp_oil_volume, d.lp_oil_volume,
                     d.motor_speed, d.motor_torque, d.generator_torque, d.flow_rate, controller->last_error(), 0.0,
                     displacement[k]);
        rm3_hydraulic::PrintExtra(out, d);
        std::fputc('\n', out);
    }
    std::fclose(out);
}

// The operations of the v1 path of RectifiedHydraulicPTO::ComputeForce and
// AdvanceState (ideal rectifier, independently clamped accumulators), in the
// same order, on the library component classes. With prescribed_speed the shaft
// equation and the controller are skipped and the motor speed comes from the input.
void RunAssembly(const Table& in, const PtoSettings& s, bool prescribed_speed, const std::string& out_path) {
    if (s.pto.bridge_model != seastack::pto::BridgeModel::kIdealRectifier ||
        s.pto.accumulator_limit_policy != seastack::pto::AccumulatorLimitPolicy::kIdealMakeUp) {
        throw std::runtime_error("modes replica and pto_prescribed_speed repeat the v1 path only "
                                 "(--bridge ideal --limit_policy makeup); use pto_tracked_speed otherwise");
    }
    const auto& time = Column(in, "time");
    const auto& velocity = Column(in, "rel_vel");
    const std::vector<double>* rpm = prescribed_speed ? &Column(in, "motor_speed_rpm") : nullptr;
    seastack::pto::HydraulicCylinder cylinder(s.pto.cylinder);
    seastack::pto::HydraulicAccumulator hp(s.pto.hp_accumulator);
    seastack::pto::HydraulicAccumulator lp(s.pto.lp_accumulator);
    seastack::pto::HydraulicMotor motor(s.pto.motor);
    seastack::control::PIController controller(s.controller);
    const double eps2 = s.pto.velocity_smoothing * s.pto.velocity_smoothing;
    double motor_speed = 0.0, generator_torque = 0.0, flow_rate = 0.0, motor_torque = 0.0;
    FILE* out = OpenOutput(out_path);
    std::fprintf(out, "%s\n", kPtoHeader);
    for (size_t k = 0; k < time.size(); ++k) {
        const double v = velocity[k];
        const double smooth_sign = v / std::sqrt(v * v + eps2);
        const double dt = (k > 0) ? time[k] - time[k - 1] : 0.0;
        if (dt > 0.0) {
            if (prescribed_speed) {
                motor_speed = (*rpm)[k - 1] * 2.0 * kPi / 60.0;
            } else {
                generator_torque = controller.Compute(motor_speed, time[k]);
            }
            const double dt_sub = dt / s.pto.num_substeps;
            for (int i = 0; i < s.pto.num_substeps; ++i) {
                const double q_rect = cylinder.ComputeFlow(v) * smooth_sign;
                flow_rate = q_rect;
                const double q_motor = motor.ComputeFlow(motor_speed);
                hp.SetOilVolume(hp.OilVolume() + (q_rect - q_motor) * dt_sub);
                lp.SetOilVolume(lp.OilVolume() + (q_motor - q_rect) * dt_sub);
                motor_torque = motor.ComputeTorque(hp.Pressure() - lp.Pressure());
                if (!prescribed_speed) {
                    const double d_omega =
                        (motor_torque - generator_torque - s.pto.generator_damping * motor_speed) /
                        s.pto.generator_inertia;
                    motor_speed += d_omega * dt_sub;
                    if (motor_speed < 0.0) motor_speed = 0.0;
                }
            }
            if (prescribed_speed) motor_speed = (*rpm)[k] * 2.0 * kPi / 60.0;  // reported value
        }
        const double force = -smooth_sign * (hp.Pressure() - lp.Pressure()) * cylinder.piston_area();
        std::fprintf(out, "%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                     time[k], v, force, hp.Pressure(), lp.Pressure(), hp.OilVolume(), lp.OilVolume(), motor_speed,
                     motor_torque, generator_torque, flow_rate, controller.last_error(), controller.integral());
    }
    std::fclose(out);
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        Options options(argc, argv);
        const std::string mode = options.Text("mode", "");
        const std::string in_path = options.Text("input", "");
        const std::string out_path = options.Text("output", "");
        // The generator torque limit of the v1 and matched sets is 1000 N m here, as in the first replays.
        const PtoSettings settings = rm3_hydraulic::ReadPtoSettings(options, 1000.0);
        options.RejectUnknown();
        if (mode.empty() || in_path.empty() || out_path.empty()) {
            std::cerr << "usage: --mode motor|accumulator|valve_law|chamber_step|pto|pto_tracked_speed|replica|"
                         "pto_prescribed_speed --input <csv> --output <csv> [--config v1|matched|realistic]"
                         " [--name value ...]\n";
            return 1;
        }
        std::cout << "RM3 hydraulic PTO replay against WEC-Sim signals\nOptions in effect:\n";
        options.Print(std::cout);
        rm3_hydraulic::PrintDerived(settings);
        const Table in = ReadCsv(in_path);
        if (mode == "motor") {
            RunMotor(in, settings, out_path);
        } else if (mode == "accumulator") {
            RunAccumulator(in, settings, out_path);
        } else if (mode == "valve_law") {
            RunValveLaw(in, settings, out_path);
        } else if (mode == "chamber_step") {
            RunChamberStep(in, settings, out_path);
        } else if (mode == "pto") {
            RunPto(in, settings, out_path);
        } else if (mode == "pto_tracked_speed") {
            RunPtoTrackedSpeed(in, settings, out_path);
        } else if (mode == "replica") {
            RunAssembly(in, settings, false, out_path);
        } else if (mode == "pto_prescribed_speed") {
            RunAssembly(in, settings, true, out_path);
        } else {
            throw std::runtime_error("unknown mode: " + mode);
        }
        std::cout << "Rows: " << Column(in, "time").size() << "\nOutput: " << out_path << "\n";
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
    return 0;
}
