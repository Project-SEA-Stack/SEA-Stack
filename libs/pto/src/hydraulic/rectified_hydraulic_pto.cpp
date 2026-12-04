#include <seastack/pto/hydraulic/rectified_hydraulic_pto.h>

#include <seastack/infra/logging.h>

#include "parameter_checks.h"

#include <algorithm>
#include <cmath>

namespace {

using seastack::pto::HydraulicAccumulator;
using seastack::pto::OrificeCheckValve;

constexpr double kPressureWarningFactor = 3.0;
constexpr double kPaToMPa = 1e6;
constexpr const char* kName = "RectifiedHydraulicPTO";

// Chamber pressure floor [Pa]. Cavitation is not modelled; a chamber
// pressure that would fall below zero is held at zero and reported.
constexpr double kChamberPressureFloor = 0.0;

// Newton iteration for the chamber pressure: absolute and relative step
// tolerances, and the iteration limit (bisection needs about 45 halvings of
// a 1e8 Pa bracket to reach the tolerance).
constexpr double kPressureAbsTolerance = 1e-6;   // [Pa]
constexpr double kPressureRelTolerance = 1e-12;  // [-]
constexpr int kMaxPressureIterations = 200;

// Oil volume an accumulator can still accept [m^3].
double Headroom(const HydraulicAccumulator& accumulator) {
    return std::max(0.0, accumulator.MaxOilVolume() - accumulator.OilVolume());
}

// Moves up to `volume` (>= 0) of oil from one accumulator to the other,
// limited by the oil available and by the room left. Returns the volume moved.
double MoveOil(HydraulicAccumulator& from, HydraulicAccumulator& to, double volume) {
    const double moved = std::max(0.0, std::min({volume, from.OilVolume(), Headroom(to)}));
    from.SetOilVolume(from.OilVolume() - moved);
    to.SetOilVolume(to.OilVolume() + moved);
    return moved;
}

// Backward Euler step of one chamber pressure. Solves for p
//   p = p_start + gain * (drive - Q(p - p_hp) + Q(p_lp - p))
// where gain = h * beta / V [Pa s/m^3], drive = +-A_p v [m^3/s] is the volume
// rate displaced by the piston into the chamber, and Q is the check-valve law
// (first term: chamber to HP; second term: LP to chamber).
//
// The residual f(p) = p - p_start - gain * (...) rises with p (apart from the
// negligible leakage of a closed valve), so the root is unique. Newton steps
// are taken inside a bracket [lo, hi] with f(lo) <= 0 <= f(hi); a step that
// leaves the bracket is replaced by its midpoint.
double SolveChamberPressure(const OrificeCheckValve& valve, double p_start, double gain,
                            double drive, double p_hp, double p_lp) {
    auto residual = [&](double p) {
        return p - p_start - gain * (drive - valve.Flow(p - p_hp) + valve.Flow(p_lp - p));
    };
    // With the valves shut the pressure would be p_free. An open valve moves
    // it towards the accumulator pressures, so the root lies between them.
    const double p_free = p_start + gain * drive;
    double lo = std::min(p_free, p_lp);
    double hi = std::max(p_free, p_hp);
    double width = 1.0;  // [Pa]
    while (residual(lo) > 0.0) {
        lo -= width;
        width *= 2.0;
    }
    width = 1.0;
    while (residual(hi) < 0.0) {
        hi += width;
        width *= 2.0;
    }

    double p = std::min(std::max(p_start, lo), hi);
    for (int iteration = 0; iteration < kMaxPressureIterations; ++iteration) {
        const double f = residual(p);
        if (f > 0.0) {
            hi = p;
        } else {
            lo = p;
        }
        const double slope = 1.0 + gain * (valve.FlowDerivative(p - p_hp) + valve.FlowDerivative(p_lp - p));
        double p_next = (slope > 0.0) ? p - f / slope : lo - 1.0;
        if (!(p_next > lo) || !(p_next < hi)) {
            p_next = 0.5 * (lo + hi);
        }
        const double step = std::abs(p_next - p);
        p = p_next;
        if (step <= kPressureAbsTolerance + kPressureRelTolerance * std::abs(p)) {
            break;
        }
    }
    return p;
}

}  // namespace

namespace seastack {
namespace pto {

RectifiedHydraulicPTO::RectifiedHydraulicPTO(
    const RectifiedHydraulicPTOParams& params,
    std::shared_ptr<seastack::control::IController> speed_controller)
    : cylinder_(params.cylinder),
      hp_accumulator_(params.hp_accumulator),
      lp_accumulator_(params.lp_accumulator),
      motor_(params.motor),
      controller_(std::move(speed_controller)),
      num_substeps_(params.num_substeps),
      generator_inertia_(params.generator_inertia),
      generator_damping_(params.generator_damping),
      velocity_smoothing_(params.velocity_smoothing),
      hp_precharge_pressure_(params.hp_accumulator.precharge_pressure),
      bridge_model_(params.bridge_model),
      limit_policy_(params.accumulator_limit_policy) {
    // Component parameters are checked by the component constructors above.
    detail::RequirePositive(kName, "generator_inertia", generator_inertia_);
    detail::RequireNonNegative(kName, "generator_damping", generator_damping_);
    // A zero band makes the smoothed sign 0/0 at rest.
    detail::RequirePositive(kName, "velocity_smoothing", velocity_smoothing_);
    if (num_substeps_ < 1) {
        detail::RejectParameter(kName, "num_substeps", num_substeps_, ">= 1");
    }

    if (bridge_model_ == BridgeModel::kIdealRectifier) {
        // The ideal rectifier has no chamber states and no valves. A value
        // set for them would have no effect, so it is rejected.
        const char* unused = "0 with bridge_model = kIdealRectifier (used only by kCompressibleChambers)";
        auto require_unset = [&](const char* name, double value) {
            if (value != 0.0) detail::RejectParameter(kName, name, value, unused);
        };
        require_unset("cylinder.dead_volume_a", params.cylinder.dead_volume_a);
        require_unset("cylinder.dead_volume_b", params.cylinder.dead_volume_b);
        require_unset("cylinder.bulk_modulus", params.cylinder.bulk_modulus);
        require_unset("initial_chamber_pressure_a", params.initial_chamber_pressure_a);
        require_unset("initial_chamber_pressure_b", params.initial_chamber_pressure_b);
        require_unset("check_valve.discharge_coefficient", params.check_valve.discharge_coefficient);
        require_unset("check_valve.max_area", params.check_valve.max_area);
        require_unset("check_valve.min_area", params.check_valve.min_area);
        require_unset("check_valve.opening_pressure_min", params.check_valve.opening_pressure_min);
        require_unset("check_valve.opening_pressure_max", params.check_valve.opening_pressure_max);
        require_unset("check_valve.oil_density", params.check_valve.oil_density);
        require_unset("check_valve.sqrt_smoothing", params.check_valve.sqrt_smoothing);
    } else {
        if (!cylinder_.HasChambers()) {
            detail::RejectParameter(kName, "cylinder.bulk_modulus", params.cylinder.bulk_modulus,
                                    "> 0 with bridge_model = kCompressibleChambers");
        }
        detail::RequirePositive(kName, "initial_chamber_pressure_a", params.initial_chamber_pressure_a);
        detail::RequirePositive(kName, "initial_chamber_pressure_b", params.initial_chamber_pressure_b);
        bridge_.emplace(params.check_valve);  // checks the valve data
        chamber_pressure_a_ = params.initial_chamber_pressure_a;
        chamber_pressure_b_ = params.initial_chamber_pressure_b;
    }
}

double RectifiedHydraulicPTO::ComputeForce(double displacement,
                                           double velocity,
                                           double time) {
    // Time-step caching: only advance state on genuinely new time steps.
    // Repeated or backward calls (e.g. from HHT sub-evaluations) return
    // the cached force without modifying internal state.
    if (time <= prev_time_ && prev_time_ >= 0.0) {
        return cached_force_;
    }

    double dt = (prev_time_ >= 0.0) ? (time - prev_time_) : 0.0;
    const bool chambers = (bridge_model_ == BridgeModel::kCompressibleChambers);

    if (dt > 0.0) {
        // Evaluate controller once per outer step (deliberate v1 decision).
        // Generator torque is held constant across all sub-steps.
        if (controller_) {
            generator_torque_ = controller_->Compute(motor_speed_, time);
        }

        if (chambers) {
            AdvanceChamberState(displacement, velocity, dt);
        } else {
            AdvanceState(velocity, dt, time);
        }
    }

    double force;
    if (chambers) {
        // A positive velocity compresses chamber A, so the force opposes it.
        force = -cylinder_.ComputeForce(chamber_pressure_a_, chamber_pressure_b_);
    } else {
        // Cylinder force with smoothed ideal rectified bridge.
        // smooth_sign(v) = v / sqrt(v^2 + eps^2) replaces the discontinuous
        // sign(v), eliminating MN-scale force jumps at velocity zero-crossings.
        double p_hp = hp_accumulator_.Pressure();
        double p_lp = lp_accumulator_.Pressure();
        double dp   = p_hp - p_lp;

        double eps2 = velocity_smoothing_ * velocity_smoothing_;
        double smooth_sign_v = velocity / std::sqrt(velocity * velocity + eps2);
        force = -smooth_sign_v * dp * cylinder_.piston_area();
    }

    prev_time_    = time;
    cached_force_ = force;
    last_piston_vel_ = velocity;
    prev_displacement_ = displacement;
    prev_velocity_     = velocity;

    return force;
}

void RectifiedHydraulicPTO::AddWithMakeUp(HydraulicAccumulator& accumulator, double volume,
                                          double& makeup_volume) {
    const double requested = accumulator.OilVolume() + volume;
    accumulator.SetOilVolume(requested);
    const double added = accumulator.OilVolume() - requested;  // by the clamp; zero inside the bounds
    if (added != 0.0) {
        makeup_volume += added;
        makeup_energy_ += accumulator.Pressure() * added;
        WarnLimitOnce("oil is added or removed there as by an ideal make-up supply "
                      "(PTODiagnostics::hp_makeup_volume, lp_makeup_volume, makeup_energy)");
    }
}

void RectifiedHydraulicPTO::RecordBlocked(double volume) {
    if (volume > 0.0) {
        blocked_volume_ += volume;
        WarnLimitOnce("the flows are reduced to what the accumulators allow "
                      "(PTODiagnostics::blocked_volume)");
    }
}

void RectifiedHydraulicPTO::WarnLimitOnce(const char* what) {
    if (limit_warning_emitted_) return;
    limit_warning_emitted_ = true;
    LOG_WARNING("[RectifiedHydraulicPTO] WARNING: an accumulator reached a bound of its oil volume "
                << "(HP " << hp_accumulator_.OilVolume() << " m^3, LP " << lp_accumulator_.OilVolume()
                << " m^3); " << what << ". Reported once.");
}

void RectifiedHydraulicPTO::WarnHighPressureOnce() {
    if (!pressure_warning_emitted_) {
        double hp_p = hp_accumulator_.Pressure();
        if (hp_p > kPressureWarningFactor * hp_precharge_pressure_) {
            LOG_WARNING("[RectifiedHydraulicPTO] WARNING: HP pressure "
                        << hp_p / kPaToMPa << " MPa exceeds 3x precharge ("
                        << hp_precharge_pressure_ / kPaToMPa << " MPa). "
                        << "Consider increasing motor displacement, "
                        << "accumulator volume, or controller output limits.");
            pressure_warning_emitted_ = true;
        }
    }
}

void RectifiedHydraulicPTO::AdvanceState(double piston_velocity,
                                         double dt,
                                         double /*time*/) {
    double dt_sub = dt / num_substeps_;

    double eps2 = velocity_smoothing_ * velocity_smoothing_;
    double smooth_sign_v = piston_velocity
        / std::sqrt(piston_velocity * piston_velocity + eps2);

    double motor_volume = 0.0;  // delivered to the motor over the call [m^3]

    for (int i = 0; i < num_substeps_; ++i) {
        // 1. Cylinder flow (signed)
        double q_cyl = cylinder_.ComputeFlow(piston_velocity);

        // 2. Smoothed rectification: smooth_abs(v) = v * smooth_sign(v)
        //    = v^2 / sqrt(v^2 + eps^2).  Nonneg, zero at v=0, approaches
        //    |A_p * v| for |v| >> eps.
        double q_rect = q_cyl * smooth_sign_v;
        last_flow_rate_ = q_rect;

        // 3. Motor flow consumption
        double q_motor = motor_.ComputeFlow(motor_speed_);

        // 4. Accumulator volume updates
        double motor_fraction = 1.0;  // delivered / requested motor flow
        if (limit_policy_ == AccumulatorLimitPolicy::kIdealMakeUp) {
            // Independent, clamped updates (open circuit). What the clamps add
            // or remove is recorded; the states are those of the original
            // ideal-rectifier update.
            double dv_hp = (q_rect - q_motor) * dt_sub;
            double dv_lp = (q_motor - q_rect) * dt_sub;
            AddWithMakeUp(hp_accumulator_, dv_hp, hp_makeup_volume_);
            AddWithMakeUp(lp_accumulator_, dv_lp, lp_makeup_volume_);
            motor_volume += q_motor * dt_sub;
        } else {
            // Oil moves between the two accumulators only: the motor return
            // first, so that the cylinder can draw what the motor returns.
            const double motor_request = q_motor * dt_sub;
            const double motor_moved = MoveOil(hp_accumulator_, lp_accumulator_, motor_request);
            const double pump_request = q_rect * dt_sub;
            const double pump_moved = MoveOil(lp_accumulator_, hp_accumulator_, pump_request);
            RecordBlocked((motor_request - motor_moved) + (pump_request - pump_moved));
            if (motor_request > 0.0) motor_fraction = motor_moved / motor_request;
            motor_volume += motor_moved;
        }

        // 5. Pressures and motor torque
        double p_hp = hp_accumulator_.Pressure();
        double p_lp = lp_accumulator_.Pressure();
        double t_motor = motor_.ComputeTorque(p_hp - p_lp);
        if (limit_policy_ == AccumulatorLimitPolicy::kConserveVolume) {
            t_motor *= motor_fraction;  // no shaft power without the oil flow
        }
        last_motor_torque_ = t_motor;

        // 6. Generator / motor shaft dynamics
        //    J * d_omega/dt = T_motor - T_gen - B * omega
        double d_omega = (t_motor - generator_torque_
                          - generator_damping_ * motor_speed_)
                         / generator_inertia_;
        motor_speed_ += d_omega * dt_sub;

        // Prevent negative motor speed (motor cannot run in reverse
        // in this simple model).
        if (motor_speed_ < 0.0) motor_speed_ = 0.0;
    }

    last_motor_flow_ = motor_volume / dt;
    WarnHighPressureOnce();
}

void RectifiedHydraulicPTO::AdvanceChamberState(double displacement, double velocity, double dt) {
    const double dt_sub = dt / num_substeps_;
    const double area = cylinder_.piston_area();
    const OrificeCheckValve& valve = bridge_->valve();

    BridgeFlows valve_volume;       // volume through each valve over the call [m^3]
    double throttling_work = 0.0;   // [J]
    double motor_volume = 0.0;      // delivered to the motor over the call [m^3]

    for (int i = 0; i < num_substeps_; ++i) {
        // Piston state at the end of the sub-step, linear in time over the call.
        const double weight = static_cast<double>(i + 1) / num_substeps_;
        const double x = prev_displacement_ + (displacement - prev_displacement_) * weight;
        const double v = prev_velocity_ + (velocity - prev_velocity_) * weight;
        const double gain_a = dt_sub * cylinder_.ChamberStiffnessA(x);
        const double gain_b = dt_sub * cylinder_.ChamberStiffnessB(x);
        const double p_hp = hp_accumulator_.Pressure();
        const double p_lp = lp_accumulator_.Pressure();

        // 1. Chamber pressures by backward Euler (accumulator pressures held).
        double p_a = SolveChamberPressure(valve, chamber_pressure_a_, gain_a, area * v, p_hp, p_lp);
        double p_b = SolveChamberPressure(valve, chamber_pressure_b_, gain_b, -area * v, p_hp, p_lp);
        BridgeFlows q = bridge_->Flows(p_a, p_b, p_hp, p_lp);

        // 2. Accumulator volumes with the valve flows at the new pressures.
        const double q_motor = motor_.ComputeFlow(motor_speed_);
        double motor_fraction = 1.0;  // delivered / requested motor flow
        if (limit_policy_ == AccumulatorLimitPolicy::kIdealMakeUp) {
            AddWithMakeUp(hp_accumulator_, (q.IntoHp() - q_motor) * dt_sub, hp_makeup_volume_);
            AddWithMakeUp(lp_accumulator_, (q.IntoLp() + q_motor) * dt_sub, lp_makeup_volume_);
            motor_volume += q_motor * dt_sub;
        } else {
            // Motor return first, then the valve flows, each reduced to what
            // the accumulators can supply or accept.
            const double motor_request = q_motor * dt_sub;
            const double motor_moved = MoveOil(hp_accumulator_, lp_accumulator_, motor_request);
            const double hp_request = q.IntoHp() * dt_sub;
            const double hp_accepted = std::min(hp_request, Headroom(hp_accumulator_));
            const double lp_request = -q.IntoLp() * dt_sub;
            const double lp_supplied = std::min(lp_request, lp_accumulator_.OilVolume());
            if (hp_accepted < hp_request || lp_supplied < lp_request) {
                // Scale the valve flows of the limited side and take the
                // chamber pressures that these flows give.
                const double hp_scale = (hp_request > 0.0) ? hp_accepted / hp_request : 1.0;
                const double lp_scale = (lp_request > 0.0) ? lp_supplied / lp_request : 1.0;
                q.a_to_hp *= hp_scale;
                q.b_to_hp *= hp_scale;
                q.lp_to_b *= lp_scale;
                q.lp_to_a *= lp_scale;
                p_a = chamber_pressure_a_ + gain_a * (area * v + q.IntoChamberA());
                p_b = chamber_pressure_b_ + gain_b * (-area * v + q.IntoChamberB());
            }
            hp_accumulator_.SetOilVolume(hp_accumulator_.OilVolume() + hp_accepted);
            lp_accumulator_.SetOilVolume(lp_accumulator_.OilVolume() - lp_supplied);
            RecordBlocked((motor_request - motor_moved) + (hp_request - hp_accepted) +
                          (lp_request - lp_supplied));
            if (motor_request > 0.0) motor_fraction = motor_moved / motor_request;
            motor_volume += motor_moved;
        }

        // 3. Pressure floor (no cavitation model).
        if (p_a < kChamberPressureFloor || p_b < kChamberPressureFloor) {
            p_a = std::max(p_a, kChamberPressureFloor);
            p_b = std::max(p_b, kChamberPressureFloor);
            chamber_floor_time_ += dt_sub;
            if (!floor_warning_emitted_) {
                floor_warning_emitted_ = true;
                LOG_WARNING("[RectifiedHydraulicPTO] WARNING: a cylinder chamber pressure fell to zero and "
                            << "is held there (cavitation is not modelled). Time at the floor is in "
                            << "PTODiagnostics::chamber_floor_time. Reported once.");
            }
        }
        chamber_pressure_a_ = p_a;
        chamber_pressure_b_ = p_b;

        valve_volume.a_to_hp += q.a_to_hp * dt_sub;
        valve_volume.b_to_hp += q.b_to_hp * dt_sub;
        valve_volume.lp_to_b += q.lp_to_b * dt_sub;
        valve_volume.lp_to_a += q.lp_to_a * dt_sub;
        throttling_work += CheckValveBridge::ThrottlingPower(q, p_a, p_b, p_hp, p_lp) * dt_sub;

        // 4. Motor torque and shaft dynamics, as for the ideal rectifier:
        //    J * d_omega/dt = T_motor - T_gen - B * omega
        double t_motor = motor_.ComputeTorque(hp_accumulator_.Pressure() - lp_accumulator_.Pressure());
        if (limit_policy_ == AccumulatorLimitPolicy::kConserveVolume) {
            t_motor *= motor_fraction;  // no shaft power without the oil flow
        }
        last_motor_torque_ = t_motor;
        const double d_omega =
            (t_motor - generator_torque_ - generator_damping_ * motor_speed_) / generator_inertia_;
        motor_speed_ += d_omega * dt_sub;
        if (motor_speed_ < 0.0) motor_speed_ = 0.0;
    }

    last_valve_flows_.a_to_hp = valve_volume.a_to_hp / dt;
    last_valve_flows_.b_to_hp = valve_volume.b_to_hp / dt;
    last_valve_flows_.lp_to_b = valve_volume.lp_to_b / dt;
    last_valve_flows_.lp_to_a = valve_volume.lp_to_a / dt;
    last_flow_rate_ = last_valve_flows_.IntoHp();
    last_throttling_power_ = throttling_work / dt;
    throttling_energy_ += throttling_work;
    last_motor_flow_ = motor_volume / dt;
    WarnHighPressureOnce();
}

PTODiagnostics RectifiedHydraulicPTO::GetDiagnostics() const {
    PTODiagnostics d{};
    d.hp_pressure       = hp_accumulator_.Pressure();
    d.lp_pressure       = lp_accumulator_.Pressure();
    d.hp_oil_volume     = hp_accumulator_.OilVolume();
    d.lp_oil_volume     = lp_accumulator_.OilVolume();
    d.motor_speed       = motor_speed_;
    d.motor_torque      = last_motor_torque_;
    d.generator_torque  = generator_torque_;
    d.cylinder_force    = cached_force_;
    d.piston_velocity   = last_piston_vel_;
    d.flow_rate         = last_flow_rate_;
    d.mechanical_power  = cached_force_ * last_piston_vel_;
    d.electrical_power  = generator_torque_ * motor_speed_;
    // controller_error cannot be computed accurately from the IController
    // interface (no setpoint accessor).  Callers with access to the concrete
    // controller (e.g. PIController::last_error()) should use that instead.
    d.controller_error  = 0.0;

    d.chamber_pressure_a      = chamber_pressure_a_;
    d.chamber_pressure_b      = chamber_pressure_b_;
    d.valve_flow_a_to_hp      = last_valve_flows_.a_to_hp;
    d.valve_flow_b_to_hp      = last_valve_flows_.b_to_hp;
    d.valve_flow_lp_to_b      = last_valve_flows_.lp_to_b;
    d.valve_flow_lp_to_a      = last_valve_flows_.lp_to_a;
    d.valve_throttling_power  = last_throttling_power_;
    d.valve_throttling_energy = throttling_energy_;
    d.chamber_floor_time      = chamber_floor_time_;
    d.motor_flow              = last_motor_flow_;
    d.hp_makeup_volume        = hp_makeup_volume_;
    d.lp_makeup_volume        = lp_makeup_volume_;
    d.makeup_energy           = makeup_energy_;
    d.blocked_volume          = blocked_volume_;
    return d;
}

}  // namespace pto
}  // namespace seastack
