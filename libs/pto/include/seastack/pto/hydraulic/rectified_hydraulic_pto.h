/*********************************************************************
 * @file  rectified_hydraulic_pto.h
 * @brief Rectified hydraulic PTO assembly with PI speed control.
 *
 * Composes HydraulicCylinder, two HydraulicAccumulators (HP/LP),
 * HydraulicMotor, and an optional IController into a single IPTOModel.
 *
 * Two bridge models are available (RectifiedHydraulicPTOParams::bridge_model).
 *
 * BridgeModel::kIdealRectifier (default; the reduced model of the original
 *   v1 equations):
 *   - Check-valve bridge uses smooth regularization near v=0:
 *       force direction: smooth_sign(v) = v / sqrt(v^2 + eps^2)
 *       rectified flow:  smooth_abs(v)  = v * smooth_sign(v)
 *     Both derive from the same velocity_smoothing parameter (eps).
 *   - No cylinder chamber pressure states. The displacement argument of
 *     ComputeForce is not used.
 *   - Internal state advanced via forward Euler sub-stepping.
 *
 * BridgeModel::kCompressibleChambers:
 *   - Two chamber pressure states p_A, p_B with oil compressibility (see
 *     HydraulicCylinder) and four orifice check valves (see CheckValveBridge).
 *   - Force F = -(p_A - p_B) * A_p. No velocity smoothing is involved.
 *   - The displacement argument of ComputeForce is the piston displacement
 *     x from its initial position; positive x shrinks chamber A. A positive
 *     velocity raises p_A, so the force opposes it, as with the ideal rectifier.
 *   - Integration: each call is divided into num_substeps equal sub-steps;
 *     x and v vary linearly between the previous and the current call. In a
 *     sub-step the two chamber pressures are advanced by backward Euler,
 *       p+ = p + h * beta / V * (+-A_p v - Q_out(p+ - p_HP) + Q_in(p_LP - p+)),
 *     one scalar equation per chamber, solved by Newton iteration inside a
 *     bracket (the right-hand side falls as p+ rises, so the root is unique).
 *     The accumulator pressures are held over the sub-step. The accumulator
 *     volumes and the shaft speed are then advanced explicitly with the
 *     valve flows at p+. Backward Euler is used because the chamber and
 *     valve pair is stiff: with forward Euler the update is unstable unless
 *     h * (beta / V) * dQ/dp < 2, which fails at practical steps. The
 *     scheme is first order; num_substeps sets the accuracy, not stability.
 *   - Chamber pressure has a floor at zero (cavitation is not modelled).
 *     Time spent at the floor is reported in PTODiagnostics.
 *
 * Common to both:
 *   - Accumulator charge/discharge via polytropic gas model.
 *   - Fixed-displacement motor driven by HP-LP differential.
 *   - Generator modelled as inertia + viscous damping + controller torque.
 *   - Controller evaluated once per call; motor speed held >= 0.
 *
 * Accumulator limits (RectifiedHydraulicPTOParams::accumulator_limit_policy).
 * The oil volume of an accumulator is bounded to [0, 0.99 V_total].
 *   - AccumulatorLimitPolicy::kIdealMakeUp (explicit open-circuit choice, not
 *     the default): the HP and LP volumes are updated independently and each
 *     is clamped to its bounds. Oil that a bound adds or removes is not taken from or given to
 *     the other accumulator: the circuit behaves as if an ideal make-up
 *     supply (and relief) held each accumulator at its bound. That oil and
 *     its energy p * dV are accumulated in PTODiagnostics, and a warning is
 *     logged the first time it happens. HP + LP oil is not conserved.
 *   - AccumulatorLimitPolicy::kConserveVolume (default): no oil is created or
 *     removed.
 *     A flow that a bound cannot supply or accept is reduced to what the
 *     accumulators allow, the shortfall is accumulated in
 *     PTODiagnostics::blocked_volume, and a warning is logged the first time.
 *     Motor torque is scaled with the delivered fraction of the motor flow,
 *     so a starved motor produces no shaft power. With the ideal rectifier
 *     HP + LP oil is constant; with chambers HP + LP oil changes only by the
 *     net flow into the chambers (oil compression).
 * Negative oil volume is not possible under either policy.
 *
 * Defaults and presets. A default-constructed RectifiedHydraulicPTOParams
 * ({}) selects the ideal rectifier with kConserveVolume. The ideal rectifier
 * is a statement about the equations; the limit policy is a statement about
 * the oil circuit; neither says anything about device sizes, which the caller
 * always provides. HydraulicAccumulatorParams::initial_oil_volume is 0, so
 * with the default policy an accumulator that is not given oil starts empty
 * and the circuit is closed: flow it cannot supply is blocked (and reported),
 * not invented. Three functions below name the circuit/model choices and set
 * nothing else:
 *   - IdealRectifierConserveVolumeParams(): the default.
 *   - IdealRectifierMakeUpParams(): ideal rectifier + kIdealMakeUp. NOT a
 *     closed circuit: oil is created or removed at the accumulator bounds.
 *     With empty accumulators that happens from the first stroke. Earlier
 *     versions of this class applied it silently as the default.
 *   - CompressibleChambersConserveVolumeParams(): chamber bridge + closed
 *     circuit; the chamber and valve data must still be set by the caller.
 * Device parameter sets (for example the RM3 examples) are not part of this
 * library.
 *
 * Solver-agnostic: C++ stdlib only (no Eigen, no Chrono).
 *********************************************************************/
#ifndef SEASTACK_PTO_HYDRAULIC_RECTIFIED_HYDRAULIC_PTO_H
#define SEASTACK_PTO_HYDRAULIC_RECTIFIED_HYDRAULIC_PTO_H

#include <seastack/pto/pto_model.h>
#include <seastack/pto/hydraulic/hydraulic_cylinder.h>
#include <seastack/pto/hydraulic/hydraulic_accumulator.h>
#include <seastack/pto/hydraulic/hydraulic_motor.h>
#include <seastack/pto/hydraulic/orifice_check_valve.h>
#include <seastack/control/controller.h>

#include <memory>
#include <optional>

namespace seastack {
namespace pto {

/// Model of the cylinder and its rectifying bridge.
enum class BridgeModel {
    kIdealRectifier,        ///< no chamber states, smoothed ideal rectification (default)
    kCompressibleChambers,  ///< two chamber pressure states and four orifice check valves
};

/// What happens when an accumulator reaches a bound of its oil volume.
enum class AccumulatorLimitPolicy {
    kIdealMakeUp,     ///< open circuit: clamp each accumulator; oil is added or removed, and reported
    kConserveVolume,  ///< closed circuit (default): reduce the flows to what the accumulators allow; the shortfall is reported
};

struct RectifiedHydraulicPTOParams {
    HydraulicCylinderParams cylinder;
    AccumulatorParams       hp_accumulator;
    AccumulatorParams       lp_accumulator;
    HydraulicMotorParams    motor;
    double generator_inertia;       // J [kg*m^2], finite and > 0
    double generator_damping;       // B [N*m*s/rad], finite and >= 0
    int    num_substeps = 10;          // sub-steps per call, >= 1
    double velocity_smoothing = 0.01;  // eps [m/s], finite and > 0 — smoothing band for
                                       // check-valve bridge regularization.
                                       // Force and flow transition smoothly
                                       // within |v| < ~eps instead of jumping.
                                       // Ideal rectifier only.

    BridgeModel bridge_model = BridgeModel::kIdealRectifier;
    AccumulatorLimitPolicy accumulator_limit_policy = AccumulatorLimitPolicy::kConserveVolume;

    // Compressible-chamber bridge only. With the ideal rectifier these, and
    // cylinder.dead_volume_a/b and cylinder.bulk_modulus, must be left at
    // zero: a non-zero value is rejected, not ignored.
    OrificeCheckValveParams check_valve;          // the four valves are identical
    double initial_chamber_pressure_a = 0.0;      // p_A at construction [Pa], finite and > 0
    double initial_chamber_pressure_b = 0.0;      // p_B at construction [Pa], finite and > 0
};

/// Ideal rectifier + kConserveVolume (what `RectifiedHydraulicPTOParams{}` is).
/// Only the circuit/model choice is set; all device data is left for the caller.
inline RectifiedHydraulicPTOParams IdealRectifierConserveVolumeParams() {
    RectifiedHydraulicPTOParams p{};
    p.bridge_model = BridgeModel::kIdealRectifier;
    p.accumulator_limit_policy = AccumulatorLimitPolicy::kConserveVolume;
    return p;
}

/// Ideal rectifier + kIdealMakeUp. This is NOT a closed circuit: oil is
/// created or removed whenever an accumulator reaches a bound (reported in
/// PTODiagnostics::hp_makeup_volume, lp_makeup_volume and makeup_energy), so
/// results that touch a bound are not physical. With the accumulator default
/// of no initial oil this happens from the first stroke. Earlier versions
/// applied this silently; it must now be requested explicitly. Only the
/// circuit/model choice is set; all device data is left for the caller.
inline RectifiedHydraulicPTOParams IdealRectifierMakeUpParams() {
    RectifiedHydraulicPTOParams p{};
    p.bridge_model = BridgeModel::kIdealRectifier;
    p.accumulator_limit_policy = AccumulatorLimitPolicy::kIdealMakeUp;
    return p;
}

/// Compressible-chamber bridge + kConserveVolume. Only the circuit/model
/// choice is set: the caller must still set the chamber and valve data
/// (check_valve, initial_chamber_pressure_a/b, cylinder.dead_volume_a/b,
/// cylinder.bulk_modulus), which the constructor requires. With the ideal
/// rectifier the same data would be rejected.
inline RectifiedHydraulicPTOParams CompressibleChambersConserveVolumeParams() {
    RectifiedHydraulicPTOParams p{};
    p.bridge_model = BridgeModel::kCompressibleChambers;
    p.accumulator_limit_policy = AccumulatorLimitPolicy::kConserveVolume;
    return p;
}

struct PTODiagnostics {
    double hp_pressure;         // [Pa]
    double lp_pressure;         // [Pa]
    double hp_oil_volume;       // [m^3]
    double lp_oil_volume;       // [m^3]
    double motor_speed;         // [rad/s]
    double motor_torque;        // [N*m]
    double generator_torque;    // [N*m]
    double cylinder_force;      // [N]
    double piston_velocity;     // [m/s] (last input)
    double flow_rate;           // [m^3/s] flow to the HP side: rectified flow (ideal rectifier,
                                // last sub-step) or valve flow A->HP plus B->HP (chambers, mean
                                // over the last call)
    double mechanical_power;    // [W] (F_pto * v_piston; negative while the PTO absorbs power)
    double electrical_power;    // [W] (T_gen * omega)
    double controller_error;    // [rad/s] (omega - setpoint, 0 if no controller)

    // Compressible-chamber bridge (zero with the ideal rectifier).
    double chamber_pressure_a;       // [Pa]
    double chamber_pressure_b;       // [Pa]
    double valve_flow_a_to_hp;       // [m^3/s] mean over the last call
    double valve_flow_b_to_hp;       // [m^3/s] mean over the last call
    double valve_flow_lp_to_b;       // [m^3/s] mean over the last call
    double valve_flow_lp_to_a;       // [m^3/s] mean over the last call
    double valve_throttling_power;   // [W] sum of Q * dp over the four valves, mean over the last call
    double valve_throttling_energy;  // [J] the same, accumulated since construction
    double chamber_floor_time;       // [s] accumulated time with a chamber pressure held at zero

    // Motor flow delivered [m^3/s], mean over the last call (both bridge models).
    double motor_flow;

    // Accumulator limit action, accumulated since construction (see the file header).
    double hp_makeup_volume;    // [m^3] oil added (+) or removed (-) at the HP bounds (kIdealMakeUp)
    double lp_makeup_volume;    // [m^3] oil added (+) or removed (-) at the LP bounds (kIdealMakeUp)
    double makeup_energy;       // [J] sum of p * dV of the oil added or removed (kIdealMakeUp)
    double blocked_volume;      // [m^3] flow volume not delivered because of a bound (kConserveVolume)
};

class RectifiedHydraulicPTO : public IPTOModel {
  public:
    /// @param params            PTO configuration.
    /// @param speed_controller  Optional controller for generator torque.
    ///                          If null, generator torque is zero.
    /// @throws std::invalid_argument naming the parameter if one is out of range
    ///         (checked here and by the component constructors), or if a
    ///         parameter of the chamber bridge is set with the ideal rectifier.
    RectifiedHydraulicPTO(
        const RectifiedHydraulicPTOParams& params,
        std::shared_ptr<seastack::control::IController> speed_controller = nullptr);

    /// @throws std::domain_error (chamber bridge) if the displacement empties a chamber.
    double ComputeForce(double displacement,
                        double velocity,
                        double time) override;

    PTODiagnostics GetDiagnostics() const;

  private:
    void AdvanceState(double piston_velocity, double dt, double time);
    void AdvanceChamberState(double displacement, double velocity, double dt);

    /// Changes the oil volume of one accumulator by `volume` under
    /// kIdealMakeUp, recording what the clamp adds or removes.
    void AddWithMakeUp(HydraulicAccumulator& accumulator, double volume, double& makeup_volume);
    /// Records flow volume that a bound did not let through under kConserveVolume.
    void RecordBlocked(double volume);
    void WarnLimitOnce(const char* what);
    void WarnHighPressureOnce();

    HydraulicCylinder     cylinder_;
    HydraulicAccumulator  hp_accumulator_;
    HydraulicAccumulator  lp_accumulator_;
    HydraulicMotor        motor_;
    std::shared_ptr<seastack::control::IController> controller_;
    std::optional<CheckValveBridge> bridge_;  // chamber bridge only

    double motor_speed_       = 0.0;
    double generator_torque_  = 0.0;
    double prev_time_         = -1.0;
    double cached_force_      = 0.0;
    double last_piston_vel_   = 0.0;
    double last_flow_rate_    = 0.0;
    double last_motor_torque_ = 0.0;
    int    num_substeps_;

    double generator_inertia_;
    double generator_damping_;
    double velocity_smoothing_;
    double hp_precharge_pressure_;
    bool   pressure_warning_emitted_ = false;

    BridgeModel bridge_model_;
    AccumulatorLimitPolicy limit_policy_;
    bool limit_warning_emitted_ = false;
    bool floor_warning_emitted_ = false;

    // Chamber bridge state and the inputs of the previous call.
    double chamber_pressure_a_ = 0.0;
    double chamber_pressure_b_ = 0.0;
    double prev_displacement_  = 0.0;
    double prev_velocity_      = 0.0;

    // Diagnostics.
    BridgeFlows last_valve_flows_;           // means over the last call
    double last_throttling_power_  = 0.0;
    double throttling_energy_      = 0.0;
    double chamber_floor_time_     = 0.0;
    double last_motor_flow_        = 0.0;
    double hp_makeup_volume_       = 0.0;
    double lp_makeup_volume_       = 0.0;
    double makeup_energy_          = 0.0;
    double blocked_volume_         = 0.0;
};

}  // namespace pto
}  // namespace seastack

#endif  // SEASTACK_PTO_HYDRAULIC_RECTIFIED_HYDRAULIC_PTO_H
