/*********************************************************************
 * @file  hydraulic_motor.h
 * @brief Fixed-displacement hydraulic motor model.
 *
 * Unit convention: displacement is stored in m^3/rad (NOT m^3/rev).
 * This means the flow and torque equations have no 2*pi factors:
 *   Q = D_m * omega / eta_vol     (flow drawn from the high-pressure side)
 *   T = D_m * delta_P * eta_mech  (shaft torque)
 *
 * These are the motor forms of the volumetric and mechanical efficiencies
 * (ISO 4391): leakage makes a motor draw more than its geometric flow
 * D_m * omega, and friction makes it deliver less than its geometric torque
 * D_m * delta_P. For delta_P > 0 and omega >= 0 the shaft power is
 *   T * omega = eta_vol * eta_mech * delta_P * Q,
 * so the overall efficiency is eta_vol * eta_mech <= 1.
 *
 * The same expressions are used when delta_P < 0; that reverse-pressure
 * regime is not modelled as pumping.
 *
 * If a datasheet gives displacement in m^3/rev, divide by 2*pi
 * before constructing HydraulicMotorParams.
 *
 * Stateless — no internal state.
 *
 * Solver-agnostic: C++ stdlib only (no Eigen, no Chrono).
 *********************************************************************/
#ifndef SEASTACK_PTO_HYDRAULIC_MOTOR_H
#define SEASTACK_PTO_HYDRAULIC_MOTOR_H

namespace seastack {
namespace pto {

struct HydraulicMotorParams {
    double displacement;     // D_m [m^3/rad], finite and > 0
    double mech_efficiency;  // eta_mech [-], in (0, 1]
    double vol_efficiency;   // eta_vol  [-], in (0, 1]
};

class HydraulicMotor {
  public:
    /// @throws std::invalid_argument naming the parameter if one is out of range.
    explicit HydraulicMotor(const HydraulicMotorParams& params);

    /// Volumetric flow consumed by the motor: Q = D_m * omega / eta_vol [m^3/s]
    double ComputeFlow(double angular_velocity) const;

    /// Mechanical torque produced: T = D_m * delta_P * eta_mech [N*m]
    double ComputeTorque(double pressure_diff) const;

    double displacement() const { return params_.displacement; }

  private:
    HydraulicMotorParams params_;
};

}  // namespace pto
}  // namespace seastack

#endif  // SEASTACK_PTO_HYDRAULIC_MOTOR_H
