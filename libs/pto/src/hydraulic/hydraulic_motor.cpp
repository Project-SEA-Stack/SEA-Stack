#include <seastack/pto/hydraulic/hydraulic_motor.h>

#include "parameter_checks.h"

namespace seastack {
namespace pto {

HydraulicMotor::HydraulicMotor(const HydraulicMotorParams& params)
    : params_(params) {
    detail::RequirePositive("HydraulicMotor", "displacement", params_.displacement);
    detail::RequireEfficiency("HydraulicMotor", "mech_efficiency", params_.mech_efficiency);
    detail::RequireEfficiency("HydraulicMotor", "vol_efficiency", params_.vol_efficiency);
}

double HydraulicMotor::ComputeFlow(double angular_velocity) const {
    // Leakage adds to the geometric flow: a motor draws more than D_m * omega.
    return params_.displacement * angular_velocity / params_.vol_efficiency;
}

double HydraulicMotor::ComputeTorque(double pressure_diff) const {
    // Friction subtracts from the geometric torque D_m * delta_P.
    return params_.displacement * pressure_diff * params_.mech_efficiency;
}

}  // namespace pto
}  // namespace seastack
