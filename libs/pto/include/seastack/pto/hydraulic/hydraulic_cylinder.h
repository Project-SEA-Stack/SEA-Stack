/*********************************************************************
 * @file  hydraulic_cylinder.h
 * @brief Double-acting hydraulic cylinder model.
 *
 * Converts linear piston motion to volumetric flow and pressure
 * differential to force.  Stateless — pure geometry, plus the oil
 * compressibility relations of the two chambers when chamber data is given.
 *
 * Chamber relations (used by the compressible-chamber bridge model of
 * RectifiedHydraulicPTO). Sign convention: x is the piston displacement from
 * its initial position and v its velocity; positive x shrinks chamber A and
 * grows chamber B.
 *   V_A = dead_volume_a - A_p * x          V_B = dead_volume_b + A_p * x
 *   dp_A/dt = beta / V_A * ( A_p * v + Q_A)
 *   dp_B/dt = beta / V_B * (-A_p * v + Q_B)
 * Q_A and Q_B are the flows into the chambers [m^3/s]. dead_volume_a/b are
 * the oil volumes of the chambers at x = 0 (swept length to the end of the
 * stroke plus ports and lines). The bulk modulus is applied at the current
 * volume. There is no oil-volume state and no end stop: a displacement that
 * would empty a chamber is rejected.
 *
 * Solver-agnostic: C++ stdlib only (no Eigen, no Chrono).
 *********************************************************************/
#ifndef SEASTACK_PTO_HYDRAULIC_CYLINDER_H
#define SEASTACK_PTO_HYDRAULIC_CYLINDER_H

namespace seastack {
namespace pto {

struct HydraulicCylinderParams {
    double piston_area;       // A_p [m^2], finite and > 0
    // Chamber data: all three zero (no chambers) or all three finite and > 0.
    double dead_volume_a = 0; // V_A at x = 0 [m^3]
    double dead_volume_b = 0; // V_B at x = 0 [m^3]
    double bulk_modulus  = 0; // beta [Pa]
};

class HydraulicCylinder {
  public:
    /// @throws std::invalid_argument naming the parameter if one is out of
    ///         range, or if only part of the chamber data is given.
    explicit HydraulicCylinder(const HydraulicCylinderParams& params);

    /// Volumetric flow produced by piston motion: Q = A_p * v
    double ComputeFlow(double piston_velocity) const;

    /// Force from chamber pressure differential: F = (P_a - P_b) * A_p
    double ComputeForce(double pressure_a, double pressure_b) const;

    double piston_area() const { return params_.piston_area; }

    /// True if chamber data (dead volumes and bulk modulus) was given.
    bool HasChambers() const { return params_.bulk_modulus > 0.0; }

    double bulk_modulus() const { return params_.bulk_modulus; }

    /// Oil volume of chamber A at piston displacement x: dead_volume_a - A_p * x [m^3].
    double ChamberVolumeA(double displacement) const;

    /// Oil volume of chamber B at piston displacement x: dead_volume_b + A_p * x [m^3].
    double ChamberVolumeB(double displacement) const;

    /// beta / V_A [Pa/m^3]: pressure rise of chamber A per unit of oil volume added.
    /// @throws std::domain_error if the chamber volume is not positive.
    double ChamberStiffnessA(double displacement) const;

    /// beta / V_B [Pa/m^3]: pressure rise of chamber B per unit of oil volume added.
    /// @throws std::domain_error if the chamber volume is not positive.
    double ChamberStiffnessB(double displacement) const;

    /// dp_A/dt = beta / V_A * (A_p * v + Q_A) [Pa/s]; inflow is Q_A [m^3/s].
    /// @throws std::domain_error if the chamber volume is not positive.
    double ChamberPressureRateA(double displacement, double velocity, double inflow) const;

    /// dp_B/dt = beta / V_B * (Q_B - A_p * v) [Pa/s]; inflow is Q_B [m^3/s].
    /// @throws std::domain_error if the chamber volume is not positive.
    double ChamberPressureRateB(double displacement, double velocity, double inflow) const;

  private:
    HydraulicCylinderParams params_;
};

}  // namespace pto
}  // namespace seastack

#endif  // SEASTACK_PTO_HYDRAULIC_CYLINDER_H
