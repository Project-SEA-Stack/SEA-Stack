/*********************************************************************
 * @file  current_component.h
 * @brief Steady, uniform current: lumped drag correction per body.
 *
 *   F = D(u_c - v) - D(-v),   D(w) = 1/2 rho Cd A |w| w
 *
 * u_c is the current velocity and v the body CG velocity, both taken in
 * the horizontal (x, y) plane of the world frame. Subtracting D(-v), the
 * still-water drag of the body's own motion, makes F exactly zero without
 * current. F alone never vanishes once a current flows, so a body needs hull
 * damping to settle. With per-DOF quadratic surge/sway hull damping of
 * 1/2 rho Cd A, the total equals the relative-velocity drag D(u_c - v) when
 * the body moves along a body axis. In oblique motion the per-DOF damping is
 * weaker than the isotropic D(-v) subtracted here, so the total exceeds
 * D(u_c - v) and a drifting body can pass the current speed.
 *
 * The force acts at the CG, so it adds no moment. The current flows TOWARD
 * direction_deg, measured counter-clockwise from +x: the same convention as
 * waves.direction. Each body may override the speed, e.g. to represent a
 * depth-varying current profile at its own depth; the direction is shared.
 * No mesh is used, so it works with linear hydrodynamics.
 *********************************************************************/

#ifndef SEASTACK_HYDRO_FORCE_COMPONENTS_CURRENT_COMPONENT_H
#define SEASTACK_HYDRO_FORCE_COMPONENTS_CURRENT_COMPONENT_H

#include <seastack/core/force_component.h>

#include <Eigen/Dense>
#include <vector>

namespace seastack::hydro {

/// Drag inputs for one body.
struct CurrentBodyDrag {
    int body_index = -1;  ///< 0-based index into SystemState::bodies
    double cd = 0.0;      ///< Drag coefficient [-]
    double area = 0.0;    ///< Projected area normal to the current [m^2]
    double speed = -1.0;  ///< Current speed at this body [m/s]; < 0 uses CurrentParameters::speed
};

/// Steady, uniform current applied to a set of bodies.
struct CurrentParameters {
    double speed = 0.0;          ///< [m/s], >= 0; default for bodies without their own speed
    double direction_deg = 0.0;  ///< [deg], flows TOWARD, counter-clockwise from +x
    double ramp_duration = 0.0;  ///< [s], half-cosine ramp on the speed; 0 = none
    double rho = 0.0;            ///< Water density [kg/m^3]
    std::vector<CurrentBodyDrag> bodies;
};

/// Half-cosine ramp factor in [0, 1]; 1 when ramp_duration <= 0.
double CurrentRampFactor(double time, double ramp_duration);

/// World-frame current velocity [m/s] (horizontal) for a speed, direction and ramp factor.
Eigen::Vector3d CurrentVelocity(double speed, double direction_deg, double ramp_factor);

/// D(u - v) - D(-v) over the horizontal components, D(w) = k |w| w, k = 1/2 rho Cd A.
Eigen::Vector3d CurrentDragCorrection(const Eigen::Vector3d& current_velocity,
                                      const Eigen::Vector3d& body_velocity,
                                      double half_rho_cd_area);

class CurrentComponent : public IHydroForceComponent {
  public:
    explicit CurrentComponent(CurrentParameters params);

    HydroComponentType Type() const override { return HydroComponentType::kCurrent; }

    void Compute(const SystemState& state,
                 double time,
                 BodyForces& inout_forces) override;

    const CurrentParameters& Parameters() const { return params_; }

  private:
    CurrentParameters params_;
    std::vector<double> half_rho_cd_area_;  ///< 1/2 rho Cd A per entry of params_.bodies
};

}  // namespace seastack::hydro

#endif  // SEASTACK_HYDRO_FORCE_COMPONENTS_CURRENT_COMPONENT_H
