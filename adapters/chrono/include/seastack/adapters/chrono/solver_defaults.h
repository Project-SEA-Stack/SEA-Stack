#ifndef SEASTACK_ADAPTERS_CHRONO_SOLVER_DEFAULTS_H
#define SEASTACK_ADAPTERS_CHRONO_SOLVER_DEFAULTS_H

#include <memory>

#include <chrono/physics/ChSystem.h>
#include <chrono/timestepper/ChTimestepperHHT.h>

namespace seastack::chrono {

/**@brief SEA-Stack default linear solver and time integrator settings.
 *
 * Linear solver: SPARSE_LU (sparse direct LU). Integrator: HHT with alpha = -0.2
 * and modified Newton (Jacobian and factorisation once per step, Chrono's
 * JacobianUpdate::EVERY_STEP), at most 50 Newton iterations, relative tolerance
 * 1e-4, absolute tolerances 1e-4 on the accelerations and 1e2 on the constraint
 * multipliers, and HHT step-size control on. With step-size control Chrono starts
 * Newton from the previous acceleration (Anew = A) rather than from zero, which removes
 * most of the one-step lag in the hydrodynamic forces; at the shipped time steps it does
 * not change the number of steps.
 *
 * The run_seastack simulation YAMLs shipped with SEA-Stack use the same values,
 * and run_seastack fills them in for any `simulation.solver` block,
 * `simulation.integrator` block or `use_modified_newton` key a simulation file
 * leaves out. Chrono's YAML parser does not read an HHT alpha; it uses -0.2.
 */
struct DefaultSolverSettings {
    static constexpr double kHhtAlpha = -0.2;
    static constexpr int kMaxIterations = 50;
    static constexpr double kRelTolerance = 1e-4;
    static constexpr double kAbsToleranceStates = 1e-4;
    static constexpr double kAbsToleranceMultipliers = 1e2;
    static constexpr bool kStepSizeControl = true;
    static constexpr bool kModifiedNewton = true;
};

/**@brief Set the SEA-Stack default solver scheme on a Chrono system, leaving the Newton settings.
 *
 * Sets SPARSE_LU and HHT (alpha -0.2, modified Newton, step-size control on). The Newton
 * iteration limit and the tolerances keep Chrono's HHT defaults, so call this where a
 * program used to call SetTimestepperType(HHT) and SetSolverType(...), before it sets its
 * own Newton settings.
 *
 * @param system the Chrono system to configure
 * @return the HHT integrator
 */
std::shared_ptr<::chrono::ChTimestepperHHT> SetDefaultSolverScheme(::chrono::ChSystem& system);

/**@brief Set the SEA-Stack default solver and integrator on a Chrono system.
 *
 * Sets SPARSE_LU and HHT (alpha -0.2, modified Newton, step-size control on) with the Newton settings
 * in DefaultSolverSettings.
 *
 * @param system the Chrono system to configure
 * @return the HHT integrator, so a caller can change a setting afterwards
 */
std::shared_ptr<::chrono::ChTimestepperHHT> UseDefaultSolver(::chrono::ChSystem& system);

}  // namespace seastack::chrono

#endif
