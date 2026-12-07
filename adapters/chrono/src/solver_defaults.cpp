#include <seastack/adapters/chrono/solver_defaults.h>

#include <stdexcept>

namespace seastack::chrono {

std::shared_ptr<::chrono::ChTimestepperHHT> SetDefaultSolverScheme(::chrono::ChSystem& system) {
    using S = DefaultSolverSettings;
    system.SetSolverType(::chrono::ChSolver::Type::SPARSE_LU);
    system.SetTimestepperType(::chrono::ChTimestepper::Type::HHT);
    auto hht = std::dynamic_pointer_cast<::chrono::ChTimestepperHHT>(system.GetTimestepper());
    if (!hht) {
        throw std::runtime_error("SetDefaultSolverScheme: the Chrono system did not create an HHT integrator");
    }
    hht->SetAlpha(S::kHhtAlpha);
    hht->SetJacobianUpdateMethod(S::kModifiedNewton ? ::chrono::ChTimestepperImplicit::JacobianUpdate::EVERY_STEP
                                                    : ::chrono::ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION);
    hht->SetStepControl(S::kStepSizeControl);
    return hht;
}

std::shared_ptr<::chrono::ChTimestepperHHT> UseDefaultSolver(::chrono::ChSystem& system) {
    using S = DefaultSolverSettings;
    auto hht = SetDefaultSolverScheme(system);
    hht->SetMaxIters(S::kMaxIterations);
    hht->SetRelTolerance(S::kRelTolerance);
    hht->SetAbsTolerances(S::kAbsToleranceStates, S::kAbsToleranceMultipliers);
    return hht;
}

}  // namespace seastack::chrono
