/*********************************************************************
 * @file  retained_model_report.h
 * @brief Fit report for state-space kernels that lose modes.
 *
 * StateSpaceFitResult::r2 describes the fitted realisation with all of its
 * states. RadiationStateSpaceModel::FromFitResult then removes unstable and
 * unpaired modes, and the retained model is the one that is simulated. These
 * helpers evaluate the retained model with the same R^2 routine and samples
 * as the fitter, as a diagnostic, and name kernels that lost modes. They do
 * not change the fit, the retained model or any result.
 *********************************************************************/
#ifndef SEASTACK_HYDRO_RADIATION_RETAINED_MODEL_REPORT_H
#define SEASTACK_HYDRO_RADIATION_RETAINED_MODEL_REPORT_H

#include <seastack/hydro/radiation/radiation_ss_fitter.h>
#include <seastack/hydro/radiation/radiation_ss_model.h>

#include <Eigen/Dense>
#include <string>

namespace seastack::hydro {

/// R^2 of the retained model's impulse response against kernel `K` (samples
/// at k*dt), computed with RadiationStateSpaceFitter::ComputeR2 on the
/// subsample the fitter uses for StateSpaceFitResult::r2 (`r2_num_samples`
/// points, stride N / r2_num_samples). NaN if `r2_num_samples` < 1 or K is empty.
double RetainedModelR2(const RadiationStateSpaceModel& retained, const Eigen::VectorXd& K, double dt,
                       int r2_num_samples);

/// Warning text naming `kernel` when the retained model keeps fewer states
/// than the fit (`fit.order`), with both state counts and both R^2 values;
/// empty when no state was removed or when none remains.
std::string RetainedModelReport(const std::string& kernel, const StateSpaceFitResult& fit,
                                const RadiationStateSpaceModel& retained, const Eigen::VectorXd& K, double dt,
                                int r2_num_samples);

}  // namespace seastack::hydro

#endif  // SEASTACK_HYDRO_RADIATION_RETAINED_MODEL_REPORT_H
