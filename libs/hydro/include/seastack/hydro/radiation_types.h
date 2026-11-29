/*********************************************************************
 * @file  radiation_types.h
 * @brief Public types for radiation damping configuration.
 *
 * MAIN TYPES:
 *   - RadiationMethod: Selects the radiation damping calculation method
 *   - RadiationKernelProcessing: Composable smoothing + tapering for RIRF kernels
 *   - StateSpaceOptions: Settings for state-space radiation approximation
 *   - ConstantCoefficientOptions: Settings for regular-wave A(w)/B(w) radiation
 *********************************************************************/

#ifndef SEASTACK_HYDRO_RADIATION_TYPES_H
#define SEASTACK_HYDRO_RADIATION_TYPES_H

#include <string>

namespace seastack::hydro {

/**
 * @brief Radiation damping calculation method.
 * 
 * Selects the overall approach for computing radiation forces:
 *   - kRirfConvolution: Direct convolution of RIRF kernels with velocity history (default)
 *   - kStateSpace: State-space approximation using exponential decay modes
 *   - kConstantCoefficients: Frequency-domain A(w), B(w) at the regular-wave
 *     frequency (monochromatic regular waves only)
 * 
 * RIRF truncation (SetRadiationTruncationTime) and kernel processing
 * (smoothing/tapering) are applied only for kRirfConvolution. kStateSpace
 * always fits the full, unprocessed RIRF from the H5 file.
 *
 * kConstantCoefficients applies F_rad = -A(w) * xddot - B(w) * xdot with the
 * full coupled 6N x 6N BEM matrices at the BEM grid point matching the
 * regular-wave frequency (see ConstantCoefficientOptions). A(w) REPLACES the
 * infinite-frequency added mass A_inf in the implicit added-mass load; B(w) is
 * applied as a radiation force, like the other methods. Intended for
 * steady-state regular-wave runs (RAO, capture width, design screening); not
 * valid for irregular seas, free decay, or transients.
 */
enum class RadiationMethod {
    kRirfConvolution,      ///< Direct RIRF convolution (default, existing method)
    kStateSpace,           ///< State-space approximation (exponential decay modes)
    kConstantCoefficients  ///< A(w), B(w) at the regular-wave frequency (regular waves only)
};

/**
 * @brief Options for constant-coefficient (regular-wave) radiation.
 *
 * Only applies when RadiationMethod == kConstantCoefficients.
 */
struct ConstantCoefficientOptions {
    /**
     * @brief Relative tolerance [-] for matching the regular-wave frequency to
     *        a BEM grid frequency: |w_k - w| / w_k <= frequency_tolerance.
     *
     * Accepts numerically equivalent representations of the same grid point
     * (H5 grids derived from 7-digit periods carry ~5e-7 relative noise;
     * user-entered periods are typically rounded to 5-7 significant figures)
     * and rejects frequencies that are genuinely absent from the grid. The
     * default 1e-4 is ~20x below the finest relative grid spacing in the
     * bundled BEM assets. A match is also rejected if more than one grid point
     * lies within the tolerance. Default: 1e-4.
     */
    double frequency_tolerance = 1e-4;
};

/**
 * @brief Composable RIRF kernel processing options (smoothing and/or tapering).
 * 
 * Applied after RIRF truncation (which is handled separately via
 * HydroSystem::SetRadiationTruncationTime). Smoothing is applied first,
 * then tapering.
 * 
 * Defaults are no-ops: smoothing is "none" and taper is disabled. If neither
 * is configured, no kernel processing occurs.
 */
struct RadiationKernelProcessing {
    /// Smoothing type: "none" (default), "sg" (Savitzky-Golay), or "moving_average"
    std::string smoothing_type = "none";
    /// Smoothing window length in RIRF samples (odd, >= 3). Used by
    /// "moving_average" only; "sg" always uses a fixed 5-point window.
    int smoothing_window = 5;

    /// Tapering: when enabled, applies a half-cosine taper window near the end of the RIRF
    bool taper_enabled = false;
    double taper_start_fraction = 0.8;     ///< Start taper at this fraction [0,1] of RIRF length
    double taper_end_fraction = 1.0;       ///< End taper at this fraction [0,1] of RIRF length
    double taper_final_amplitude = 0.0;    ///< Final amplitude (0.0 = zero, 1.0 = no change)

    bool export_csv = false;               ///< Export before/after CSV for diagnostics

    /// Returns true if any processing (smoothing or tapering) is configured.
    bool RequiresProcessing() const {
        return smoothing_type != "none" || taper_enabled;
    }

    /// Returns a recommended preset: Savitzky-Golay smoothing + half-cosine taper.
    /// Use this when you want "smooth RIRF" without tuning individual options.
    static RadiationKernelProcessing DefaultSmoothing() {
        RadiationKernelProcessing opts;
        opts.smoothing_type = "sg";
        opts.smoothing_window = 5;
        opts.taper_enabled = true;
        opts.taper_start_fraction = 0.8;
        opts.taper_end_fraction = 1.0;
        opts.taper_final_amplitude = 0.0;
        return opts;
    }
};

/**
 * @brief Options for state-space radiation approximation.
 * 
 * Only applies when RadiationMethod == kStateSpace.
 * 
 * The state-space method approximates the radiation impulse response as a sum
 * of exponential decay modes: K(τ) ≈ Σ H_m * exp(-α_m * τ). This enables O(1)
 * per-timestep computation vs O(N) for direct convolution.
 * 
 * These options control the fitting process that determines the number of
 * exponential modes and their parameters (H_m, α_m) from the RIRF data.
 * 
 * TUNING GUIDE:
 *   - For faster fitting: reduce max_hankel_size (e.g., 100)
 *   - For finer time resolution of the fit: increase max_hankel_size (e.g., 500)
 *   - For faster simulations: increase max_order (more modes = better fit = lower residual)
 */
struct StateSpaceOptions {
    /**
     * @brief Maximum number of state-space modes to use per DOF pair.
     * 
     * Higher values improve fit quality but increase per-step computation.
     * The fitter may use fewer modes if a good fit is achieved earlier.
     * Typical values: 4-15. Default: 10.
     */
    int max_order = 10;
    
    /**
     * @brief R² target, in (0, 1]; a value outside this range is an error.
     * 
     * It does not select or reject fits: the fitter tries every order up to
     * max_order and keeps the one with the best R² (higher orders can add
     * fast-decaying poles that improve transient accuracy). Each kernel whose
     * best fit is below the target is reported with its R² and order. That
     * R² describes the fitted model before unstable and unpaired modes are
     * removed; a kernel that loses modes is reported with both state counts
     * and the R² of the retained model.
     * Default: 0.95.
     */
    double r2_threshold = 0.95;
    
    /**
     * @brief Maximum size n of the n x n Hankel matrix used for the SVD.
     * 
     * SVD cost is O(n³) per DOF pair, so this controls fitting time.
     * The fit always covers the full RIRF duration: an n x n Hankel matrix
     * spans 2n - 1 samples, and longer RIRFs are decimated uniformly (step
     * stride * dt_rirf) to fit. This value therefore sets the time
     * resolution of the fit, not how much of the kernel is seen.
     * Example: RM3 RIRF, 2001 samples at 0.01 s -> stride 6 (0.06 s).
     * 
     * Larger values give finer resolution but slower fitting. Measured total
     * fitting time for RM3 (144 DOF pairs): ~1 s at 200, ~25 s at 500,
     * ~3 min at 1000.
     * Minimum 2. Default: 200.
     */
    int max_hankel_size = 200;
    
    /**
     * @brief Number of subsamples used for R² quality check during fitting.
     * 
     * Lower values speed up fitting; higher values give more accurate R² estimates.
     * Typical values: 30-100. Default: 50.
     */
    int r2_num_samples = 50;
};

// ─────────────────────────────────────────────────────────────────────────────
// Kernel Fit Diagnostics (for state-space radiation)
// ─────────────────────────────────────────────────────────────────────────────

struct DofPairInfo {
    int dof_i = 0;
    int dof_j = 0;
    double r_squared = 0.0;
    int state_order = 0;
    int num_exp_modes = 0;
    int num_osc_modes = 0;
};

}  // namespace seastack::hydro

// KernelFitDiagnostics is defined outside the namespace to avoid Eigen
// dependency in radiation_types.h when only forward-declared.
#include <Eigen/Dense>
#include <vector>

namespace seastack::hydro {

struct KernelFitDiagnostics {
    std::string body_name;
    int body_index = 0;
    int num_dofs = 0;
    double min_r2 = 0.0;
    double max_r2 = 0.0;
    double mean_r2 = 0.0;
    int total_modes = 0;
    Eigen::VectorXd time;
    Eigen::MatrixXd K_actual;
    Eigen::MatrixXd K_fit;
    std::vector<DofPairInfo> dof_pairs;
};

}  // namespace seastack::hydro

#endif  // SEASTACK_HYDRO_RADIATION_TYPES_H

