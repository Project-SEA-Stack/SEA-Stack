/*********************************************************************
 * @file  radiation_rirf_convolution.h
 * @brief Radiation force by convolution of the retardation kernel with
 *        the velocity history.
 *********************************************************************/

#ifndef SEASTACK_HYDRO_RADIATION_RIRF_CONVOLUTION_H
#define SEASTACK_HYDRO_RADIATION_RIRF_CONVOLUTION_H

#include <vector>

#include <Eigen/Dense>
#include <unsupported/Eigen/CXX11/Tensor>

#include <seastack/hydro/radiation/velocity_history.h>

namespace seastack::hydro {

/**
 * @brief Convolution integral of the Cummins equation.
 *
 * With N bodies there are 6N degrees of freedom (surge, sway, heave, roll,
 * pitch, yaw of each body). The radiation force in degree of freedom i is
 *
 *   F_i(t) = sum_j integral_0^T K_ij(tau) v_j(t - tau) dtau
 *
 * where K_ij is the retardation kernel (radiation impulse response
 * function) from the BEM data and v_j the velocity of degree of freedom j.
 * The kernel is given on a grid of lags tau_k, k = 0 .. S-1, and the
 * integral is evaluated with the trapezoid rule on that grid:
 *
 *   F_i(t) = sum_j sum_k K_ij(tau_k) w_k v_j(t - tau_k)
 *
 * with w_k the trapezoid weights. The number of terms per call is therefore
 * (6N)^2 S whatever the time step of the simulation.
 *
 * Velocities are recorded once per time step. v_j(t - tau_k) is the
 * recorded sample at that time when there is one, and is interpolated
 * linearly between the two neighbouring samples otherwise. A lag reaching
 * back before the first recorded sample is left out (start of a run).
 *
 * How it is evaluated. For each pair (i, j) the products K_ij(tau_k) w_k
 * are stored once as one array, ordered from the largest lag to lag zero.
 * The lagged velocities of j are an array in the same order, i.e. in time
 * order. The sum over k is then one dot product of two arrays:
 *
 *   kernel array of (i, j) :  K w at tau_{S-1}   ...   K w at tau_1   K w at tau_0
 *   velocities of j        :  v_j(t - tau_{S-1}) ...   v_j(t - tau_1) v_j(t)
 *
 * When the time step is constant and the lag spacing is a whole multiple of
 * it (commonly equal to it), the lagged velocities are recorded samples and
 * no interpolation is done.
 *
 * The result does not depend on the number of threads: the evaluation is
 * serial.
 *
 * Reference: Cummins, W.E. (1962) "The Impulse Response Function and Ship
 * Motions", Schiffstechnik, 9, 101-109.
 */
class RadiationRirfConvolution {
  public:
    /**
     * @param num_bodies        Number of bodies N (> 0).
     * @param rirf_steps        Number of lags S (> 0).
     * @param rirf_time_vector  Lags tau_k [s], S values, non-negative and increasing.
     * @param rirf_width_vector Trapezoid weights w_k [s], S values
     *                          (ComputeRirfWidthVector() in hydro_setup_helpers.h).
     */
    RadiationRirfConvolution(int num_bodies,
                             int rirf_steps,
                             const Eigen::VectorXd& rirf_time_vector,
                             const Eigen::VectorXd& rirf_width_vector);

    /**
     * @brief Set the retardation kernel. Call once before ComputeForces().
     *
     * @param kernel_per_body One tensor per body, holding that body's six rows
     *        of K: kernel_per_body[b](i, j, k) = K at row 6b + i, column j,
     *        lag tau_k, in dimensional units [kg/s, kg.m/s or kg.m^2/s]. Each
     *        tensor is 6 x 6N x (S or more); lags beyond S are not used.
     */
    void SetKernel(const std::vector<Eigen::Tensor<double, 3>>& kernel_per_body);

    /// True once SetKernel() has been called.
    bool HasKernel() const { return has_kernel_; }

    /**
     * @brief Record the velocities at a new time.
     *
     * @param simulation_time  Time of the sample [s]. If it is earlier than
     *        the last recorded time (the integrator repeated a step), the
     *        samples at or after it are discarded first.
     * @param body_velocities  [body][6] linear then angular velocity of each
     *        body [m/s, rad/s], in the frame the kernel is defined in.
     * @throws std::runtime_error if simulation_time equals the last recorded time.
     */
    void RecordVelocities(double simulation_time, const std::vector<std::vector<double>>& body_velocities);

    /**
     * @brief Radiation force at the time of the last RecordVelocities().
     *
     * @return 6N values F_i [N or N.m], ordered by body, then surge .. yaw.
     *         The reference stays valid until the next call. All zeros while
     *         fewer than two samples are recorded.
     */
    const std::vector<double>& ComputeForces();

  private:
    /// One retained kernel: force degree of freedom `row`, velocity degree of freedom `column`.
    struct KernelPair {
        int row;
        int column;
    };

    /// Fill lagged_velocity_ for every moving degree of freedom and return the
    /// number of lags L that the record reaches back to (lags 0 .. L-1).
    int PrepareLaggedVelocities();

    /// If the recorded samples fall on the lags, the number of samples per lag
    /// spacing (>= 1) and the number of lags covered; 0 if they do not.
    int SamplesPerLagSpacing(int& lags_covered) const;

    /// Lagged velocities by linear interpolation in the record. Returns the
    /// number of lags covered.
    int InterpolateLaggedVelocities();

    int num_bodies_;
    int num_lags_;    ///< S
    int total_dofs_;  ///< 6N
    Eigen::VectorXd lag_times_;    ///< tau_k [s]
    Eigen::VectorXd lag_weights_;  ///< w_k [s]

    bool has_kernel_ = false;
    /// Retained kernels (those not identically zero), ordered by column.
    std::vector<KernelPair> kernel_pairs_;
    /// weighted_kernel_(q, p) = K_ij(tau_k) w_k for pair p = (i, j), with
    /// q = S - 1 - k: each column runs from the largest lag to lag zero.
    Eigen::MatrixXd weighted_kernel_;

    VelocityHistory history_;
    std::vector<double> newest_sample_;  ///< Scratch for RecordVelocities(), 6N values.
    bool warned_time_reversal_ = false;

    /// Where the lagged velocities of each degree of freedom are for the
    /// current call (L values in time order): in the record itself, in
    /// lagged_buffer_, or nullptr for a degree of freedom at rest.
    std::vector<const double*> lagged_velocity_;
    Eigen::MatrixXd lagged_buffer_;  ///< S x 6N
    /// Interpolation data per lag: index in the record of the sample at or
    /// before t - tau_k, and the weight of that sample (1 = that sample alone).
    std::vector<int> older_sample_;
    std::vector<double> older_weight_;

    std::vector<double> force_;  ///< Result, 6N values.
};

}  // namespace seastack::hydro

#endif  // SEASTACK_HYDRO_RADIATION_RIRF_CONVOLUTION_H
