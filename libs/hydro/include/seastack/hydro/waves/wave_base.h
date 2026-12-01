/*********************************************************************
 * @file  wave_base.h
 * @brief Base classes shared by all wave models (kinematics only).
 *
 * WaveBase provides the kinematics interface: elevation, velocity,
 * acceleration. Excitation forces are computed by ExcitationComponent or
 * ExcitationIrfComponent, not on the wave object.
 *********************************************************************/

#ifndef SEASTACK_HYDRO_WAVES_WAVE_BASE_H
#define SEASTACK_HYDRO_WAVES_WAVE_BASE_H

#include <seastack/core/types.h>
#include <seastack/hydro/waves/amplitude_envelope.h>
#include <seastack/hydro/waves/wave_component.h>

#include <Eigen/Core>
#include <cstddef>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace seastack::hydro {

enum class WaveMode {
    kNoWave   = 0,
    kRegular  = 1,
    kIrregular = 2
};

/// One component set of a live period or direction change: components
/// [begin, end) of GetWaveComponents(), weighted by w(t) [-]. A change fades
/// the current set out (w: 1 -> 0) and the new set in (w: 0 -> 1) with the
/// same half-cosine ramp, so the weights sum to 1:
///   eta(x, t) = sum_l w_l(t) sum_{i in l} A_i cos(k_i.x - w_i t + phi_i)
struct WaveLayer {
    std::size_t begin = 0;
    std::size_t end = 0;
    AmplitudeEnvelope weight;
};

/**
 * @brief Abstract base class for all wave models (kinematics only).
 *
 * Coordinate conventions:
 *   - LinearDirectionalWaveField supports arbitrary propagation directions.
 *   - Z is vertical (positive upward), with z = mwl_ at mean water level.
 *   - Direction convention: 0 = +X, pi/2 = +Y (counter-clockwise from +X).
 *
 * Units:
 *   - Positions: meters [m]
 *   - Time: seconds [s]
 *   - Elevation η: meters [m]
 *   - Gradients ∂η/∂x, ∂η/∂y: dimensionless [m/m]
 *   - Velocities: meters per second [m/s]
 *   - Accelerations: meters per second squared [m/s²]
 */
class WaveBase {
  public:
    virtual ~WaveBase() = default;

    WaveBase(const WaveBase&)            = delete;
    WaveBase& operator=(const WaveBase&) = delete;

    virtual void Initialize()                                                                                     = 0;
    virtual WaveMode GetWaveMode() const                                                                          = 0;
    virtual double GetElevation(const Eigen::Vector3d& position, double time) const                               = 0;
    virtual Eigen::Vector3d GetVelocity(const Eigen::Vector3d& position, double time, double elevation) const     = 0;
    virtual Eigen::Vector3d GetAcceleration(const Eigen::Vector3d& position, double time, double elevation) const = 0;

    /// Surface slope (∂η/∂x, ∂η/∂y) at a given position and time.
    /// Default returns (0,0); subclasses with spatial variation override this.
    virtual Eigen::Vector2d GetElevationGradientXY(const Eigen::Vector3d& /*position*/, double /*time*/) const {
        return Eigen::Vector2d(0.0, 0.0);
    }

    Eigen::Vector3d GetVelocity(const Eigen::Vector3d& position, double time) const;
    Eigen::Vector3d GetAcceleration(const Eigen::Vector3d& position, double time) const;

    /// Incident-wave dynamic pressure head p_d / (rho g) [m], without any ramp.
    ///
    /// Linear (Airy) pressure, always with Wheeler stretching of the vertical
    /// coordinate (independent of GetWaveStretching()):
    ///   z_s = h (z - elevation) / (h + elevation), or z_s = z - elevation in deep water.
    /// At z = elevation, z_s = 0 and the head equals sum_i a_i cos(k_i.x - w_i t + phi_i).
    /// A caller that ramps the wave by r(t) passes elevation = r * eta and uses
    /// p_d = rho g r * head, so the total pressure rho g (r * head - z) is zero
    /// on the free surface. Theory: docs/theory/NONLINEAR_FROUDE_KRYLOV.md, section 5.
    ///
    /// @param position   World point [m], intended at or below the free surface.
    /// @param time       Time [s].
    /// @param elevation  Free-surface elevation at (x, y) used for stretching [m].
    /// @throws std::logic_error if the wave model has no linear pressure field.
    virtual double GetDynamicPressureHead(const Eigen::Vector3d& position, double time, double elevation) const;

    /// Elevation and dynamic pressure head at many points in one call.
    ///
    /// For each column j of points:
    ///   elevation[j] = elevation_scale * GetElevation(points.col(j), time)
    ///   pressure_head[j] = GetDynamicPressureHead(points.col(j), time, elevation[j])
    ///                      if the point is on or below that surface, else 0.
    /// elevation_scale is typically an excitation ramp r(t) in [0, 1]; the head
    /// is not scaled (see GetDynamicPressureHead). Units: m.
    /// Pass pressure_head = nullptr when only the elevation is needed.
    /// The default loops over the per-point functions; wave models with
    /// discrete components override it to share the phase evaluation.
    virtual void GetElevationAndPressureHead(const Eigen::Matrix3Xd& points,
                                             double time,
                                             double elevation_scale,
                                             Eigen::VectorXd& elevation,
                                             Eigen::VectorXd* pressure_head) const;

    /// Elevation using at most max_components (for faster visualization).
    /// Default ignores the limit and calls GetElevation(pos, t).
    virtual double GetElevation(const Eigen::Vector3d& pos, double t, int /*max_components*/) const {
        return GetElevation(pos, t);
    }

    /// Dominant-component period [s]; 0 if unknown or no wave.
    virtual double GetCharacteristicPeriod() const { return 0.0; }

    /// Propagation direction [rad] of a wave model that has no discrete
    /// components but stands for a long-crested sea (a tabulated elevation
    /// record). Counter-clockwise from +x. Empty when not applicable; wave
    /// models with components give their directions in GetWaveComponents().
    virtual std::optional<double> GetEtaRecordDirection() const { return std::nullopt; }

    /// Compute elevation at the origin over a uniform time grid:
    /// (times, elevations) at t_start, t_start + dt, ... up to t_end.
    virtual std::pair<std::vector<double>, std::vector<double>>
    ComputeElevationTimeSeries(double t_start, double t_end, double dt) const;

    void SetNumBodies(unsigned int n) { num_bodies_ = n; }
    unsigned int GetNumBodies() const { return num_bodies_; }

    /// Set excitation ramp duration [s]. 0 = no ramp.
    virtual void SetRampDuration(double /*seconds*/) {}

    /// Get the excitation ramp duration [s]. 0 = no ramp.
    virtual double GetRampDuration() const { return 0.0; }

    /// Time-dependent factor applied to incident free-surface elevation in
    /// visualization. Its start-up shape depends on the wave field. Does not
    /// change kinematic GetElevation() (used by IRF and other physics).
    /// Includes the amplitude envelope e(t); default e(t) alone (no ramp).
    virtual double GetExcitationRampForVisualization(double time) const;

    /// Runtime amplitude envelope e(t) [-] (live wave-height changes). Like the
    /// excitation ramp it is not applied by GetElevation() and the other
    /// kinematics: every force component and the visualization multiply
    /// their ramp by e(t). Shared, so components can hold it.
    const std::shared_ptr<AmplitudeEnvelope>& GetAmplitudeEnvelope() const { return amplitude_envelope_; }

    /// Component sets of live period / direction changes, oldest first,
    /// covering all of GetWaveComponents(). Empty until the first change:
    /// every component then has weight 1 and consumers keep their original
    /// code path, so unchanged runs are bit-identical. Unlike e(t), the
    /// weights are applied by the kinematics (GetElevation and friends).
    const std::vector<WaveLayer>& GetWaveLayers() const { return layers_; }

    /// Weight w(t) [-] of every component (size of GetWaveComponents());
    /// all 1 when there are no layers.
    void GetComponentWeights(double time, Eigen::VectorXd& weights) const;

    /// Set excitation IRF truncation time [s]. 0 = full IRF.
    virtual void SetExcitationTruncationTime(double /*seconds*/) {}

    double GetMWL() const { return mwl_; }
    double GetGravity() const { return g_; }
    double GetWaterDepth() const { return water_depth_; }
    bool GetWaveStretching() const { return wave_stretching_; }

    /// Discrete wave component list, or nullptr if this wave model does not
    /// decompose into a set of linear components (e.g. table-based waves).
    /// Used by the builder and excitation components to construct
    /// frequency-domain force computation without knowing the concrete type.
    virtual const std::vector<WaveComponent>* GetWaveComponents() const {
        return nullptr;
    }

    /// Update environment parameters (gravity, water depth) from H5 or
    /// simulation metadata. The base implementation stores the values;
    /// subclasses with cached derived quantities (e.g. wavenumbers) must
    /// override and recompute after calling the base version.
    virtual void UpdateEnvironment(double gravity, double depth) {
        g_ = gravity;
        water_depth_ = depth;
    }

  protected:
    WaveBase() = default;

    double mwl_           = 0.0;
    double g_             = 9.81;
    double water_depth_   = 0.0;
    bool wave_stretching_ = true;
    unsigned int num_bodies_ = 0;
    std::shared_ptr<AmplitudeEnvelope> amplitude_envelope_ = std::make_shared<AmplitudeEnvelope>();
    std::vector<WaveLayer> layers_;
};

class NoWave : public WaveBase {
  public:
    NoWave() = default;

    void Initialize() override {}
    WaveMode GetWaveMode() const override { return mode_; }
    double GetElevation(const Eigen::Vector3d&, double) const override { return 0.0; }
    Eigen::Vector3d GetVelocity(const Eigen::Vector3d&, double, double) const override { return Eigen::Vector3d(0.0, 0.0, 0.0); }
    Eigen::Vector3d GetAcceleration(const Eigen::Vector3d&, double, double) const override { return Eigen::Vector3d(0.0, 0.0, 0.0); }
    double GetDynamicPressureHead(const Eigen::Vector3d&, double, double) const override { return 0.0; }

  private:
    static constexpr WaveMode mode_ = WaveMode::kNoWave;
};

}  // namespace seastack::hydro

#endif  // SEASTACK_HYDRO_WAVES_WAVE_BASE_H
