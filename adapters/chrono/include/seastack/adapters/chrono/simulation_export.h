/**
 * @file simulation_export.h
 * @brief Public interface for exporting SEA-Stack simulations to HDF5.
 *
 * Provides a thin, high-level API to record inputs, model description, and
 * time histories into a structured HDF5 file. Does not own the Chrono system.
 *
 * @note Thread-safety: not thread-safe. Use one instance per simulation and
 *       synchronize externally if accessed from multiple threads.
 * @note Encoding & units: strings are UTF-8; time in seconds, distances in meters,
 *       angles in radians unless documented otherwise in attribute names.
 */
#ifndef SEASTACK_ADAPTERS_CHRONO_SIMULATION_EXPORT_H
#define SEASTACK_ADAPTERS_CHRONO_SIMULATION_EXPORT_H

#include <functional>
#include <limits>
#include <memory>
#include <vector>
#include <string>

namespace seastack::hydro { struct KernelFitDiagnostics; }
namespace seastack::viz { struct MooringLineVizData; }

namespace chrono { class ChSystem; class ChBody; class ChLink; }
namespace seastack::hydro_io { class H5Writer; }

namespace seastack::hydro { struct ComponentForceRecord; }

namespace seastack::chrono {

struct ForceSample;

enum class H5Verbosity { Quiet = 0, Verbose = 1 };

/// Controls the breadth of datasets written to HDF5.
enum class ExportLevel {
    kCompact,   ///< Lean output: essential kinematics + PTO scalars + power
    kStandard,  ///< Normal engineering output (default, same scope as schema v0.3)
    kDetailed   ///< Full output including per-component hydro force breakdowns
};

/// Dataset-level export options (compression, decimation, precision).
struct ExportConfig {
    ExportLevel level = ExportLevel::kStandard;
    int decimation = 1;           ///< Write every Nth step (1 = every step)
    bool compression = true;      ///< gzip-1 chunked compression
    bool use_float32 = false;     ///< Store time-series as float32 (opt-in)
};

/// A live sea change as applied during the run (/events/waves/change_<i>).
struct WaveChangeRecord {
    double start_time_s = 0.0;  ///< Simulation time at which the transition starts [s]
    double duration_s = 0.0;    ///< Transition length [s]
    std::string kind;           ///< "height", "period" or "direction"
    std::string parameter;      ///< Runtime parameter id, e.g. "waves.period"
    double value = 0.0;         ///< New value in the parameter's units (m, -, s or deg)
    /// height: target of the amplitude envelope e(t) [-] (1 = sea of the hydro YAML).
    double envelope_target = 1.0;
    /// period / direction: the new component set as stored by the wave field
    /// (phases matched at start_time_s; same conventions as
    /// /inputs/simulation/waves/components). Empty for height changes.
    std::vector<double> omega_rad_s, k_rad_m, amplitude_m, phase_rad, direction_rad;
};

class SimulationExporter {
  public:
    /**
     * @brief Options controlling export paths, provenance, and verbosity.
     */
    struct Options {
      /** Absolute or relative output HDF5 file path */
      std::string output_path;
      /** Full YAML text of the model (optional; used for provenance) */
      std::string model_yaml;
      /** Full YAML text of hydrodynamics config (optional; provenance) */
      std::string hydro_yaml;
      // Provenance
      std::string input_model_file;       // absolute or relative path used
      std::string input_simulation_file;  // absolute or relative path used
      std::string input_hydro_file;       // may be empty if no hydro file
      std::string output_directory;       // resolved output directory
      std::string output_tag;             // optional tag from CLI
      std::string setup_yaml_text;        // exact setup.yaml text
      std::string setup_yaml_path;        // path to setup.yaml used
      // Runtime (filled at end)
      int run_steps = 0;                  // steps simulated
      double run_dt = 0.0;                // seconds
      double run_time_final = 0.0;        // seconds
      std::string run_started_at_utc;  // set by runner
      std::string run_finished_at_utc; // set by runner
      double run_wall_time_s = 0.0;    // set by runner (seconds)
      // Wall-time breakdown (seconds); negative = not recorded.
      double run_setup_wall_time_s = -1.0;   // start of run to start of time loop
      double run_active_wall_time_s = -1.0;  // time loop spent stepping
      double run_paused_wall_time_s = -1.0;  // time loop paused/idle (GUI only)
      std::string run_mode;                  // "interactive" | "headless"

      // Scenario summary written to /inputs/simulation/waves (from the parsed
      // config). A value is written only when it is known and applies. Otherwise
      // "<name>_status" is written instead: "unknown", or the status given below.
      std::string scenario_type;          // still | regular | irregular | no_wave
      double scenario_H = std::numeric_limits<double>::quiet_NaN();   // m (regular); NaN = not known
      double scenario_T = std::numeric_limits<double>::quiet_NaN();   // s (regular); NaN = not known
      double scenario_Hs = std::numeric_limits<double>::quiet_NaN();  // m (irregular); NaN = not known
      double scenario_Tp = std::numeric_limits<double>::quiet_NaN();  // s (irregular); NaN = not known
      int scenario_seed = -1;             // irregular: seed of the random phases; -1 = not known
      H5Verbosity verbosity = H5Verbosity::Quiet;

      ExportConfig export_config;           // output level, decimation, compression
      /// If false, `Finalize()` does not log the HDF5 output path (e.g. temp metrics-only dir).
      bool log_final_output_path = true;

      // Added in v1.1.1; kept last so that positional initialisers of the
      // members above keep their meaning.
      /** How hydro_yaml relates to the run, written as hydro_yaml.role. Empty:
          the settings were read from this text unchanged. A campaign cell sets
          "template" with the overridden settings named. */
      std::string hydro_yaml_role;
      /// Status for H/T or Hs/Tp when not given, e.g. "not_applicable: sea defined by partitions".
      std::string scenario_height_period_status;
      std::string scenario_seed_source;   // "input" or "default" when scenario_seed >= 0
      /// Status for the seed when not given, e.g. "not_applicable: imported elevation record".
      std::string scenario_seed_status;

      // Added in v1.2.0, last for the same reason.
      /// How /inputs/simulation/time@dt and @duration were obtained, written as
      /// dt_source and duration_source, e.g. "simulation file" or the default
      /// used. Empty: not written.
      std::string time_step_source;
      std::string duration_source;
      /// Propagation direction of the sea at t = 0 [deg, counter-clockwise
      /// from +x], written as /inputs/simulation/waves@direction for a regular
      /// or irregular sea. NaN: direction_status is written instead
      /// (scenario_direction_status, or "unknown").
      double scenario_direction_deg = std::numeric_limits<double>::quiet_NaN();
      std::string scenario_direction_status;
    };

    /**
     * @brief Construct an exporter.
     * @param opts Export options; must specify a valid `output_path`.
     * @throws std::runtime_error if the HDF5 file cannot be opened/created.
     */
    SimulationExporter(const Options& opts);
    /**
     * @brief Destructor (non-throwing).
     */
    ~SimulationExporter() noexcept;

    // Non-copyable, movable (PIMPL unique ownership)
    SimulationExporter(const SimulationExporter&) = delete;
    SimulationExporter& operator=(const SimulationExporter&) = delete;
    SimulationExporter(SimulationExporter&&) noexcept = default;
    SimulationExporter& operator=(SimulationExporter&&) noexcept = default;

    /**
     * @brief Write simulation metadata and inputs to the file.
     * @param system Non-null Chrono system (world frame provides gravity).
     * @param chrono_version Chrono version string.
     * @param model_name Human-readable model name.
     * @param timestep Integration time step (seconds).
     * @param duration_seconds Planned simulation duration (seconds).
     * @pre system != nullptr
     * @throws H5::Exception or std::runtime_error on I/O failures.
     */
    void WriteSimulationInfo(::chrono::ChSystem* system,
                             const std::string& chrono_version,
                             const std::string& model_name,
                             double timestep,
                             double duration_seconds);

    /**
     * @brief Deprecated: initial conditions are captured in WriteSimulationInfo.
     */
    [[deprecated("WriteInitialConditions is a no-op since schema v0.3; use WriteSimulationInfo")]]
    void WriteInitialConditions(::chrono::ChSystem* system,
                                double water_density,
                                const std::string& wave_type,
                                double wave_height,
                                double wave_period);

    /**
     * @brief Discover and serialize model structure and initial state.
     * @param system Non-null Chrono system.
     * @pre system != nullptr
     * @throws H5::Exception or std::runtime_error on I/O failures.
     */
    void WriteModel(::chrono::ChSystem* system);

    /**
     * @brief Initialize result buffers and record static provenance.
     * @param system Non-null system; used for immediate snapshotting if needed.
     * @param expected_steps Upper bound used to reserve buffers.
     * @pre system != nullptr; expected_steps >= 0
     * @throws std::invalid_argument if preconditions are violated.
     */
    void BeginResults(::chrono::ChSystem* system, int expected_steps);
    /**
     * @brief Append one simulation step of state to in-memory buffers.
     * @pre system != nullptr
     * @throws std::invalid_argument if system is null.
     */
    void RecordStep(::chrono::ChSystem* system);
    /**
     * @brief Flush all buffered results and close out metadata.
     */
    void Finalize();

    /**
     * @brief Write irregular wave input arrays under /inputs/simulation/waves/irregular.
     *
     * All arrays are 1D and written with attributes documenting units.
     */
    void WriteIrregularInputs(const std::vector<double>& frequencies_hz,
                              const std::vector<double>& spectral_densities,
                              const std::vector<double>& free_surface_time,
                              const std::vector<double>& free_surface_eta);

    /**
     * @brief Write linear wave components under /inputs/simulation/waves/components.
     *
     * Arrays are 1D, same length N. Elevation convention:
     *   eta_i = A * cos(k (x cos θ + y sin θ) − ω t + φ)
     */
    void WriteWaveComponents(const std::vector<double>& omega_rad_s,
                             const std::vector<double>& k_rad_m,
                             const std::vector<double>& amplitude_m,
                             const std::vector<double>& phase_rad,
                             const std::vector<double>& direction_rad);

    /**
     * @brief Write the visual scene for offline replay under /visualization.
     *
     * Self-contained: every supported body visual shape (box, sphere,
     * cylinder, triangle mesh with its vertices), colours, the visual-frame
     * offset from each body's centre-of-mass frame, the input pose at the
     * current (start) time, MoorDyn topology and TSDA cable glyphs. Cable
     * endpoints are then recorded with each output sample. Visual only;
     * results are unchanged. Call after WriteModel() and before stepping.
     * @param wave_ramp_duration_s Excitation ramp of the wave field [s] (0 = none),
     *        so a replay shows the same ramped water surface.
     * @param water_depth_m Water depth [m]; <= 0 = deep water.
     * @param gravity_m_s2 Gravitational acceleration used by the wave field [m/s^2].
     * @param viewer_colors True if a GUI viewer already painted the bodies (its
     *        palette, linear colours); false for model colours as authored (headless).
     */
    void WriteVisualization(::chrono::ChSystem* system, double wave_ramp_duration_s, double water_depth_m,
                            double gravity_m_s2, bool viewer_colors);

    /**
     * @brief Also record per-component hydrodynamic loads for offline replay.
     *
     * Each output sample then stores the force and moment of each source on
     * each body under /visualization/forces (world axes, applied at the
     * centre of mass), so a replay can draw force arrows and load plots.
     * Pass MakeHydroForceProvider(hydro) (viz_extractor.h) for the hydro
     * components, as the live viewer does; results are unchanged. Call after
     * WriteVisualization() and before stepping. An empty provider is ignored.
     */
    void RecordVisualizationForces(std::function<ForceSample()> forces);

    /**
     * @brief Drop the replay data after WriteVisualization() failed part-way.
     *
     * Removes /visualization and stops recording cable endpoints and replay
     * loads; /results and every other group are unaffected. Does not throw;
     * if the group cannot be removed, a warning is logged.
     */
    void DiscardVisualization();

    // Runtime metadata (written into /meta/run at Finalize)
    /**
     * @brief Record runtime metadata under /meta/run.
     * @param started_at_utc ISO-8601 UTC timestamp
     * @param finished_at_utc ISO-8601 UTC timestamp
     * @param wall_time_s Elapsed wall time (seconds)
     * @param steps Total number of steps
     * @param dt_s Time step (seconds)
     * @param time_final_s Final simulation time (seconds)
     */
    void SetRunMetadata(const std::string& started_at_utc,
                        const std::string& finished_at_utc,
                        double wall_time_s,
                        int steps,
                        double dt_s,
                        double time_final_s);

    /**
     * @brief Record the wall-time breakdown under /meta/run (SIM-161).
     *
     * `wall_time_s` from SetRunMetadata stays the total elapsed time; these
     * split it so that pauses and setup do not distort compute-speed figures.
     * @param setup_s Wall time before the time loop (seconds)
     * @param active_s Wall time spent stepping (seconds)
     * @param paused_s Wall time paused or idle inside the time loop (seconds)
     * @param interactive True for GUI runs, false for headless runs
     */
    void SetRunTiming(double setup_s, double active_s, double paused_s, bool interactive);

    /**
     * @brief Record per-component hydrodynamic force breakdown for one timestep.
     *
     * Only meaningful in detailed export mode. If level != kDetailed this is a
     * no-op. Should be called once per output step, after RecordStep.
     */
    void RecordHydroForces(
        const std::vector<seastack::hydro::ComponentForceRecord>& records);

    /// Bind detailed hydro result names in BEM block order before recording starts.
    void SetHydroBodyNames(std::vector<std::string> names);

    /**
     * @brief Record MoorDyn line node positions / tensions for offline viz.
     *
     * Call once per simulation step after RecordStep. Per-line peak tension is
     * updated every call so short snatch peaks are not missed between output
     * frames; line_max_tension is kept at every recorded step. Node positions
     * and tensions follow the output level, with their own sample_time:
     * compact none, standard about 10 Hz in float32, detailed every recorded step.
     */
    void RecordMooringLines(
        const std::vector<seastack::viz::MooringLineVizData>& lines);

    /// True if the most recent RecordStep() wrote a time sample (not skipped
    /// by decimation). Used by callers that sample auxiliary channels in sync
    /// with the animation geometry rate.
    bool LastStepWasRecorded() const;

    /**
     * @brief Follow a runtime change of a TSDA/RSDA parameter (RuntimeControls).
     *
     * Updates the coefficients the exporter uses for PTO power (c v^2) and the
     * extension / relative angle reference from the next RecordStep on.
     * spring_coefficient is followed only for links without a force functor,
     * where it was read from the link. Unknown links or fields are ignored.
     *
     * @param link_name Chrono link name; field: spring_coefficient,
     *        damping_coefficient, rest_length or rest_angle; value in SI units.
     */
    void UpdateLinkParameter(const std::string& link_name, const std::string& field, double value);

    /**
     * @brief Record the applied runtime commands under /events (written by Finalize).
     *
     * Columns: step (steps taken before the change), time [s], parameter id,
     * value, previous_value, origin ("gui" or "schedule"). Nothing is written
     * when the list is empty.
     */
    void SetRuntimeEvents(const std::vector<long long>& steps, const std::vector<double>& times,
                          const std::vector<std::string>& parameters, const std::vector<double>& values,
                          const std::vector<double>& previous_values,
                          const std::vector<std::string>& origins);

    /**
     * @brief Record a live sea change as applied (written under /events/waves by Finalize).
     *
     * With at least one change, /events/waves also holds the incident
     * elevation at the origin recorded by RecordIncidentElevation, and
     * /inputs/simulation/waves is flagged as the initial sea only.
     */
    void AddWaveChange(WaveChangeRecord change);

    /**
     * @brief Record the incident elevation at the origin (x = y = 0) [m] for this step.
     *
     * Call after RecordStep with the wave field's display ramp, amplitude
     * envelope and crossfade weights. The display ramp can differ from the
     * excitation ramp. Kept only when the step was recorded, so it is sampled at
     * /results/time/time; written only if the sea changed (AddWaveChange).
     */
    void RecordIncidentElevation(double eta_m);

    /**
     * @brief Write radiation kernel fit diagnostics to HDF5.
     * @param diagnostics Vector of per-body kernel fit diagnostics
     */
    void WriteRadiationDiagnostics(
        const std::vector<seastack::hydro::KernelFitDiagnostics>& diagnostics);

    /// Per-PTO viscous damper power summary from running integrals (c*v^2 / c*omega^2; functor fallback).
    struct PtoSummary {
        std::string name;
        double final_energy_J = 0.0;  ///< time-integral of damper power at end of sim
        double mean_power_W   = 0.0;  ///< final_energy_J / sim_duration
    };

    /// Returns per-PTO summary metrics from the running integrals.
    /// Valid after the last RecordStep() call.
    /// @param sim_duration_s Total simulation duration for mean power calculation.
    std::vector<PtoSummary> GetPtoSummary(double sim_duration_s) const;

    /// Decimated time base and sum of PTO absorbed_power samples (TSDA+RSDA) per time row.
    /// Same length as `/results/time/time` after export; valid after the last RecordStep()
    /// (still available after Finalize(); buffers are not cleared until destruction).
    void GetTotalPtoPowerSeries(std::vector<double>& time_s,
                                std::vector<double>& total_absorbed_power_W) const;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace seastack::chrono

#endif // SEASTACK_ADAPTERS_CHRONO_SIMULATION_EXPORT_H
