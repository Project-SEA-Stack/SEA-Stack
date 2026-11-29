/*********************************************************************
 * @file  simulation_timing.h
 * @brief Time step and end time of a run, from the simulation YAML that
 *        Chrono reads. The one source of both values in run_seastack.
 *********************************************************************/

#ifndef SEASTACK_APP_SIMULATION_TIMING_H
#define SEASTACK_APP_SIMULATION_TIMING_H

#include <yaml-cpp/yaml.h>

#include <string>

namespace seastack::app {

/// End time [s] of a headless run whose simulation file gives no end_time.
inline constexpr double kDefaultHeadlessEndTime = 40.0;

/**
 * @brief Time step and end time of one run.
 *
 * Each value is either given in the simulation file (explicit) or absent.
 * An absent end time means: a headless run stops at kDefaultHeadlessEndTime;
 * a GUI run continues until it is stopped. An absent time step is replaced by
 * the step of the newly created Chrono system (ApplyDefaultTimeStep).
 */
struct SimulationTiming {
    double time_step = 0.0;           ///< [s], finite and > 0 once resolved
    bool time_step_explicit = false;  ///< simulation.time_step or simulation.integrator.time_step given
    double end_time = 0.0;            ///< [s], meaningful only when end_time_explicit
    bool end_time_explicit = false;   ///< simulation.end_time given

    /// End time [s] of a headless run: the explicit value or the default.
    double HeadlessEndTime() const { return end_time_explicit ? end_time : kDefaultHeadlessEndTime; }
};

/**
 * @brief Read simulation.end_time and the time step from the parsed simulation YAML.
 *
 * Reads `simulation.end_time`, `simulation.time_step` and
 * `simulation.integrator.time_step` (values as written, quoted or not). An
 * explicit value that is not a scalar, not a number, not finite or not greater
 * than zero is an error, as are two time steps that differ.
 *
 * @param document Parsed simulation YAML (the document Chrono receives)
 * @param file     Its path, for messages
 * @throws std::runtime_error naming the file, line and key
 */
SimulationTiming ResolveSimulationTiming(const YAML::Node& document, const std::string& file);

/// Use `system_step` [s], the initial step of the Chrono system, when the file gives none.
void ApplyDefaultTimeStep(SimulationTiming& timing, double system_step);

}  // namespace seastack::app

#endif  // SEASTACK_APP_SIMULATION_TIMING_H
