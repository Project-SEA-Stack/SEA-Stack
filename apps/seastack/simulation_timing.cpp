/*********************************************************************
 * @file  simulation_timing.cpp
 * @brief Time step and end time of a run from the parsed simulation YAML.
 *********************************************************************/

#include "simulation_timing.h"

#include <cmath>
#include <optional>
#include <sstream>
#include <stdexcept>

namespace seastack::app {
namespace {

std::string Seconds(double value) {
    std::ostringstream text;
    text.precision(17);
    text << value;
    return text.str();
}

/// An optional key holding a time in seconds: absent, or a finite value > 0.
std::optional<double> ReadPositiveSeconds(const YAML::Node& parent, const char* key, const std::string& path,
                                          const std::string& file) {
    const YAML::Node node = parent[key];
    if (!node.IsDefined()) {
        return std::nullopt;
    }
    const std::string where = file + ":" + std::to_string(node.Mark().line + 1) + ": " + path;
    if (!node.IsScalar()) {
        throw std::runtime_error(where + " must be a number of seconds, not " +
                                 (node.IsSequence() ? "a list" : node.IsMap() ? "a block" : "an empty value"));
    }
    double value = 0.0;
    try {
        value = node.as<double>();
    } catch (const YAML::Exception&) {
        throw std::runtime_error(where + " (\"" + node.Scalar() + "\") is not a number");
    }
    if (!std::isfinite(value) || value <= 0.0) {
        throw std::runtime_error(where + " must be a finite number of seconds greater than 0; got \"" +
                                 node.Scalar() + "\"");
    }
    return value;
}

}  // namespace

SimulationTiming ResolveSimulationTiming(const YAML::Node& document, const std::string& file) {
    const YAML::Node simulation = document["simulation"];
    if (!simulation.IsDefined() || !simulation.IsMap()) {
        throw std::runtime_error(file + ": no 'simulation:' block");
    }
    SimulationTiming timing;
    if (const auto end = ReadPositiveSeconds(simulation, "end_time", "simulation.end_time", file)) {
        timing.end_time = *end;
        timing.end_time_explicit = true;
    }
    const auto step = ReadPositiveSeconds(simulation, "time_step", "simulation.time_step", file);
    std::optional<double> integrator_step;
    const YAML::Node integrator = simulation["integrator"];
    if (integrator.IsDefined() && integrator.IsMap()) {
        integrator_step = ReadPositiveSeconds(integrator, "time_step", "simulation.integrator.time_step", file);
    }
    if (step && integrator_step && *step != *integrator_step) {
        throw std::runtime_error(file + ": simulation.time_step (" + Seconds(*step) +
                                 " s) and simulation.integrator.time_step (" + Seconds(*integrator_step) +
                                 " s) differ; give the time step once");
    }
    if (step || integrator_step) {
        timing.time_step = step ? *step : *integrator_step;
        timing.time_step_explicit = true;
    } else if (integrator.IsDefined() && integrator.IsMap() && simulation["contact_method"].IsDefined()) {
        // The solver settings (loaded with contact_method) need integrator.time_step;
        // without one, Chrono stops on an internal assertion naming neither file nor key.
        throw std::runtime_error(file + ": simulation.time_step (or simulation.integrator.time_step) must be given "
                                 "when simulation.integrator and contact_method are set");
    }
    return timing;
}

void ApplyDefaultTimeStep(SimulationTiming& timing, double system_step) {
    if (!timing.time_step_explicit) {
        timing.time_step = system_step;
    }
}

}  // namespace seastack::app
