/*********************************************************************
 * @file  current_component.cpp
 * @brief Steady, uniform current drag correction (see current_component.h).
 *********************************************************************/

#include <seastack/hydro/force_components/current_component.h>

#include <cmath>
#include <set>
#include <stdexcept>
#include <string>

namespace seastack::hydro {

namespace {

constexpr double kPi = 3.14159265358979323846;

Eigen::Vector3d Drag(const Eigen::Vector3d& w, double half_rho_cd_area) {
    return half_rho_cd_area * w.norm() * w;
}

}  // namespace

double CurrentRampFactor(double time, double ramp_duration) {
    if (ramp_duration <= 0.0 || time >= ramp_duration) {
        return 1.0;
    }
    if (time <= 0.0) {
        return 0.0;
    }
    return 0.5 * (1.0 - std::cos(kPi * time / ramp_duration));
}

Eigen::Vector3d CurrentVelocity(double speed, double direction_deg, double ramp_factor) {
    const double theta = direction_deg * kPi / 180.0;
    return ramp_factor * speed * Eigen::Vector3d(std::cos(theta), std::sin(theta), 0.0);
}

Eigen::Vector3d CurrentDragCorrection(const Eigen::Vector3d& current_velocity,
                                      const Eigen::Vector3d& body_velocity,
                                      double half_rho_cd_area) {
    const Eigen::Vector3d u(current_velocity.x(), current_velocity.y(), 0.0);
    const Eigen::Vector3d v(body_velocity.x(), body_velocity.y(), 0.0);
    return Drag(u - v, half_rho_cd_area) - Drag(-v, half_rho_cd_area);
}

CurrentComponent::CurrentComponent(CurrentParameters params) : params_(std::move(params)) {
    const auto finite_at_least = [](double value, double min) { return std::isfinite(value) && value >= min; };
    if (!finite_at_least(params_.speed, 0.0)) {
        throw std::invalid_argument("CurrentComponent: speed must be finite and >= 0");
    }
    if (!std::isfinite(params_.direction_deg)) {
        throw std::invalid_argument("CurrentComponent: direction must be finite");
    }
    if (!finite_at_least(params_.ramp_duration, 0.0)) {
        throw std::invalid_argument("CurrentComponent: ramp_duration must be finite and >= 0");
    }
    if (!(std::isfinite(params_.rho) && params_.rho > 0.0)) {
        throw std::invalid_argument("CurrentComponent: rho must be finite and > 0");
    }
    if (params_.bodies.empty()) {
        throw std::invalid_argument("CurrentComponent: at least one body is required");
    }
    std::set<int> seen;
    for (const auto& body : params_.bodies) {
        const std::string which = "CurrentComponent: body index " + std::to_string(body.body_index);
        if (body.body_index < 0 || !seen.insert(body.body_index).second) {
            throw std::invalid_argument(which + " is negative or listed twice");
        }
        if (!finite_at_least(body.cd, 0.0)) {
            throw std::invalid_argument(which + ": cd must be finite and >= 0");
        }
        if (!(std::isfinite(body.area) && body.area > 0.0)) {
            throw std::invalid_argument(which + ": area must be finite and > 0");
        }
        if (!std::isfinite(body.speed)) {
            throw std::invalid_argument(which + ": speed must be finite (< 0 uses the block speed)");
        }
        half_rho_cd_area_.push_back(0.5 * params_.rho * body.cd * body.area);
    }
}

void CurrentComponent::Compute(const SystemState& state,
                               double time,
                               BodyForces& inout_forces) {
    const double ramp = CurrentRampFactor(time, params_.ramp_duration);
    for (size_t i = 0; i < params_.bodies.size(); ++i) {
        const auto& body = params_.bodies[i];
        const auto b = static_cast<size_t>(body.body_index);
        if (b >= state.bodies.size() || b >= inout_forces.size()) {
            throw std::invalid_argument("CurrentComponent::Compute: body index " + std::to_string(b) +
                                        " is out of range");
        }
        const double speed = body.speed >= 0.0 ? body.speed : params_.speed;
        const Eigen::Vector3d current = CurrentVelocity(speed, params_.direction_deg, ramp);
        inout_forces[b].force +=
            CurrentDragCorrection(current, state.bodies[b].linear_velocity, half_rho_cd_area_[i]);
    }
}

}  // namespace seastack::hydro
