/*********************************************************************
 * @file  chrono_force_attacher.cpp
 * @brief Implementation of ChronoForceAttacher and Chrono force callbacks.
 *
 * Force flow: Chrono -> ComponentFunc::GetVal() ->
 *             ChronoForceAttacher::CoordinateFuncForBody() ->
 *             ForceEvaluator callback.
 *
 * ComponentFunc and BodyForceCallbacks are implementation details defined
 * entirely in this translation unit. They are not part of the public API.
 *********************************************************************/

#include "seastack/adapters/chrono/chrono_force_attacher.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

#include <seastack/core/math_constants.h>
#include <seastack/infra/debug_trace.h>
#include <seastack/infra/logging.h>
#include "chrono_state_utils.h"

namespace seastack::chrono {

using ::chrono::ChBody;
using ::chrono::ChForce;

// ────────────────────────────────────────────────────────────────────
// ComponentFunc — per-DOF ChFunction callback (implementation detail)
// ────────────────────────────────────────────────────────────────────
//
// Each instance routes Chrono's ChForce::GetVal(time) call directly to
// ChronoForceAttacher::CoordinateFuncForBody(body_num, dof).
//
// LIFETIME: holds a non-owning raw pointer to ChronoForceAttacher. The
// attacher MUST outlive all Chrono force evaluations. This is guaranteed
// by the HydroSystem ownership hierarchy (HydroSystem owns the attacher
// and the Chrono body references), but is not enforced at compile time.

class ComponentFunc : public ::chrono::ChFunction {
  public:
    ComponentFunc() = default;

    ComponentFunc(ChronoForceAttacher* attacher, int body_num, int dof_index)
        : attacher_(attacher), body_num_(body_num), dof_index_(dof_index) {}

    ComponentFunc* Clone() const override { return new ComponentFunc(*this); }

    double GetVal(double) const override {
        if (attacher_ == nullptr) {
            LOG_ERROR("ComponentFunc::GetVal: attacher pointer is null "
                      "(body " << body_num_ << " DOF " << dof_index_ << ")");
            return 0.0;
        }
        return attacher_->CoordinateFuncForBody(body_num_, dof_index_);
    }

  private:
    ChronoForceAttacher* attacher_ = nullptr;
    int body_num_ = 0;
    int dof_index_ = 0;
};

// ────────────────────────────────────────────────────────────────────
// BodyForceCallbacks — per-body grouping of Chrono force objects
// ────────────────────────────────────────────────────────────────────

struct ChronoForceAttacher::BodyForceCallbacks {
    std::shared_ptr<ChForce> force;
    std::shared_ptr<ChForce> torque;
    std::array<std::shared_ptr<ComponentFunc>, kDofPerBody> funcs;
};

// ────────────────────────────────────────────────────────────────────
// ChronoForceAttacher
// ────────────────────────────────────────────────────────────────────

ChronoForceAttacher::ChronoForceAttacher(
    std::vector<std::shared_ptr<::chrono::ChBody>> bodies,
    ForceEvaluator evaluator,
    bool attach_forces_to_bodies,
    DivergenceLimits limits)
    : bodies_(std::move(bodies)),
      num_bodies_(static_cast<int>(bodies_.size())),
      force_evaluator_(std::move(evaluator)),
      prev_time_(-1),
      attach_forces_to_bodies_(attach_forces_to_bodies),
      limits_(limits) {

    int total_dofs = kDofPerBody * num_bodies_;
    total_force_.assign(total_dofs, 0.0);
    deferred_.assign(num_bodies_, 0);

    if (!attach_forces_to_bodies_) {
        return;
    }

    callbacks_.reserve(num_bodies_);
    for (int b = 0; b < num_bodies_; ++b) {
        BodyForceCallbacks cb;
        for (int i = 0; i < kDofPerBody; ++i) {
            cb.funcs[i] = std::make_shared<ComponentFunc>(this, b + 1, i);
        }

        cb.force = std::make_shared<ChForce>();
        cb.force->SetAlign(ChForce::AlignmentFrame::WORLD_DIR);
        cb.force->SetName("hydroforce");
        cb.force->SetF_x(cb.funcs[0]);
        cb.force->SetF_y(cb.funcs[1]);
        cb.force->SetF_z(cb.funcs[2]);

        cb.torque = std::make_shared<ChForce>();
        cb.torque->SetAlign(ChForce::AlignmentFrame::WORLD_DIR);
        cb.torque->SetMode(ChForce::ForceType::TORQUE);
        cb.torque->SetName("hydrotorque");
        cb.torque->SetF_x(cb.funcs[3]);
        cb.torque->SetF_y(cb.funcs[4]);
        cb.torque->SetF_z(cb.funcs[5]);

        bodies_[b]->AddForce(cb.force);
        bodies_[b]->AddForce(cb.torque);

        callbacks_.push_back(std::move(cb));
    }
}

ChronoForceAttacher::~ChronoForceAttacher() = default;

void ChronoForceAttacher::CheckBodyStateDivergence() {
    // The position limit is a displacement from where each body was at the
    // first force evaluation, so it does not depend on the model's placement.
    if (start_positions_.size() != cached_state_.bodies.size()) {
        start_positions_.clear();
        start_positions_.reserve(cached_state_.bodies.size());
        for (const auto& bs : cached_state_.bodies) {
            start_positions_.push_back(bs.position);
        }
    }

    for (int bi = 0; bi < static_cast<int>(cached_state_.bodies.size()); ++bi) {
        const auto& bs = cached_state_.bodies[bi];
        const double pos_mag = bs.position.norm();
        const double displacement = (bs.position - start_positions_[bi]).norm();
        const double vel_mag = bs.linear_velocity.norm();
        const double angvel_mag = bs.angular_velocity.norm();
        const double roll  = std::abs(bs.orientation_rpy[0]);
        const double pitch = std::abs(bs.orientation_rpy[1]);

        // Non-finite values always trip; magnitude caps only when enabled.
        const bool non_finite = !std::isfinite(pos_mag) || !std::isfinite(displacement)
                || !std::isfinite(vel_mag) || !std::isfinite(angvel_mag)
                || !std::isfinite(roll) || !std::isfinite(pitch);
        std::string exceeded;  // the limits exceeded, for the message
        if (limits_.enabled) {
            if (limits_.max_position_m > 0.0 && displacement > limits_.max_position_m) {
                exceeded += ", max_position (displacement from the starting position)";
            }
            if (limits_.max_velocity_ms > 0.0 && vel_mag > limits_.max_velocity_ms) {
                exceeded += ", max_velocity";
            }
            if (limits_.max_ang_vel_rads > 0.0 && angvel_mag > limits_.max_ang_vel_rads) {
                exceeded += ", max_angular_velocity";
            }
            if (limits_.max_roll_pitch_rad > 0.0
                    && (roll > limits_.max_roll_pitch_rad
                        || pitch > limits_.max_roll_pitch_rad)) {
                exceeded += ", max_roll_pitch";
            }
        }
        const bool magnitude_bad = !exceeded.empty();

        if ((non_finite || magnitude_bad) && !diverged_) {
            diverged_ = true;
            if (!divergence_logged_) {
                divergence_logged_ = true;
                LOG_ERROR("Simulation stopped by the divergence guard at t="
                    << prev_time_ << " s on body" << (bi + 1) << ": "
                    << (non_finite ? "non-finite body state" : "exceeded " + exceeded.substr(2))
                    << ". displacement=" << displacement << " m from the starting position"
                    << " (distance from the origin " << pos_mag << " m), vel=" << vel_mag
                    << " m/s, ang_vel=" << angvel_mag << " rad/s"
                    << ", roll=" << (roll * kRadToDeg) << " deg"
                    << ", pitch=" << (pitch * kRadToDeg) << " deg"
                    << " (limits enabled=" << (limits_.enabled ? "true" : "false")
                    << ", max_position=" << limits_.max_position_m << " m"
                    << ", max_velocity=" << limits_.max_velocity_ms << " m/s"
                    << ", max_angular_velocity=" << limits_.max_ang_vel_rads << " rad/s"
                    << ", max_roll_pitch="
                    << (limits_.max_roll_pitch_rad * kRadToDeg) << " deg)."
                    << " The limits are set under hydrodynamics.divergence in the hydro YAML.");
            }
            return;
        }
    }
}

void ChronoForceAttacher::CheckForceValidity() {
    const int total_dofs = kDofPerBody * num_bodies_;
    for (int i = 0; i < total_dofs; ++i) {
        const bool non_finite = !std::isfinite(total_force_[i]);
        const bool magnitude_bad = limits_.enabled
                && limits_.max_force_magnitude > 0.0
                && std::abs(total_force_[i]) > limits_.max_force_magnitude;
        if (non_finite || magnitude_bad) {
            const int body_idx = i / kDofPerBody;
            const int dof = i % kDofPerBody;
            if (!divergence_logged_) {
                divergence_logged_ = true;
                LOG_ERROR("Invalid force detected at t=" << prev_time_
                    << " s on body" << (body_idx + 1) << " DOF " << dof
                    << " value=" << total_force_[i]
                    << " (limits enabled=" << (limits_.enabled ? "true" : "false")
                    << ", max_force=" << limits_.max_force_magnitude << ")"
                    << " — zeroing all forces");
            }
            diverged_ = true;
            std::fill(total_force_.begin(), total_force_.end(), 0.0);
            return;
        }
    }
}

double ChronoForceAttacher::CoordinateFuncForBody(int b, int dof_index) {
    if (dof_index < 0 || dof_index >= kDofPerBody || b < 1 || b > num_bodies_) {
        throw std::out_of_range("Invalid index in CoordinateFuncForBody: "
            "b=" + std::to_string(b) + " (valid: 1-" + std::to_string(num_bodies_) + "), "
            "dof=" + std::to_string(dof_index) + " (valid: 0-5)");
    }

    const int body_num_offset = kDofPerBody * (b - 1);
    const int total_dofs      = kDofPerBody * num_bodies_;

    if (bodies_.empty() || !bodies_[0]) {
        throw std::runtime_error("bodies_ array is empty or invalid in CoordinateFuncForBody");
    }

    if (diverged_) {
        return 0.0;
    }

    if (!attach_forces_to_bodies_) {
        return 0.0;
    }

    const double time = bodies_[b - 1]->GetChTime();
    if (time == prev_time_) {
        return total_force_[body_num_offset + dof_index];
    }

    // Chrono sets the new state and time on the bodies one at a time
    // (ChAssembly::IntStateScatter / ChAssembly::Update), and each body
    // updates its forces as soon as its own state is set. Until every body
    // has reached `time`, some bodies still hold their previous state, so the
    // evaluation waits for the last body. Bodies asking before then get the
    // provisional cached value and are refreshed after the evaluation.
    if (!AllBodiesAtTime(time)) {
        if (!has_pending_time_ || pending_time_ == time) {
            has_pending_time_ = true;
            pending_time_ = time;
            deferred_[b - 1] = 1;
            return total_force_[body_num_offset + dof_index];
        }
        // An earlier deferred time never completed: some body is not being
        // updated with the others. Evaluate with the state as it is rather
        // than serve stale forces indefinitely.
        if (!unsynced_warning_logged_) {
            unsynced_warning_logged_ = true;
            LOG_WARNING("ChronoForceAttacher: the bodies are not all at the same time (t="
                << time << " s on body" << b << "); hydrodynamic forces are evaluated "
                "with the bodies' states as they are. Check that every hydrodynamic "
                "body is in the Chrono system.");
        }
    }

    prev_time_ = time;
    EvaluateAndCacheForces();
    RefreshDeferredBodies(b - 1, time);
    if (diverged_) {
        return 0.0;
    }

    if (body_num_offset + dof_index < 0 || body_num_offset >= total_dofs) {
        throw std::out_of_range("Accessing out-of-bounds index in CoordinateFuncForBody");
    }

    return total_force_[body_num_offset + dof_index];
}

bool ChronoForceAttacher::AllBodiesAtTime(double time) const {
    for (const auto& body : bodies_) {
        if (body->GetChTime() != time) {
            return false;
        }
    }
    return true;
}

void ChronoForceAttacher::RefreshDeferredBodies(int caller_index, double time) {
    // Only refresh when the evaluation completes the deferred time; after the
    // unsynchronised fallback the deferred bodies are at another time.
    const bool refresh = has_pending_time_ && pending_time_ == time;
    has_pending_time_ = false;
    for (int i = 0; i < num_bodies_; ++i) {
        if (!deferred_[i]) {
            continue;
        }
        deferred_[i] = 0;
        // The caller is inside its own force update and reads the new cache.
        // Other bodies' ComponentFuncs now hit the cache (time == prev_time_),
        // so this does not call the evaluator again.
        if (refresh && i != caller_index) {
            bodies_[i]->UpdateForces(time, ::chrono::UpdateFlags::UPDATE_ALL_NO_VISUAL);
        }
    }
}

void ChronoForceAttacher::EvaluateAndCacheForces() {
    seastack::chrono::BuildSystemStateFromChronoBodies(bodies_, cached_state_);

    CheckBodyStateDivergence();
    if (diverged_) {
        std::fill(total_force_.begin(), total_force_.end(), 0.0);
        return;
    }

    SEASTACK_TRACE_ONCE(
        std::string("ChronoForceAttacher entering ForceEvaluator at t=") +
        std::to_string(prev_time_));
    seastack::hydro::BodyForces body_forces = force_evaluator_(prev_time_);
    SEASTACK_TRACE_ONCE(
        std::string("ChronoForceAttacher returned from ForceEvaluator at t=") +
        std::to_string(prev_time_));

    std::fill(total_force_.begin(), total_force_.end(), 0.0);
    for (int body_idx = 0; body_idx < num_bodies_; ++body_idx) {
        const int offset = kDofPerBody * body_idx;
        auto vec = body_forces[body_idx].ToVector6d();
        for (int dof = 0; dof < kDofPerBody; ++dof) {
            total_force_[offset + dof] = vec[dof];
        }
    }

    CheckForceValidity();
}

}  // namespace seastack::chrono
