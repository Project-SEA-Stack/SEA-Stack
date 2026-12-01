/*********************************************************************
 * @file  velocity_history.h
 * @brief Recorded body velocities for the radiation convolution.
 *********************************************************************/

#ifndef SEASTACK_HYDRO_RADIATION_VELOCITY_HISTORY_H
#define SEASTACK_HYDRO_RADIATION_VELOCITY_HISTORY_H

#include <cstddef>
#include <vector>

namespace seastack::hydro {

/**
 * @brief Velocity samples of every degree of freedom, in time order.
 *
 * The radiation convolution needs the velocity of each degree of freedom
 * over the length of the retardation kernel. This class keeps those
 * samples so that the convolution can read them as plain arrays:
 *
 *   Times()   :  t[0]    t[1]    ...  t[Size()-1]      oldest first
 *   Column(j) :  v_j[0]  v_j[1]  ...  v_j[Size()-1]    same order
 *
 * Each column is one degree of freedom (6 per body: surge, sway, heave,
 * roll, pitch, yaw) and is stored contiguously, so a sum over past samples
 * of one degree of freedom runs through memory in order.
 *
 * New samples are appended at the end. Samples older than the kernel are
 * dropped from the front with DropOlderThan(). The arrays are moved back to
 * the start of their storage only when the storage is full, so appending
 * and dropping cost a fixed amount per sample on average.
 */
class VelocityHistory {
  public:
    /// @param num_columns Number of degrees of freedom (6 per body), > 0.
    explicit VelocityHistory(int num_columns);

    /// Number of degrees of freedom.
    int NumColumns() const { return num_columns_; }

    /// Number of samples held.
    int Size() const { return size_; }

    /// Add a sample at the end.
    /// @param time       Sample time [s]; must be later than NewestTime().
    /// @param velocities NumColumns() values [m/s or rad/s].
    void Append(double time, const double* velocities);

    /// Drop the oldest samples that are no longer needed to evaluate the
    /// velocity at `time` or later. The last sample taken before `time` is
    /// kept, so that `time` stays between two held samples.
    void DropOlderThan(double time);

    /// Drop every sample taken at `time` or later. Used when the integrator
    /// repeats a step and time goes backwards.
    void DropFrom(double time);

    /// Sample times [s], Size() values, oldest first.
    const double* Times() const { return times_.data() + first_; }

    /// Samples of one degree of freedom, Size() values, oldest first.
    const double* Column(int column) const { return values_.data() + Offset(column) + first_; }

    /// Time of the newest sample [s]. Size() must be > 0.
    double NewestTime() const { return times_[first_ + size_ - 1]; }

    /// True if every held sample of this degree of freedom is exactly zero.
    bool ColumnIsZero(int column) const { return nonzero_samples_[column] == 0; }

  private:
    /// Start of a column's storage in values_.
    std::size_t Offset(int column) const {
        return static_cast<std::size_t>(column) * static_cast<std::size_t>(capacity_);
    }
    void DropOldest();
    /// Make room for one more sample: move the held samples to the start of
    /// the storage, enlarging it when it is more than half full.
    void MakeRoom();

    int num_columns_;
    int capacity_ = 0;  ///< Samples each array can hold.
    int first_ = 0;     ///< Position of the oldest held sample in each array.
    int size_ = 0;      ///< Number of held samples.
    std::vector<double> times_;         ///< capacity_ values.
    std::vector<double> values_;        ///< num_columns_ arrays of capacity_ values, one after another.
    std::vector<int> nonzero_samples_;  ///< Per column: held samples that are not exactly zero.
};

}  // namespace seastack::hydro

#endif  // SEASTACK_HYDRO_RADIATION_VELOCITY_HISTORY_H
