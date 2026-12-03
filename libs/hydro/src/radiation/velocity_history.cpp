/*********************************************************************
 * @file  velocity_history.cpp
 * @brief Recorded body velocities for the radiation convolution.
 *********************************************************************/

#include <seastack/hydro/radiation/velocity_history.h>

#include <algorithm>
#include <stdexcept>
#include <string>

namespace seastack::hydro {

VelocityHistory::VelocityHistory(int num_columns) : num_columns_(num_columns) {
    if (num_columns_ <= 0) {
        throw std::invalid_argument("VelocityHistory: num_columns must be > 0 (got " +
                                    std::to_string(num_columns_) + ")");
    }
    nonzero_samples_.assign(num_columns_, 0);
}

void VelocityHistory::Append(double time, const double* velocities) {
    if (size_ > 0 && !(time > NewestTime())) {
        throw std::invalid_argument("VelocityHistory::Append: time " + std::to_string(time) +
                                    " s is not later than the newest sample (" + std::to_string(NewestTime()) +
                                    " s)");
    }
    if (first_ + size_ == capacity_) {
        MakeRoom();
    }
    const int position = first_ + size_;
    times_[position] = time;
    for (int column = 0; column < num_columns_; ++column) {
        values_[Offset(column) + position] = velocities[column];
        if (velocities[column] != 0.0) {
            ++nonzero_samples_[column];
        }
    }
    ++size_;
}

void VelocityHistory::DropOlderThan(double time) {
    // The oldest sample can go while the next one is still before `time`.
    while (size_ > 1 && times_[first_ + 1] < time) {
        DropOldest();
    }
}

void VelocityHistory::DropFrom(double time) {
    while (size_ > 0 && NewestTime() >= time) {
        const int position = first_ + size_ - 1;
        for (int column = 0; column < num_columns_; ++column) {
            if (values_[Offset(column) + position] != 0.0) {
                --nonzero_samples_[column];
            }
        }
        --size_;
    }
}

void VelocityHistory::DropOldest() {
    for (int column = 0; column < num_columns_; ++column) {
        if (values_[Offset(column) + first_] != 0.0) {
            --nonzero_samples_[column];
        }
    }
    ++first_;
    --size_;
}

void VelocityHistory::MakeRoom() {
    // Enlarge when the held samples fill more than half of the storage, so
    // that the samples are moved at most once per `size_` appended samples.
    const int new_capacity = (2 * size_ >= capacity_) ? std::max(64, 2 * capacity_) : capacity_;
    if (new_capacity != capacity_) {
        std::vector<double> new_times(new_capacity);
        std::vector<double> new_values(static_cast<std::size_t>(num_columns_) * new_capacity);
        std::copy_n(times_.begin() + first_, size_, new_times.begin());
        for (int column = 0; column < num_columns_; ++column) {
            std::copy_n(values_.begin() + Offset(column) + first_, size_,
                        new_values.begin() + static_cast<std::size_t>(column) * new_capacity);
        }
        times_.swap(new_times);
        values_.swap(new_values);
        capacity_ = new_capacity;
    } else {
        std::copy_n(times_.begin() + first_, size_, times_.begin());
        for (int column = 0; column < num_columns_; ++column) {
            const auto column_begin = values_.begin() + Offset(column);
            std::copy_n(column_begin + first_, size_, column_begin);
        }
    }
    first_ = 0;
}

}  // namespace seastack::hydro
