/*********************************************************************
 * @file  hydraulic_accumulator.h
 * @brief Gas-charged hydraulic accumulator (polytropic model).
 *
 * Pressure–volume relationship:
 *   P * V_gas^gamma = P_0 * V_0^gamma   (polytropic)
 * where V_gas = V_total - V_oil.
 *
 * State: current oil volume, bounded to [0, MaxOilVolume()]. The state
 * starts at initial_oil_volume (default 0: gas at precharge).
 *
 * An accumulator that starts partly full represents an oil reserve. A
 * shell of volume V_0 + V_res precharged to P_0 (V_0 / (V_0 + V_res))^gamma
 * and started with V_res of oil has the pressure P_0 (V_0 / (V_0 - dV))^gamma
 * for a transferred volume dV, down to dV = -V_res. This is the curve of a
 * gas spring about its initial state, with a physically valid lower bound.
 *
 * Solver-agnostic: C++ stdlib only (no Eigen, no Chrono).
 *********************************************************************/
#ifndef SEASTACK_PTO_HYDRAULIC_ACCUMULATOR_H
#define SEASTACK_PTO_HYDRAULIC_ACCUMULATOR_H

namespace seastack {
namespace pto {

struct AccumulatorParams {
    double total_volume;        // V_total [m^3]: gas volume at precharge (no oil), finite and > 0
    double precharge_pressure;  // P_0 [Pa]: gas pressure with no oil, finite and > 0
    double gamma;               // polytropic exponent (1.4 for adiabatic), finite and > 0
    double initial_oil_volume = 0.0;  // V_oil at construction [m^3], in [0, 0.99 V_total]
};

class HydraulicAccumulator {
  public:
    /// @throws std::invalid_argument naming the parameter if one is out of range.
    explicit HydraulicAccumulator(const AccumulatorParams& params);

    /// Current gas-side pressure [Pa].
    double Pressure() const;

    /// Current oil volume in the accumulator [m^3].
    double OilVolume() const { return oil_volume_; }

    /// Set the oil volume directly (clamped to [0, MaxOilVolume()]).
    /// The clamp changes the amount of oil without a matching flow; callers
    /// that must conserve oil compare the requested and stored volumes, or
    /// keep the request inside the bounds.
    void SetOilVolume(double volume);

    /// Pressure that would result from a given oil volume.
    double PressureForOilVolume(double oil_volume) const;

    /// Maximum oil that can enter before gas is fully compressed.
    /// Leaves a small residual gas volume to avoid singularity.
    double MaxOilVolume() const;

    /// Total gas volume at precharge (= total_volume) [m^3].
    double PrechargeGasVolume() const { return params_.total_volume; }

  private:
    AccumulatorParams params_;
    double oil_volume_;
};

}  // namespace pto
}  // namespace seastack

#endif  // SEASTACK_PTO_HYDRAULIC_ACCUMULATOR_H
