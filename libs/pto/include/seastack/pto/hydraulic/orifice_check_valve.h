/*********************************************************************
 * @file  orifice_check_valve.h
 * @brief Orifice check valve with a smooth pressure-dependent opening,
 *        and the four-valve rectifying bridge built from it.
 *
 * Flow law (dp is the pressure drop in the forward direction [Pa]):
 *   Q(dp)  = Cd * Av(dp) * sqrt( 2 * dp * tanh(k1 * dp) / rho )
 *   Av(dp) = Amin + (Amax - Amin) * (1 + tanh( k2 * (dp - (pMax + pMin)/2) )) / 2
 *   k2     = atanh( 2 * Amin / (Amax - Amin) - 1 ) / ( pMin - (pMax + pMin)/2 )
 * The opening area rises from about Amin below pMin to about Amax above
 * pMax (Av(pMin) = 2 Amin). tanh(k1 dp) smooths the square root at dp = 0.
 * This is the law of the WEC-Sim PTO-Sim "Rectifying Check Valve" block.
 *
 * Property of the law: dp * tanh(k1 * dp) is even in dp, so Q >= 0 for a
 * negative dp as well. A closed valve therefore passes a small flow in the
 * forward direction through Amin, of the order of 1e-6 of the open flow for
 * Amin / Amax = 5e-6. The valve never passes reverse flow.
 *
 * Bridge wiring (A and B are the cylinder chambers, HP and LP the
 * accumulators):
 *   valve 1: A -> HP, dp = p_A - p_HP      valve 3: LP -> B, dp = p_LP - p_B
 *   valve 2: B -> HP, dp = p_B - p_HP      valve 4: LP -> A, dp = p_LP - p_A
 * Flows into the nodes: Q_A = -Q1 + Q4, Q_B = -Q2 + Q3, Q_HP = Q1 + Q2,
 * Q_LP = -Q3 - Q4. Their sum is zero: the bridge neither stores nor creates oil.
 *
 * Solver-agnostic: C++ stdlib only (no Eigen, no Chrono).
 *********************************************************************/
#ifndef SEASTACK_PTO_HYDRAULIC_ORIFICE_CHECK_VALVE_H
#define SEASTACK_PTO_HYDRAULIC_ORIFICE_CHECK_VALVE_H

namespace seastack {
namespace pto {

struct OrificeCheckValveParams {
    double discharge_coefficient = 0;  // Cd [-], finite and > 0
    double max_area = 0;               // Amax [m^2], finite and > min_area
    double min_area = 0;               // Amin [m^2], finite and > 0 (leakage area of the closed valve)
    double opening_pressure_min = 0;   // pMin [Pa], finite and >= 0: start of the opening
    double opening_pressure_max = 0;   // pMax [Pa], finite and > opening_pressure_min: fully open
    double oil_density = 0;            // rho [kg/m^3], finite and > 0
    double sqrt_smoothing = 0;         // k1 [1/Pa], finite and > 0
};

class OrificeCheckValve {
  public:
    /// @throws std::invalid_argument naming the parameter if one is out of range.
    explicit OrificeCheckValve(const OrificeCheckValveParams& params);

    /// Opening area Av(dp) [m^2].
    double OpeningArea(double pressure_drop) const;

    /// Flow Q(dp) [m^3/s], >= 0 for either sign of dp.
    double Flow(double pressure_drop) const;

    /// dQ/d(dp) [m^3/(s Pa)]. At dp = 0 the law has a corner; the value for
    /// dp -> 0+ is returned there.
    double FlowDerivative(double pressure_drop) const;

    /// Opening gain k2 [1/Pa], derived from the areas and opening pressures.
    double opening_gain() const { return opening_gain_; }

  private:
    OrificeCheckValveParams params_;
    double opening_gain_;
    double opening_centre_;  // (pMax + pMin) / 2 [Pa]
};

/// Flows of the four-valve bridge [m^3/s]; each is >= 0 in its forward direction.
struct BridgeFlows {
    double a_to_hp = 0.0;  // valve 1
    double b_to_hp = 0.0;  // valve 2
    double lp_to_b = 0.0;  // valve 3
    double lp_to_a = 0.0;  // valve 4

    double IntoChamberA() const { return -a_to_hp + lp_to_a; }
    double IntoChamberB() const { return -b_to_hp + lp_to_b; }
    double IntoHp() const { return a_to_hp + b_to_hp; }
    double IntoLp() const { return -lp_to_b - lp_to_a; }
};

/// Four identical orifice check valves between two chambers and two accumulators.
class CheckValveBridge {
  public:
    explicit CheckValveBridge(const OrificeCheckValveParams& valve) : valve_(valve) {}

    BridgeFlows Flows(double pressure_a, double pressure_b,
                      double pressure_hp, double pressure_lp) const;

    /// Power dissipated in the four valves, sum of Q * dp [W].
    static double ThrottlingPower(const BridgeFlows& flows, double pressure_a, double pressure_b,
                                  double pressure_hp, double pressure_lp);

    const OrificeCheckValve& valve() const { return valve_; }

  private:
    OrificeCheckValve valve_;
};

}  // namespace pto
}  // namespace seastack

#endif  // SEASTACK_PTO_HYDRAULIC_ORIFICE_CHECK_VALVE_H
