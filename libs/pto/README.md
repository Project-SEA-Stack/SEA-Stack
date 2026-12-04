# SEAStack::PTO — Power Take-Off Module

The PTO module provides solver-independent models for power take-off
devices. It has **no external dependencies** beyond the C++ standard library —
no Eigen, no HDF5, no Chrono.

## Key types

| Type | Header | Purpose |
|------|--------|---------|
| `IPTOModel` | `include/seastack/pto/pto_model.h` | Abstract interface for 1-DOF PTO devices |
| `LinearPTO` | `include/seastack/pto/linear_pto.h` | Spring-damper: `F = -kx - cv` |
| `RectifiedHydraulicPTO` | `include/seastack/pto/hydraulic/rectified_hydraulic_pto.h` | Check-valve bridge, HP/LP accumulators, motor-generator, optional controller |
| `HydraulicCylinder`, `HydraulicAccumulator`, `HydraulicMotor`, `OrificeCheckValve`, `CheckValveBridge` | `include/seastack/pto/hydraulic/` | Components of the hydraulic PTO |

## Hydraulic PTO

`RectifiedHydraulicPTO` has two bridge models, selected by
`RectifiedHydraulicPTOParams::bridge_model`:

| `BridgeModel` | Cylinder and valves | Force |
|---|---|---|
| `kIdealRectifier` (default) | No chamber states; all of the swept volume `A_p abs(v)` goes to the HP side | `-smooth_sign(v) (p_HP - p_LP) A_p` |
| `kCompressibleChambers` | Two chamber pressures with oil compressibility (`cylinder.dead_volume_a/b`, `cylinder.bulk_modulus`) and four orifice check valves (`check_valve`) | `-(p_A - p_B) A_p` |

The chamber model needs the `displacement` argument of `ComputeForce`: the
piston displacement from its initial position, positive when chamber A
shrinks. `dead_volume_a/b` are the chamber oil volumes at zero displacement.
Chamber and valve data given with the ideal rectifier are rejected at
construction, not ignored. The ideal rectifier is the limit of the chamber
model for stiff oil and valves without pressure drop.

Integration. The ideal rectifier advances its states by forward Euler in
`num_substeps` sub-steps. The chamber model advances the two chamber pressures
by backward Euler in each sub-step (one scalar equation per chamber, solved by
Newton iteration inside a bracket), because the chamber and valve pair is
stiff: an explicit update is unstable unless `h (beta / V) dQ/dp < 2`. The
accumulator volumes and the shaft speed are advanced explicitly. Displacement
and velocity vary linearly between calls. The scheme is first order;
`num_substeps` sets the accuracy.

Accumulators. The oil volume of an accumulator is bounded to
`[0, 0.99 total_volume]` and starts at `AccumulatorParams::initial_oil_volume`
(default 0). `RectifiedHydraulicPTOParams::accumulator_limit_policy` sets what
happens at a bound:

| `AccumulatorLimitPolicy` | At a bound | Reported in `PTODiagnostics` |
|---|---|---|
| `kIdealMakeUp` (default) | Each accumulator is clamped independently: oil is added or removed as by an ideal make-up supply, so HP + LP oil is not conserved | `hp_makeup_volume`, `lp_makeup_volume`, `makeup_energy`; one warning |
| `kConserveVolume` | Flows are reduced to what the accumulators can supply or accept; no oil is created or removed, and a starved motor produces no torque | `blocked_volume`; one warning |

With the default parameters (accumulators that start empty, `kIdealMakeUp`)
the LP accumulator is at its lower bound from the first stroke and the make-up
supply provides all the oil the circuit stores. A closed circuit needs
`kConserveVolume` and accumulators that start with oil.

Not modelled: relief valves and pressure limits, cylinder end stops,
cavitation (a chamber pressure is held at zero and the time is reported),
line losses, heat exchange of the accumulator gas.

Verification. The chamber model is compared with the WEC-Sim PTO-Sim case
`RM3_cHydraulic_PTO` in the verification suite (`rm3_hydraulic_pto_wecsim`).
[data/verification/rm3_hydraulic_pto_wecsim/README.md](../../data/verification/rm3_hydraulic_pto_wecsim/README.md)
describes the case, its parameter sets, and why the values that match WEC-Sim
are not library defaults.

## Interface

```cpp
namespace seastack::pto {

class IPTOModel {
  public:
    virtual ~IPTOModel() = default;
    virtual double ComputeForce(double displacement,
                                double velocity,
                                double time) = 0;
};

}  // namespace seastack::pto
```

Units: displacement [m or rad], velocity [m/s or rad/s], time [s],
force [N or N.m]. Sign convention: force opposes motion.

## CMake target

```cmake
find_package(SEAStack REQUIRED)
target_link_libraries(my_app PRIVATE SEAStack::PTO)
```

## Standalone usage

PTO works without any simulation engine. See
[`examples/standalone_controller/`](../../examples/standalone_controller/)
for a runnable example that uses `LinearPTO` with a proportional controller
in a simple Euler integration loop.

## Chrono integration

When used inside a Chrono simulation, `PTOForceFunctor` in
`adapters/chrono/` wraps any `IPTOModel` and connects it to a
`ChLinkTSDA`. No adapter changes are needed for new PTO models.

## Extending

To add a new PTO model, implement `IPTOModel` and add the source to this
module. See [docs/extending/EXTENDING.md](../../docs/extending/EXTENDING.md)
for the full walkthrough.
