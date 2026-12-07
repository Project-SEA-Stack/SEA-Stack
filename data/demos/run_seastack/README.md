# SEA-Stack Demo Cases

This folder contains runnable YAML-based demo cases for SEA-Stack.
Each model has its own directory with shared assets (geometry, hydro data)
and one or more case configurations.

## Running a demo

From the **packaged release** root:

```
bin\run_seastack.exe demos\rm3\irregular_waves\rm3_irregular_waves.setup.yaml --nogui
```

If running from a **source build**, use the build-tree paths instead:

```
build\bin\Release\run_seastack.exe data\demos\run_seastack\rm3\irregular_waves\rm3_irregular_waves.setup.yaml --nogui
```

Output files are written to an `outputs/` subdirectory next to the setup YAML.

## Demo tools

The `features/` folder holds two optional Python tools. Neither is needed to run `run_seastack`.

- [`MHKiT_writer.py`](features/MHKiT_writer_README.md): downloads NDBC buoy wave data with MHKiT and writes the wave block of a hydro YAML (regular, irregular, partitioned or custom spectra).
- [`h5_reader.py`](features/h5_reader_README.md): plots SEA-Stack HDF5 outputs (body motion, joint reactions, TSDA forces and energy, mooring) and overlays several runs with `--compare`.

Install their dependencies with:

```
pip install -r features/requirements.txt
```

**Release ZIP note:** Some folders exist only in the full source repository (e.g. RM3 `regular_waves`, F3OF `decay_dt1` / `decay_dt2`). The downloadable runtime package omits those to keep the bundle focused; see each model’s `README.md`.

## Available demos

Each model directory has a `README.md` with a short description, **key
parameters**, and an **available cases** table (paths below are relative to
`run_seastack/`).

| Model | Case | Description | Setup YAML |
|-------|------|-------------|------------|
| 5sa | regular_waves | 5SA attenuator, regular waves | `5sa/regular_waves/5sa_regular.setup.yaml` |
| 5sa | irregular_waves | 5SA attenuator, irregular waves | `5sa/irregular_waves/5sa_irregular.setup.yaml` |
| 5sa | mooring | 5SA attenuator with MoorDyn mooring lines | `5sa/mooring/5sa_mooring.setup.yaml` |
| 5sa | bimodal | 5SA attenuator, bimodal sea state | `5sa/bimodal/5sa_bimodal.setup.yaml` |
| 5sa | spreading | 5SA attenuator, directional spreading | `5sa/spreading/5sa_spreading.setup.yaml` |
| 5sa | power_matrix | Batch / AEP-style inputs | `5sa/power_matrix/` (see `README.md` there) |
| rm3 | irregular_waves | RM3 WEC, JONSWAP irregular sea, linear PTO | `rm3/irregular_waves/rm3_irregular_waves.setup.yaml` |
| rm3 | external_pto* | Irregular waves + out-of-process Python PTO on TSDA (linear / adaptive / hydraulic) | `rm3/external_pto*/` |
| rm3 | mooring | RM3 WEC with MoorDyn mooring lines, irregular waves (eta import) | `rm3/mooring/rm3_mooring.setup.yaml` |
| rm3 | decay | RM3 two-body free decay in still water (minimal) | `rm3/decay/rm3_decay.setup.yaml` |
| rm3 | regular_waves | *(source repo only; omitted from release ZIP)* | `rm3/regular_waves/rm3_regular_waves.setup.yaml` |
| rm3 | regular_waves_cc | Regular waves, constant-coefficient radiation *(source repo only)* | `rm3/regular_waves_cc/rm3_regular_waves_cc.setup.yaml` |
| iea_sphere | decay | IEA sphere, free decay (RIRF convolution) | `iea_sphere/decay/iea_sphere_decay.setup.yaml` |
| iea_sphere | decay_ss | IEA sphere, free decay with state-space radiation | `iea_sphere/decay_ss/iea_sphere_decay_ss.setup.yaml` |
| iea_sphere | irregular_waves_ss | IEA sphere, irregular waves with state-space radiation | `iea_sphere/irregular_waves_ss/iea_sphere_irregular_waves_ss.setup.yaml` |
| iea_sphere | decay_nl_1m | IEA sphere, nonlinear hydrostatics, 1 m drop | `iea_sphere/decay_nl_1m/iea_sphere_decay_nl_1m.setup.yaml` |
| iea_sphere | decay_nl_5m | IEA sphere, nonlinear hydrostatics, 5 m drop | `iea_sphere/decay_nl_5m/iea_sphere_decay_nl_5m.setup.yaml` |
| iea_sphere | decay_lin_5m | IEA sphere, linear hydrostatics, 5 m drop | `iea_sphere/decay_lin_5m/iea_sphere_decay_lin_5m.setup.yaml` |
| iea_sphere | regular_waves_nl | IEA sphere, calm-water nonlinear hydrostatics (`wetted_surface: calm_water`), regular waves H = 2 m, T = 8 s (not in the v1.0.0 package) | `iea_sphere/regular_waves_nl/iea_sphere_regular_waves_nl.setup.yaml` |
| iea_sphere | regular_waves_lin | IEA sphere, linear hydrostatics, regular waves H = 6 m, T = 8 s, optimum PTO (twin of `regular_waves_nlfk`; not in the v1.0.0 package) | `iea_sphere/regular_waves_lin/iea_sphere_regular_waves_lin.setup.yaml` |
| iea_sphere | regular_waves_nlfk | IEA sphere, nonlinear Froude-Krylov, regular waves H = 6 m, T = 8 s, optimum PTO (not in the v1.0.0 package) | `iea_sphere/regular_waves_nlfk/iea_sphere_regular_waves_nlfk.setup.yaml` |
| oswec | regular_waves | OSWEC flap, regular waves | `oswec/regular_waves/oswec_regular_waves.setup.yaml` |
| oswec | irregular_waves | OSWEC flap, JONSWAP irregular sea | `oswec/irregular_waves/oswec_irregular_waves.setup.yaml` |
| oswec | divergence_limits | Free flap + configurable hydro `divergence:` limits (raised roll/pitch) | `oswec/divergence_limits/oswec_divergence_limits.setup.yaml` |
| oswec | translucent_hull | Free flap with mesh `opacity` (see-through flap in VSG) | `oswec/translucent_hull/oswec_translucent_hull.setup.yaml` |
| oswec | external_pto* | Irregular waves + out-of-process Python PTO on RSDA (linear / adaptive / hydraulic) | `oswec/external_pto*/` |
| oswec | decay | OSWEC flap free decay in still water (minimal) | `oswec/decay/oswec_decay.setup.yaml` |
| f3of | irregular_waves | F3OF platform, JONSWAP irregular sea, surge restraint | `f3of/irregular_waves/f3of_irregular_waves.setup.yaml` |
| f3of | decay_dt3 | F3OF platform, DT3 flap pitch decay (base locked) | `f3of/decay_dt3/f3of_decay_dt3.setup.yaml` |
| f3of | decay_dt1, decay_dt2 | *(source repo only; omitted from release ZIP)* | `f3of/decay_dt1/…`, `f3of/decay_dt2/…` |
| trimaran | rigid | Three-hull trimaran with rigid cross-arms, irregular waves | `trimaran/model.setup.yaml` or `trimaran/rigid/trimaran_rigid.setup.yaml` |

**Note:** RM3 `irregular_waves` and OSWEC `irregular_waves` use **long-crested** seas with single-heading BEMIO data (`rm3.h5`, `oswec.h5`). For **bimodal** or **directional spreading** examples, see **5sa** `bimodal` / `spreading` and scripts under `5sa/assets/` (and `wigley/assets/` in the source repository; Wigley cases are not included in the release package).

## Directory layout

Each model follows this structure:

```
<model>/
  assets/           Shared geometry (.obj) and hydro data (.h5)
  <case>/           One directory per demo case
    <name>.setup.yaml
    <name>.model.yaml
    <name>.simulation.yaml
    <name>.hydro.yaml
    expected/       Reference baseline output (if available)
  signal_adapter.py Test signal extraction (used by test runner)
```

## Solver settings

Every `<name>.simulation.yaml` writes its solver settings out in full. The
SEA-Stack default is the sparse direct solver with the HHT integrator,
modified Newton (Jacobian and factorisation once per step) and HHT step-size
control. Step-size control also makes Newton start from the previous
acceleration, which removes most of the one-step lag in the hydrodynamic
forces; at the shipped time steps it does not add steps:

```yaml
  integrator:
    type: HHT
    rel_tolerance: 1e-4
    abs_tolerance_states: 1e-4
    abs_tolerance_multipliers: 1e2
    max_iterations: 50
    use_stepsize_control: true
    use_modified_newton: true

  solver:
    type: SPARSE_LU
    lock_sparsity_pattern: false
    use_sparsity_pattern_learner: true
```

HHT uses alpha = -0.2, which is not a YAML key. When a file with
`contact_method` leaves out the `solver` block, `run_seastack` uses
`SPARSE_LU`; when it leaves out the `integrator` block (and gives a time step),
the block above; and when an HHT block leaves out `use_modified_newton` or
`use_stepsize_control`, `true`.
The crane demo keeps `EULER_IMPLICIT_LINEARIZED` with `SPARSE_LU` at a 1 ms step.
Iterative solvers (`GMRES`, `MINRES`, `BICGSTAB`) and `SPARSE_QR` can return a
wrong answer without an error on some models; use them only with a check
against `SPARSE_LU`.
## Running the automated test suite

The `tests\` folder (at the package root) contains Python scripts that run
these same demos headless and compare the output against expected baselines.
From the package root (Python 3.10+):

```
tests\RUN-TESTS.ps1
```

On macOS / Linux use `./tests/RUN-TESTS.sh` instead.

See [`tests/README.md`](../../../tests/README.md) for verifying installs and
running test suites; per-demo flags for `RUN-TESTS.ps1` are documented on this page
and in [`tests/regression/run_seastack/README.md`](../../../tests/regression/run_seastack/README.md).
