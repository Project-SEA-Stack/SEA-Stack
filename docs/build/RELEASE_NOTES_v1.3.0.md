# SEA-Stack v1.3.0 release notes: multibody force fix and new default solver

**Release date:** December 2026. Changes since v1.2.0 (30 November 2026). The
v1.2.0 notes are unchanged: [RELEASE_NOTES_v1.2.0.md](RELEASE_NOTES_v1.2.0.md).

v1.3.0 corrects a force-timing defect that affects every multibody case, and it
changes the default solver settings. **Both change results.** Multibody results
differ from v1.2.0 (and from earlier releases), and single-body results differ
too, most for the OSWEC. The reference data in the repository were regenerated.
[Compatibility](#compatibility) summarises what to check when moving from
v1.2.0. The release also makes the hydrodynamics much faster on a single core
([Performance](#performance)), adds the RM3 hydraulic PTO verification against
WEC-Sim PTO-Sim, and corrects several statements in the test and verification
documentation.

## Results-affecting corrections

Results from v1.2.0 or earlier may need to be reassessed if the conditions
below applied.

- **Multibody hydrodynamic force lag.** Chrono applies the force on each body
  through a per-body callback. The hydrodynamic force was cached with a key
  taken from the first body's time. Bodies 2 to N therefore saw hydrodynamic
  forces from a stale state. v1.3.0 keys the cache on the calling body's time,
  defers the evaluation until every body is at the new time, evaluates once and
  refreshes the deferred bodies. The defect is present in v1.2.0 and earlier
  releases. Single-body cases are unchanged by this correction. Every case with
  two or more hydrodynamic bodies changes: RM3, F3OF, the 5SA array, the
  trimaran and any user model with several bodies. Reassess multibody results
  from v1.2.0 or earlier. Between the v1.2.0 baselines and the v1.3.0 results,
  with both changes in this release applied, the RMS relative differences on
  the shipped cases are:

  | Case | Signal | RMS relative difference |
  |---|---|---:|
  | `rm3/regular_waves` | pitch (float) | 2.1% |
  | `rm3/regular_waves_cc` | pitch (float) | 2.9% |
  | `rm3/mooring` | float surge | 0.2% |
  | `trimaran/rigid` | roll, bodies 2 and 3 | up to 8.1% |
  | `5sa/spreading`, `5sa/bimodal` | all 30 degrees of freedom | up to 1.2% |
  | `f3of/decay_dt3` | flap decay | 27% (45% with this correction alone) |
  | `f3of/decay_dt2` | pitch | 5.7% |

- **New default solver settings.** The shipped cases, the C++ demos and the
  tests now use SPARSE_LU, the HHT integrator with alpha = -0.2, modified Newton
  (the Jacobian is updated every step) and step-size control. Earlier
  releases used a mix of GMRES, SPARSE_QR and the Euler-linearised integrator,
  depending on the case. `run_seastack` fills in the same values when a
  simulation file leaves `solver`, `integrator` or `use_modified_newton` out.
  Cases that set their own solver or integrator keep it. Single-body results
  also change. RMS relative differences between the v1.2.0 baselines and the
  v1.3.0 results (both changes in this release applied):

  | Case | Signal | RMS relative difference |
  |---|---|---:|
  | `oswec/decay` | flap | 10.6% |
  | `oswec/regular_waves` | flap | 8.5% |
  | `oswec/irregular_waves` | flap | 5.4% |
  | `oswec/native_pto` | pitch | 1.9% |
  | `wigley/spreading`, `wigley/damping` | surge and sway | 1.6% to 2.3% |
  | `iea_sphere` cases | heave | at most 0.64% |

  Reassess OSWEC, Wigley and sphere results from v1.2.0 or earlier if they
  were produced with the old defaults and are compared with these. A
  step-size control check on four shipped cases gave identical step counts with
  control off and on (for example the 5SA bimodal case, 60,001 steps). The
  effect of the new solver settings on the run time of a single run is small
  (see [Performance](#performance)).

- **Reference data regenerated.** All 41 CTest regression references and 27
  `run_seastack` demo and extended baselines were regenerated on the same
  Windows Release build, after the two changes above. Tolerances are unchanged.
  The F3OF decay references (c1, c2, c3) were written first with the lag fix
  and again with the new defaults. The references are SEA-Stack's own results,
  not independent validation. Cross-code comparisons are in the verification
  suite. Under the new defaults the c1 base surge can differ between platforms
  by about 1e-6 m, and a printed sample can sit on a rounding boundary, so the
  maximum-error gate on the plotted f3of decay channels is 1.5e-4 rather than
  1e-6 (see Known issues). The RMS limits and the Newton tolerance are
  unchanged.

## Performance

Run time of one simulation, v1.2.0 compared with v1.3.0. The hydrodynamics are
faster because the radiation and excitation convolutions are evaluated more
cheaply, and because the radiation convolution no longer runs in parallel
inside a run. Commit `8eb33ff` removed that in-run OpenMP parallelism so that
one run stays on one core and a batch of runs can use all the cores. Almost all
of the gain comes from the hydrodynamics code, not from the new solver
defaults.

**On a single core, v1.3.0 runs the shipped benchmark cases 1× to 18× faster
than v1.2.0:** about 5× to 18× for the cases dominated by the radiation and
excitation convolutions, 2× to 3× for the 5-body array and the regular-wave
nonlinear Froude-Krylov sphere, and about 1× for the irregular-wave nonlinear
Froude-Krylov sphere and the state-space radiation decay.

Conditions: the ten `test_bench_*` benchmark cases, integration time of one
simulation per process, single thread (`OMP_NUM_THREADS=1`), median of 3 runs.
WSL (Ubuntu 24.04, GCC 13.3, Release -O3) on an AMD Ryzen 9 9950X (16 cores,
32 threads), with the machine idle at the start of each run. Chrono 10.0.0 in
both. Windows and macOS timings were not measured.

| Case | v1.2.0 (s) | v1.3.0 (s) | v1.2.0 / v1.3.0 |
|---|---:|---:|---:|
| `f3of_decay_c3` | 70.05 | 3.83 | 18.3 |
| `oswec_reg_batch` (16 conditions) | 300.14 | 19.36 | 15.5 |
| `sphere_irreg_conv` | 15.15 | 1.27 | 11.9 |
| `sphere_decay_conv` (short run) | 0.23 | 0.02 | 9.3 |
| `sphere_irreg_ss` | 11.49 | 1.68 | 6.9 |
| `rm3_mooring_irreg` | 41.27 | 9.07 | 4.6 |
| `5sa_spreading` | 9.01 | 3.39 | 2.7 |
| `sphere_reg_nlfk` | 3.13 | 1.47 | 2.1 |
| `sphere_irreg_nlfk` | 21.71 | 20.69 | 1.05 |
| `sphere_decay_ss` | 0.59 | 0.59 | 1.0 |

Notes on reading these figures:

- The new solver defaults account for little of the change. Running v1.3.0
  with the v1.2.0 solver settings restored in the benchmark programs gave run
  times between 0.98 and 1.19 times those with the new defaults, mostly within
  10%.
- With the default thread count, v1.2.0 used all 32 threads inside the
  radiation convolution. Its run times at the default thread count include
  OpenMP overhead and thread contention (for example `sphere_irreg_conv` took
  26.9 s at the default thread count and 15.2 s on one thread), so a comparison
  at the default thread count is not a per-core comparison. It is not used for
  the figures above.
- The timing runs did not compare the simulation outputs of v1.2.0 and v1.3.0.
  See [Results-affecting corrections](#results-affecting-corrections) for the
  differences in results.

## New features

- **RM3 hydraulic PTO verification against WEC-Sim PTO-Sim.** A new verification
  case compares the native hydraulic PTO with the WEC-Sim PTO-Sim model on the
  RM3, with harness programs for the matched cases and WEC-Sim reference data.
  A further context-only comparison (ideal against realistic circuit, with no
  pass or fail) runs on the irregular RM3 case. The verification accepts
  metres per second and pascals as units. On the open-loop matched comparison
  the verification run on the v1.3.0 build gives 0.92% NRMSE on PTO force
  (pass 1.5%, warning 3%), 0.27% on high- and low-side pressure (pass 0.5%,
  warning 1%), and a 0.80% difference in mean absorbed power (pass 1.25%,
  warning 2.5%). The coupled comparison gives 0.33% on PTO force (pass 0.5%,
  warning 1%).
- **Compressible-chamber bridge and conserve-volume accumulator limit for the
  hydraulic PTO.** The default accumulator limit policy is now
  `kConserveVolume`; a default-constructed `RectifiedHydraulicPTOParams{}`
  equals `IdealRectifierConserveVolumeParams()`.
  `IdealRectifierMakeUpParams()` is the explicit open-circuit choice, in which
  oil is created or removed at the accumulator limits. The shipped hydraulic
  demo, the irregular linear-against-hydraulic comparison and the v1 defaults
  helper keep the previous make-up behaviour, so their results do not change.
  Code that relies on the default parameters now gets the closed circuit. With
  `kConserveVolume` no oil is created: a flow that an accumulator cannot supply
  or accept is reduced, the shortfall is reported in `blocked_volume`, and a
  starved motor produces no torque. The accumulators still start empty by
  default, so a default-constructed circuit blocks the flow until the
  accumulators are given oil. The accumulator clamping issue in the v1.2.0
  known issues therefore still applies to the make-up policy, and to the cases
  above that keep it.
- **UI start with no window.** A UI can start with no window and the simulation
  already running.

## Documentation corrections

- **Nonlinear Froude-Krylov and horizontal drift.** The documentation now states
  that the start-up check covers only the initial position. During the run, the
  BEM excitation (including diffraction) and the subtracted linear
  Froude-Krylov force stay phased at the BEM position, while the nonlinear
  pressure is integrated on the hull where it is now. A body that drifts
  horizontally by more than a small fraction of the shortest wavelength gets a
  spurious wave-force component, and no warning is logged. See
  [NONLINEAR_FROUDE_KRYLOV.md](../theory/NONLINEAR_FROUDE_KRYLOV.md), sections 4,
  6 and 11, and the warning in
  [EXAMPLE_WORKFLOWS.md](../usage/EXAMPLE_WORKFLOWS.md).
- **Verification suite description.**
  - The F3OF verification case is described as a floating three-body
    oscillating flap (base plus fore and aft flaps).
  - The sphere and OSWEC RAO rows named "SEA-Stack reference" as the source.
    The comparison scripts compare with external data: InWave (primary),
    InWave-HOTINT, Marin, NREL and ProteusDS for the sphere, and WEC-Sim for the
    OSWEC. The `_regression_data` step only runs SEA-Stack to produce the
    histories.
  - The source lists of the F3OF case and the sphere RAO case now agree with the
    scripts and the data directories. The F3OF comparison uses InWave, WEC-Sim
    and WaveDyn; ProteusDS and other stored datasets are not compared.
  - `tests/README.md` no longer says that a pre-built package can run the
    verification suite. The package ships only the demo-case runner; the CTest
    suites and the verification data need a source build.

## Testing

The checks below were run on the tagged v1.3.0 build (commit `d2211a9`) on each
platform.

| Platform | Compiler | unit | chrono-free | regression | verification | comparison | benchmark | external |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Windows 11 x64 | MSVC 19.50 | 80 tests, 0 failed, 1 skipped | 63/63 | 48/48 | 16/16 | 31/31 | 10/10 | 3/3 |
| macOS 15.7 arm64 | Apple clang | 80/80 | 63/63 | 48/48 | 16/16 | 31/31 | 10/10 | 3/3 |
| Linux x64 (Ubuntu 24.04 on WSL2) | | 80/80 | 63/63 | 48/48 | 16/16 | 31/31 | 10/10 | 3/3 |

- The skipped Windows unit test is `test_demo_features_python` (skip code 77).
  The Windows suites ran on a rebuild from the same tagged source and options as
  the package, not on the packaged executable itself; the packaged executables
  were covered by the package checks below.
- **Package checks** on all three platforms: package contents, install-prefix
  and dependency checks, `--version`, `--help` and `--doctor` from the
  unpacked package, a downstream-consumer build, and the demo cases
  `rm3/mooring`, `oswec/decay`, `rm3/external_pto` and `5sa/spreading` run from
  the unpacked package (all exit 0 with outputs written).
- **Reports** (generated on Windows from the same build): the regression report
  covers 13 cases, all PASS. The comparison report covers 15 cases: 4 INFO,
  10 PASS and 1 WARN. The WARN is the check of the sphere irregular-wave
  elevation from the DFT against the convolution (0.363 against a limit of 0.1),
  the same warning as in v1.2.0. The verification report covers 8 cases. One
  check is in its warning band: the F3OF c1 surge against WEC-Sim, with a
  maximum difference of 5.51 against a warning threshold of 5 and a limit of 8.
  All other checks are within their pass limits.
- **Not exercised:** launching and stepping the GUI, and the decimated export
  from the GUI, were not part of these checks on any platform. The macOS package
  is signed ad hoc only and is not notarised, as for earlier releases.
- A regression run compares SEA-Stack with its own stored results, which were
  regenerated for this release (see
  [Results-affecting corrections](#results-affecting-corrections)); it is not
  independent validation.
- The RM3 mooring verification, its comparison step and the RM3 mooring
  benchmark all write or read `lines_rm3*.out` next to the shared input. Run
  in parallel, they could race on those files; this made the RM3 mooring
  verification fail on a Mac, and on Windows and Linux when CTest ran in
  parallel. The tests now share a CTest resource lock and the benchmark runs
  after the comparison step. All suites passed on macOS on the tagged build.

## Compatibility

**Results-affecting corrections.** See
[Results-affecting corrections](#results-affecting-corrections). Multibody
results and, for single-body cases, results produced with the old solver
settings differ from v1.2.0.

**Solver settings.** Cases that left `solver`, `integrator` or
`use_modified_newton` out now run with SPARSE_LU, HHT (alpha -0.2), modified
Newton and step-size control. To keep an earlier configuration, set the keys
explicitly. SPARSE_QR is not recommended: in a solver study of 23 cases (Chrono
10.0.0, HHT) it returned a different trajectory with no error or warning on 6
cases (the two ellipsoid cases and the four RM3 variants, with joint
constraints violated by 1 cm to 6.8 m), and it diverged on the OSWEC. It
matched SPARSE_LU on the other cases it was run on. The crane demo keeps its
own settings.

**C++ API.** `seastack::chrono::UseDefaultSolver(sys)` and
`SetDefaultSolverScheme(sys)` (header `solver_defaults.h`) set the default
scheme. Code linked against the SEA-Stack libraries must be rebuilt: the
libraries are static and their layout changes between releases. The default
hydraulic PTO accumulator policy changes as described above.

**Reference files.** Baselines and references that you made with v1.2.0 or
earlier will not match v1.3.0 results within the unchanged tolerances.
Regenerate them from a reviewed run.

**Checklist for users moving from v1.2.0.**
1. Reassess multibody results (RM3, F3OF, 5SA, trimaran, user models with two or
   more bodies) from v1.2.0 and earlier.
2. Reassess single-body results made with the old default solver settings, in
   particular the OSWEC.
3. Set the solver and integrator explicitly in files that must reproduce earlier
   numbers.
4. Check native hydraulic PTO code that relies on the default parameters.
5. Rebuild C++ code against the new libraries.

## Known issues and limitations

- **Nonlinear Froude-Krylov and horizontal drift.** See the documentation
  correction above. A runtime warning or a design change that follows the
  body's horizontal position is not part of this release. A nonlinear campaign
  on a lightly moored body that drifts should be checked against a linear run.
- **f3of c1 cross-platform agreement.** Under the new default solver settings
  the base surge in the f3of c1 decay differs between platforms by up to 1e-6 m
  (about 2e-7 of the 5 m amplitude, the level of the Newton tolerance). The
  reference histories are printed with 4 decimals, so a sample close to a
  rounding boundary can differ by one printed digit (1e-4). The maximum-error
  gate on the plotted channels of the f3of decay comparisons (c1, c2, c3) is
  therefore 1.5e-4 (1.5 times the printed resolution) instead of 1e-6. The RMS
  limits and the Newton tolerance (1e-4) are unchanged.
- **F3OF decay_dt2.** `f3of/decay_dt2` failed its packaged baseline on v1.2.0
  (pitch RMS relative error 2.9e-4 against 1e-4). With the multibody force lag
  fix, the new solver defaults and the regenerated baseline it passes on Windows
  and Linux (WSL) in the integration checks for this release; those checks did
  not separate the effect of the two changes. The difference in natural period
  between SEA-Stack and the reference on the DT2 case has not yet been
  investigated.
- **OSWEC RAO sweep reference.** With the new default solver settings
  `oswec_rao_sweep` moved from PASS to WARN against the 2023 reference (largest
  relative difference 14.4% before, 17.6% after, at the resonance period). The
  2023 reference (an Excel file whose WEC-Sim version, time step, solver, ramp,
  run length and extraction method were not recorded) could not be reproduced:
  WEC-Sim 7.1.0 is converged in the time step and agrees with SEA-Stack within
  0.4% when both run the same way, but differs from the 2023 file by 12 to 18%
  near the resonance at 19 to 19.5 s. The reference was regenerated with WEC-Sim
  7.1.0 (commit 0753b2e; regularCIC, ode4, dt 0.03 s, no ramp, 2500 s, last-half
  DFT, SEA-Stack's own `oswec.h5`) and the settings are recorded in
  `data/verification/oswec_rao_sweep/`. The old file is kept there for
  provenance. The test now gives a maximum error of 1.3% (mean 0.4%) and PASS;
  the 1.3% at 19.5 s comes from the test's 1000 s extraction window.
- **PR #33 programs and the new defaults.** The three new hydraulic PTO
  verification programs set HHT and SPARSE_LU directly, without modified Newton
  or step-size control. Their WEC-Sim comparison was validated with these
  settings. They are not changed in this release.
- **Windows build-tree runtime DLLs.** Chrono_parsers.dll imports the VSG DLL
  chain at load time even when `SEASTACK_ENABLE_VSG` is off, and the
  executables import hdf5.dll. The build now copies the VSG and HDF5 runtime
  DLLs next to `run_seastack` in the build-tree output directory, so a Windows
  ctest or `run_seastack` run no longer depends on those bins being on `PATH`.
- The known issues listed in the v1.2.0 notes that are not addressed above
  still apply.
