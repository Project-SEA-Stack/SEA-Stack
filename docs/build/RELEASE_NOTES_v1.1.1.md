# SEA-Stack v1.1.1 release notes

**Release date:** to be confirmed. Changes since v1.1.0 (17 November 2026).
The v1.1.0 notes are unchanged:
[RELEASE_NOTES_v1.1.md](RELEASE_NOTES_v1.1.md).

v1.1.1 is a correctness release. It adds no new features. It corrects
defects that could give wrong results or report a failed run as a success,
and it stops a run before the first time step when an input cannot be used
as requested. The conditions for reassessing earlier results are listed below.

## Results-affecting corrections

Results from v1.1.0 or earlier may need to be reassessed if the conditions
below applied.

- **Native hydraulic PTO motor efficiency.** `RectifiedHydraulicPTO` used the
  pump form of volumetric efficiency for its motor: it drew
  `Q = D*omega*vol_efficiency` instead of `Q = D*omega/vol_efficiency`. The
  motor's overall efficiency was therefore `mech_efficiency/vol_efficiency`
  instead of `vol_efficiency*mech_efficiency`, and it created energy whenever
  `vol_efficiency < mech_efficiency`. Torque is unchanged. On the RM3
  linear-versus-hydraulic comparison (irregular waves, seed 42,
  `mech_efficiency` 0.85, `vol_efficiency` 0.90, means after 45 s):

  | Quantity | v1.1.0 | v1.1.1 | Change |
  |---|---:|---:|---:|
  | Mean electrical power | 104.4 kW | 84.6 kW | −19.0% |
  | Mean mechanical power absorbed | 164.5 kW | 166.1 kW | +1.0% |
  | Mean motor speed | 129.1 rad/s | 115.7 rad/s | −10.3% |
  | Mean HP / LP pressure | 31.7 / 9.9 MPa | 29.3 / 9.6 MPa | |

  The RM3 hydraulic demo uses the same efficiencies and is affected in the
  same way; it was not quantified separately. Cases with
  `vol_efficiency = 1` are unchanged. External PTO modules, including the
  Python hydraulic examples, do not use this motor and are unchanged.
  Reassess electrical power, energy, motor speed and pressure results from
  any native hydraulic PTO with `vol_efficiency < 1`.

- **Hydrodynamic body association.** Each hydrodynamic body is now bound to
  its BEM body by its `bodyN` name: its coupled coefficient blocks, its model
  body, its force callback and its per-body settings. v1.1.0 used the order
  of `hydrodynamics.bodies` for the BEM data and settings, but the name for
  the force callback. If that list was not in `body1`, `body2`, ... order,
  forces and coefficients were applied to the wrong bodies. On RM3 with the
  two bodies listed in reverse, v1.1.0 diverged at 4.45 s; v1.1.1 reproduces
  the canonical result exactly. Cases listed in canonical order are
  unchanged: RM3, F3OF, 5SA, the trimaran and the crane give bit-identical
  histories. Reassess multibody results whose hydro YAML did not list the
  bodies in `body1..bodyN` order. See
  [Hydrodynamic bodies and BEM numbering](../usage/EXAMPLE_WORKFLOWS.md#hydrodynamic-bodies-and-bem-numbering).

- **Requested hydrodynamics that could not be loaded.** If the hydro YAML
  named in the setup was missing, or its BEM file could not be read or set
  up, v1.1.0 logged a message, ran without hydrodynamics and exited 0. A
  floating body then fell freely: in the RM3 example, the float reached
  −1962 m after 20 s, compared with −1.47 m with hydrodynamics. v1.1.1 stops
  before the first step, names the file and exits with an error. Discard
  v1.1.0 results whose log reports "Hydro file not found" or "Failed to setup
  hydrodynamic forces". A case without a `hydro_file` still runs without
  hydrodynamics, as before.

- **Detailed output with decimation.** With `output.level: detailed` and
  `decimation` greater than 1, v1.1.0 recorded hydrodynamic force components
  at every step but the time base only at output steps. Writing the results
  then failed, leaving a partial file without hydrodynamic forces, PTO
  metrics or run metadata. v1.1.1 records every synchronized channel on the
  same output steps, and the file is complete. Each decimated channel equals
  the corresponding samples of the full-rate output. Output at decimation 1
  is unchanged.

- **Excitation ramp shape (`waves.ramp_type`).** v1.1.0 read `ramp_type` but
  did not use it: frequency-domain excitation always ramped with a half
  cosine and IRF convolution excitation always ramped linearly. v1.1.1 applies
  an explicit `linear` or `cosine` to the excitation of either method and to
  the nonlinear Froude-Krylov force. Without `ramp_type` each method keeps its
  default, and results are unchanged. Affected cases set `linear` with
  frequency-domain excitation, or `cosine` with IRF excitation. IRF excitation
  is the automatic choice for long-crested irregular seas, including
  `eta_file` imports. On RM3 (PTO energy at the end of the run):

  | Case | Ramp | v1.1.0 | v1.1.1 | Change |
  |---|---|---:|---:|---:|
  | Regular waves, `ramp_type: linear`, 30 s | 10 s | 3877 kJ | 3773 kJ | −2.7% |
  | Irregular waves, `ramp_type: cosine`, 80 s | 60 s | 3231 kJ | 3436 kJ | +6.4% |
  | `rm3/mooring` demo as shipped, 40 s | 40 s | 635.0 kJ | 628.6 kJ | −1.0% |

  In the irregular case, mean PTO power
  from 60 s to 80 s differs by 0.3% and float heave by at most 6 mm. The
  `rm3/mooring` demo sets `ramp_type: cosine` and runs entirely within its
  40 s ramp. Its PTO force changes by up to 15% of the peak value, mooring
  line tension by up to 4% and float heave by up to 76 mm. Against the
  original packaged reference, the float surge difference is 71 mm RMS
  and 148 mm maximum over the 40 s run. Restoring the legacy linear
  ramp on the same input reproduces the original surge to within 2 nm.
  For inputs written
  by `features/MHKiT_writer.py`, check the emitted shape and duration and the
  resolved excitation method. Both DFT and table imports of a long-crested
  irregular record can use IRF excitation. Reassess start-up
  and short-duration results from cases with an explicit `ramp_type` that
  differs from the method's default. Discard the ramp period, as usual, when
  assessing steady-state results.

- **Truncated radiation kernels.** With a positive radiation
  `truncation_time`, v1.1.0 computed the trapezoid weights on the full RIRF
  grid and then discarded the later samples. The last retained sample
  therefore kept a full-interval weight instead of a half-interval weight. For
  a unit kernel on τ = 0, 1, 2, 3 s truncated at 2 s, the integral was 2.5
  instead of 2.0. v1.1.1 computes the weights on the retained grid. The
  convolution changes by K(T)·Δτ/2 times the velocity at lag T, so the effect
  is small when the kernel has decayed by T. On RM3 (Δτ = 0.01 s, truncation at 10 s), PTO
  power changes by less than 1e-6 of its peak value and body positions by
  less than 1e-7 m. Zero or omitted `truncation_time` retains the full grid
  and its original quadrature weights.

- **Narrow directional spreading (cos-2s, `s` > 169).** Above `s` = 169,
  v1.1.0 replaced the cos-2s normalisation constant with an approximation
  twice its true value. The sea-state variance was therefore nearly doubled
  and wave heights increased by a factor of about √2. v1.1.1 evaluates the
  same normalisation for all `s`. On the Wigley spreading case with `s` = 200,
  the standard deviation of heave falls from 1.120 m to 0.792 m (factor
  0.707). Cases with `s` ≤ 169, including every shipped demo, are unchanged
  to the last bit. Reassess results from cases with `s` > 169.

## Changes that can stop a previously running case

These inputs produce errors that name the parameter, body or dataset.

- Hydrodynamic bodies: a duplicate or out-of-range `bodyN`, a name with no
  model body, bodies on different BEM files, or a body set that does not
  cover every body in a multibody BEM file. Bodies without hydrodynamics
  belong only in the model YAML.
- BEM files: a dataset with the wrong rank or shape, a scalar holding more
  than one value, an unreadable numeric string, block metadata that
  contradicts the `bodyN` group, a time vector with fewer than two samples or
  not increasing, or body time grids that differ where a method uses a
  shared grid.
- Hydro YAML: any key that SEA-Stack does not read. v1.1.0 used the default
  for unknown, misspelt and misplaced keys: it warned for unknown body and
  `hydrostatics` keys and skipped the others without a message, so `wavez:`
  ran in still water and `directon: 30` ran at 0°. The error gives the file,
  the line, the key path and the keys accepted at that place. A file holds one
  YAML document with one top-level key, `hydrodynamics:`; a misspelt or
  repeated root and any other top-level entry are also errors. A scalar value
  on a block key (`taper: true`, `diagnostics: true`) is rejected; v1.1.0
  ignored it. Giving the radiation method twice, as `radiation.method` and as
  the older global `radiation_method`, is rejected. No shipped or example hydro
  file is affected. If an older study's hydro file now stops, its earlier
  results used the default for the reported setting.
- Hydro YAML: two forms that v1.1.0 accepted without a message are now read
  as written, which changes results for files that use them. A section header
  followed by a comment (`waves:  # regular sea`) was ignored with its whole
  section, so the run used still water or the default radiation; the section
  is now read. A global key such as `nonlinear_hydrostatics` after a section
  was ignored; it now applies. No shipped or example hydro file uses either
  form. A UTF-8 byte-order mark at the start of the file is accepted.
- Hydro YAML: a value that is not one complete number, integer or boolean.
  v1.1.0 read the leading number and ignored the rest, so `height: 2,5` ran
  with 2 m, `seed: 4.2` with seed 4 and `n_omega: 512x` with 512, and it used
  the default for other text (`max_position: large`, `enabled: ture`). The
  error gives the file, the line and the value. An empty value still keeps the
  default. No shipped, test or example hydro file is affected.
- Hydro YAML: a body entry without a name, or an empty `h5_file`.
- Hydro YAML: `include_radiation: false` or `include_excitation: false` on a
  body. v1.1.0 accepted both and ignored them; radiation and excitation were
  always included. Radiation couples all bodies through the BEM coefficients
  and cannot be switched off for one body. Remove the key. `true` is still
  accepted. The parser also recognises `yes`/`no` and `1`/`0` as booleans.
- Hydro YAML: a `waves.ramp_type` other than `linear` or `cosine` (v1.1.0
  ignored it).
- Excitation IRF convolution: fewer than two lags left after truncation, or
  a number of IRF headings in `excitation/impulse_response_fun/f` that differs
  from the number of `wave_dir` entries. With one lag, v1.1.0 applied no wave
  excitation (a single sample has zero trapezoid weight); with mismatched
  headings it used the first heading's kernel for every wave direction, and
  warned only when `wave_dir` had several entries. No shipped BEM file is
  affected.
- Campaigns: `hs` and `tp` axes on a template whose sea they cannot change:
  still water, spectral partitions or an imported elevation record
  (`eta_file`), or a case without a hydro file. v1.1.0 ran every cell with the
  same forcing under different Hs and Tp labels. The campaign now stops before
  the first cell and names the template's sea definition. No shipped campaign
  is affected.
- Radiation: a negative or non-numeric `truncation_time`; a `truncation_time`
  shorter than the first RIRF time step, which would keep a single sample;
  and positive `truncation_time` with `method: state_space`. State-space radiation
  always fits the full kernel, and v1.1.0 ignored the setting.
- State-space radiation: an `r2_threshold` that is not a number in (0, 1].
  v1.1.0 replaced it silently with 0.95.
- Output: a results file that cannot be created or written.
- Native hydraulic PTO: non-finite or out-of-range parameters. Efficiencies
  must be in (0, 1], sizes, pressures, inertia and smoothing positive,
  damping non-negative, and `num_substeps` at least 1. Zero damping and
  starting at rest remain valid.

## Other fixes

- Campaigns: failed cells retain their status and have no reported power.
  A missing or unreadable hydro template stops the campaign. A campaign file
  in the base case directory (`case: .`) now finds the model's geometry.
- The force callback no longer depends on the Chrono body names; it uses the
  BEM body order.
- State-space radiation reports its fit. The start-up log gives the number
  of kernels fitted, the number classified as zero, the number without a
  retained model, the fit R² range and the kernel with the lowest R². A warning names each
  kernel whose best fit is below `r2_threshold`, and each non-zero kernel
  without a retained model, whose term is omitted as in v1.1.0. The fitted models
  and results are unchanged. `r2_threshold` sets only which fits are reported:
  the fitter keeps the best fit up to `max_order`, as before.
- Results files: the `*.sha256` attributes under `/meta/config` are now
  SHA-256 digests of the exact bytes stored beside them, marked by
  `digest_algorithm = SHA-256`. An input file containing NUL bytes (for
  example UTF-16 text) is not stored; a `status` attribute says so. Earlier files hold a non-cryptographic
  fingerprint under the same names; [RUNTIME_OUTPUT.md](RUNTIME_OUTPUT.md)
  shows how to recompute it. The hydro and setup YAML are now embedded as well
  as the model and simulation YAML; for a campaign cell the hydro text is
  marked as the template. `/inputs/simulation/waves` now records `H`, `T` or
  `Hs`, `Tp` and the seed actually used, or states why a value does not apply.
  v1.1.0 wrote 0 for the height and period of every run.
- Version identity: `--version`, `--doctor`, the log file and the results
  file report the full version, including a pre-release suffix such as
  `-rc.1`. The log file header reported `unknown` in v1.1.0.
- C++ interface: members new in v1.1.1 are last in their structures
  (`HydroSystemConfig::excitation_ramp_shape`; the provenance and wave-status
  members of `SimulationExporter::Options`), so v1.1.0 code that initialises
  them positionally still compiles with the same meaning. The
  `SimulationExporter::Options` wave summary values `scenario_H`, `scenario_T`,
  `scenario_Hs` and `scenario_Tp` now default to NaN, meaning "not known";
  a caller that leaves them unset gets a `_status` attribute instead of 0. As
  for any release, code linked against the SEA-Stack libraries must be
  rebuilt: the libraries are static and their layout changes between
  releases.

## External modules and power matrices

- External PTO configuration now preserves double precision, quoted strings,
  lists and nested maps. Reassess calculations whose coefficients were rounded
  by v1.1.0. A failed exchange ends the session; non-finite force and torque
  replies are errors. Controller set-point holds retain their existing meaning.
- A parallel campaign now launches workers directly and reads each result from
  the current attempt. A successful cell requires a matching identity and exit
  status, finite power and energy, the requested duration and a complete capture
  window. The summary records failed cells; annual energy is available only
  when each positive scatter row is uniquely represented by a successful
  cell. Extra cells outside the diagram do not invalidate the sum, and the
  supplied probabilities are not rescaled. Recheck older parallel summaries
  from interrupted runs or sweeps with closely spaced values.
- The finer 5SA example has 56 cells and 34 positive scatter rows. Every
  row has a distinct grid match below the steepness limit. Its weighted
  energy covers the supplied probability mass of 0.885; no contribution
  is estimated for the remaining 0.115.
- The host reads `status`, `out`, `message` and `log` only as members of the
  top-level reply object. v1.1.0 took the first field of that name anywhere in
  the reply, so an error reply carrying `"status": "ok"` and `out` in nested
  diagnostics was accepted as a force. A repeated member, or a reply that is
  not one complete object, is now an error. Replies in the documented format,
  including those of the shipped Python helper, are read as before.
- External modules may omit `protocol` from a v1 initialization reply.
  When present, it must be the integer `1`. A duplicate or malformed field,
  or an unsupported version, stops initialization.

## Testing

- The regression comparison now checks histories on the reference time grid:
  every sample present, finite and increasing, with errors reported in
  physical units (RMS and maximum). A truncated or empty history no longer
  passes, and numerical checks no longer depend on the plotting libraries.
- The packaged demo runner (`run_tests.py`) now fails a case that has no
  reference, a reference that lacks one of the case's signals, or a signal
  adapter that raises an error. v1.1.0 compared the run with itself, skipped
  the signal or fell back to a different signal. The RM3 mooring check of
  fairlead tension read MoorDyn's output file from the current run (and
  looked for it in the wrong folder, so it was never compared). It is replaced
  by line 4 maximum tension read from the reference results file.
- The `rm3/mooring` packaged reference was regenerated with the cosine ramp
  that the case requests (see the excitation ramp correction above and the
  case's `expected/BASELINE.txt`). It is a deterministic regression reference
  for v1.1.1, not an independent validation of the surge response. The
  comparison tolerance is unchanged.
- Duplicate regression sweeps were removed. CTest labels select test suites
  exactly, and every test has a time limit.
- New tests cover body association, the complete-body-set check, BEM dataset
  validation, decimated detailed output, failure handling in single runs and
  campaigns, the hydraulic motor efficiency definitions, and an
  energy-balance check of the hydraulic PTO. Further tests cover the ramp
  shapes and how they are applied by each excitation method, truncated RIRF
  quadrature, cos-2s normalisation and variance for narrow spreading,
  state-space fit reporting, the validation of the hydrodynamic settings
  above, external reply parsing, and the provenance recorded in results
  files.

## Known issues and limitations

- **External reply diagnostics.** The host does not check the syntax
  inside nested reply values beyond matched brackets and strings, and it
  reports only the top-level `message` of an error reply. Nested diagnostic
  fields are not shown.
- **Native hydraulic PTO accumulator clamping.** Each accumulator's oil
  volume is clamped to its physical range, but the opposite side still
  receives the full flow. When the LP accumulator empties, oil and stored
  gas energy are created that no flow supplied. Both accumulators start
  empty, at precharge pressure, so this is largest during start-up. On the
  RM3 comparison the created energy is 9.4% of the mechanical input over the
  first 60 s, and 1.5% of the mechanical input (3% of the electrical output)
  after 45 s. It does not decrease towards zero with smaller time steps or
  more sub-steps. Discarding the start-up does not remove the defect: energy is
  created whenever an accumulator saturates, at any time in the run. Energy,
  power and efficiency results from this PTO may be unreliable whenever an
  accumulator reaches either volume limit. The formulation is under
  investigation.
- **Native hydraulic PTO reverse pressure.** When the HP pressure falls below
  the LP pressure, the motor uses the same equations rather than acting as a
  pump, and the PTO force acts along the motion. On the RM3 comparison this
  occurs for 0.34 s in 60 s and returns less than 3 J to the WEC.
- **Joint reaction loads and thread count.** Results can differ slightly
  with the OpenMP thread count. On RM3 regular waves, joint reaction torques
  differ by up to 0.17% of their peak between one thread and the default,
  while body positions agree to within 5e-9 m. v1.1.0 behaves identically.
  Compare runs at the same `OMP_NUM_THREADS`.
- **Displayed ramp.** The GUI water surface and the recorded incident
  elevation (`/events/waves/free_surface_eta`) ramp spectral and DFT-imported
  waves with a half cosine and eta-table waves linearly, whatever ramp the
  excitation uses. The recorded trace is a display quantity at the origin;
  a replay cannot infer the force ramp from it. Neither the renderer nor the
  recorder feeds elevation back into the solver. Frequency-domain excitation
  scales the instantaneous force once; IRF excitation scales each elevation
  sample at its own time before convolution. Nonlinear FK uses the physical
  ramp for both pressure and its linear subtraction; see the
  [force formulation](../theory/NONLINEAR_FROUDE_KRYLOV.md).
- **State-space radiation on the crane demo.** The crane vessel's state-space
  fit (`max_order: 8`, `max_hankel_size: 100`) retains no model for 18 of
  its 36 kernels, and 8 more are below its `r2_threshold` of 0.90. These are
  cross-couplings. Each kernel norm is below 1.4% of the geometric
  mean of the two corresponding diagonal kernel norms. Neither that ratio nor
  R² alone bounds the error in coupled loads or motions. All diagonal kernels
  and the strong surge-pitch and sway-roll couplings are fitted within the
  threshold. v1.1.0 omitted the same terms without reporting them. On the IEA
  sphere demos, only the yaw-yaw kernel is below the 0.99 threshold
  (R² = 0.912).
- **`5sa/irregular_waves` demo stops at 568 s.** The unmoored five-segment
  raft starts without a wave ramp, and it keeps the surge velocity it gains in
  the first 20 s (about 0.07 m/s): the linear model has no surge restoring, no
  mean drift force and almost no damping at zero frequency. The divergence
  guard measures each body's distance from the origin; the tail segment starts
  162 m from it and reaches the 200 m limit at 568 s of 600 s. The run exits
  with an error and its results up to that time are written. The drift is a
  start-up artefact, not a physical drift: with a 60 s wave ramp
  (`waves.ramp_duration: 60`) the raft moves 0.3 m in the first 200 s instead
  of 13 m. v1.1.0 behaves identically.
- **Model and simulation YAML keys.** These files are read by Chrono's YAML
  parser, which ignores keys it does not know. A misspelt optional key keeps
  its default without a message: for example a TSDA with
  `damping_coeficient` has no damping. Check spelling in these files; strict
  checking of the hydro YAML (above) does not cover them.
- **Windows: Vulkan loader required.** `run_seastack.exe` needs `vulkan-1.dll`
  to start, also with `--nogui`. GPU drivers normally install it; on a
  machine without one, install the Vulkan Runtime (see the package's
  `QUICKSTART_RELEASE.txt`). Without it the program cannot start. A
  `run_seastack` that does not need graphics libraries is not available in
  v1.1.1.
- **MATLAB external modules.** The MATLAB helper
  (`libs/external/matlab/seastack_external.m`) was not run with MATLAB for
  this release. The v1.1.1 protocol checks were tested with the Python
  helper and with host-side protocol tests, which do not exercise MATLAB.
- **Chrono builds require HydroIO.** A build with `SEASTACK_ENABLE_CHRONO=ON`
  and `SEASTACK_ENABLE_HYDRO_IO=OFF` does not compile, as in v1.1.0. Builds
  without Chrono can omit HydroIO.
- The known issues listed in the v1.1.0 notes that are not addressed above
  still apply.
