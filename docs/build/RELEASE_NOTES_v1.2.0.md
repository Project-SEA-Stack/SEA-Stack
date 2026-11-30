# SEA-Stack v1.2.0 release notes: Scientific Correctness and Reliability

**Release date:** 30 November 2026. Changes since v1.1.0 (17 November 2026).
The v1.1.0 notes are unchanged:
[RELEASE_NOTES_v1.1.md](RELEASE_NOTES_v1.1.md). The 1.1.1 release candidates
were not released; their changes are included here.

v1.2.0 adds no new simulation features. It corrects defects that could give
wrong results or report a failed run as a success; it stops a run before the
first time step when an input cannot be used as requested; and its tests fail
when a comparison cannot be made. The conditions for reassessing earlier
results are listed below, and [Compatibility](#compatibility) summarises what
to check when moving from v1.1.0.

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

  | Quantity | v1.1.0 | v1.2.0 | Change |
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
  two bodies listed in reverse, v1.1.0 diverged at 4.45 s; v1.2.0 reproduces
  the canonical result exactly. Cases listed in canonical order are
  unchanged: RM3, F3OF, 5SA, the trimaran and the crane give bit-identical
  histories. Reassess multibody results whose hydro YAML did not list the
  bodies in `body1..bodyN` order. See
  [Hydrodynamic bodies and BEM numbering](../usage/EXAMPLE_WORKFLOWS.md#hydrodynamic-bodies-and-bem-numbering).

- **Requested hydrodynamics that could not be loaded.** If the hydro YAML
  named in the setup was missing, or its BEM file could not be read or set
  up, v1.1.0 logged a message, ran without hydrodynamics and exited 0. A
  floating body then fell freely: in the RM3 example, the float reached
  −1962 m after 20 s, compared with −1.47 m with hydrodynamics. v1.2.0 stops
  before the first step, names the file and exits with an error. Discard
  v1.1.0 results whose log reports "Hydro file not found" or "Failed to setup
  hydrodynamic forces". A case without a `hydro_file` still runs without
  hydrodynamics, as before. A hydro file that enables MoorDyn without naming
  a MoorDyn input file also stops.

- **Simulation duration and time step.** v1.1.0 found `end_time` and
  `time_step` by scanning the simulation file's text, separately from the
  YAML parser that configured the solver. It took the first key of that name
  at any depth and the leading number of its value. Where the two readings
  differed, the run's duration or step was not the one the file states: for
  example a quoted `end_time: "120"` ran for 40 s with a 0.04 s step. v1.2.0
  takes both values once from the parsed simulation file, and every part of
  the run (stepping, progress, hydrodynamic set-up, results file, campaign
  checks) uses them. An absent `end_time` still runs 40 s headless (a GUI run
  continues until stopped); an absent `time_step` uses the solver's initial
  step, 0.04 s, unless the file has an `integrator` solver block, which needs a
  time step (see below). Both defaults are logged, and the results file records how
  each value was obtained (`/inputs/simulation/time@dt_source` and
  `@duration_source`). `/inputs/simulation/time@duration` is the requested
  end time, an input: it does not show that the run completed
  or the simulated time it reached (see
  [RUNTIME_OUTPUT.md](RUNTIME_OUTPUT.md#inputssimulationtime-attributes)).
  None of the 49,193 simulation files checked for this
  release is affected. Reassess results whose simulation file quotes these
  values, or has another `end_time` or `time_step` key before the
  `simulation` entries.

- **Detailed output with decimation.** With `output.level: detailed` and
  `decimation` greater than 1, v1.1.0 recorded hydrodynamic force components
  at every step but the time base only at output steps. Writing the results
  then failed, leaving a partial file without hydrodynamic forces, PTO
  metrics or run metadata. v1.2.0 records every synchronized channel on the
  same output steps, and the file is complete. Each decimated channel equals
  the corresponding samples of the full-rate output. Output at decimation 1
  is unchanged.

- **Excitation ramp shape (`waves.ramp_type`).** v1.1.0 read `ramp_type` but
  did not use it: frequency-domain excitation always ramped with a half
  cosine and IRF convolution excitation always ramped linearly. v1.2.0 applies
  an explicit `linear` or `cosine` to the excitation of either method and to
  the nonlinear Froude-Krylov force. Without `ramp_type` each method keeps its
  default, and results are unchanged. Affected cases set `linear` with
  frequency-domain excitation, or `cosine` with IRF excitation. IRF excitation
  is the automatic choice for long-crested irregular seas, including
  `eta_file` imports. On RM3 (PTO energy at the end of the run):

  | Case | Ramp | v1.1.0 | v1.2.0 | Change |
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
  instead of 2.0. v1.2.0 computes the weights on the retained grid. The
  convolution changes by K(T)·Δτ/2 times the velocity at lag T, so the effect
  is small when the kernel has decayed by T. On RM3 (Δτ = 0.01 s, truncation at 10 s), PTO
  power changes by less than 1e-6 of its peak value and body positions by
  less than 1e-7 m. Zero or omitted `truncation_time` retains the full grid
  and its original quadrature weights.

- **Narrow directional spreading (cos-2s, `s` > 169).** Above `s` = 169,
  v1.1.0 replaced the cos-2s normalisation constant with an approximation
  twice its true value. The sea-state variance was therefore nearly doubled
  and wave heights increased by a factor of about √2. v1.2.0 evaluates the
  same normalisation for all `s`. On the Wigley spreading case with `s` = 200,
  the standard deviation of heave falls from 1.120 m to 0.792 m (factor
  0.707). Cases with `s` ≤ 169, including every shipped demo, are unchanged
  to the last bit. Reassess results from cases with `s` > 169.

- **Directional resolution (cos-2s with too few `n_theta` bins).** The
  directional bins carry a fraction Σ D(θ_j)·Δθ of each partition's variance,
  where D is the normalised cos-2s function evaluated at the midpoints θ_j of
  `n_theta` equal bins centred on the mean direction. The fraction is 1 only
  when the bins carry all of the spreading function's weight. v1.1.0 used the
  bins as given, so a coarse `n_theta` changed the sea's variance without a
  message: by +3.4% for `s` = 20 with 9 bins, and by up to 2.4% with the
  21 bins that `features/MHKiT_writer.py` wrote by default (`s` = 100).
  cos-2s with `n_theta` of 0 or 1 ran a long-crested sea. v1.2.0 stops such
  a case (see below). Reassess directional results whose `n_theta` is
  smaller than the value the error message names; cases that run in v1.2.0
  are unchanged. Conserving the variance does not mean that the directional
  distribution is resolved: a sum within tolerance can come from bins too
  coarse to represent the shape of a narrow lobe, so the angular resolution
  needed for a given result remains a modelling choice.
- **`features/MHKiT_writer.py` directional bins.** Without `--n_theta`, the
  writer now applies the same check to every partition it writes and uses
  21 bins, or the smallest number above 21 that passes, and prints the value
  and the reason. An explicit `--n_theta` is written as given; if it fails
  the check, the writer stops, names the smallest value that passes, and
  leaves the YAML unchanged. Files the writer produced with the default for
  `s` of 0.8 or less, or more than 45.7, stop in v1.2.0; rewrite them with
  this writer or set `n_theta` as the error message gives.

## Changes that can stop a previously running case

These inputs produce errors that name the file, parameter, body or dataset.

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
  ran in still water and `directon: 30` ran at 0°. Every line under
  `hydrodynamics:` is now read by exactly one setting or rejected, including a
  line placed under the wrong section or sub-block. The error gives the file,
  the line and the key path, and the keys accepted there when the line is under
  a known block. A file holds one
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
- Hydro YAML: a value that is not one complete finite number, integer or
  boolean, in every section and in the inline forms (`period: {values: [...]}`,
  `linspace`, `range`, partitions). v1.1.0 read the leading number and ignored
  the rest, so `height: 2,5` ran with 2 m, `seed: 4.2` with seed 4 and
  `n_omega: 512x` with 512, and it used the default for other text
  (`max_position: large`, `enabled: ture`). `inf` and `nan` were accepted as
  numbers: `ramp_duration: nan` selected the default ramp, and a `range` with
  `stop: inf` never finished. The error gives the file, the line and the
  value. An empty value still keeps the default. A `linspace` or `range` that
  would give more than 100,000 periods, or whose step is lost in rounding, also
  stops. An inclusive `range` whose `start` equals its `stop` now gives that
  one period; v1.1.0 read past an empty list and crashed. No shipped, test or example hydro file is affected.
- Hydro YAML: an `excitation.method`, `radiation.method` or
  `radiation.smoothing.type` that is not one of the listed names. v1.1.0 used
  a default method for an unrecognised name.
- Hydro YAML: `moordyn.enabled: true` without an `input_file` that names a
  file.
- Hydro YAML: a body entry without a name, or an empty `h5_file`.
- Hydro YAML: `include_radiation: false` or `include_excitation: false` on a
  body. v1.1.0 accepted both and ignored them; radiation and excitation were
  always included. Radiation couples all bodies through the BEM coefficients
  and cannot be switched off for one body. Remove the key. `true` is still
  accepted. The parser also recognises `yes`/`no` and `1`/`0` as booleans.
- Hydro YAML: a `waves.ramp_type` other than `linear` or `cosine` (v1.1.0
  ignored it).
- Directional spreading: cos-2s with `n_theta` of 0 or 1 (v1.1.0 ran a
  long-crested sea), or with bins whose weights do not sum to 1 within 1e-4,
  that is |Σ D(θ_j)·Δθ − 1| ≤ 1e-4: a variance error of 0.01% (an Hs error
  of 0.005%). This is about eight times smaller than the variance error of the
  default frequency discretisation (7.8e-4 to 4.9e-3) and far above
  round-off (about 1e-15). The message
  gives `s`, `n_theta`, the sum and the smallest `n_theta` that meets the
  tolerance. The weights are not rescaled. The check concerns the energy
  only; it does not show that the directional shape is resolved. Small and
  non-integer `s` converge slowly: `s` = 0.5 needs 65 bins and `s` = 1.5
  needs 11. No shipped or example case is affected.
- Simulation YAML: an `end_time` or `time_step` that is present but not a
  finite positive number; a `simulation.time_step` that differs from
  `simulation.integrator.time_step`; and no time step at all in a file with
  `contact_method` and an `integrator` block, which otherwise stops on an
  internal solver assertion that names neither file nor key.
- Excitation IRF convolution: fewer than two lags left after truncation, or
  a number of IRF headings in `excitation/impulse_response_fun/f` that differs
  from the number of `wave_dir` entries. With one lag, v1.1.0 applied no wave
  excitation (a single sample has zero trapezoid weight); with mismatched
  headings it used the first heading's kernel for every wave direction, and
  warned only when `wave_dir` had several entries. No shipped BEM file is
  affected.
- Campaigns, sea: `hs` and `tp` axes on a template whose sea they cannot
  change: still water, spectral partitions or an imported elevation record
  (`eta_file`), or a case without a hydro file. v1.1.0 ran every cell with the
  same forcing under different Hs and Tp labels. A seed axis on a sea without
  random phases (a regular wave), and a seed that is not an integer from 1 to
  2,147,483,647 (v1.1.0 labelled seed 0 as `S=0` but simulated the default
  seed 42).
- Campaigns, configuration: a `case.setup` that does not exist; several
  `*.setup.yaml` files in the case directory without `case.setup` (a
  `model.setup.yaml` is preferred over the others, as before); several `*.model.yaml`,
  `*.simulation.yaml` or `*.hydro.yaml` files that the setup does not choose
  between; an axis that is not a list, a number or a `linspace` with exactly
  `start`, `stop` and `num`, with `num` at least 1 (v1.1.0 ran the
  template's value for an axis in another form, and one cell at `start` for a
  `num` of 0 or below, without a message); a value repeated on an axis; and
  axis values so close that two cells would share a directory name (six
  significant digits). v1.1.0 ignored
  `case.setup` whenever it found a setup file itself, and chose among several
  files by directory order. No shipped campaign is affected; none of the 46
  campaign files checked for this release resolves differently.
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
- External modules: a reply that is not valid as described under
  [External modules](#external-modules).

## Other fixes

- The divergence guard's position limit (`hydrodynamics.divergence.max_position`,
  default 200 m) is now the displacement of each body from its position at
  the start of the run. v1.1.0 measured the distance from the global origin,
  so a body placed more than 200 m from the origin (a long raft, a spaced
  array, a model in site coordinates) stopped the run at the first step with
  "Simulation divergence detected", and a slow drift could stop a run for a
  body that started near the limit. A body that starts at the origin is
  judged as before. A run can now stop where v1.1.0 continued only if a body
  moves more than the limit while staying within it of the origin. The
  message names the limit exceeded and the setting that changes it.
- The C++ demo programs for the sphere, OSWEC, RM3, 5SA and F3OF stop with
  exit code 2 and a message on standard error when the divergence guard
  trips. A tripped guard zeroes the hydrodynamic forces, and these demos
  kept stepping, so the bodies fell freely for the rest of the run.
  `run_seastack` and the trimaran demos already stopped.
- The `5sa/irregular_waves` demo now starts its waves with a 60 s ramp and
  runs its full 600 s. As shipped in v1.1.0 it had no ramp: the unmoored
  raft drifted 38 m in surge, its last segment (which starts 162 m from the
  origin) reached 200 m from the origin, and the divergence guard stopped
  the run at 568 s with exit code 2. With the ramp the net surge drift over
  600 s is 0.05 m.
  The demo's results differ from v1.1.0 throughout, because the sea builds
  up over the first 60 s. See the known issue on unmoored bodies below.
- Campaigns: failed cells retain their status and have no reported power.
  A missing or unreadable hydro template stops the campaign. A campaign file
  in the base case directory (`case: .`) now finds the model's geometry.
- The force callback no longer depends on the Chrono body names; it uses the
  BEM body order.
- State-space radiation reports its fit. The start-up log gives the number
  of kernels fitted, the number classified as zero, the number without a
  retained model, the number that keep fewer states than were fitted, the
  fitted-model R² range and the kernel with the lowest R². The fitted-model
  R² describes each kernel's fitted model before unstable and unpaired modes
  are removed. A warning names each kernel that loses modes, with the fitted
  and retained state counts and the R² of the retained model, which is the
  model simulated (when no state is retained, the warning gives the
  fitted-model R² and says that there is no retained model); each kernel whose fitted-model R² is below `r2_threshold`;
  and each non-zero kernel without a retained model, whose term is omitted as
  in v1.1.0. The fitted models and results are unchanged. `r2_threshold` sets
  only which fits are reported: the fitter keeps the best fit up to
  `max_order`, as before.
- Results files: the `*.sha256` attributes under `/meta/config` are now
  SHA-256 digests of the exact bytes stored beside them, marked by
  `digest_algorithm = SHA-256`. An input file containing NUL bytes (for
  example UTF-16 text) is not stored; a `status` attribute says so. Earlier files hold a non-cryptographic
  fingerprint under the same names; [RUNTIME_OUTPUT.md](RUNTIME_OUTPUT.md)
  shows how to recompute it. The hydro and setup YAML are now embedded as well
  as the model and simulation YAML, also in every campaign cell (serial or
  parallel) whose base case has a setup file; for a campaign cell the hydro
  text is marked as the template.
  `/inputs/simulation/waves` now records `H`, `T` or `Hs`, `Tp`, the seed and
  the wave direction actually used, or states why a value does not apply.
  v1.1.0 wrote 0 for the height and period of every run. The results schema
  version is 1.2; [RUNTIME_OUTPUT.md](RUNTIME_OUTPUT.md) lists the changes
  from 1.1.
- Version identity: `--version`, `--doctor`, the log file and the results
  file report the full version, including a pre-release suffix such as
  `-rc.1`. The log file header reported `unknown` in v1.1.0.

## External modules

- External PTO configuration now preserves double precision, quoted strings,
  lists and nested maps. Reassess calculations whose coefficients were rounded
  by v1.1.0. A failed exchange ends the session; non-finite force and torque
  replies are errors. Controller set-point holds retain their existing meaning.
- Every reply is checked once, before any member is read. It must be exactly
  one JSON object, with nothing after it; each top-level member value must be
  one complete JSON value followed by `,` or `}`; no top-level name may
  repeat; bare numbers must follow the JSON grammar (`0x10`, `+5`, `.5` and
  `nan` are rejected); and `status`, `message`, `log`, `out`, `protocol` and
  `n_states` must have their documented types. `NaN`, `Infinity` and
  `-Infinity` in `out` are accepted only as a controller's hold value in an
  `evaluate` reply. For a force or torque, and in the `out` of any other
  reply, they are errors, as they are as the value of any other top-level
  member. Nested values that SEA-Stack does not read are not checked for them. Strings must use only JSON escapes. `name` and `version` are informational and
  keep their defaults when they are not strings. v1.1.0 took the first field
  of a name anywhere in the reply, so an error reply carrying `"status": "ok"`
  and `out` in nested diagnostics was accepted as a force, and it read the
  leading number of a malformed value. Any violation ends the session and the
  run with a non-zero exit, and an error status never yields outputs.
  Replies in the documented format, including those of the shipped Python
  helper, are read as before. See
  [EXTERNAL_FORCE_MODULES.md](../extending/EXTERNAL_FORCE_MODULES.md#what-sea-stack-checks-in-a-reply)
  for what the checks do not cover.
- External modules may omit `protocol` from a v1 initialization reply.
  When present, it must be the integer `1`. A duplicate or malformed field,
  or an unsupported version, stops initialization.
- Shutdown: a module must finish its work before it replies to `shutdown`.
  A shutdown reply that is missing, malformed or not `"ok"` makes the run exit
  with an error (the results are already written); v1.1.0 ignored it. On Linux
  and macOS, after an `"ok"` reply SEA-Stack sends `SIGTERM` to the module's
  process group, waits up to one second, then sends `SIGKILL`; on error and
  timeout paths the module is killed at once. Windows ends the process tree
  immediately, as before.

## Power matrices (campaigns)

- The base case's files are resolved once. An explicit `case.setup` takes
  precedence over a setup file found in the case directory; the setup used is
  logged, recorded in the summary and, when there is one, embedded in every
  cell.
- A cell is identified by its position on the axes, which every result,
  serial or parallel, must report back. A parallel campaign launches workers
  directly and reads each result from the current attempt. Cell directories
  keep the readable v1.1.0 names, such as `Hs=2.3_Tp=8_Dir=0_S=1`; for an
  irregular sea the seed in a name is the seed simulated.
- The summary (version 2) records each cell's state (ok, excluded by the
  steepness filter, or failed) and the counts of each. The matrix is complete
  when every cell that was not excluded is ok. Annual energy is written only
  when every scatter row with positive probability is matched by exactly one
  ok cell (the nearest row within 1e-3 in Hs and Tp); otherwise the summary
  says why, and how much of the probability was covered. Extra cells outside
  the diagram, ok or failed, do not invalidate the sum (a failed cell still
  makes the matrix incomplete), and the supplied probabilities are not
  rescaled. The summary's last attribute
  marks the file complete; a summary without it is partial. Summaries left by
  an earlier campaign in the same output directory, and the directories of
  this campaign's cells, are removed before the cells run. See [RUNTIME_OUTPUT.md](RUNTIME_OUTPUT.md#campaign-summary-power_matrix_summaryh5).
- Results files are closed when they are written. v1.1.0 left every results
  file it wrote open until the program exited, because an HDF5 group
  reference was never released. A serial campaign therefore held one more
  open file for each finished cell. When the operating system's limit on open
  files was reached (256 by default on macOS, typically 1024 on Linux), later
  cells failed with a misleading "bad file" message for the simulation YAML
  and the campaign ended without a summary. On Windows the metrics-only file
  of each cell could not be deleted and remained in the temporary directory
  (`seastack_metrics_*`). Results written were not affected.
- The finer 5SA example has 56 cells and 34 positive scatter rows. Every
  row has a distinct grid match below the steepness limit. Its weighted
  energy covers the supplied probability mass of 0.885; no contribution
  is estimated for the remaining 0.115.

## Testing

- Every comparison test (deterministic regression, the packaged demo
  runner, method comparisons and verification against other codes) decides
  its verdict through one module. A verdict of PASS or WARN needs at least
  one executed comparison, every required reference, result and signal,
  finite non-empty histories with increasing time, and finite metrics; a
  missing input is a failure, not a skip. The verdict is written before any
  plot, and a plotting error does not change it. Deterministic regression
  compares the reference's samples at the same times, without interpolation.
  Comparisons that resample (method comparisons, verification, RAO
  extraction) do so on a declared window or grid that both histories must
  cover. CTest controls on synthetic data show each family failing for a
  truncated or one-sample history, a non-finite value, a missing reference or
  result, no comparison, and a missing or extra signal.
- The packaged demo runner (`run_tests.py`) clears each case's outputs before
  it runs (and fails if it cannot), requires exactly one results file and a
  reference (`expected/baseline.h5`, or the only `*.h5` in `expected/`), and
  fails a case without a setup, a reference, the same signals as the
  reference, or at least two samples per signal. `--update-baseline` writes
  the reference and reports the case as not compared. The default limit on
  the RMS relative error is 1e-4 (v1.1.0: 0.02, which a change of 1% in a
  signal passed); `--tol` sets another. The Windows and Linux release builds
  differ from the packaged references by at most 8e-7.
  v1.1.0 compared a run with itself when the reference was missing, skipped
  missing signals or fell back to a different signal, and interpolated the
  run onto the reference times. The RM3 mooring check of fairlead tension read
  MoorDyn's output file from the current run (and looked for it in the wrong
  folder, so it was never compared). It is replaced by line 4 maximum tension
  read from the reference results file.
- The `rm3/mooring` packaged reference was regenerated with the cosine ramp
  that the case requests (see the excitation ramp correction above and the
  case's `expected/BASELINE.txt`). It is a deterministic regression reference,
  not an independent validation of the surge response. The comparison
  tolerance is unchanged.
- Duplicate regression sweeps were removed. CTest labels select test suites
  exactly, and every test has a time limit.
- New tests cover body association, the complete-body-set check, BEM dataset
  validation, decimated detailed output, failure handling in single runs and
  campaigns, the hydraulic motor efficiency definitions, and an
  energy-balance check of the hydraulic PTO. Further tests cover the ramp
  shapes and how they are applied by each excitation method, truncated RIRF
  quadrature, cos-2s normalisation, variance and directional resolution,
  state-space fit reporting, the validation of the hydrodynamic settings
  above, simulation timing, external reply validation and shutdown, campaign
  configuration and attribution, the comparison contract, and the provenance
  recorded in results files.

## Compatibility

**Inputs that now stop.** See [Changes that can stop a previously running
case](#changes-that-can-stop-a-previously-running-case). Each message names
the setting, and the file for hydro and simulation YAML; correct the input
rather than the code.

**Results-affecting corrections.** See
[Results-affecting corrections](#results-affecting-corrections) for the
conditions under which earlier results should be reassessed.

**Output-format changes.**
- Results files use schema 1.2 (`/meta@schema_version`): SHA-256 input
  digests; wave summary values absent (with a `_status`) rather than 0;
  `/inputs/simulation/time@dt_source` and `@duration_source`;
  `/inputs/simulation/waves@direction`; embedded hydro and setup YAML. Readers
  of 1.1 files are unaffected; the transition is in
  [RUNTIME_OUTPUT.md](RUNTIME_OUTPUT.md).
- Campaign summaries are version 2: cell states and counts,
  `matrix_complete`, `aep_status` and its reason, cell positions
  (`/cells/*_index`), the setup used and `file_complete`. `/aep` is absent
  unless the scatter coverage is complete. Status code 1 now means excluded.

**C++ behaviour changes.** Code linked against the SEA-Stack libraries must be
rebuilt: the libraries are static and their layout changes between releases.
- Members new in this release are last in their structures
  (`HydroSystemConfig::excitation_ramp_shape`; the provenance, timing and
  wave-status members of `SimulationExporter::Options`), so v1.1.0 code that
  initialises them positionally still compiles with the same meaning.
- `SimulationExporter::Options` wave summary values (`scenario_H`,
  `scenario_T`, `scenario_Hs`, `scenario_Tp`, `scenario_direction_deg`)
  default to NaN, meaning "not known"; a caller that leaves them unset gets a
  `_status` attribute instead of 0. `WaveSettings::ramp_type` defaults to
  empty, meaning each excitation method's default.
- `HydraulicMotor::ComputeFlow` returns `D*omega/vol_efficiency` (see the
  motor correction). The hydraulic PTO components and
  `RadiationStateSpaceFitter` throw `std::invalid_argument` for parameters
  outside their valid ranges.
- `ComponentSampler::Build` throws `std::invalid_argument` for inadequate
  directional resolution, and `ReadHydroYAML` and the hydro set-up call
  `ValidateHydroConfig`, which throws for the settings listed above.
- `DivergenceLimits::max_position_m` (Chrono adapter) is a displacement from
  each body's position at the first force evaluation, not a distance from
  the origin (see Other fixes).
- `IpcExternalForceModel::Shutdown` throws `std::runtime_error`, after
  closing the session, for a missing, malformed or non-"ok" reply;
  `ExternalPtoModel::Shutdown` and `ExternalForceComponent::Shutdown` pass it
  on. The destructors still do not throw.
- `seastack::external::protocol` adds `Reply` and `ParseReply`; the existing
  reply functions apply the same checks. `windows_argv.h`, installed by the
  1.1.1 release candidates, is internal and no longer installed.

**External-protocol changes.** The protocol version is still 1. Replies are
checked as described under [External modules](#external-modules), including
the reply to `shutdown`, and modules must finish their work before replying
to it.

**Checklist for users moving from v1.1.0.**
1. Run each case once with v1.2.0 and correct any input that now stops.
2. Check the results-affecting corrections against your cases, in particular
   native hydraulic PTOs with `vol_efficiency < 1`, multibody hydro files not
   in `body1..bodyN` order, explicit `ramp_type`, cos-2s with `s` > 169 or few
   `n_theta` bins, and quoted or repeated `end_time` and `time_step`.
3. Update readers of results files and campaign summaries for schema 1.2 and
   summary version 2; take campaign completeness from `matrix_complete` and
   `file_complete`, and AEP only from a present `/aep`.
4. Rebuild C++ code against the new libraries.
5. For external modules, check that replies follow the documented format and
   that work finishes before the `shutdown` reply.

## Known issues and limitations

- **External replies.** The checks above do not match a reply to its
  request (a module that sends an extra frame makes every later reply one
  step stale), do not authenticate the process that connects, and check
  nested values only for balanced brackets and well-formed strings. Only the
  top-level `message` of an error reply is shown.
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
  (fitted-model R² = 0.912).
- **Unmoored bodies drift after an abrupt start.** A body with no mooring or
  other surge restraint keeps the surge velocity it gains when waves start
  without a ramp: the linear model has no surge restoring, no mean drift
  force and almost no damping at zero frequency. The drift is a start-up
  artefact, not a physical drift; use a wave ramp (`waves.ramp_duration`)
  for unmoored cases. A body that drifts more than the divergence guard's
  `max_position` (200 m by default) from its starting position stops the
  run with exit code 2.
- **Campaign YAML keys.** Keys of the campaign file other than the documented
  ones are ignored without a message: a misspelt `headings:` axis runs the
  template's direction.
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
  v1.2.0.
- **MATLAB external modules.** The MATLAB helper
  (`libs/external/matlab/seastack_external.m`) was not run with MATLAB for
  this release. The protocol checks were tested with the Python helper and
  with host-side protocol tests, which do not exercise MATLAB.
- **Chrono builds require HydroIO.** A build with `SEASTACK_ENABLE_CHRONO=ON`
  and `SEASTACK_ENABLE_HYDRO_IO=OFF` does not compile, as in v1.1.0. Builds
  without Chrono can omit HydroIO.
- The known issues listed in the v1.1.0 notes that are not addressed above
  still apply.
