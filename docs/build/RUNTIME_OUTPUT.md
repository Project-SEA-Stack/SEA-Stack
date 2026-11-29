# Runtime output layout and HDF5 exports

This describes **outputs created when you run** SEA-Stack tools—not the CPack ZIP layout (see [PACKAGE_LAYOUT.md](PACKAGE_LAYOUT.md)).

## `run_seastack` (YAML-driven)

- Working directory is usually the case folder (e.g. `demos\5sa\bimodal`) or the repo/build output directory during development.
- Output directory and filenames come from the case YAML (simulation / export settings). Typical patterns include `results.<wave_type>.h5` under a per-run or per-case folder.
- For exact keys and defaults, see the case YAML files under `data/demos/run_seastack/` and application code in `apps/seastack/`.

## C++ demos (`demo_*`)

Demos use a compile-time `RESULTS_DIR_NAME` and write under a results subdirectory for that demo group; see `demos/CMakeLists.txt` and each `demo_*.cpp` for paths.

## Simulation export HDF5 schema (Chrono adapter)

Time-domain runs that export through the Chrono adapter use an HDF5 file with a **schema version** attribute, `/meta@schema_version` (see `simulation_export.cpp` in `adapters/chrono`).

| `schema_version` | Written by | Changes |
| --- | --- | --- |
| `1.1` | v1.1.0 and the 1.1.1 release candidates | `/visualization`, `/results/mooring`. In v1.1.0 files the `*.sha256` attributes are a non-cryptographic fingerprint and wave summary values are 0 when not applicable; in release-candidate files they are SHA-256 and absent. The version does not distinguish the two. |
| `1.2` | v1.2.0 | `*.sha256` are SHA-256 (`/meta/config@digest_algorithm`); wave summary values are absent, with a `_status`, when they do not apply; `/meta/config/hydro_yaml` and `setup_yaml` are embedded (also for campaign cells); `/inputs/simulation/time@dt_source` and `@duration_source`; `/inputs/simulation/waves@direction`. Datasets and their meanings are otherwise unchanged. |

A reader that handles 1.1 files reads 1.2 files unchanged; the additions are
attributes. Check `digest_algorithm` rather than the schema version to decide
how to verify a digest.

Top-level groups (high level):

- `/inputs` — model and simulation inputs (joints, PTO, environment, waves, etc.)
- `/results` — time histories (bodies, PTOs, joints, hydro components)
- `/meta` — run metadata (`system`, `config`, `run`)
- `/diagnostics` — optional diagnostics (e.g. radiation)
- `/visualization` — visual scene and per-sample display data for `run_seastack --replay`: body shapes and
  input pose, TSDA cable endpoints, and hydrodynamic loads by component (`forces`, float32). Visual only.
- `/events` — parameter changes applied while running (GUI or `--schedule`); see
  [docs/usage/GUI.md](../usage/GUI.md#changing-parameters-while-the-model-runs)

### `/meta/run` timing attributes

All times are wall-clock seconds.

| Attribute | Meaning |
| --- | --- |
| `wall_time_s` | Total elapsed time for the run, from start-up to the end of the time loop. Includes setup, GUI pauses and idle time after `end_time`. |
| `setup_wall_time_s` | Time before the time loop starts (model load, hydro set-up, viewer start-up). |
| `active_wall_time_s` | Headless: time spent stepping; use this for compute speed (simulated time / `active_wall_time_s`). GUI: time the simulation was playing, which includes drawing and the wait that paces it to the chosen speed, so it is not a measure of compute speed. |
| `paused_wall_time_s` | Time inside the time loop that was not stepping: GUI paused, waiting for Play, or idle after `end_time`. About zero for headless runs. |
| `mode` | `interactive` (GUI) or `headless` (`--nogui`). |

Headless `active_wall_time_s` includes HDF5 recording done during stepping. The console "Simulation speed" uses `active_wall_time_s`; for compute speed, time a `--nogui` run.

### `/meta` identity and `/meta/config` input files

`/meta@build_version` is the full version of the program that wrote the file,
including any pre-release suffix (for example `1.2.0-rc.1`). Files from v1.1.0
and earlier hold only the numeric version.

`/meta/config` keeps the text of the input files that configured the run, each as
a UTF-8 string dataset with the exact bytes of the file (no newline conversion):

| Dataset | Written when | Notes |
| --- | --- | --- |
| `setup_yaml` | the case was run from a setup file | Attributes `source_path`, `bytes`, `sha256` |
| `model_yaml` | the model file could be read | Attributes `model_yaml.source_path`, `.bytes`, `.sha256` |
| `simulation_yaml` | the simulation file could be read | Attributes `simulation_yaml.source_path`, `.bytes`, `.sha256` |
| `hydro_yaml` | the run has a hydro file | Attributes `hydro_yaml.source_path`, `.bytes`, `.sha256`, `.role` |

`hydro_yaml.role` starts with `input` when the hydrodynamic settings were read from
this text unchanged. A campaign cell records its template file instead, with `role`
starting `template` and naming the wave settings the cell replaced; the simulated
sea is then the one in `/inputs/simulation/waves`.

HDF5 strings end at the first NUL byte, so a file containing NUL bytes (for
example UTF-16 text) is not stored: its dataset is absent, `<name>.status` (or
`status` for the setup file) starts with `not_embedded`, and no digest is
written for it.

**Digests.** `/meta/config@digest_algorithm` is `SHA-256`. Each `*.sha256`
attribute, and the setup file's `sha256`, is the SHA-256 of the bytes of the
matching dataset, so it can be checked with standard tools, for example in Python:
`hashlib.sha256(f["meta/config/model_yaml"][()]).hexdigest()` (h5py 3 returns
the string as bytes; encode a `str` as UTF-8 first). The digests cover
these YAML files only, not the BEM, mesh, mooring or elevation files they refer to.

**Files written before v1.1.1** have no `digest_algorithm` attribute, no
`hydro_yaml` and no `setup_yaml`. Their `*.sha256` attributes are not SHA-256: they
are a 64-hex-digit non-cryptographic fingerprint of the embedded text. The text
itself is the reference. The fingerprint can be recomputed to check that the text
is unchanged:

```python
def legacy_fingerprint(data: bytes) -> str:
    """The '*.sha256' value written by SEA-Stack v1.1.0 and earlier."""
    mask = (1 << 64) - 1
    acc = [0x1234567890ABCDEF, 0x0FEDCBA098765432, 0xA5A5A5A5A5A5A5A5, 0x5A5A5A5A5A5A5A5A]
    for i, byte in enumerate(data):
        j = i % 4
        acc[j] = (acc[j] * 1315423911 + byte + ((acc[(i + 1) % 4] << 7) & mask)
                  + (acc[(i + 2) % 4] >> 3)) & mask
    return "".join(f"{a:016x}" for a in acc)
```

### `/inputs/simulation/time` attributes

`dt` [s] is the time step and `duration` [s] the requested end time, both from
the parsed simulation file; the run stops at the first step at or after
`duration`, so it can end up to one step later. `duration` records what was
requested: it does not show that the run completed or how far it got. The
simulated time reached is `/meta/run@time_final_s`; with decimated output the
time history's last value can be earlier. `dt_source` and `duration_source` (from v1.2.0) say how each was
obtained: `simulation file`, or the default used when the key is absent (the
Chrono system's initial step, 0.04 s, when the file has no `integrator` solver
block; 40 s for a headless run).
A GUI run without `end_time` runs until stopped and records a duration of 0
with `duration_source` saying so.

### `/inputs/simulation/waves` summary attributes

The group describes the sea at t = 0 (`changed_during_run` flags later changes).
Attribute `type` is the wave type from the hydro file. Summary values are written
only when they apply and are known:

| Wave type | Attributes |
| --- | --- |
| `regular` | `H` [m], `T` [s], `direction` [deg] |
| `irregular`, single spectrum | `Hs` [m], `Tp` [s], `seed`, `seed_source` (`input`, or `default` when the hydro file sets no positive seed), `direction` [deg] |
| `irregular`, spectral `partitions` | `seed`, `seed_source`; `Hs_status`, `Tp_status` and `direction_status` are `not_applicable: ...` (see each partition in `hydro_yaml`) |
| any wave type with an imported elevation (`eta_file`) | `H_status`/`T_status` (regular) or `Hs_status`/`Tp_status` and `seed_status` (irregular) are `not_applicable: ...`; `direction` [deg] is the direction of every imported component |

`direction` is `waves.direction`, the propagation direction counter-clockwise
from +x, with `direction.units` (`deg`) and `direction.convention`. It is written
from v1.2.0; earlier files do not record it.

A value that should apply but is not known is replaced by `<name>_status` =
`unknown`; no value is reported as zero. Files written before v1.1.1 report
`H`, `T`, `Hs` and `Tp` as 0 for every run and usually omit the seed; read those
values from `hydro_yaml` or the original input files instead. The wave components
used by the run are in `/inputs/simulation/waves/components` in all versions.

Units, sign conventions, and dataset names are defined in code; treat the exporter implementation as the source of truth when extending the schema.

## Campaign summary (`power_matrix_summary.h5`)

`run_seastack --campaign` writes `power_matrix_summary.h5` (and, with
`output.csv: true`, `power_matrix_summary.csv`) in the campaign's output
directory, and one subdirectory per cell. This section describes summary
version 2 (`/meta@version` = `"2"`, from v1.2.0).

### Base case

The base case's files are resolved once, before any cell runs. An explicit
`case.setup` (relative to `case.directory`) takes precedence and must exist.
Otherwise the setup is `model.setup.yaml` if present (it is preferred over
other setup files), else the only `*.setup.yaml` in the case directory; several
`*.setup.yaml` files without `model.setup.yaml` stop the campaign. Model, simulation and hydro
files that the setup does not name are the only `*.model.yaml`,
`*.simulation.yaml` and `*.hydro.yaml` in the case directory; several candidates
stop the campaign. `/meta@setup_file` and `@setup_source` record the result.
When the base case has a setup file, every cell, serial or parallel, embeds
its text and digest in `/meta/config/setup_yaml`, as a single run does.

### Cells

A cell's identity is its zero-based position on the hs, tp, heading and seed
axes, recorded in `/cells/hs_index`, `tp_index`, `heading_index` and
`seed_index`. A result that reports another position is a failed cell. The
cell's directory is named with six significant digits, for example
`Hs=2.3_Tp=8_Dir=0_S=1`. A campaign in which two cells would share a name, or an
axis repeats a value, stops before any cell runs.

For an irregular sea, the seed in a cell's name is the seed it simulates (`/inputs/simulation/waves@seed`
in the cell's results). A seed axis needs a single irregular spectrum (a sea
with random phases) and integer seeds from 1 to 2,147,483,647. Without a seed axis the seed
follows the template's `waves.seed`: a positive seed is used as given, a seed of 0
selects the wave model's default, 42, and an unset or negative seed gives 1.
`/meta@seed_source` says which.

**Cell states** (`/cells/status`):

| Code | State | Meaning |
| --- | --- | --- |
| 0 | ok | The cell ran and its metrics are valid. |
| 1 | excluded | Intentionally not run: the steepness filter (`/cells/skip_reason`). |
| 2 | failed | The cell did not run to completion, or its result could not be used (`/cells/skip_reason`). |

`/meta@cells_total`, `cells_ok`, `cells_excluded` and `cells_failed` count them.
The **matrix is complete** (`/meta@matrix_complete` = `"true"`) when every cell
that was not excluded is ok.

### AEP

With a scatter table, the AEP is `8766 h × Σ (probability × mean_absorbed_power_W)`
over the scatter rows. It is computed only when the **coverage is complete**:
every row with positive probability is matched by exactly one ok cell. A cell
is matched to the nearest scatter row by Euclidean distance in (Hs [m],
Tp [s]), if that distance is at most 1e-3; a cell equidistant from two rows,
or two ok cells matched to one row, make the coverage incomplete. A failed or
excluded cell that matches no positive row does not affect the AEP (but makes
the matrix incomplete if it failed). `/meta@aep_status` is `complete`, `unavailable` (with
`aep_reason`) or `not_requested`; `aep_probability_covered` and
`aep_probability_positive` give the matched and total positive probability. The
`/aep` group, with `annual_energy_Wh`, is written only when the coverage is
complete. The probabilities are not renormalised.

### Completeness of the file

`/meta@file_complete` = `"true"` is written last, after every other group and a
checked flush. A summary without it is partial (an interrupted write). Summaries
left in the output directory by an earlier campaign are removed before the cells
run, so a file without the marker belongs to the current campaign. The
directories of the current campaign's cells are also removed before the cells
run, so a result in one of them is from this campaign. Directories of cells
outside the current grid (from an earlier campaign with other axis values) are
left in place; the summary lists the current campaign's cells. The CSV
is written under a temporary name and renamed when complete.

### Changes from summary version 1 (v1.1.0)

| Version 1 | Version 2 |
| --- | --- |
| `/meta@version` = `"1"` | `/meta@version` = `"2"` |
| Cell directories named with 17 significant digits in 1.1.1 release candidates (`Hs=2.2999999999999998_...`) | Six significant digits, as in v1.1.0 (`Hs=2.3_...`); colliding names stop the campaign |
| Status code 1 described as `skipped_invalid` | Code 1 is `excluded` (same value) |
| `/meta@complete` in 1.1.1 release candidates only | Replaced by `matrix_complete`, the cell counts and `file_complete` |
| `/aep` written when coverage was complete, with no reason otherwise | Unchanged, plus `/meta@aep_status`, `aep_reason` and the probability covered |
| Cells did not embed the setup file | Every cell embeds `/meta/config/setup_yaml` when the base case has a setup file |
| No cell positions | `/cells/*_index` |

## BEMIO / HydroIO inputs

Hydrodynamic **input** HDF5 files (BEMIO-style layout) are documented by the WEC-Sim/BEMIO ecosystem. SEA-Stack HydroIO reads that layout via `libs/hydro_io`; this is separate from the simulation **export** schema above.
