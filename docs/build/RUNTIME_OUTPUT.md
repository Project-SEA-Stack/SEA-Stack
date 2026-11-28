# Runtime output layout and HDF5 exports

This describes **outputs created when you run** SEA-Stack tools—not the CPack ZIP layout (see [PACKAGE_LAYOUT.md](PACKAGE_LAYOUT.md)).

## `run_seastack` (YAML-driven)

- Working directory is usually the case folder (e.g. `demos\5sa\bimodal`) or the repo/build output directory during development.
- Output directory and filenames come from the case YAML (simulation / export settings). Typical patterns include `results.<wave_type>.h5` under a per-run or per-case folder.
- For exact keys and defaults, see the case YAML files under `data/demos/run_seastack/` and application code in `apps/seastack/`.

## C++ demos (`demo_*`)

Demos use a compile-time `RESULTS_DIR_NAME` and write under a results subdirectory for that demo group; see `demos/CMakeLists.txt` and each `demo_*.cpp` for paths.

## Simulation export HDF5 schema (Chrono adapter)

Time-domain runs that export through the Chrono adapter use an HDF5 file with a **schema version** attribute (see `simulation_export.cpp` in `adapters/chrono`).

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
including any pre-release suffix (for example `1.1.1-rc.1`). Files from v1.1.0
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

### `/inputs/simulation/waves` summary attributes

The group describes the sea at t = 0 (`changed_during_run` flags later changes).
Attribute `type` is the wave type from the hydro file. Summary values are written
only when they apply and are known:

| Wave type | Attributes |
| --- | --- |
| `regular` | `H` [m], `T` [s] |
| `irregular`, single spectrum | `Hs` [m], `Tp` [s], `seed`, `seed_source` (`input`, or `default` when the hydro file sets no positive seed) |
| `irregular`, spectral `partitions` | `seed`, `seed_source`; `Hs_status` and `Tp_status` are `not_applicable: ...` (see each partition in `hydro_yaml`) |
| any wave type with an imported elevation (`eta_file`) | `H_status`/`T_status` (regular) or `Hs_status`/`Tp_status` and `seed_status` (irregular) are `not_applicable: ...` |

A value that should apply but is not known is replaced by `<name>_status` =
`unknown`; no value is reported as zero. Files written before v1.1.1 report
`H`, `T`, `Hs` and `Tp` as 0 for every run and usually omit the seed; read those
values from `hydro_yaml` or the original input files instead. The wave components
used by the run are in `/inputs/simulation/waves/components` in all versions.

Units, sign conventions, and dataset names are defined in code; treat the exporter implementation as the source of truth when extending the schema.

## BEMIO / HydroIO inputs

Hydrodynamic **input** HDF5 files (BEMIO-style layout) are documented by the WEC-Sim/BEMIO ecosystem. SEA-Stack HydroIO reads that layout via `libs/hydro_io`; this is separate from the simulation **export** schema above.
