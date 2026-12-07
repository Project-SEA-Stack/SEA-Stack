# oswec_rao_sweep: WEC-Sim reference

Reference for the OSWEC pitch RAO sweep (16 wave periods, 4 to 24 s, PTO damping 0). The verification test
(`oswec_rao_sweep`) reads `normalized/wecsim/pitch_rao.txt`, which `normalize.py` builds from `raw/RAO_dat.xlsx`.

## Current reference (7 December 2026)

Regenerated with WEC-Sim 7.1.0 because the 2023 file could not be reproduced (see below).

| item | value |
|---|---|
| tool | WEC-Sim v7.1.0-3-g0753b2e (release 7.1.0 plus 3 commits), commit `0753b2e47f2457c078751dcfe5d251d1767b80ab` |
| run date | 2026-12-07T15:53:05+00:00 (MATLAB R2026b, headless) |
| wave type | regularCIC (regular waves, convolution integral), cicEndTime 30 s (the whole IRF in the h5) |
| solver, step | ode4 (fixed step), dt = 0.03 s |
| ramp | none (0 s) |
| run length | 2500.02 s (83334 steps), pitch sampled every 0.03 s |
| wave height | 0.02 m (amplitude 0.01 m, as in the SEA-Stack test) |
| model | WEC-Sim OSWEC example: flap mass 127000 kg, inertia 1.85e6 kg m^2, fixed base, PTO at z = -8.9 m, PTO damping 0 and stiffness 0 |
| hydrodynamic data | SEA-Stack's own `oswec.h5` (`data/demos/run_seastack/oswec/assets/hydroData/oswec.h5`), sha256 `abab25a34e582fab39a3b121fd8fdfb48e037c155f9aaee45659599f7d39f5bf` |
| extraction | single-frequency DFT at the wave frequency over the last half of each record, mean removed (`tests/verification/utilities/rao_extraction.py`, `steady_state_fraction=0.5`); the stationarity check passed at all 16 periods |
| `raw/RAO_dat.xlsx` | sha256 `5176607baf144c999a3fd8908ffca6f7012ecec3ec5124423df34f62a7fa241a`; columns Wave Period (s), Pitch (pitch amplitude, rad), RAO (= Pitch / wave height), Wave height (m) |
| generator | `generator/generate_wecsim_reference.py` with `generator/os_sweep.m` and `generator/wecSimInputFile.m` |

`raw/GENERATION.json` holds the same settings in machine-readable form, the sha256 of each pitch record and the
amplitude at each period. The pitch records themselves (16 files, 2 MB each) are not kept in the repository.

To regenerate: run `generate_wecsim_reference.py run ...` (needs MATLAB with WEC-Sim on the path), then
`generate_wecsim_reference.py extract ...`, then `python normalize.py`. The commands are in the script's docstring.

Check against SEA-Stack with the v1.3 defaults (7 December 2026, WSL): `oswec_rao_sweep` reports max_rel_err 1.3 %,
mean 0.4 %, PASS. The maximum is at T = 19.5 s and comes from the extraction window: the SEA-Stack test runs 1000 s
without a ramp (the free resonance mode has not decayed), the reference uses the last half of 2500 s. Run with the same
window the two codes agree within 0.4 % at all 16 periods (steady-state, last half of 2500 s to 5000 s: within 0.5 %).
WEC-Sim at dt = 0.03 is converged: at T = 19, 19.25 and 19.5 s the steady RAO changes by less than 0.4 % between
dt = 0.1 and dt = 0.0075 s.

## Previous reference (2023, superseded)

`raw/legacy_2023/RAO_dat.xlsx` is an Excel file created by Dave Ogden on 26 May 2023 (sheet `PTO_damping=0.0`, columns
Wave Period (s), Pitch, RAO). The WEC-Sim version, time step, solver, ramp, run length and extraction method were not
recorded, and WEC-Sim 7.1.0 could not reproduce it with any of the set-ups tried (about 12 to 18 % different near the
resonance at T = 19 to 19.5 s; within about 1.4 % elsewhere). It is kept for provenance only and is not read by
`normalize.py`. The 2023 curve looks like the converged curve shifted to a resonance about 0.4 % lower in frequency
(an inference from the curve shape).
