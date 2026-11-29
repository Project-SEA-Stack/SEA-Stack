# External Force Modules

Language-agnostic coupling of user-written force / PTO / controller models
(Python, MATLAB, or later FMI) into a running SEA-Stack simulation.

## Design summary

SEA-Stack owns a C++ abstract interface `IExternalForceModel`
(`libs/external/include/seastack/external/external_force_model.h`).
Transport backends implement that interface. Higher-level bridges reuse the
existing PTO and hydro force paths:

| Bridge | Base | Role |
|--------|------|------|
| `ExternalPtoModel` | `IPTOModel` | 1-DOF link force/torque via `ChLinkTSDA` **or** `ChLinkRSDA` |
| `ExternalForceComponent` | `IHydroForceComponent` | 6-DOF body forces in the hydro pipeline |

Chrono functors:

| Functor | Link | Role |
|---------|------|------|
| `PTOForceFunctor` | TSDA | Lean `IPTOModel` (disp, vel) |
| `PTOTorqueFunctor` | RSDA | Lean `IPTOModel` (angle/omega as disp/vel) |
| `ExternalPtoForceFunctor` | TSDA | Rich kinematics → `ExternalPtoState` |
| `ExternalPtoTorqueFunctor` | RSDA | Rich kinematics → `ExternalPtoState` |

YAML `external_pto.link` may name either a `ChLinkTSDA` or a `ChLinkRSDA`;
attach discovers the type and registers the matching functor. Absorbed power
export uses `-(F·v)` / `-(T·ω)` when an IPTO / external functor is attached.

The first transport is **out-of-process IPC** over TCP loopback with
length-prefixed JSON (`IpcExternalForceModel`). Python and MATLAB speak the
same protocol; only thin client helpers differ.

## Why out-of-process IPC

- One C++ side serves every language (no embedded CPython / MATLAB Engine).
- Crash isolation: a bad user script does not corrupt the Chrono heap.
- No interpreter is bundled in the release package.
- Latency of one loopback round-trip per accepted step is negligible vs HHT.

## Solver re-evaluation (HHT) and time-caching

Chrono's HHT integrator re-queries forces during Newton iterations at the
same simulation time. SEA-Stack already freezes hydro/mooring/hydraulic-PTO
forces within a time level. External bridges follow the same rule:

- Round-trip to the module **only when** `time` advances.
- Repeated / backward evaluations return the cached output.

v1 therefore uses **explicit-within-step** coupling. Stiff controllers should
use a small `time_step`. The protocol also defines `commit` / `rollback`
operations for future FMI / true co-simulation; SEA-Stack does not send them
during a run (see [Lifecycle](#lifecycle)).

## Wire protocol (v1)

**Transport:** TCP to `127.0.0.1` on an ephemeral port chosen by SEA-Stack.
The listen port is passed to the child as `--seastack-port <N>`.

**Framing:** each message is a 4-byte big-endian unsigned length followed by
that many UTF-8 JSON bytes (no newline required).

**Protocol version:** integer `kProtocolVersion = 1`, sent in `initialize`.

### Messages (SEA-Stack → module)

```json
{"op":"initialize","protocol":1,"kind":"pto_tsda","n_inputs":17,"n_outputs":1,"dt":0.01,"in_names":["displacement","velocity","length", "..."],"config":{"damping":1200000}}
{"op":"evaluate","t":1.23,"dt":0.01,"in":[0.05,-0.12, ...]}
{"op":"reset"}
{"op":"commit"}
{"op":"rollback"}
{"op":"shutdown"}
```

The optional additive `in_names` array labels the positional `in` channels
(protocol v1, no version bump). Older modules may ignore it. Lean replay /
unit-test paths still use `kind:"pto"` with `n_inputs:2` and
`in_names:["displacement","velocity"]`. Chrono attach defaults to rich state
(`kind:"pto_tsda"` or `"pto_rsda"`, 17 channels); set `rich_state: false` in
YAML to keep the lean 2-channel contract.

An optional `out_names` array labels the positional `out` channels. It is
sent for `kind:"controller"` (see [CONTROLLERS.md](CONTROLLERS.md)), where a
NaN in `out` means "hold the previous value".

### Replies (module → SEA-Stack)

```json
{"status":"ok","protocol":1,"name":"MyPTO","version":"1.0","n_states":0}
{"status":"ok","out":[-144000.0]}
{"status":"ok"}
{"status":"error","message":"division by zero"}
```

- `initialize` replies can echo `protocol: 1`. A different explicit protocol
  version is an error. Older v1 replies without this field are accepted.
- `evaluate` reply must include `out` (array of numbers, length = `n_outputs`).
  Forces and torques must be finite. A single output still requires an array.
- Any reply may end with an optional `log` array of strings, for example
  `{"status":"ok","out":[0.0],"log":["gain = 2"]}`. SEA-Stack prints each line
  prefixed with the script name. This is how module output reaches the console
  on Windows, where the child process has no console. Put `log` last.
- JSON strings may use the standard escapes (`\n`, `\t`, `\"`, `\uXXXX`).
- Any `status` other than `"ok"`, a malformed reply (below), wrong array
  length, non-finite force, or IPC timeout raises a C++ exception, ends the
  session and aborts the run with a non-zero exit. The child process is
  terminated on failure. An error status never yields outputs.

#### What SEA-Stack checks in a reply

Every reply goes through one validator before any member is read. A reply is
**malformed** when:

- the frame is not exactly one JSON object (text or a second object after
  it, or an unterminated object);
- a top-level member value is not one complete JSON value followed by `,` or
  `}` (for example `"status":"ok" x`, `"out":[1] 2`, or a trailing comma);
- a top-level member name appears twice (any name, not only `status` or
  `out`);
- a bare number does not follow the JSON grammar: `0x10`, `+5`, `.5`, `5.`,
  `01`, `nan` and `inf` are rejected, as is a number outside the range of a
  double such as `1e999`;
- a member SEA-Stack acts on has the wrong type: `status` and `message` must
  be strings, `log` an array of strings, `out` an array of numbers, and
  `protocol` and `n_states` JSON integers.

`out` may contain `NaN`, `Infinity` or `-Infinity` (as written by Python's
`json` module). For `kind:"controller"` a non-finite output is the documented
"hold the previous value"; for every other kind it is an error. These literals
are not JSON and are accepted nowhere else as a top-level member value.

Strings must be valid JSON strings: only the escapes `\"`, `\\`, `\/`, `\b`,
`\f`, `\n`, `\r`, `\t` and `\u` with four hex digits, and no raw control
characters.

`name` and `version` are informational: if either is not a string, SEA-Stack
uses `external` and `0` instead of rejecting the reply.

The checks do **not** cover:

- matching a reply to its request: a module that sends an extra frame makes
  every later reply one step stale;
- authentication of the process that connects to the port;
- the contents of nested values (members SEA-Stack does not read) beyond
  balanced brackets and well-formed strings;
- the MATLAB helper `libs/external/matlab/seastack_external.m`, which has not
  been run against this release.

### 1-DOF PTO I/O

Channels 0/1 are universal for both link types:

| Index | Input | TSDA unit | RSDA unit | Convention |
|-------|-------|-----------|-----------|------------|
| 0 | displacement | m | rad | extension positive (`length − rest_length` or `angle − rest_angle`) |
| 1 | velocity | m/s | rad/s | extending / opening positive |

| Index | Output | TSDA unit | RSDA unit | Convention |
|-------|--------|-----------|-----------|------------|
| 0 | force | N | N·m | resistive / opposes motion (same as `IPTOModel`) |

Rich Chrono attach also publishes (indexes 2–16):

| Names (TSDA) | Names (RSDA) | Notes |
|--------------|--------------|-------|
| `length`, `rest_length` | `angle`, `rest_angle` | Link-native absolute measure |
| `rel_accel` | `rel_accel` | Finite difference of relative velocity across accepted steps (0 on first step) |
| `body1_pos_{x,y,z}`, `body1_vel_{x,y,z}` | same | World-frame body 1 |
| `body2_pos_{x,y,z}`, `body2_vel_{x,y,z}` | same | World-frame body 2 |

### 6-DOF body-force I/O (ExternalForceComponent)

Inputs (per body, concatenated): position(3), orientation_rpy(3),
linear_velocity(3), angular_velocity(3) — world frame, matching `BodyState`.
Outputs (per body): force(3) [N], moment(3) [N·m] — world frame, matching
`GeneralizedForce`.

## Lifecycle

```
spawn child → accept TCP → initialize → evaluate* → shutdown → join
```

`Reset` clears module state without tearing down the connection.

SEA-Stack does not call `Commit` or `Rollback` during a run: with
explicit-within-step coupling, advancing time commits the step. If a host
program calls them, `IpcExternalForceModel` sends `commit` / `rollback` and
requires a `"status":"ok"` reply like any other request, so a module should
still answer both. The FMI backend does not implement them yet.

**Shutdown.** A module must finish its own work (closing files, flushing
logs) **before** it replies to `shutdown`. After the reply SEA-Stack closes
the connection and ends the process:

- On Linux and macOS, after an `"ok"` reply SEA-Stack sends `SIGTERM` to the
  module's process group, waits up to one second for it to exit, then sends
  `SIGKILL` to the group. A module that handles `SIGTERM` may use that second
  to exit cleanly, but should not rely on more.
- On error and timeout paths, and when the shutdown reply is missing, malformed
  or not `"ok"`, the process group is killed at once. A failed shutdown
  exchange at the end of a run is reported and makes the run exit with an
  error; the results are already written.
- On Windows the module's job object is closed, which ends the process tree
  immediately, in every case.

## User workflow (Python)

The same script works on a TSDA or an RSDA. Units follow the link: the value
you return is force [N] on a TSDA or torque [N·m] on an RSDA.

### Preferred: `PtoModule.force(state)` + `run(...)`

Subclass `PtoModule`, implement `force(state)`, and call `run(...)`. Config
goes in optional `setup(cfg)`; stateful controllers also override `reset`
(and `commit` / `rollback` when needed). SEA-Stack's state arrives as a
`PtoState`; your return value is the actuator force (or torque).

```python
from seastack_external import PtoModule, PtoState, run

class MyPTO(PtoModule):
    def setup(self, cfg):
        self.c = float(cfg.get("damping", 1.2e6))
        return {"name": "MyPTO", "version": "1.0", "n_states": 0}

    def force(self, state: PtoState) -> float:
        return -self.c * state.velocity

    # optional lifecycle: reset(self) / commit(self) / rollback(self)

if __name__ == "__main__":
    run(MyPTO())
```

The same skeleton scales across the three demos:

1. **Linear** — only `force` (`F = -c v`).
2. **Adaptive** — same law, plus adapting `c(t)`, force saturation, and `reset`.
3. **Hydraulic** — internal physics states with `commit` / `rollback`.

`PtoState` always has `time`, `dt`, `displacement`, `velocity`. With rich state
enabled (default), it also carries link extras (`length`/`rest_length` or
`angle`/`rest_angle`), `rel_accel`, and body kinematics. Use `state.get(name)`
or `state.raw` for additional channels.

### Low-level positional API (still supported)

For non-PTO / multi-output modules, subclass `ExternalForceModule` and
implement `initialize` / `evaluate` with positional arrays:

```python
from seastack_external import ExternalForceModule, run

class MyPTO(ExternalForceModule):
    def initialize(self, cfg):
        self.c = cfg.get("damping", 1.2e6)
        return {"name": "MyPTO", "version": "1.0", "n_states": 0}

    def evaluate(self, t, dt, inputs):
        return [-self.c * inputs[1]]

if __name__ == "__main__":
    run(MyPTO())
```

YAML (`*.setup.yaml`), when `SEASTACK_ENABLE_EXTERNAL` is on. Prefer a dedicated
attach file (peer of `hydro_file`); this path is for **link actuators**
(`ChLinkTSDA` / `ChLinkRSDA`) only — not a custom 6-DOF body wrench:

```yaml
# setup.yaml
external_pto_file: my_case.external_pto.yaml
```

```yaml
# my_case.external_pto.yaml
link: PTO                 # name of a ChLinkTSDA or ChLinkRSDA
command: ["python", "my_pto.py"]
# rich_state: false       # optional; default true (17-channel kinematics)
# combine_native: true    # optional; layer model YAML k/c on top of external force
timeout_ms: 20000
config:
  damping: 1200000
```

Attaching an external PTO **replaces** Chrono’s built-in TSDA/RSDA force
functor. Model YAML `spring_coefficient` / `damping_coefficient` /
`preload` are ignored unless you set `combine_native: true`, which applies
Chrono’s linear spring-damper law (`F = P - k Δx - c v`) **in addition to**
the external module force. Link coefficients stay at zero so HDF5 absorbed
power uses `-(F·v)` on the **total** force (external + native); in combined
mode that total includes the passive term. Non-zero model YAML k/c with
`combine_native` left at its default (`false`) produces a warning at attach.

An inline `external_pto:` map in setup is still accepted for small one-offs;
do not set both `external_pto_file` and `external_pto:` together.

The `command` array is the child's argv (SEA-Stack appends `--seastack-port
<N>`). `["python", "my_pto.py"]` is the portable convention: on Windows it needs
`python` on `PATH`, and on macOS/Linux the host retries `python3` automatically
if `python` is not found, so a stock Homebrew/apt Python 3 works unmodified. To
pin a specific interpreter, set `command[0]` to an absolute path (e.g. a venv's
`python`). Relative `.py` paths in `command` are resolved against the setup
directory.

### Worked examples

| Module | What it shows | TSDA (heave) | RSDA (pitch) |
|--------|---------------|--------------|--------------|
| `linear_damper_pto.py` | Stateless `F = -c v` / `τ = -c ω` | `rm3/external_pto/` | `oswec/external_pto/` |
| `adaptive_damping_pto.py` | Adapting `c(t)` + saturation + `reset` | `rm3/external_pto_adaptive/` | `oswec/external_pto_adaptive/` |
| `hydraulic_accumulator_pto.py` | Internal states + `commit`/`rollback` | `rm3/external_pto_hydraulic/` | `oswec/external_pto_hydraulic/` |

Start with the linear damper, then open the adaptive file — it is the same
skeleton with three small additions. The hydraulic demo is the advanced case.
The same Python scripts attach to either link kind; only YAML `config` units
change (N / m/s vs N·m / rad/s).

RM3 (TSDA) and OSWEC (RSDA) each share one irregular sea state within their
trio (JONSWAP Hs = 2 m, Tp = 8 s, seed = 42, 600 s) so absorbed power and
controller behaviour can be compared. Side-by-side plots (source checkout or
release ZIP — packaging installs these scripts under `examples/external_pto/`
and enables `-DSEASTACK_ENABLE_EXTERNAL=ON`):

```bash
python examples/external_pto/run_visual_verification.py              # RM3
python examples/external_pto/run_visual_verification.py --platform oswec
```

### Verifying a module without a full run

`examples/external_pto/replay_harness.py` replays a `(time, displacement,
velocity)` trace through any module **in-process** and reports force,
mechanical power `P_abs = -F v`, cumulative absorbed energy and saturation/limit
events. `examples/external_pto/verify_examples.py` runs the prescribed-input
golden checks for all three cases (ctest `test_external_pto_examples_golden`).
Use the harness to check a new module against your own reference before wiring
it into an RM3 run.

Release ZIPs install the IPC helper at `python/seastack_external.py`. Demo
scripts under `demos/` search parents for that folder (and, in a source
checkout, `libs/external/python/`). Keep interesting model code in the demo
script itself; do not put physics into `seastack_external.py`.

## Build option

```
-DSEASTACK_ENABLE_EXTERNAL=ON
```

Default is OFF. Enables `SEAStack::External`, unit tests, and YAML wiring
in `run_seastack`.

## Extending to MATLAB (not yet shipped as a worked example)

The protocol is language-agnostic, so the same C++ side works with a MATLAB
module — **no C++ changes are required**. Only the worked examples above are
Python today; a MATLAB port is a documented extension point, not a shipped
example.

To add one:

1. Reuse the reference IPC helper `libs/external/matlab/seastack_external.m`,
   which already implements the v1 framing (4-byte big-endian length + JSON)
   and the `initialize`/`evaluate`/`reset`/`commit`/`rollback`/`shutdown`
   dispatch loop against `127.0.0.1` on `--seastack-port`.
2. Write your model as `initialize`/`evaluate` handles (see the header comment
   in that file). Keep the physics in your model file; the helper stays generic.
3. Point the demo at it:

   ```yaml
   # setup.yaml
   external_pto_file: my_case.external_pto.yaml
   ```

   ```yaml
   # my_case.external_pto.yaml
   link: PTO
   command: ["matlab", "-batch", "run_my_pto"]
   ```

The same displacement/velocity replay approach used by `replay_harness.py`
can validate a MATLAB module by feeding it a CSV trace and comparing forces
against the Python reference.

## Risks

- Explicit-within-step coupling is not fully implicit (see above).
- Parallel campaign cells each need their own child and ephemeral port.
- MATLAB startup cost can dominate short campaign cells.
- Stateful external models can break regression determinism; use `reset`
  and seed RNGs for reproducible cases.
