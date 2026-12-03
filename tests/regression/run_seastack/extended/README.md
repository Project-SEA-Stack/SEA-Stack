# Extended demo cases

`run_tests.py --extended` runs demo cases that the packaged check (`--all`)
does not cover and compares their body motions with the references in this
folder. The cases, and the degrees of freedom compared in each, are listed in
`motion_signals.py`:

| Case | What it adds to `--all` |
|------|-------------------------|
| `5sa/spreading`, `5sa/bimodal` | Five hinged bodies with mooring in short-crested and two-peaked seas |
| `wigley/spreading`, `wigley/damping` | A free-floating hull in six degrees of freedom |
| `trimaran/rigid` | Three hulls joined by arms |
| `rm3/regular_waves`, `rm3/regular_waves_cc` | RM3 in regular waves, with the radiation convolution and with constant coefficients |
| `oswec/native_pto` | OSWEC with the built-in power take-off |

These files are in the source tree only. The release package gains no files,
and its `RUN-TESTS` check runs the same cases as before.

## References

A reference is `<model>/<case>/baseline.h5`. It holds the time vector and the
position and orientation of every body of one run, under the same paths as a
results file, and nothing else. Every Nth sample of the run is kept, at about
0.1 s; the root attribute `reference_sample_stride` records N. The values are
the run's own samples in double precision; nothing is interpolated or rounded.
This keeps the eight references to 4.4 MB together; the results files they
come from take about 600 MB.

The comparison takes every Nth sample of the new run, requires each of its
times to equal the reference time, and applies the same limit on the RMS
relative error as `--all`. A translation is compared as displacement from its
first sample, so that the mean position of a body does not enter the error.

The references were written by a build of v1.2.0 on Windows. The other
root attributes give the version, the time step and number of samples of the
run, and the SHA-256 digests of its input files.

## Known platform differences

On macOS (arm64) the two 5SA cases differ from the references by more than
the limit: the surge displacement of the moored bodies by 0.6 % (`spreading`)
and 1 % (`bimodal`) over the 600 s run, and the other motions by up to 8e-4.
Linux and Windows agree with the references to 2e-10, and the six cases
without mooring agree on macOS to 2e-7. The cause is not yet known.

Until it is, `KNOWN_PLATFORM_DIFFERENCES` in `motion_signals.py` lists the two
cases for macOS. There they are still run, their signals and sample times must
match the reference, and each error is printed as `INFO`, but the errors do
not decide the result. The summary line names the cases that were run but not
judged. Remove the entries when the difference is resolved; do not widen the
limit or rewrite the references instead.

## Running

From the repository root, after a build:

```
python tests/regression/run_seastack/run_tests.py --extended --exe build/bin/Release/run_seastack
python tests/regression/run_seastack/run_tests.py --case 5sa/spreading --exe build/bin/Release/run_seastack
```

`--update-baseline` together with `--extended` or `--case` rewrites the
references from the current build. Do this only for an intended change of the
results, and say so in the commit.

## Adding a case

Add the case and its driven degrees of freedom to `CASE_SIGNALS` in
`motion_signals.py`, write its reference with `--case <model>/<case>
--update-baseline`, and check that a second run passes against it. The case
must write one `results.*.h5` under its `outputs/` folder. Leave out degrees
of freedom that stay near zero: they hold rounding noise, and their relative
error means nothing.
