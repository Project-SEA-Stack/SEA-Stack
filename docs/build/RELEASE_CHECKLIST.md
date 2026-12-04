# SEA-Stack release checklist

Short, repeatable steps for cutting a prerelease or release (e.g. `v1.0.0-beta.N`).
Keep Windows, macOS and Linux in sync before tagging.

## 1. Branch and version bump

1. Create / check out `release/vX.Y.Z` from `dev` once every feature for the
   release is merged into `dev`. After the cut, only fixes go onto the
   release branch.
2. Bump every product-facing version string:
   - [`CMakeLists.txt`](../../CMakeLists.txt) — `project(VERSION X.Y.Z)` and
     `SEASTACK_VERSION_SUFFIX` (e.g. `"-rc.1"`, or `""` for a release)
   - [`README.md`](../../README.md) — badge + “current release” prose
   - [`CITATION.cff`](../../CITATION.cff) — `version` and `date-released`
   - [`TECHNICAL_OVERVIEW.md`](../../TECHNICAL_OVERVIEW.md) — version header and body mentions
   - [`scripts/windows/stage_release_reports.ps1`](../../scripts/windows/stage_release_reports.ps1) — usage examples (`-Version v…`)
3. Commit: `Bump version to vX.Y.Z-rc.1`.

While the platforms are being tested, keep an `-rc.N` suffix so test ZIPs
(e.g. `SEAStack-1.1.0-rc.1-win64.zip`) cannot be mistaken for the release.
Bump `N` for each new round of packages after a fix. In the last commit
before the tag, set the suffix to `""` (`Set version to vX.Y.Z`).

If release candidates are built with the suffix already `""`, their ZIPs
carry the final version name (e.g. `SEAStack-1.0.0-win64.zip`). Keep those
packages internal; publish only the ZIPs built from the final tag.

## 2. Clean package (Windows)

From a Visual Studio / `vcvars64` environment:

```powershell
.\scripts\windows\build.ps1 -Clean -Package -MoorDyn -VSG -Demos
```

Expect: `build/SEAStack-<version>-win64.zip`. Confirm layout in
[PACKAGE_LAYOUT.md](PACKAGE_LAYOUT.md). Packaging installs only git-tracked
files from `data/demos/run_seastack/` (so build from a git checkout), then
checks the ZIP contents and fails the build on a mismatch (demo allowlist,
`bin/run_seastack.exe` as the only executable, nothing forbidden). To re-run
the check by hand:

```powershell
python scripts/check_package_contents.py build/SEAStack-<version>-win64.zip --platform win64
```

## 3. Clean package (macOS and Linux)

```bash
./scripts/unix/build.sh --clean --package --moordyn --vsg --demos
```

Expect: `build/SEAStack-<version>-darwin-*.zip` or
`build/SEAStack-<version>-linux-x64.zip`. Same automatic content check as
Windows; to re-run it by hand:

```bash
python3 scripts/check_package_contents.py build/SEAStack-<version>-*.zip --platform darwin     # or linux-x64
```

On Linux, record the distro and version (`/etc/os-release`) and the glibc
version (`ldd --version`) with the release evidence; the glibc version is the
minimum the package runs on.

On macOS, build Chrono with the release options in
[BUILD_CHRONO.md](BUILD_CHRONO.md#macos-release-packages) (no Python, no Eigen
OpenMP). A VSG package also needs MoltenVK: packaging fails if
`libMoltenVK.dylib` or `MoltenVK_icd.json` cannot be found next to the Vulkan
library or under `$VULKAN_SDK`. Packaging rewrites the bundled Mach-O files to
use `@rpath`, ad-hoc re-signs each file it changes, and aborts on any
dependency it cannot resolve inside the package. Check the unpacked ZIP independently:

```bash
mkdir /tmp/seastack-unpacked && ditto -x -k build/SEAStack-<version>-darwin-arm64.zip /tmp/seastack-unpacked
python3 scripts/check_macho_portability.py /tmp/seastack-unpacked
```

Expect `[OK] All Mach-O dependencies and rpaths resolve inside the package`.
Record the `minos` summary it prints; that is the minimum macOS version.

**Linux packaging.** Packaging stages Chrono/VSG (and transitive) shared libs via
`RUNTIME_DEPENDENCIES` with `DIRECTORIES` from the Chrono/VSG install prefixes,
excludes Chrono/SEA-Stack build trees, then rewrites RUNPATH on `bin/run_seastack`
(`$ORIGIN/../lib`) and every staged `lib/*.so*` (`$ORIGIN`). Check the install
prefix and an unpacked ZIP:

```bash
python3 scripts/verify_release_install_prefix.py build/install
python3 scripts/check_elf_portability.py build/install
mkdir -p /tmp/seastack-unpacked && unzip -q build/SEAStack-<version>-linux-x64.zip -d /tmp/seastack-unpacked
python3 scripts/check_elf_portability.py /tmp/seastack-unpacked
```

Expect `[OK] Package-relative RUNPATHs; Chrono/VSG stack resolves from the package`.
Relocated runs must work with **no** `LD_LIBRARY_PATH`.

**Linux build-tree tests.** If Chrono and VSG were installed outside the
system library search path, CMake can configure successfully while CTest
executables or their child `run_seastack` processes fail to load a library.
Use the shared-library directories from the same two installations used to
configure the build. For example, with `CHRONO_LIBDIR` and `VSG_LIBDIR`
set to those directories, run from the source root:

```bash
(
  export LD_LIBRARY_PATH="${VSG_LIBDIR:?}:${CHRONO_LIBDIR:?}"
  export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 MPLBACKEND=Agg
  ldd build/bin/Release/run_seastack   # No "not found"; verify the resolved prefixes.
  bash scripts/unix/ctest_suite.sh unit -j 4
  bash scripts/unix/ctest_suite.sh regression --long -j 4
  ctest --test-dir build -C Release -L '^external$' --output-on-failure
)
```

Activate the qualification Python environment before configuring the build
and running the tests. Record the interpreter, library prefixes and thread
count with the results. Set `--long` for the intended suite only; it changes
the simulated duration for tests that honour `SEASTACK_LONG_TESTS`.

**Linux ZIP runtime.** Leave the build-tree subshell before testing the
unpacked ZIP. Run the portability checker above, then start the executable
in a fresh environment, for example:

```bash
env -i PATH=/usr/bin:/bin HOME="$HOME" LANG=C ldd "$unpacked/bin/run_seastack"
env -i PATH=/usr/bin:/bin HOME="$HOME" LANG=C "$unpacked/bin/run_seastack" --doctor
```

Here `unpacked` is the absolute path containing `bin/` and `lib/`. Chrono,
MoorDyn, VSG and its plugins, yaml-cpp, draco and glslang must resolve from
that tree. On Ubuntu the loader, glibc, C++ and OpenMP runtimes, HDF5,
Vulkan loader, X11 and their system dependencies can resolve from distribution
packages. Record `readelf -dW` search paths and the resolved library paths;
investigate any unresolved library or path into a development installation.

**macOS clean-machine test.** Build-machine paths still exist on the build
machine, so a normal run can hide a missing library. Run the unpacked package
under a sandbox that denies reads of the source tree, Homebrew, and the Vulkan
SDK (adjust paths):

```bash
cat > /tmp/strict.sb <<'EOF'
(version 1)
(allow default)
(deny file-read* (subpath "/Users/<you>/dev") (subpath "/Users/<you>/VulkanSDK")
  (subpath "/opt/homebrew") (subpath "/usr/local") (subpath "/Library/Developer/CommandLineTools"))
EOF
cd /tmp/seastack-unpacked
sandbox-exec -f /tmp/strict.sb ./bin/run_seastack --doctor
sandbox-exec -f /tmp/strict.sb ./bin/run_seastack --nogui demos/rm3/mooring
sandbox-exec -f /tmp/strict.sb /usr/bin/env DYLD_PRINT_LIBRARIES=1 ./bin/run_seastack --debug demos/oswec/decay
```

Expect doctor `0 FAIL`, and every non-system image (including
`libMoltenVK.dylib`) loaded from the package `lib/`. Use `/usr/bin/env` for
`DYLD_*` variables; SIP strips them when they are set outside the sandbox. For
the external-PTO demos and `tests/RUN-TESTS.sh`, add `allow file-read*` rules
for just the Python interpreter and its virtual environment.

## 4. Full test suites (Windows)

After the packaged Release build exists (do **not** `-Clean` again before staging
reports):

```powershell
.\scripts\windows\run_unit_tests.ps1
.\scripts\windows\run_chrono_free_tests.ps1
.\scripts\windows\run_regression_tests.ps1
.\scripts\windows\run_verification_tests.ps1
.\scripts\windows\run_comparison_tests.ps1
.\scripts\windows\run_benchmarks.ps1
```

Repeat the equivalent runners on macOS and Linux via `scripts/unix/ctest_suite.sh`
(`unit`, `chrono-free`, `regression`, `verification`, `comparison`,
`benchmark`). If a fresh checkout reports `permission denied`, the scripts lost
their executable bit — run `chmod +x scripts/unix/*.sh` (or invoke with
`bash scripts/unix/...`).

The six suite runners do **not** cover the `external` label. Run it separately
on every platform so the external-PTO and external-controller (crane) Chrono
tests are exercised:

```bash
ctest --test-dir build -C Release -L external --output-on-failure
```

**PDF reports:** suite scripts request PDF via pandoc when available. PDF needs a
LaTeX engine on PATH (`xelatex` / `pdflatex` / `lualatex`, e.g. MiKTeX on
Windows, MacTeX on macOS). Without it, suites still pass and write Markdown
only — but release staging expects the PDFs.

## 5. Stage release report assets

```powershell
.\scripts\windows\stage_release_reports.ps1 -Version vX.Y.Z-suffix
```

Copies regression / verification / comparison **PDF** reports into
`./release-assets/` (gitignored) with GitHub Release names, e.g.
`SEA-Stack-v1.0.0-regression-report.pdf`. Fails if any PDF is missing.

## 6. Staged-install smoke

From the install prefix produced by packaging (`build/install`), run one or two
representative demos with the staged `run_seastack` (and `PATH` set so bundled
DLLs / shared libraries resolve). Confirm the case starts cleanly and writes
outputs under the case directory.

Include at least one external-PTO demo, since it exercises the child-process
launch path (needs Python 3 on `PATH`; `python3` alone is fine on macOS/Linux):

```bash
./bin/run_seastack --nogui demos/rm3/external_pto
```

## 7. Downstream-consumer check

Installs a Chrono-free Debug SDK to a temporary prefix, builds
[`tests/consumer`](../../tests/consumer) against it with
`find_package(SEAStack)`, and runs it. It asserts the Eigen ABI contract from
`SEAStack::Core` (`/arch:AVX2` and `_ENABLE_EXTENDED_ALIGNED_STORAGE` on MSVC;
`EIGEN_MAX_ALIGN_BYTES=16` / `EIGEN_MAX_STATIC_ALIGN_BYTES=16` on Linux/macOS).
On MSVC it also runs under the CRT debug heap, which catches Eigen alignment
mismatches between the libraries and downstream code.

```powershell
.\scripts\windows\run_consumer_check.ps1    # VS x64 developer shell
```

```bash
./scripts/unix/run_consumer_check.sh        # --prefix-path for Eigen/HDF5 if not on the default path
```

On macOS with Homebrew, Apple Clang needs keg-only `libomp` on the prefix path:

```bash
./scripts/unix/run_consumer_check.sh --prefix-path "$(brew --prefix);$(brew --prefix libomp)"
```

## 8. Tagging and publishing

Conventions used in this project:

- Work on a **`release/v…` branch** (not directly on `main`), then open a PR and
  merge it into `main` when the cut is ready.
- Tag the release commit with an annotated tag matching the version string, e.g.
  `v1.0.0` (same stem as the branch / `SEASTACK_VERSION_FULL`).
- Beta / RC tags are published as **GitHub pre-releases**; attach the Windows,
  macOS and Linux ZIPs plus any staged reports from `release-assets/`.
- Prefer creating the GitHub Release in the web UI (or `gh release create`) after
  the tag exists — include a short summary of what changed since the previous
  tag (the body of `docs/build/RELEASE_NOTES_vX.Y.Z.md`; v1.1 and earlier used `vX.Y`).
- After the tag, merge `main` back into `dev` so the version bump and any
  release-branch fixes reach `dev`.

## Related docs

| Doc | Role |
|-----|------|
| [BUILD_WINDOWS.md](BUILD_WINDOWS.md) / [BUILD_MACOS.md](BUILD_MACOS.md) | Machine setup and `build.ps1` / `build.sh` flags |
| [PACKAGE_LAYOUT.md](PACKAGE_LAYOUT.md) | What is inside the runtime ZIP |
| [QUICKSTART_RELEASE.txt](QUICKSTART_RELEASE.txt) | End-user notes installed as `QUICKSTART.txt` |
