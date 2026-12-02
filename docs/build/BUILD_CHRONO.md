# Building Project Chrono for SEA-Stack

SEA-Stack does **not** vendor Project Chrono. For `run_seastack`, the Chrono adapter, and Chrono-backed tests, you must build and **install** Chrono yourself, then point `ChronoDir` in `build-config.json` at the installed CMake package directory (the folder that contains `ChronoConfig.cmake` or `chrono-config.cmake`).

This page describes the **Chrono modules and CMake options** that match what SEA-Stack actually consumes. Official upstream instructions remain authoritative for toolchains, optional third-party libraries, and troubleshooting; see [Project Chrono](https://projectchrono.org/) and the Chrono repository documentation.

---

## Version

- SEA-Stack v1.0.0 is tested with and requires **Chrono 10.0.0** (release tag `10.0.0`).
- Newer Chrono versions, including Chrono `main`, are not supported: they already contain API changes that break the SEA-Stack build. CMake configure prints a warning if Chrono reports a version other than 10.0.0, but it does not stop the build, and a Chrono `main` build can still report 10.0.0. Pin the tag yourself.

---

## What SEA-Stack asks CMake for

From the SEA-Stack root `CMakeLists.txt`:

| CMake usage | Meaning |
|-------------|---------|
| `find_package(Chrono … COMPONENTS Parsers)` | **Parsers** is **required** whenever Chrono is enabled. It supplies `Chrono::Chrono_parsers` (YAML-driven workflows in `run_seastack`). |
| `COMPONENTS VSG` | Added only when `SEASTACK_ENABLE_VSG` is ON (e.g. `-VSG` on `build.ps1`). Your Chrono install must have been built with the **VSG module** enabled, or configure will fail. |

The adapter and apps also link **`Chrono::Chrono_core`**, **OpenMP**, and **yaml-cpp** (often exposed as `Chrono::yaml-cpp` from Chrono’s package config).

---

## Recommended Chrono configuration (minimal for SEA-Stack)

Enable only what you need. For a typical **headless or default GUI-off** SEA-Stack build:

| CMake option | Recommended | Notes |
|--------------|-------------|--------|
| `CH_ENABLE_MODULE_PARSERS` | **ON** | **Required** for SEA-Stack with Chrono. |
| `CH_ENABLE_HDF5` | **ON** if you use SEA-Stack **HydroIO** | Keeps HDF5 usage consistent between Chrono and `SEAStack::HydroIO`. Use the same HDF5 install (e.g. same vcpkg triplet) for both Chrono and SEA-Stack when possible. |
| `CH_ENABLE_OPENMP` | **ON** | SEA-Stack requires **OpenMP (C++)** when Chrono is enabled. |
| `CH_ENABLE_MODULE_VSG` | **ON** only if you plan to use **`-VSG`** | Large dependency chain (Vulkan Scene Graph). Otherwise leave **OFF**. |
| `BUILD_SHARED_LIBS` | **ON** (typical on Windows) | Matches common DLL-based deployments; SEA-Stack copies Chrono DLLs next to executables on Windows. |
| `BUILD_TESTING` / `BUILD_DEMOS` | **OFF** | Optional; speeds up Chrono builds. |

You do **not** need Irrlicht, Vehicle, Sensor, etc., for the stock SEA-Stack stack unless you extend it yourself.

The SEA-Stack Chrono adapter links to **`Chrono::Chrono_core`** and **`Chrono::Chrono_parsers`** (and **`Chrono::Chrono_vsg`** if you use `-VSG`).

---

## Install layout and `ChronoDir`

After `cmake --install` (or the `INSTALL` target in Visual Studio):

- Set **`ChronoDir`** to the directory containing **`ChronoConfig.cmake`** (often `<install-prefix>/cmake` on Windows/Linux).

SEA-Stack’s `build-config.example.json` uses an **install** prefix path such as `…/chrono-install/cmake`; the same idea applies if your layout places the package config only in a build tree.

---

## Windows example (Visual Studio + vcpkg HDF5 / Eigen)

Prerequisites (see [BUILD_WINDOWS.md](BUILD_WINDOWS.md)): Visual Studio C++ workload, CMake, and vcpkg packages such as `hdf5[cpp,hl]:x64-windows` and `eigen3:x64-windows` if not supplied elsewhere. Chrono links the HDF5 high-level libraries, so the `hl` feature is needed as well as `cpp`.

[`scripts/windows/build_chrono.ps1`](../../scripts/windows/build_chrono.ps1) runs the recipe below for the pinned `10.0.0` tag from a Visual Studio x64 developer shell:

```powershell
.\scripts\windows\build_chrono.ps1 -Prefix C:/path/to/chrono-install -VcpkgRoot C:/path/to/vcpkg
```

It also turns off the optional Python parser (`CMAKE_DISABLE_FIND_PACKAGE_Python3=ON`), so no Chrono library links Python. The continuous integration workflow builds Chrono with the same script.

To configure Chrono by hand (adjust paths):

```powershell
cmake -S C:/path/to/chrono-src -B C:/path/to/chrono-build `
  -G "Visual Studio 17 2022" -A x64 `
  -DCMAKE_INSTALL_PREFIX=C:/path/to/chrono-install `
  -DCMAKE_TOOLCHAIN_FILE=C:/path/to/vcpkg/scripts/buildsystems/vcpkg.cmake `
  -DCMAKE_PROJECT_INCLUDE=C:/path/to/sea-stack/cmake/ChronoHdf5ToolsShim.cmake `
  -DBUILD_SHARED_LIBS=ON `
  -DCH_ENABLE_MODULE_PARSERS=ON `
  -DCH_ENABLE_HDF5=ON `
  -DCH_ENABLE_OPENMP=ON `
  -DCH_ENABLE_MODULE_VSG=OFF `
  -DBUILD_TESTING=OFF `
  -DBUILD_DEMOS=OFF
```

Build and install:

```powershell
cmake --build C:/path/to/chrono-build --config Release
cmake --install C:/path/to/chrono-build --config Release
```

Then in `build-config.json`:

```json
"ChronoDir": "C:/path/to/chrono-install/cmake"
```

**`CMAKE_PROJECT_INCLUDE`** is needed with vcpkg's HDF5: Chrono 10.0.0 links a target named `hdf5::hdf5_tools-shared`, which that package does not export, and the configure otherwise stops with *"target was not found"*. [`cmake/ChronoHdf5ToolsShim.cmake`](../../cmake/ChronoHdf5ToolsShim.cmake) defines the missing target and leaves existing targets untouched.

If you do **not** use the vcpkg toolchain when configuring Chrono, you must still ensure **HDF5**, **ZLIB**, and other transitive dependencies are discoverable (e.g. `CMAKE_PREFIX_PATH` pointing at `vcpkg/installed/x64-windows`). Using **`CMAKE_TOOLCHAIN_FILE`** is the most reproducible approach on Windows.

---

## Linux: official portable Chrono 10 recipe (required for SEA-Stack)

On Linux, SEA-Stack pins a **portable Eigen ABI** on `SEAStack::Core`:

- `EIGEN_MAX_ALIGN_BYTES=16`
- `EIGEN_MAX_STATIC_ALIGN_BYTES=16`

Chrono’s shared libraries and exported INTERFACE options must use the **same**
contract. A Chrono build that enables SIMD / `-march=native` keeps a 32-byte
Eigen default alignment inside Chrono-facing code even if you later try to pin
`EIGEN_MAX_ALIGN_BYTES=16` in SEA-Stack alone; that split causes double-free /
heap corruption when Eigen objects cross Chrono and Chrono-free translation
units.

**Do not** add `-march=native` (or `-mtune=native`) to Chrono or SEA-Stack for
the official Linux dependency stack.

Required Chrono features for the stock SEA-Stack stack: **Parsers**, **HDF5**,
**OpenMP**, and **VSG** (when you build SEA-Stack with VSG / GUI support).

Example (adjust paths; install Eigen, HDF5, OpenMP, and Chrono’s VSG
prerequisites first):

```bash
cmake -S /path/to/chrono-src -B /path/to/chrono-build \
  -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=/path/to/chrono-install \
  -DCMAKE_PREFIX_PATH=/path/to/vsg-install \
  -DCMAKE_CXX_FLAGS='-DEIGEN_MAX_ALIGN_BYTES=16 -DEIGEN_MAX_STATIC_ALIGN_BYTES=16' \
  -DBUILD_SHARED_LIBS=ON \
  -DBUILD_TESTING=OFF \
  -DBUILD_DEMOS=OFF \
  -DCH_ENABLE_MODULE_PARSERS=ON \
  -DCH_ENABLE_HDF5=ON \
  -DCH_ENABLE_OPENMP=ON \
  -DCH_ENABLE_MODULE_VSG=ON \
  -DCH_USE_SIMD=OFF
cmake --build /path/to/chrono-build --parallel
cmake --install /path/to/chrono-build
```

[`scripts/unix/build_chrono.sh`](../../scripts/unix/build_chrono.sh) runs this
recipe for the pinned `10.0.0` tag and checks the result:

```bash
./scripts/unix/build_chrono.sh --prefix /path/to/chrono-install                                  # headless
./scripts/unix/build_chrono.sh --prefix /path/to/chrono-install --vsg --prefix-path /path/to/vsg-install
```

It also turns off the optional Python parser
(`CMAKE_DISABLE_FIND_PACKAGE_Python3=ON`), so no Chrono library links Python.
The continuous integration workflow builds Chrono with the same script.

Notes:

- **`CH_USE_SIMD=OFF`** is what keeps `-march=native` out of Chrono objects and
  out of `ChronoTargets.cmake` `INTERFACE_COMPILE_OPTIONS`.
- The two **`EIGEN_MAX_*_ALIGN_BYTES=16`** definitions must be present when
  Chrono itself is compiled (via `CMAKE_CXX_FLAGS` as above, or an equivalent
  cache entry), not only when configuring SEA-Stack.
- SEA-Stack configure prints a **WARNING** if Chrono’s imported targets still
  export `-march=native` / `-mtune=native` (or an explicit 32-byte Eigen pin).
- For a headless Chrono without VSG, set `-DCH_ENABLE_MODULE_VSG=OFF` and build
  SEA-Stack without `--vsg` / `-VSG`. The Eigen / `CH_USE_SIMD=OFF` rules stay
  the same.

### macOS / Linux example (generic)

Same logical feature options as Windows; install Eigen (and HDF5 if
`CH_ENABLE_HDF5=ON`) via your package manager or vcpkg. On **Linux**, prefer the
official portable recipe above. A minimal Chrono without VSG:

```bash
cmake -S /path/to/chrono-src -B /path/to/chrono-build \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=/path/to/chrono-install \
  -DCMAKE_CXX_FLAGS='-DEIGEN_MAX_ALIGN_BYTES=16 -DEIGEN_MAX_STATIC_ALIGN_BYTES=16' \
  -DBUILD_SHARED_LIBS=ON \
  -DCH_ENABLE_MODULE_PARSERS=ON \
  -DCH_ENABLE_HDF5=ON \
  -DCH_ENABLE_OPENMP=ON \
  -DCH_ENABLE_MODULE_VSG=OFF \
  -DCH_USE_SIMD=OFF \
  -DBUILD_TESTING=OFF \
  -DBUILD_DEMOS=OFF
cmake --build /path/to/chrono-build --parallel
cmake --install /path/to/chrono-build
```

Use **`-DCH_ENABLE_MODULE_VSG=ON`** only if you will build SEA-Stack with
**`--vsg` / `-VSG`** and have installed Chrono’s VSG prerequisites per upstream
docs.
### macOS release packages

If you will build a redistributable macOS ZIP (`--package`), add these two options to the Chrono configure:

```bash
  -DCMAKE_DISABLE_FIND_PACKAGE_Python3=ON \
  -DCH_USE_EIGEN_OPENMP=OFF
```

- **`CMAKE_DISABLE_FIND_PACKAGE_Python3=ON`**: Chrono's Parsers module auto-detects Python and, if found, links `libChrono_parsers` against it (on the release build Mac it found the Command Line Tools Python 3.9). SEA-Stack only uses the YAML parser, but that link would make the package require the build machine's Python install. With this option `CHRONO_HAS_PYTHON` is undefined in `ChConfigParsers.h`, and no Chrono library links Python.
- **`CH_USE_EIGEN_OPENMP=OFF`**: the macOS v1.0.0 Chrono libraries were built with Eigen's internal OpenMP parallelism off (`EIGEN_DONT_PARALLELIZE`), as in the earlier release candidates. Keep it off so the package matches the tested build.

`scripts/unix/build_chrono.sh` applies both options on macOS. With Homebrew, pass the locations of the keg-only Eigen 3 and libomp, and of HDF5:

```bash
export CMAKE_PREFIX_PATH="$(brew --prefix eigen@3):$(brew --prefix hdf5):$(brew --prefix libomp)"
./scripts/unix/build_chrono.sh --prefix /path/to/chrono-install -- \
  "-DEIGEN3_INCLUDE_DIR=$(brew --prefix eigen@3)/include/eigen3" \
  "-DHDF5_DIR=$(brew --prefix hdf5)/lib/cmake/hdf5" \
  "-DOpenMP_ROOT=$(brew --prefix libomp)"
```

The script also sets `CMAKE_INSTALL_NAME_DIR` to the `lib` folder of the install prefix. Chrono 10.0.0 otherwise installs its libraries with a bare file name as install name, and a program linked against the installation stops with *"dyld: Library not loaded: libChrono_core.dylib"*. A Chrono build tree does not have this problem.

Use a separate Chrono build directory for this configuration and point `ChronoDir` at it. The SEA-Stack packaging step aborts if any bundled library still references a path outside the package.

---

## Checklist before configuring SEA-Stack

1. `ChronoDir` points at the folder with **`ChronoConfig.cmake`**.
2. Chrono built with **`CH_ENABLE_MODULE_PARSERS=ON`**.
3. **OpenMP** available to the SEA-Stack configure (same compiler family as Chrono).
4. If **HydroIO** is ON: HDF5 found for SEA-Stack (and compatible with Chrono if Chrono was built with HDF5).
5. If **`-VSG`**: Chrono was built with **`CH_ENABLE_MODULE_VSG=ON`** and VSG dependencies are installed.
6. On **Linux**: Chrono built with **`CH_USE_SIMD=OFF`** and explicit
   **`EIGEN_MAX_ALIGN_BYTES=16` / `EIGEN_MAX_STATIC_ALIGN_BYTES=16`** (see the
   official portable recipe above). Confirm Chrono’s installed
   `ChronoTargets.cmake` does **not** export `-march=native`.

Run **`.\scripts\windows\build.ps1 -Doctor`** (or **`./scripts/unix/build.sh --doctor`**) to sanity-check paths before a full configure.
