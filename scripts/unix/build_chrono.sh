#!/usr/bin/env bash
# Build and install Project Chrono for SEA-Stack on macOS/Linux.
#
# Implements the portable recipe in docs/build/BUILD_CHRONO.md: release tag
# 10.0.0, Parsers + HDF5 + OpenMP, CH_USE_SIMD=OFF and a 16-byte Eigen
# alignment (the Eigen ABI contract of SEAStack::Core), no Python link. On
# macOS, Eigen's internal OpenMP parallelism is off (CH_USE_EIGEN_OPENMP=OFF),
# as in the released macOS packages.
#
# Usage: scripts/unix/build_chrono.sh --prefix DIR [options] [-- CMAKE_ARG...]
#   --prefix DIR        Install prefix (required), e.g. /opt/chrono-10.0.0
#   --work-dir DIR      Source and build directory
#                       (default: ${TMPDIR:-/tmp}/seastack-chrono-10.0.0)
#   --vsg               Enable the Chrono VSG module (needs VSG, vsgXchange and
#                       vsgImGui; pass their install prefix with --prefix-path)
#   --prefix-path PATH  Extra CMAKE_PREFIX_PATH (e.g. the VSG install prefix)
#   --jobs N            Parallel build jobs (default: CMake/Ninja default)
#   -h, --help          This help
#   -- CMAKE_ARG...     Extra arguments for the Chrono CMake configure, e.g. on
#                       macOS with Homebrew:
#                         -- "-DEIGEN3_INCLUDE_DIR=$(brew --prefix eigen@3)/include/eigen3"
#                            "-DOpenMP_ROOT=$(brew --prefix libomp)"
#
# Prerequisites: git, cmake, a C++17 compiler, Eigen3, HDF5 and OpenMP (see
# docs/build/BUILD_MACOS.md). Ninja is used when it is on PATH.
#
# After a successful run, set "ChronoDir" in build-config.json to the directory
# printed at the end (the one that contains ChronoConfig.cmake).
set -euo pipefail

CHRONO_REPOSITORY="https://github.com/projectchrono/chrono.git"
CHRONO_TAG="10.0.0"
# Commit of the 10.0.0 tag. The checkout is verified against it because a
# Chrono main build can also report version 10.0.0.
CHRONO_COMMIT="9faf13dd8f1128dd75ed233a9627027b0422c3f7"

PREFIX=""
WORK_DIR="${TMPDIR:-/tmp}/seastack-chrono-${CHRONO_TAG}"
ENABLE_VSG=OFF
PREFIX_PATH=""
JOBS=""
EXTRA_CMAKE_ARGS=()

usage() { sed -n '2,28p' "$0" | sed 's/^# \{0,1\}//'; }
fail() { echo "[FAIL] $*" >&2; exit 1; }

while [[ $# -gt 0 ]]; do
  case "$1" in
    --prefix) PREFIX="$2"; shift 2 ;;
    --work-dir) WORK_DIR="$2"; shift 2 ;;
    --vsg) ENABLE_VSG=ON; shift ;;
    --prefix-path) PREFIX_PATH="$2"; shift 2 ;;
    --jobs) JOBS="$2"; shift 2 ;;
    --) shift; EXTRA_CMAKE_ARGS=("$@"); break ;;
    -h|--help) usage; exit 0 ;;
    *) echo "[FAIL] unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

[[ -n "${PREFIX}" ]] || { echo "[FAIL] --prefix is required" >&2; usage >&2; exit 2; }
command -v git >/dev/null || fail "git not on PATH"
command -v cmake >/dev/null || fail "cmake not on PATH"

# Absolute prefix: it is written into the installed libraries on macOS.
mkdir -p "${PREFIX}"
PREFIX="$(cd "${PREFIX}" && pwd)"

SOURCE_DIR="${WORK_DIR}/chrono"
BUILD_DIR="${WORK_DIR}/build"

echo "Chrono tag:     ${CHRONO_TAG} (${CHRONO_COMMIT})"
echo "Install prefix: ${PREFIX}"
echo "Work dir:       ${WORK_DIR}"
echo "VSG module:     ${ENABLE_VSG}"

echo ""
echo ">> Source"
if [[ ! -d "${SOURCE_DIR}/.git" ]]; then
  mkdir -p "${WORK_DIR}"
  git clone --depth 1 --branch "${CHRONO_TAG}" "${CHRONO_REPOSITORY}" "${SOURCE_DIR}"
fi
actual_commit="$(git -C "${SOURCE_DIR}" rev-parse HEAD)"
if [[ "${actual_commit}" != "${CHRONO_COMMIT}" ]]; then
  fail "${SOURCE_DIR} is at ${actual_commit}, expected ${CHRONO_COMMIT} (tag ${CHRONO_TAG})"
fi
echo "   [OK] ${SOURCE_DIR} at ${actual_commit}"

echo ""
echo ">> Configure"
cmake_args=(
  -S "${SOURCE_DIR}"
  -B "${BUILD_DIR}"
  -DCMAKE_BUILD_TYPE=Release
  "-DCMAKE_INSTALL_PREFIX=${PREFIX}"
  "-DCMAKE_CXX_FLAGS=-DEIGEN_MAX_ALIGN_BYTES=16 -DEIGEN_MAX_STATIC_ALIGN_BYTES=16"
  -DBUILD_SHARED_LIBS=ON
  -DBUILD_TESTING=OFF
  -DBUILD_DEMOS=OFF
  -DBUILD_BENCHMARKING=OFF
  -DCH_ENABLE_MODULE_PARSERS=ON
  -DCH_ENABLE_HDF5=ON
  -DCH_ENABLE_OPENMP=ON
  "-DCH_ENABLE_MODULE_VSG=${ENABLE_VSG}"
  -DCH_USE_SIMD=OFF
  -DCMAKE_DISABLE_FIND_PACKAGE_Python3=ON
)
if [[ "$(uname -s)" == "Darwin" ]]; then
  cmake_args+=(-DCH_USE_EIGEN_OPENMP=OFF)
  # Chrono 10.0.0 installs its libraries with a bare file name as install name
  # (libChrono_core.dylib), so programs linked against the installation fail to
  # start with "dyld: Library not loaded". Record the absolute path instead.
  cmake_args+=("-DCMAKE_INSTALL_NAME_DIR=${PREFIX}/lib")
fi
if command -v ninja >/dev/null; then
  cmake_args+=(-G Ninja)
fi
if [[ -n "${PREFIX_PATH}" ]]; then
  cmake_args+=("-DCMAKE_PREFIX_PATH=${PREFIX_PATH}")
fi
# Bash 3.2 (macOS) with set -u: an empty array must not be expanded directly.
cmake "${cmake_args[@]}" ${EXTRA_CMAKE_ARGS[@]+"${EXTRA_CMAKE_ARGS[@]}"}

echo ""
echo ">> Build"
if [[ -n "${JOBS}" ]]; then
  cmake --build "${BUILD_DIR}" --parallel "${JOBS}"
else
  cmake --build "${BUILD_DIR}" --parallel
fi

echo ""
echo ">> Install"
cmake --install "${BUILD_DIR}"

echo ""
echo ">> Verify"
config_file="$(find "${PREFIX}" \( -name ChronoConfig.cmake -o -name chrono-config.cmake \) -print | head -n 1)"
[[ -n "${config_file}" ]] || fail "no Chrono package config found under ${PREFIX}"
chrono_dir="$(dirname "${config_file}")"
# The installed targets must not export native-architecture flags: they would
# raise Eigen's default alignment in every target that links Chrono.
if grep -R -l -E -e '-m(arch|tune)=native' "${chrono_dir}" >/dev/null 2>&1; then
  fail "the installed Chrono package exports -march=native / -mtune=native (${chrono_dir})"
fi
echo "   [OK] no -march=native / -mtune=native in the exported targets"
if [[ "$(uname -s)" == "Darwin" ]]; then
  # Every installed library, and every library it depends on, must be recorded
  # by an absolute or @-relative path (see CMAKE_INSTALL_NAME_DIR above).
  for dylib in "${PREFIX}"/lib/*.dylib; do
    [[ -e "${dylib}" ]] || fail "no libraries found under ${PREFIX}/lib"
    [[ -L "${dylib}" ]] && continue
    bare_names="$(otool -L "${dylib}" | tail -n +2 | awk '{print $1}' | grep -v -E '^(/|@)' || true)"
    if [[ -n "${bare_names}" ]]; then
      fail "${dylib} records a library without a path: ${bare_names}"
    fi
  done
  echo "   [OK] installed libraries are recorded by path"
fi
echo ""
echo "Chrono ${CHRONO_TAG} installed."
echo "ChronoDir: ${chrono_dir}"
