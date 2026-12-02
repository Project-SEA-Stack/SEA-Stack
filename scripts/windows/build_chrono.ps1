<#
.SYNOPSIS
  Build and install Project Chrono for SEA-Stack on Windows.

.DESCRIPTION
  Implements the recipe in docs/build/BUILD_CHRONO.md: release tag 10.0.0,
  shared libraries, Parsers + HDF5 + OpenMP, no Python link. Counterpart of
  scripts/unix/build_chrono.sh.

  Eigen3 and HDF5 are taken from vcpkg (triplet x64-windows) when -VcpkgRoot is
  given, for example after:
      vcpkg install eigen3:x64-windows hdf5[cpp]:x64-windows

  Run from a Visual Studio x64 developer shell. Ninja is used when cl and ninja
  are both on PATH; otherwise CMake's default generator (Visual Studio).

  After a successful run, set "ChronoDir" in build-config.json to the directory
  printed at the end (the one that contains the Chrono package config file).

.PARAMETER Prefix
  Install prefix (required), e.g. C:/deps/chrono-10.0.0.

.PARAMETER WorkDir
  Source and build directory. Default: %TEMP%\seastack-chrono-10.0.0.

.PARAMETER VcpkgRoot
  vcpkg root directory. Its CMake toolchain file is passed to the Chrono configure.

.PARAMETER PrefixPath
  Extra CMAKE_PREFIX_PATH (e.g. the VSG install prefix).

.PARAMETER VSG
  Enable the Chrono VSG module (needs VSG, vsgXchange and vsgImGui).

.PARAMETER Jobs
  Parallel build jobs (default: the build tool's default).

.PARAMETER CMakeArgs
  Extra arguments for the Chrono CMake configure.

.EXAMPLE
  .\scripts\windows\build_chrono.ps1 -Prefix C:/deps/chrono-10.0.0 -VcpkgRoot C:/vcpkg
#>
param(
    [Parameter(Mandatory)][string]$Prefix,
    [string]$WorkDir = "",
    [string]$VcpkgRoot = "",
    [string]$PrefixPath = "",
    [switch]$VSG,
    [int]$Jobs = 0,
    [string[]]$CMakeArgs = @()
)
# Native tools write progress to stderr; failures are detected via exit codes below.
$ErrorActionPreference = 'Continue'

$ChronoRepository = "https://github.com/projectchrono/chrono.git"
$ChronoTag = "10.0.0"
# Commit of the 10.0.0 tag. The checkout is verified against it because a
# Chrono main build can also report version 10.0.0.
$ChronoCommit = "9faf13dd8f1128dd75ed233a9627027b0422c3f7"

function Fail([string]$msg) { Write-Host "[FAIL] $msg" -ForegroundColor Red; exit 1 }

foreach ($tool in 'git', 'cmake') {
    if (-not (Get-Command $tool -ErrorAction SilentlyContinue)) { Fail "$tool not on PATH" }
}

if (-not $WorkDir) { $WorkDir = Join-Path $env:TEMP "seastack-chrono-$ChronoTag" }
New-Item -ItemType Directory -Force -Path $Prefix, $WorkDir | Out-Null
$Prefix = (Resolve-Path -LiteralPath $Prefix).Path -replace '\\', '/'
$WorkDir = (Resolve-Path -LiteralPath $WorkDir).Path
$sourceDir = Join-Path $WorkDir "chrono"
$buildDir = Join-Path $WorkDir "build"
$enableVsg = if ($VSG) { 'ON' } else { 'OFF' }

Write-Host "Chrono tag:     $ChronoTag ($ChronoCommit)"
Write-Host "Install prefix: $Prefix"
Write-Host "Work dir:       $WorkDir"
Write-Host "VSG module:     $enableVsg"

Write-Host "`n>> Source"
if (-not (Test-Path -LiteralPath (Join-Path $sourceDir ".git"))) {
    & git clone --depth 1 --branch $ChronoTag $ChronoRepository $sourceDir
    if ($LASTEXITCODE -ne 0) { Fail "git clone" }
}
$actualCommit = (& git -C $sourceDir rev-parse HEAD)
if ($actualCommit -ne $ChronoCommit) {
    Fail "$sourceDir is at $actualCommit, expected $ChronoCommit (tag $ChronoTag)"
}
Write-Host "   [OK] $sourceDir at $actualCommit"

Write-Host "`n>> Configure"
$configureArgs = @(
    '-S', $sourceDir,
    '-B', $buildDir,
    '-DCMAKE_BUILD_TYPE=Release',
    "-DCMAKE_INSTALL_PREFIX=$Prefix",
    '-DBUILD_SHARED_LIBS=ON',
    '-DBUILD_TESTING=OFF',
    '-DBUILD_DEMOS=OFF',
    '-DBUILD_BENCHMARKING=OFF',
    '-DCH_ENABLE_MODULE_PARSERS=ON',
    '-DCH_ENABLE_HDF5=ON',
    '-DCH_ENABLE_OPENMP=ON',
    "-DCH_ENABLE_MODULE_VSG=$enableVsg",
    '-DCMAKE_DISABLE_FIND_PACKAGE_Python3=ON'
)
if ((Get-Command cl -ErrorAction SilentlyContinue) -and (Get-Command ninja -ErrorAction SilentlyContinue)) {
    $configureArgs += @('-G', 'Ninja')
}
if ($VcpkgRoot) {
    $toolchain = Join-Path $VcpkgRoot "scripts\buildsystems\vcpkg.cmake"
    if (-not (Test-Path -LiteralPath $toolchain)) { Fail "vcpkg toolchain file not found: $toolchain" }
    $configureArgs += @("-DCMAKE_TOOLCHAIN_FILE=$($toolchain -replace '\\', '/')", '-DVCPKG_TARGET_TRIPLET=x64-windows')
}
# Chrono links an HDF5 "tools" target that vcpkg's HDF5 does not export.
$hdf5Shim = (Join-Path $PSScriptRoot "..\..\cmake\ChronoHdf5ToolsShim.cmake")
if (-not (Test-Path -LiteralPath $hdf5Shim)) { Fail "HDF5 shim not found: $hdf5Shim" }
$configureArgs += "-DCMAKE_PROJECT_INCLUDE=$((Resolve-Path -LiteralPath $hdf5Shim).Path -replace '\\', '/')"
if ($PrefixPath) { $configureArgs += "-DCMAKE_PREFIX_PATH=$PrefixPath" }
$configureArgs += $CMakeArgs
& cmake @configureArgs
if ($LASTEXITCODE -ne 0) { Fail "Chrono configure" }

Write-Host "`n>> Build"
$buildArgs = @('--build', $buildDir, '--config', 'Release', '--parallel')
if ($Jobs -gt 0) { $buildArgs += "$Jobs" }
& cmake @buildArgs
if ($LASTEXITCODE -ne 0) { Fail "Chrono build" }

Write-Host "`n>> Install"
& cmake --install $buildDir --config Release
if ($LASTEXITCODE -ne 0) { Fail "Chrono install" }

Write-Host "`n>> Verify"
$configFile = Get-ChildItem -LiteralPath $Prefix -Recurse -File |
    Where-Object { $_.Name -in 'ChronoConfig.cmake', 'chrono-config.cmake' } |
    Select-Object -First 1
if (-not $configFile) { Fail "no Chrono package config found under $Prefix" }
$chronoDir = $configFile.DirectoryName -replace '\\', '/'
foreach ($dll in 'Chrono_core.dll', 'Chrono_parsers.dll') {
    if (-not (Get-ChildItem -LiteralPath $Prefix -Recurse -File -Filter $dll | Select-Object -First 1)) {
        Fail "$dll not found under $Prefix"
    }
}
Write-Host "   [OK] Chrono_core.dll and Chrono_parsers.dll installed"

Write-Host "`nChrono $ChronoTag installed."
Write-Host "ChronoDir: $chronoDir"
exit 0
