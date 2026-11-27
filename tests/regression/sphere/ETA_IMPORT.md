# ETA import test notes (SEA-Stack)

Deep dive on the DFT eta-import pathway and how it relates to verification and comparison tests. See also the `sphere_irreg_waves_eta` row in [`../../TEST_SUITES_REFERENCE.md`](../../TEST_SUITES_REFERENCE.md).

The `sphere_irreg_waves_eta` regression compares heave from `BuildFromEtaFile`
against a frozen history from that pathway. Its RMS and maximum errors, in metres,
measure repeatability. They do not measure how closely the DFT reconstructs the
input wave or agrees with direct convolution.

The ordinary and imported-wave sphere heave regressions use an RMS limit of `1e-4 × √40001` m
(approximately 0.02000025 m) and a maximum absolute error of 0.02 m. The
40,001 reference samples define the comparison window in both run modes.
Wave reconstruction accuracy requires comparison of the reconstructed and input
surface elevation; method comparisons use the resulting forces or motions.

**Factors affecting reconstruction:**

- `BuildFromEtaFile` uses the natural Fourier frequencies of the input record.
  This test retains bins in the 0.001–1.0 Hz band, with a cap of 1,000 components.
- Frequencies outside the band are omitted. If the band contains more bins
  than the cap, the sampler retains a subset at uniform stride.

**Diagnostics:**

- `tests/regression/sphere/diagnose_eta_failure.py` — detailed analysis and hypotheses
- The regression status file records the time-grid coverage, displacement errors and limits.

## Verification vs comparison strategy for eta-import

- The **RM3 MoorDyn verification** test uses the direct convolution pathway
  (`EtaTableWaveField`) — no DFT reconstruction. This ensures reliable cross-code
  comparison against WEC-Sim/MoorDyn without spectral approximation artifacts.
- The **DFT vs convolution comparison** (`compare_eta_dft_vs_convolution_sphere_irreg`)
  reports the surface-elevation reconstruction error and the difference between
  the two heave responses separately. Both use non-gating guidelines.
- The DFT pathway remains intact in `ComponentSampler::BuildFromEtaFile` and is exercised by
  the `sphere_irreg_waves_eta` regression test.

## Excitation pathway summary

| Pathway | Wave model | Excitation | When to use |
|---------|-----------|------------|-------------|
| Direct eta convolution | `EtaTableWaveField` | IRF slow path | Verification with imported eta (faithful reproduction) |
| DFT decomposition | `BuildFromEtaFile` + `LinearDirectionalWaveField` | IRF fast path | Spectral analysis of imported eta (introduces reconstruction error) |
| Spectrum-based | `ComponentSampler::Build` + `LinearDirectionalWaveField` | IRF fast path | Standard parametric sea states (JONSWAP, PM, etc.) |
