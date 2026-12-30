# Astra RC21 Linux and offline verification

Production source `5b03013350da7db895fd41f358413db7822c4ae7`. The Windows ZIP and the [initial RC21 qualification](ASTRA-F8-FOLLOWUP.md) retain their original identities. This check adds results for the exact Ubuntu WSL build and the frozen A82 detector replay.

## Ubuntu WSL

The 16 engineering-core CTests passed on the same build as the previously reported native CAD test, giving 17 passes across the two runs. Both receipts identify the same source and the same Linux executable SHA-256, `ab35220f3b9ddd00d0e19a4f177a01eaafbba41a490b5333a7ccce79e859ef45`.

In a fresh Linux network namespace, the opened socket interface inventory contained only `lo`. The route table had zero IPv4 routes. In that namespace, the native executable rendered the part preset. The local Python worker created a synthetic project, returned byte-identical outputs for two identical solves, and exported a report. The solver identified its result as `QUASI_3D_CORRELATION_MODEL`, and the report retained `DEVELOPMENT` status. The earlier report records the Windows checks and their network scope.

## A82 detector replay

The historical runner's workflow defines no explicit BLAS thread count. Repeating the train-only fit with the count unset and set to 2 and 4 produced the same calibration digest as the earlier one-thread run. For each case five thresholds differed, by at most `6.661338147750939e-15`. Launching the historical Python interpreter through the extracted Ubuntu 26.04 base loader and its libc/libm package `2.43-2ubuntu2` produced the same digest and differences. The test loader selected both libraries from the extracted package. The Debian package SHA-256 was `c13775dc0c984403f3fcad229d14507a9f387763bd07ace1e5f93897ee6b8434`. A separate glibc experiment changed the resolved implementations of `sin`, `cos` and `sincos` by disabling AVX and FMA dispatch. The fit produced the same digest again.

QEMU CPU profiles for Skylake Server and EPYC Genoa both lacked AVX-512 support in this execution. NumPy reported X86_V3 in both probes. The frozen replay's original CPU and numerical dispatch remain unverified. The strict replay remains open and the detector remains in DEVELOPMENT.

## Evidence

The supplement ZIP and its manifest contain the two CTest results, execution logs, offline inputs and outputs, the rendered frame and the commands used for these observations. The [machine-readable receipt](ASTRA-F8-RC21-LOCAL-CHECKS.json) identifies both evidence archives, the tested executable, suite counts and the independent output hashes.

The supplement is `.local/results/astra-f8-followup/ASTRA_EVIDENCE_RC21_LOCAL_SUPPLEMENT_5b030133.zip`. To reproduce the checks on this workspace, consult the initial qualification for the WSL build and dependency paths. Use fresh scratch directories for each attempt.

```bash
bash .local/results/astra-f8-followup/linux-core-rc21.sh
bash .local/results/astra-f8-followup/verify-rc21-offline.sh
bash .local/results/astra-f8-followup/replay-a82-dispatch.sh
bash .local/results/astra-f8-followup/replay-a82-libc.sh
bash .local/results/astra-f8-followup/replay-a82-libm-dispatch.sh
```
