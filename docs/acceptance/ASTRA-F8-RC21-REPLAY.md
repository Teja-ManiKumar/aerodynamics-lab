# RC21 exact detector replay and final local checks

**The strict P0A-011 replay was reproduced in a controlled, emulated AVX-512 environment.** The tested production source remains `5b03013350da7db895fd41f358413db7822c4ae7`.

## Detector replay

The earlier [RC21 qualification](ASTRA-F8-FOLLOWUP.md) recorded a strict replay failure on the local Windows and Ubuntu WSL hosts. The [additional local checks](ASTRA-F8-RC21-LOCAL-CHECKS.md) found that changing BLAS thread counts, glibc packages and libm dispatch did not resolve it. The host and the available QEMU profiles exposed X86_V3.

Intel Software Development Emulator 10.17.0 was downloaded from the official [Intel release](https://www.intel.com/content/www/us/en/download/684897/intel-software-development-emulator.html). Its Linux XZ archive matched the published SHA-512:

```text
9c6d0d012648cb50eadb63d9fcb5813ae0d5dd253ac86201618e88742dfe5a30d6d184c8255243cb8a2047d6c36c772f40aa6fca5676c2858c30ef6b667cda43
```

The historical CPython 3.11.18 interpreter, NumPy 2.4.6 and SciPy 1.17.1 were used. NumPy reported the dispatch features below while running the unmodified two-recording training adapter. The frozen calibration digest is `cc2587ac7727c9ebd9f3904a0a023533e4c9eaa5b633d62c046817df5aaf4633`.

| Tested environment | Differing thresholds | Maximum absolute difference | Exact frozen calibration |
| --- | ---: | ---: | --- |
| Native Ubuntu WSL, X86_V3 | 5 | 6.661338147750939e-15 | Failed |
| Emulated Skylake Server, X86_V4 | 0 | 0 | Passed |
| Emulated Ice Lake Server, AVX512_ICL | 0 | 0 | Passed |
| Emulated Sapphire Rapids, AVX512_SPR | 0 | 0 | Passed |
| Skylake Server with NumPy X86_V4 disabled | 0 | 0 | Passed |
| Skylake Server with OpenBLAS Haswell forced | 5 | 6.661338147750939e-15 | Failed |

The controlled BLAS override reproduces the same differing calibration SHA-256,
`0e3b0b65ada8a8afa9519978e930f0f44c14268711e864a987d1a50952bcdae1`, on the same emulated CPU. The experiment establishes an OpenBLAS dispatch dependency in the tested environment. The original runner's exact CPU remains unknown.

The full pinned eight-recording command with `--check` passed under Skylake Server emulation. A second execution through the committed reproduction script passed the same check. The P0A-011 opt-in acceptance suite passed **19/19**, including the live publisher comparison, with no skips. The frozen JSON file retained its SHA-256 in both full checks, `ea4986afe82f65bbf249437f47a3fd6ba63a206c180b9604a2eb1ad6ee2926e7`.

This resolves the historical exact-replay reproduction under a documented environment. Native cross-CPU bitwise portability remains restricted under A82. The detector retains its original two healthy false alarms, the limitations of the pinned recordings and DEVELOPMENT classification. The scientific thresholds, decisions and source bytes remain frozen.

## Reproduce locally

Obtain the [historical Python 3.11.18 release](https://github.com/actions/python-versions/releases/tag/3.11.18-40260280589) Ubuntu 26.04 x64 archive. Its SHA-256 is `0a446ea4a20256d83f10c38f05707e6028a8ecd462abcf2e89ee48fc0c3e32e7`. Extract it and the verified Intel emulator into isolated workspace directories. Install the locked Linux backend wheels using the repository's hash-verified dependency lock. Acquire the eight pinned originals using the procedure in [P0A-011](P0A-011.md).

Run from Ubuntu WSL in the project root with the appropriate runtime, wheel and SDE directories. The script checks the interpreter and library versions and the frozen artifact digest, then invokes the unchanged benchmark command.

```bash
bash docs/acceptance/reproduce_p0a011_x86_v4.sh \
  .local/results/astra-f8-followup/replay-runtime/python \
  .local/results/astra-f8/tmp/linux-numeric/target311 \
  .local/results/astra-f8-followup/intel-sde/sde-external-10.17.0-2026-12-02-lin \
  data/local/source-physical/UAV-FD
```

The emulator was used solely for the numerical reproduction in the audit workspace. It is an optional diagnostic dependency outside the standalone desktop package.

## Extracted Windows runtime and governance

The extracted RC21 bundled interpreter completed the 48 archived dispatch cases with 26 successful operations and 22 expected refusals. Request-source hashes and return codes matched all 48 RC20 records. Two rounded-plate construction paths produced valid seven-face B-reps. The analytical reference volume was `0.0007316632134672193 m³`, with recipe mass error zero and slot mass error `2.220446049250313e-16 kg`.

All five governance checks passed, including the scientific dossier and capability matrix. The backend and CAD dependency audits found no known vulnerabilities at the time of execution. The dependency lock files, web implementation and frozen campaign files match RC20.

## Final local status

The [preserved RC20 audit](../review/astra-f8-rc20/README.md) now has its primary reports, defect register, matrices and owner-prompt dispositions in local Git. The Windows RC21 installer and the verified evidence ZIPs remain local. The earlier RC21 reports record the exact Windows and Linux regression results, package integrity and stopped desktop recovery walkthrough.

RC21 remains a restricted engineering evaluation candidate. The remaining independent physical qualification, external custody and review, native cross-platform or hardware-tier verification beyond available results, signing and exact-source remote CI gates retain their documented requirements. The owner requested local commits.
