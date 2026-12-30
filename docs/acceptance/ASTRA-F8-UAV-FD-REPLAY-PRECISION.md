# Exact replay of the frozen UAV-FD vibration calibration

The pinned-source P0A-011 test refused exact equality on the RC37 source. The runner accepted all eight original recording hashes, used the original training and evaluation split, and reproduced the six per-recording decisions and their detailed outputs. The difference is confined to the fitted vibration calibration and the digest that identifies those exact values. It is independent of the A126 hover-endurance repair.

| Execution environment | Scalar differences | Largest absolute delta | Largest ULP delta |
| --- | ---: | ---: | ---: |
| Windows locked backend Python 3.11.9, NumPy 2.4.6, SciPy 1.17.1 | 10 | 7.327471962526033 × 10⁻¹⁵ | 66 |
| Windows extracted RC37 interpreter 3.11.15 and numerical libraries with checked-out benchmark | 10 | 7.327471962526033 × 10⁻¹⁵ | 66 |
| Ubuntu WSL Python 3.11.15, NumPy 2.4.6, SciPy 1.17.1 | 9 | 6.661338147750939 × 10⁻¹⁵ | 60 |

The changed fields are threshold or centre values from the linear detrending and Lomb–Scargle vibration path. The recorded calibration digests differ as expected when any scalar changes. The historical benchmark and detector computation functions still match the frozen source. Single-thread BLAS runs and two Windows Python builds reproduced the Windows difference. The earlier RC21 audit isolated the dependency on OpenBLAS CPU dispatch and reproduced the exact frozen values under emulated AVX-512. The RC37 native measurement is a recheck of A82. [RC21 controlled replay](ASTRA-F8-RC21-REPLAY.md)

The original test and frozen artefact retain their exact-byte requirement. The source recheck provides decision replay on the eight pinned recordings and retains the classification of four detected faults and two alarms on healthy recordings. It supplies zero independent physical acceptance. The other six opted-in SIT, UIUC, UAV-FD and QDrone2 tests passed with their local pinned files.

The RC37 checkpoint reran the committed Skylake Server emulation recipe with all eight pinned recordings. The complete P0A-011 CLI comparison passed bit-for-bit on Python 3.11.18, NumPy 2.4.6 and SciPy 1.17.1 under Intel SDE 10.17.0. The frozen artefact hash matched before and after. The native Windows and Ubuntu WSL calibration differences remain reproducible. Both receipts retain DEVELOPMENT status.
