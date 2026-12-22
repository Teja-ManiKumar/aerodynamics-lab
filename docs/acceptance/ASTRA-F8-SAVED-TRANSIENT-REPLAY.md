# Replaying a saved timed conformal flow study

Source `c1c2a849967774788b9bb2f0f7ef01ad9634bb69`.

RC32 saved the study identities but cleared the retained result arrays when a project reopened. The current desktop Results panel adds **Replay Saved Timed Flow** to completed current timed studies. For exact CAD, rebuild the original geometry first if the study is awaiting mesh verification. The workbench recomputes the saved stationary flow and compares the analysis mesh, request, numerical configuration, computational mesh, boundary conditions, source, output, result, all sampled fields, sample count and final elapsed time. Export becomes available only when those identities reproduce. The original study occurrence remains in the history, with no duplicate record or physical qualification change.

The recorded 948-cell RC32 project from the prior Windows run was reopened from independent copies in Windows and Ubuntu WSL. Both workbenches reproduced occurrence `58fee6ac-b2c1-45e9-8998-d0c2eb7af3c8` and result SHA-256 `25773dd3bc78b717d0e6d936da057df46128da82a08273d2add2bed498b36028`. The persisted evidence record was identical to the original in each case. Each platform produced four byte-identical files matching the original exports:

| File | SHA-256 |
| --- | --- |
| `flow.pvd` | `c04dc52afa5aea94fb20e4662ff663684db0f6f0e3c3fe5db1efb091ec658cf7` |
| `step-4.vtu` | `ebef92c37da3af27a8c15f198d54e9c55c09d78bb4ba2a16024078216f386110` |
| `step-8.vtu` | `d2f5aab890941dc267d36134f01d2102fc9e39e368c27cd74500792dfc17bd97` |
| `step-12.vtu` | `30aba13bac749ef8f1ba8d4f075c985e4dbe55b2c08b1ce061552940958b16f2` |

A separate native Windows GUI replay opened an isolated copy of the project produced by the independently extracted RC32 application. Rebuilding the rounded plate with OCCT returned the original 2,184-cell study `5de4bac3-d98d-4de7-adb4-feacfacf14f9` to CURRENT. The replay action restored the pressure display and the export button. All four output files from the GUI had the same SHA-256 as the corresponding files exported by RC32 itself, including PVD `980eff8488dcb7cc589ee4e8d287642b159ee1374fe05f1476a5449e0be6761c`.

The native regression exercises the run, save, reopen, replay, export and byte comparison. It also tests a wrong stored field digest and a changed airspeed, both of which refuse restoration. Contract, registry and generated master-plan checks passed.

The recovery feature is numerical replay of the recorded supported study. Historical arrays outside the verified replay format require their own persisted evidence. A mismatch in solver or geometry identity withholds export. The short stationary development window, moving-body studies, older result formats, other platforms and physical qualification retain their original limitations. RC32 predates replay support.


Each platform also completed 48 consecutive replays, alternating between two distinct occurrences of the same 948-cell study. Every replay selected the intended occurrence, reproduced its result digest and preserved both history entries. On Windows, elapsed time was 90.60 to 118.38 ms per replay in this workload, with 158–159 process handles, a peak sampled private allocation of 6,565,888 bytes and a peak sampled working set of 22,179,840 bytes. Ubuntu WSL completed the same 48 replays. These tests provide bounded session evidence on the tested host and workload.

All three selected Windows CTests passed in 324.50 seconds and both Ubuntu WSL CTests passed in 818.82 seconds. The 44-entry local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_c1c2a84_TRANSIENT_REPLAY.zip` passed CRC and per-entry SHA-256 verification. SHA-256 `904129fe12cd6f848a5b3432a289660b39a73e4ffb2cdd364f0c2d12e1c08b63`.
