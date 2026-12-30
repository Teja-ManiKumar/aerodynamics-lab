# RC33 offline Windows evaluation package

The Windows x64 candidate was built from clean source `0d6bf05591394bf76cb526055397689f6a3332d4`. It includes saved timed-flow replay and the RANS execution-reporting correction.

| Artifact | SHA-256 |
| --- | --- |
| `dist/AerodynamicsLab-F8-Astra-RC33-0d6bf055-win64.zip` | `8bade507aa702a365dfb4bfc9d012df464a3c6b89e620866e45cbeee74165765` |
| `AerodynamicsLab.exe` | `bffbc090de41e3f94e1995e721ad96481286769f08617daf3d21d828b0644418` |

The 346,946,918-byte archive passed complete ZIP integrity verification and independent extraction. All 12,705 listed payload files matched their digests, and the staged source comparison found no differences. The bundled runtime passed its capability probe.

With an isolated profile, system-only PATH and the bundled runtime, the extracted desktop rendered the plate and the bundled worker rebuilt exact rounded-plate STEP and DXF. Its offline replays preserved six study histories, the 10 N thrust ceiling, potential and stock-quad evidence identities and the timed study's saved metadata and HTML field identity.

The extracted GUI opened a copy of an RC32 exact rounded-plate study, rebuilt its CAD mesh and replayed the recorded timed CFD. The re-exported PVD and all three 2,184-cell VTUs are byte-identical to the RC32 files. An independent VTK reader confirmed the saved occurrence `5de4bac3-d98d-4de7-adb4-feacfacf14f9`, matching result and field digests, three time stamps and UNVALIDATED status. PVD SHA-256 `980eff8488dcb7cc589ee4e8d287642b159ee1374fe05f1476a5449e0be6761c`.

The unsigned package is restricted to local engineering evaluation. Exact-head remote CI and independent physical acceptance remain open. The 31-entry evidence archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_0d6bf05_RC33_OFFLINE.zip` passed ZIP CRC and per-entry SHA-256 verification. SHA-256 `8e5c96c9323c5c3c7d3f5e10133897f86c244cedfd162dba69d512f5a8fed03a`.
