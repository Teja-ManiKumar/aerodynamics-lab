# RC32 offline Windows evaluation package

The RC32 Windows x64 candidate was built from clean source `319b8ca59ba4607784e00cd38e451a738b691984`. It includes the timed conformal volume export and the RC31 checkpoint and mesh repairs.

| Artifact | SHA-256 |
| --- | --- |
| `dist/AerodynamicsLab-F8-Astra-RC32-319b8ca5-win64.zip` | `48e8d3a31573976aaac9d16b5e546c283a2bd40559dc6d2a1c114cfc03a3db5b` |
| Packaged `AerodynamicsLab.exe` | `f825d88b518a80bd75eacecfc7b620b6d27ce4276c269ea1604570a9abe0c44f` |

The 346,941,120-byte ZIP passed complete CRC verification, independent extraction and manifest digest checks. All 12,705 payload entries matched and the bundled runtime passed capability verification. The package check found no staged source differences against the named commit.

With a fresh profile and system-only PATH, the extracted renderer and bundled worker passed offline checks. These covered exact rounded-plate STEP and DXF, six-study recovery with preserved lineage, potential screening and stock-quad study identity, and the independently replayed 10 N propulsion ceiling. The bundled worker verified the saved timed study on the 948-cell fixture and rendered its field digest and end time in the engineering report.

The extracted desktop independently built the exact plate and ran the timed study. The Results button wrote the PVD and three 2,184-cell VTUs. A VTK reader verified that all expected arrays were readable and finite. The steps and times matched the PVD index, and the last time, qualification and study identities matched the recovery record. The last time was `6.911057495691606e-06` s and the exported PVD SHA-256 was `980eff8488dcb7cc589ee4e8d287642b159ee1374fe05f1476a5449e0be6761c`.

RC32 is unsigned and restricted to engineering evaluation. Exact-head remote CI and physical acceptance remain open. The local 29-entry verification archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_319b8ca_RC32_OFFLINE.zip` passed full integrity and per-entry digest checks. SHA-256 `843cf59a02c200330fa3a03eb29743fb995e6fe5db18b90fa4b1fe6002511b2d`.
