# RC34 standalone Windows evaluation package

The candidate was built in a clean Windows x64 Release build from `e029570048f9417afde70cddbc74ba7f9a5bc5c8`. It includes the software HIL transport and link-loss correction and the decoded IMU input repair. It remains a restricted engineering evaluation build.

| Artifact | SHA-256 |
| --- | --- |
| `dist/AerodynamicsLab-F8-Astra-RC34-e0295700-win64.zip` | `82ac008a4a2f8638ffd32c975cbea5bede675089d0b8d897f8160702cb978e97` |
| `AerodynamicsLab.exe` | `55fcee6541b4db21d7e3b8eea754003fa07b6dc5f605aa1c2cf0da2a04ba0868` |
| `package_manifest.json` | `fbc9087d4ecfa622cf4cc7e53fb30b2fa4d73bbdfffab94a9e3d82d2a6cf31fd` |
| `SBOM_CycloneDX.json` file bytes | `416202a76065b21d45bddc2fb42ba34b69549325eb3ec9fe80a6a9f405f637cf` |
| `SHA256SUMS.txt` | `5c8772136ab2773be733a63d97f913420916a5d8a83c46fccf8d7185e2095aeb` |

The 346,950,037-byte archive contains 12,707 entries. Complete ZIP integrity, all 12,705 listed payload digests and all 354 source comparisons passed. The separate digest inside the SBOM covers its canonical content. Authenticode returned `NotSigned`. The bundled runtime capability probe passed.

The independently extracted application ran from an isolated Unicode directory with a system-only PATH and separate user state. A renderer smoke generated the plate image. The bundled exact CAD worker reproduced the rounded plate's independent 1.1560278772782064 kg reference and wrote STEP and DXF. Six saved study records survived validation, versioning and recovery with their original identities and status. The supplied 10 N thrust ceiling, potential and quad study evidence identities, and timed-flow report attribution passed.

The extracted HIL worker measured a local sensor and actuator exchange with the expected two MAVLink messages and reported a host round trip of 0.4498 ms for that run. The nominal three-second simulation completed 150 steps and checked 450 frames. The injected disconnect finished after two ticks at 0.04 s and reported `INCONCLUSIVE_LINK_LOSS`. The extracted desktop independently displayed 50 biased samples, six held commands, 40 cutout steps and a verified watchdog. No serial ports or controller firmware were present. These observations support software qualification within the fixture scope.

The verified package evidence is `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_e0295700_RC34_OFFLINE.zip`. The 33-entry bundle passed ZIP integrity and all payload digest checks. SHA-256 `b5c660f09b15f45452bda3c9736b96dee91042f71b980d1d555f351fb0c807e6`.

The complete Windows native CTest run on this build passed all 18 cases in 1,290.58 s. The local JUnit receipt is `.local/results/astra-f8-remaining/hil-causal-wire/windows-native-complete.xml` with SHA-256 `d1c784217e7a4ecbe2fadd19d0208efa1af7923cdfcac5031a07e768590f61bc`. The locked CAD and project-asset suite passed all 81 cases, and the worker lifecycle and resource suite passed all 36 cases. Their JUnit identities are recorded in `.local/results/astra-f8-remaining/hil-causal-wire/windows-cad-and-workers-verification.json`. The locked backend completed with 1,740 passes, 42 skips and eight warnings in 4,187.39 s. Its XML receipt is included in the [A124 evidence](ASTRA-F8-TIMED-PRESSURE-DISPLAY.md). The 42 skips comprise 35 CAD dependency skips, including four at collection, and seven external data cases. The 81-case CAD suite covered the CAD directory and project assets. Separate RC35 follow-up covers additional CAD acceptance modules. Exact-source GitHub CI and independent physical acceptance remain open.
