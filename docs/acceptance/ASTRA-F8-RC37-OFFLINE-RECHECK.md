# RC37 standalone Windows evaluation package

**Restricted engineering evaluation.** Windows x64 package source `bf0ae7e5683d4d69f1a977de814036f38e96b66a`. The repository CLI UTF-8 repair at `bf0a60ff5dd7682bd496d4b476809b5ccc3121b0` is verified separately and is outside the package allowlist.

| Artifact | SHA-256 |
| --- | --- |
| `dist/AerodynamicsLab-F8-Astra-RC37-bf0ae7e5-win64.zip` | `4de6e1c4d05677c55ff3d3a958a69ba6dfaf5e5cf07d9d80e5c1243aa2412564` |
| `AerodynamicsLab.exe` | `b24534016a08c7a3019020c6bc281915750597ffe0c4c98951200b2cbfb6bc57` |
| `package_manifest.json` | `d5c38e7162840f412e358d123557da968e1fb0205f9c81b8f77e833e51f6b60c` |
| `SBOM_CycloneDX.json` | `0d7adf3852acf53473937dded6869ecbd06a1f22bcc67f35cb8da0be18e7eb19` |
| `SHA256SUMS.txt` | `a565981068405cedd7350c4b089f5e115407d2de296ee546a64850b19c041de0` |

The 346,956,773-byte archive passed ZIP integrity, all 12,705 payload checks and all 354 source comparisons. Authenticode returned `NotSigned`. The extracted release used a system-only PATH, bundled Python and OCCT, and an isolated Unicode directory. It rendered the test plate, reproduced its 1.1560278772782064 kg analytic mass, and exported STEP and DXF. Six saved study identities and their statuses survived validation, versioning and recovery. Report qualification remained DEVELOPMENT. The 10 N project thrust ceiling, potential and quad records, and timed-flow attribution passed. The software HIL fixture checked all 450 nominal frames in 150 ticks. The disconnect stopped after two ticks at 0.04 s with six accepted frames. No external firmware was executed.

RC37 and RC36 have an identical Windows executable and 12,704 identical package payloads. The changed payload is `packages/physics/validation/uq.py`. The bundled interpreter from the extracted RC37 package reproduced the three corrected hover-power and warning-time results. The other archived Windows executable tests were run on RC36, whose native code, CAD assets and worker command paths used by those tests match RC37.

## Windows workbench, regression and performance

The RC36 graphical replay built an exact propeller and tapered shell after switching from an oversized plate, and recovered that plate's original dimensions with Undo. The propeller displayed 0.119 kg and the shell 0.220 kg. Rebuilding the saved rounded plate restored its 2,184-cell timed study. Step 4 displayed Cp from −3.72 to 3.87 and hid the final-state arrows. Step 8 ranged from −6.78 to 7.08 and step 12 from −9.27 to 9.68. The PVD and three VTU files exported during step 4 were byte-identical to the original RC32 exports. Raising airspeed from 18 to 19 m/s withdrew the field and replay. Save & Continue created a child revision and preserved the original study as STALE with the same metrics and identity.

| RC36 viewport case | Frames | Mean FPS | p95 interval | Peak working set |
| --- | ---: | ---: | ---: | ---: |
| 200 parts / 9,896 triangles | 600 | 60.00 | 18.14 ms | 326,705,152 bytes |
| 2,000 parts / 60,400 triangles | 600 | 56.07 | 32.96 ms | 325,402,624 bytes |

The benchmark ran on Windows 11 build 26300 at 1920 × 1200 and 60 Hz, with an Intel Core Ultra 7 155U, integrated Intel graphics and approximately 4.5 GiB available memory at start. Other local regression and packaging jobs were active. Both runs observed 20 selection updates, zero geometry rebuilds and zero GPU uploads in the measured loop. Additional physical PC tiers and native macOS remain unverified.

The complete RC36 Windows native CTest run passed 18/18 in 1,503.76 s. Two Ubuntu WSL native tests covered the CAD changes on the same source inputs. RC35's exact-source locked backend passed 1,740 with 42 skips. Its separate CAD and worker suites passed 101 and 36 respectively. RC37's CAD and project suite passed 101. Its first selected worker run passed 25 and returned 11 memory admission refusals under concurrent load. The isolated RC37 worker rerun passed all 36. The exact RC37 locked backend completed with 1,738 passed, 44 skipped and a synthetic package-fixture failure. The test was corrected at repository source 4351506. Six release unit tests and two formerly skipped native GUI tests passed. A clean full repository run is still active. Exact-source remote CI is unrun. The required CAD dependency audit remains blocked by the Pillow advisory. The web testing dependency update passed the full audit, build and all 148 local tests. See the [dependency audit](ASTRA-F8-RC37-DEPENDENCY-AUDIT.md).

The RC36 inventory recorded 2,123 product entry sites, 769 controls and 653 scientific entries represented by 655 fixture rows. It includes 44 frozen web or HTTP sites. The 321 source-linked input runs and 16 packaged GUI outcomes exercised 311 uniquely mapped controls. Four slider actions also produced measured numeric changes. The RC37 product matrix has 344 scoped exercised entries. The scientific matrix has 35 rows of scoped evidence, including 32 passing analytical fixtures, one first-order applicability limit, the timed-study replay and the bundled hover replay. Each count uses its own denominator. See the [current audit status](ASTRA-F8-CURRENT-AUDIT-STATUS.md) for remaining limitations.

See the [platform and fixture follow-up](ASTRA-F8-RC37-PLATFORM-AND-FIXTURE.md) for the Linux staged extraction, tested scope and Windows retest.
