# Astra RC23 local repairs and qualification evidence

This follow-up extends the RC21 defect register. RC22 was built from `16573118f9a9196ac0c008bf527014231b7b707b`. RC23 adds the project interoperability repair at `1e3850d6b04d5dde69d40645c6bc2ce2c2541bd8` and uses the cross-platform test fixture correction `1a7786b`. The repair commits and test inputs are local. The evaluation candidate remains subject to the physical, platform and independent-review gates in the original audit and acceptance ledger.

The [updated defect register](ASTRA_COMPLETE_DEFECT_REGISTER_RC23.json) retains the historical dispositions and identifies the current evidence for each retest. The [verification receipt](ASTRA-F8-RC23-REMAINING.json) records the exact Windows package and evidence-archive hashes.

## New reproductions and repairs

| ID | Reproduced failure | Repair and local evidence |
| --- | --- | --- |
| A93 | Replacing the bytes of an immutable snapshot with a newer valid same-project document led Restore to accept the replacement. | `0e6d72b` validates the canonical digest of the actual bytes read and the version entry's project/revision identity, and bounds the path to the project's version directory. The initial test failed in `version-integrity-red.log` and passed after the repair in `remaining-native.xml` and `runtime-mode-green.xml`. The test preserves working state on a tampered snapshot, wrong path or wrong revision, and succeeds with the authentic snapshot. |
| A94 | Python and C++ both accepted zero and nonfinite enabled joint axes and produced solutions. The workbench's alert was conditional on the inconsistent-loop flag only. | `41a7489` validates enabled axes and rejects undefined kinematic solutions. Python tests cover seven malformed vectors and a scaled valid axis. Core tests cover three invalid vectors. `mate-axis-red.log`, `mate-axis-native-red.log`, `mate-axis-final.xml`, `remaining-native.xml`. The live Windows desktop displayed a specific invalid-axis message and a red kinematic alert without zero-state clearance metrics (`gui/invalid-mates.jpeg`). |
| A95 | A contradictory rigid assembly had `valid=false`, and both the actuator-envelope sweep and XCAF export completed. | `d6c0b64` rejects invalid solutions at each evaluated sweep sample and before STEP publication. The two failing tests and 27 passing related tests are recorded in `invalid-mates-downstream-red.log` and `invalid-mates-downstream-green.xml`. Normal `solve-mates` and `assembly-step` commands exited 2 with specific failure text and produced no STEP file. |
| A96 | A runtime-only `--no-python` change was serialized as a document edit. Opening a project could also make the menu preference disagree with the actual worker mode. | `1657311` makes the worker's runtime state authoritative and omits the obsolete project preference from new serialization. Existing documents containing the legacy field remain readable. `runtime-mode-red.log` records the dirty-state assertion failure, and `runtime-mode-green.xml` records the passing tests with the locked CAD runtime. The live updated desktop showed a never-saved draft after startup, opened the chooser directly, reopened a saved project, toggled the runtime mode while retaining **Saved**, and closed without an erroneous unsaved-edit dialog (`gui-runtime/`). |
| A97 | The strict Python project reader rejected the `custom_part_appearance` field from an actual native saved project. | `1e3850d` defines the display material in the document schema with numeric channel bounds and preserves it on save/reopen. The appearance remains outside the engineering projection. An invalid opacity is refused. `appearance-red.log` and `schema-compat.xml` retain the red and green results. |
| A98 | Python recomputed different engineering hashes from actual native saved projects because it added three unset structural fields as null. | `1e3850d` canonicalizes only the three optional overrides as absent when null in both runtimes. Explicit material values still affect the hash. The Python recovery reader verifies both valid historical and current projection hashes while preserving stored evidence. Both runtimes reproduced the mismatch in tests before the repair. `material-hash-python-red.log`, `material-hash-native-red.log`, `schema-compat.xml`, `schema-native.xml` and `lineage-probe-green.json` retain the results. |

These six fixes are evaluated within the listed inputs and paths. The malformed-axis and contradictory-assembly tests use synthetic engineering fixtures.

## RC23 Windows evaluation package

`dist/AerodynamicsLab-F8-Astra-RC23-1e3850d6-win64.zip` contains 12,707 entries and is 346,778,241 bytes. Independent extraction verified all 12,705 listed payloads, the archive CRCs and all 354 source-file comparisons. The runtime probe verified exact OCCT B-Rep, STEP export and the local Python scientific worker. The extracted launch used a system-only PATH, a folder containing Ω and disposable application state. The executable is unsigned.

| Artifact | SHA-256 |
| --- | --- |
| Windows ZIP | `0e6c7c31549081b63a7ce50a6922b02b3f3fe005d127a6fa62a161573ab75c3f` |
| AerodynamicsLab.exe | `380c785626107a6e93cb30ccc9758ed7cbcb959f8107d572723a0cda3fc44b0a` |
| WSL AerodynamicsLab | `113b5908b5bf4c99f0842a195093e0dae9b3c33b1d2869aa973a6ff921b9f6e8` |

The extracted desktop saved a 245 mm version, then saved a newer 250 mm primary. Replacing the isolated snapshot with the newer document produced the inline digest mismatch warning. The app kept the 250 mm primary saved and left both files byte-identical to their state before the failed Restore. Reinstating the authentic snapshot let the desktop restore 245 mm with **Unsaved Edits**. Both durable files retained their hashes until **Save & Continue**. The primary then matched the authentic snapshot and the app closed. See `gui-version/`.

The extracted RC23 worker, with HOME and USERPROFILE removed, refused the contradictory sweep and STEP requests with exit 2 and structured error output. It built the rounded plate at the analytic mass `1.1560278772782064 kg`, produced STEP and DXF, and preserved all valid copies of the 3,120,000-byte synthetic asset while refusing a corrupt source. The separate extracted `validate-v2`, `save-version-v2`, `list-versions-v2` and `recover-v2` workflow preserved the captured trainer's project and revision identity, display material, engineering and result digests, and saved current/stale study states. The native workbench then reopened the Python-recovered file headlessly with the same digest, the two saved studies, a clean primary, no live field and native-only mode retained. An extra interactive window check of this last step was unavailable because the Computer Use helper twice reported `foreground window did not report a process id`. File identities and worker outputs are in `packaged-worker/`, `packaged-lineage-verified/` and `recovered-native.log`.

On Ubuntu WSL the RC23 executable and local worker ran in a distinct network namespace with only the loopback interface and zero IPv4 routes. The app rendered a 1600 × 960 part frame, and the worker created a project, produced two byte-identical screening solves and exported a report with DEVELOPMENT status. The isolated run establishes offline operation for those named workflows. `offline.log` records the measured namespace, executable and output hashes.

## Local rendering and performance

The Windows graphics regression rendered 14 vehicle presets and ten shading, section and interface combinations. The two 60-frame benchmark runs measured 53.61 FPS with 200 parts and 59.00 FPS with 2,000 parts. Their p95 frame times were 32.91 ms and 22.73 ms, and peak process working sets were 327,598,080 and 325,001,216 bytes. The 2,000-part scene used 1,820 instanced components. These are measurements on the workspace host during the RC23 run. The configured benchmark checks passed for both workloads. The complete samples are in `evidence/b200.json` and `evidence/b2000.json`.

## Regression results

| Run | Result and tested source |
| --- | --- |
| Windows native and engineering-core | All 18 passed on RC23. The first three tests took 281.64 s and the remaining 15 tests took 1,257.01 s. |
| Windows backend | 1,707 passed, 34 skipped and two deselected on RC23 in 2,279.27 s. The separate graphics run passed. The deselected standalone-build wrapper repeats the engineering-core CTests. The exact RC23 CTests are recorded separately. |
| Ubuntu WSL | The final RC23 native CAD and engineering-document CTests both passed in 1,334.94 s. Both smoke frames rendered. The separate RC22 core run passed all 16 core tests. |
| Locked CAD and worker | 79 CAD and project-asset tests and 36 worker lifecycle, admission and locking tests passed on the RC22 repair path. RC23 passed a combined 33-test Python document, asset and audit verification and the extracted package's CAD and worker workflows. These checks overlap the broader suites. |
| Repository governance | Contract export, source registry, master plan, scientific dossier and capability matrix checks passed on RC23. |

The first RC22 WSL native test failed because the test fixture assumed the state directory lived inside the project root. Commit `1a7786b` corrected the test to use the same state-directory resolver as the workbench. The regenerated native fixture passed in Windows and WSL. The RC22 package staging command then exited on its final HEAD guard because the isolated test correction landed during extraction verification. All 354 packaged sources and the shipped executable matched RC22. RC23 packaging exited successfully from a clean and stable HEAD.

The first independent packaged-lineage check compared every metadata field, including timestamps supplied by the worker for older documents that lacked them. The corrected check verifies project and revision lineage, author, display values and study identifiers and digests. The complete run passed again from fresh state. Earlier observations and negative controls are retained in the archive.

## Previously partial D04 and D16

The normal native Flight command generated a native RK4 trajectory for a disposable quad. With the Pause control visible and playback running, Ctrl+O opened the Unsaved Changes Guard. Save & Continue opened the default Documents/AerodynamicsLab/Projects directory and saved the primary project to `project.v2.json`. Selecting a distinct custom-part project removed all flight replay controls and trajectory visuals. The destination Results & Lineage pane reported no CFD or FEA studies, and the viewport displayed Field Not Solved. The walkthrough covers the original D04 defect and the historical I02 first-save location. Screenshots and the saved synthetic document are in `gui-replay/`.

The independent D16 export probe created four embedded screening results. The repeated 42 GPa/5° input produced the same complete result digest and all 12 exported-file digests, despite separate output directories. Increasing the modulus to 110 GPa changed the result and CalculiX deck bytes, preserved the computational mesh digest, and reduced maximum displacement from 0.00477808 mm to 0.00182436 mm. Changing incidence from 5° to 9° produced a third result identity and different VTK bytes. All four reopened field JSON files matched their returned data. Each VTK field contained 528 surface-triangle values, agreeing with the rounded JSON pressure and stress arrays within 0.000056 in the corresponding units. The results retained `UNVALIDATED_CUSTOM`. This strengthens the original result-identity regression, within the steady screening and export formats exercised. `embedded_export_probe.py` and `embedded-export.json` retain the full hashes.

## Previously partial D19

The extracted RC22 desktop used a system-only PATH and ran two bundled Python screening jobs for the same trainer at 5.5° and 6.0°. The first became `CURRENT` upon completion, then `STALE` after the design edit. The second became `CURRENT` on the new revision. Opening another project during the third job gave `ResultSuperseded` and displayed an empty study history and `Field Not Solved` in the destination. Reopening the trainer recovered exactly the two saved records with the expected current and stale states and left the saved primary unchanged. The RC23 Python parser independently matched both native engineering hashes from the captured documents. Their request and result hashes differed across the engineering edit. The screenshots and frozen records are in `gui-packaged/`.

## Previously partial asset finding A52

The maximum-size capacity test verified and copied a synthetic 268,435,456-byte file and verified the destination. Peak Python traced allocations were 2,107,192, 2,121,261 and 2,107,360 bytes respectively. The cap-plus-one byte file was refused by verification, copying and byte reading without publishing a destination. The eight tiny reads each satisfied the memory assertion. The native 200/2,000-part benchmarks in the fresh CTest measured approximately 50 ms save and 49/39 ms open under the stated synthetic workloads. The byte-returning geometry consumer allocates for the input payload. The bounded streaming verification/copy path is regression verified at the existing file-size cap on one local host. See `asset-capacity.json`, `asset_capacity_probe.py`, `runtime-mode-green.xml` and the project asset suite.

## Historical findings retested

The current source contains the historical remediations. This follow-up records a fresh regression pass of the identified assertions without reconstructing a failing pre-remediation revision or changing RC21's historical reproduction classification. All native assertion references refer to `apps/native/tests/native_cad_tests.cpp` at the candidate source. The Python audit tests and CAD tests use the locked local environments.

| Historical IDs | Exercised current assertion area |
| --- | --- |
| D01, D02, D03, D05, D06, D11, D12, D15, D17, D18, S02 | Native independent audit section 27: display invariance, flight gating, geometry payload, failure-state propulsion, mate rank and conflicts, default dimensions, engineering identity, viscous CFD, isolation of fastener mechanics and failed OCCT publication. |
| D07, D08, D12, D13, D14 | `tests/acceptance/test_audit_remediation.py`: malformed material/solver/grid inputs, canonical identity, scorecard bounds and absent wiring. |
| D16 | Python embedded result digests were path-independent and distinguished changes in modulus. Native result, request and boundary digests remained distinct and survived save and reopen. The four new export comparisons are listed above. |
| D09, N07 | Native scalar-transfer and color-map regression, including global-only damage withholding. Tiny-value rendering and arbitrary UI clipping still require visual review. |
| D10, UI07 | Native saved study restoration and Python VLM replacement of stale native field state. |
| N01, N05, N10 | Native geometry and material invariance, exact material lookup and installed rotor positions. |
| UI01, UI03, UI04, UI06, UI09, UI10, UI13 | Native document/appearance/coupling/lineage checks, exact workplane basis, field and PBR invariance. Fresh workbench startup/save-state observation also covers UI13. |
| S03, UI08, UI09, F8-06 | Locked CAD freeform regressions, including explicit D03/S03 and UI08/UI09 tests. The whole CAD suite passed. General CAD topology remains bounded by the original contracts. |
| F8-01 | Locked Python unauthenticated-acceptance false-promotion refusal in `tests/acceptance/test_f8_industrial_maturity.py`. Physical acceptance still requires independent evidence. |
| F8-02 | Native `ctest_mms_vv --structural-fast` directly repeated the Phase 6A beam/patch fixture. The three L/h=20 cantilever errors were 2.26224%, 1.248% and 0.833503%, the patch error was 6.50521e-19 m, and all 14 negative tests passed. JSON also exported using `--dump-structural-json`. |
| F8-03 | Native F8 material-fallback negative control for unassigned secondary solids. |
| D04, D19, N06, F8-04 | Native project replacement, playback flag clearing, project and study identity, stale-result discard, recovery and historical snapshot checks. D04 and D19 also have the running replay and worker walkthroughs above. N06 and F8-04 retain broader workflow and migration limitations. |
| N02, N09, UI14, A22, A30 | Native synthetic source/electrical, material, mass and flight result checks within documented screening bounds. Existing calibration and physics limitations remain. |
| N03 | RC23 built a 240 mm rounded plate to an exact solid, invalidated the displayed exact mesh after changing its length to 245 mm, and rebuilt it. Saving, opening a different project and reopening the plate restored the 245 mm inputs. A third exact build reproduced the earlier edited volume of `0.0001327739452636557 m³` and mass of `0.20579961515866632 kg`. A separately imported STEP measured exactly 245 × 48 × 12 mm with matching volume. The general solver/topology limitation remains open. |
| A33, A82, N04, N08, A08, A09, A17, A18, A35, A49 | Prior restrictions remain in force. Scope includes controller target qualification, CPU-specific strict replay, mesh/material/force/mass limitations, and release/physical approval gates. No new independent physical evidence is available in this work. |

Historical `NOT_REPRODUCED` is a source-specific disposition. The fresh tests support the repaired behavior where named. Remaining UI visual cases and external limitations are listed explicitly in the final receipt.

## Remaining qualification

The register contains 151 records. The 90 verified repairs include 80 inherited verified statuses, four previously partial findings with new evidence and six defects reproduced and repaired here. The 13 partial findings retain specific limitations. The ten restricted findings retain their current refusal or limited claim. The 38 historical findings retain their pre-remediation reproduction status, even where the current assertions passed.

| Partial findings | Evidence still required for wider closure |
| --- | --- |
| S01, UI02 | Fresh Windows accounts and additional host/driver variation for the original multi-instance exception. These IDs describe one symptom. |
| N02, N09, A22 | Applicable measured propulsion and altered flight conditions, broader controller and flight-input qualification, plus the concept-specific calibration already listed in the register. |
| N03, UI08, UI14, A30 | Broader exact CAD topology coverage and independent material/mesh comparisons outside the tested geometries. |
| N06, F8-04 | Additional coupled-field workflow, historical migration and long-run resource evidence. |
| UI12 | More screen/DPI configurations and dense panels beyond the tested workbench. |
| A33 | Target runtime and controller hardware evidence, MISRA-C and MC/DC assessment. |

Physical bench/flight, custodian and reviewer evidence and release-system approval remain outstanding. The existing A82 controlled CPU-dispatch reproduction remains the supported strict replay evidence. The 20 registered measured campaigns retain DEVELOPMENT status. The local audit does not attest platform parity beyond the recorded Windows/WSL runs or external acceptance.
