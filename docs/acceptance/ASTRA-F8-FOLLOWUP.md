# Astra F8 follow-up qualification

**RC21 is a restricted Windows engineering evaluation candidate. Full release qualification remains withheld.** The production source is `5b03013350da7db895fd41f358413db7822c4ae7`. Both remediation commits are local.

The original independent audit tested the Phase 12 Windows ZIP at packaging source `ceec0e34245b709c4cb5fd7d98413334630baf47` and repository head `71618ed48e9fb174e21effa4b7d88483a60500ca`. It documented 19 confirmed defects, three suspected issues, two improvement suggestions and 40 workflow records. Its verdict was supervised exploration with engineering sign-off withheld. See the original report and 34-section assignment index in `Aerodynamics-Lab-Independent-Audit-71618ed.zip`, and the subsequent independent remediation retest in `Aerodynamics-Lab-Retest-1f7a4c5.zip`. The follow-up evidence archive embeds both verified originals.

This record extends the later RC20 audit at `384b05a1778551fd11263c27c4d9d1fc42e143e5`. The F8 baseline candidate was rejected after reproducing the second-instance access violation, rounded-plate geometry mismatch, and unsupported convergence claim. The RC20 audit retained 144 defect records and all 145 owner-prompt section dispositions. Its 2,100 product-entry records include 2,054 exercised entries. Its interface inventory records 749 exercised of 751 eligible entries on RC18, with 12 directly exercised on RC20. The scientific inventory contains 653 entries and 33 successful comparisons out of 34 predeclared comparison cases. Those counts retain their original execution scope.

## Reproduced and repaired

| Finding | Observed failure | Change and verified scope |
| --- | --- | --- |
| D04, N06 and F8-04 | Project recovery retained the previously active project's study summary. The new native test failed when it expected the recovered project's study. | Both recovery paths and Open clear transient results, playback, selection and isolation. Undo and redo are cleared on a project ID change. Saved history is reconstructed from the loaded document. An explicit unconverged status takes precedence over a contradictory legacy boolean. Saved history remains unvalidated and the live field remains unavailable. This covers the tested replacement paths and preserves the wider limitations in the historical register. |
| A92 | After restoring a previously saved arm length, the new native check found that the older version was marked clean while the newer primary file remained on disk. | Restore compares the working document against the primary document's saved state. A detached restore requires saving. The same-project target and concurrent-write digest are preserved. Save does not modify the retained version snapshot. |
| A52 | A 2,400,003-byte asset caused a single 2,400,004-byte read request on the verification path. | The verifying and copying paths use read requests of at most 1 MiB. Tests verify copied bytes, digest and refusal of a corrupt source without publishing it. The geometry consumer that returns actual bytes retains allocation proportional to the consumed asset. |

With A92, the combined register retains 145 records, including 80 fixes with targeted regression proof, 17 partial repairs, 10 detected and restricted findings, and 38 historical claims that the audit did not directly reproduce. D04, N06, F8-04 and A52 gain the scoped proof above.

A92 is high severity because exiting after a historical restore could silently discard the requested working version. The reproduction begins with a project whose primary file has a later saved dimension than its immutable version snapshot. Restore that snapshot and check the dirty-state indicator before saving. The headless check failed at `has_unsaved_changes()` on the pre-fix code. The repaired test also checks the original save target and its digest, explicit Save, and detached restoration from a different project. The source entry point is `AppWorkbench::restore_version_snapshot`.

## Local results

The final targeted Windows graphics run rendered all 14 preset frames and 10 feature combinations. The visible 60-frame workloads averaged 60.0019 FPS at 200 parts with 328,421,376 bytes peak working set and 57.1224 FPS at 2,000 parts with 325,222,400 bytes. Both exceeded the 35 FPS regression threshold and remained below 600 MiB. The 2,000-part case was slower in this run than the 59.95 FPS recorded in RC20. These are single workloads on the identified Windows host.

The worker suite passed all 36 cases on the committed source. Two earlier attempts recorded 33 and 28 passes, with remaining cases refused by the existing memory admission guard. One captured refusal shows 3,096,813,568 bytes available against a request and reserve totaling 3,153,280,000 bytes. The passing run's sampled cancel completed in 1.2761483 s and reclaimed 410,169,344 observed bytes of owned resident memory. The report describes the measured process tree.

All 18 Windows native CTests passed in 1,941.45 s. The CAD and project subset passed 77 cases on the streaming implementation. The manufactured-solution case took 1,632.02 s during the concurrent qualification runs, up from 683.46 s in the historical RC20 receipt. The two Windows test executables differ by four bytes in PE metadata. The timings were obtained under different host workloads.

The locked Python suite passed 1,697 cases and skipped 33. The isolated graphics run passed the one deselected case, giving 1,698 passes across both runs. All five CAD-dependent acceptance checks rerun in the locked CAD environment passed. These checks overlap the product suites. The backend XML and logs preserve the skip reasons.

On Ubuntu 26.04 under WSL, the exact-source native CAD regression passed in 1,057.02 s. The WSL executable also rendered part and fixed-wing smoke scenes at 1600 × 960. This is WSL verification.

Contract export, source registry and master plan checks passed. The 20 registered campaigns remain DEVELOPMENT. The plan continues to show 150 tasks.

## Extracted Windows package

The release ZIP `dist/AerodynamicsLab-F8-Astra-RC21-5b030133-win64.zip` contains 12,707 entries and is 346,773,641 bytes. The independent extraction test verified CRCs, all 12,705 listed payload digests and all 354 packaged source comparisons. The executable launched from the extracted path containing spaces and Ω, with isolated writable state and a system-only PATH. The bundled interpreter capability check passed. The executable is unsigned.

| Identity | SHA-256 |
| --- | --- |
| Windows ZIP | `8ca43d3f7d7e396d17f66a29335245de29fe1a8c013fc59646a18c7bffbd5b5f` |
| AerodynamicsLab.exe | `8bd8322330e6d3711499f618fc3ecf6ced084b1dd91d4496b3d36a299bc4c023` |
| package_manifest.json | `35d59e895b5d1d552d88664291df9bbdc32636ceae144a01a228f3173a753b84` |
| SBOM_CycloneDX.json | `e43abfe624e5a011a1cc20bff9321f1b10d8cd21f2d2321ff91cac3d08cdd84b` |
| SHA256SUMS.txt | `d913d406adb4e4c5838ef3c975fd51cfd393883df22032888118fed916a016bb` |

The extracted UI opened the RC20 synthetic rounded plate at 250 mm, saved v1, increased the length to 255 mm, saved and restored v1. The app showed 250 mm and **Unsaved Edits**. The 255 mm primary file and v1 both retained their exact bytes through Restore. On exit the Unsaved Changes Guard appeared. **Save & Continue** saved the restored state and exited with code zero. The primary bytes then matched the immutable v1. Its two stored studies retained `COMPLETED/CONVERGED` and `PARTIAL/NOT_CONVERGED`, respectively. The live stress view displayed **Field Not Solved**. The process responded to all 132 sampled checks during the 165.67 s session. The largest sampled working set was 314,507,264 bytes. These observations cover seven controls on one Windows host.

The fixture was selected from the file listing inside the isolated profile. Automated filename typing did not produce text in the native chooser during this pass.

The owner stopped Computer Use with Escape before a separate desktop recovery walkthrough started. The completed version-restore workflow and the Windows and WSL headless recovery regressions provide the recovery evidence recorded here.

The extracted interpreter verified the 3,120,000-byte transport fixture at the primary, version and recovery destinations. It classified a changed source as `corrupt_asset` and preserved the saved primary bytes. The test used the bundled code and interpreter from a separate working directory. RC21 testing did not establish network denial.

## A82 exact detector replay

The strict P0A-011 publisher replay still fails. Historical GitHub Actions job `137972502100` ran the strict check with CPython 3.11.18 on Ubuntu runner image `20261116.202.1`. The historical runtime was obtained from the GitHub Actions Python release `3.11.18-40260280589` for Ubuntu 26.04 x64. The archive SHA-256 was `0a446ea4a20256d83f10c38f05707e6028a8ecd462abcf2e89ee48fc0c3e32e7`. The Windows host's Ubuntu WSL environment used glibc 2.43 and the locked NumPy 2.4.6 and SciPy 1.17.1 wheels. This host exposes NumPy X86_V2 and X86_V3. The original runner's CPU and loaded dispatch path were not recorded. [Historical run](https://github.com/god88844-hub/aerodynamics-lab/actions/runs/45254467995) · [Published runtime](https://github.com/actions/python-versions/releases/tag/3.11.18-40260280589)

| Fresh process, train-only fit | Differing thresholds | Largest absolute difference |
| --- | ---: | ---: |
| Historical Python, default dispatch | 5 | 6.661338147750939e-15 |
| OpenBLAS Nehalem | 6 | 1.1102230246251565e-14 |
| OpenBLAS Sandybridge | 6 | 1.1501910535116622e-13 |
| OpenBLAS Haswell | 5 | 6.661338147750939e-15 |
| OpenBLAS Zen | 5 | 6.661338147750939e-15 |
| Nehalem with NumPy AVX2 and FMA3 disabled | 6 | 1.1102230246251565e-14 |

The frozen JSON SHA-256 is `ea4986afe82f65bbf249437f47a3fd6ba63a206c180b9604a2eb1ad6ee2926e7`. The archived calibration SHA-256 is `cc2587ac7727c9ebd9f3904a0a023533e4c9eaa5b633d62c046817df5aaf4633`. The default historical runtime produced `0e3b0b65ada8a8afa9519978e930f0f44c14268711e864a987d1a50952bcdae1`. This rules out matching the Python release alone as a sufficient condition for exact reproduction. The particular source of all downstream differences remains unresolved. RC20's recorded decision comparison retained two healthy false alarms. The frozen gate, decisions and calibration are unchanged. The detector remains DEVELOPMENT and physically unaccepted.

The archived replay command takes the pinned UAV-FD publisher originals from the workspace, following [P0A-011](P0A-011.md). The evidence archive preserves the train-only probe and the environment-selection shell script alongside the raw output.

```bash
python scripts/benchmark_p0a_011_uav_fd.py --originals data/local/source-physical/UAV-FD --check
```

## Reproduction

Use a clean local checkout of the source revision identified in the release manifest. [Development environment](../dev_guide.md)

```powershell
cmake -S apps/native -B .local/rc21-native-build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build .local/rc21-native-build --parallel 4
$env:LAB_CAD_PYTHON = (Resolve-Path '.local/cad-venv/Scripts/python.exe').Path
$env:LAB_PYTHON = $env:LAB_CAD_PYTHON
$env:LAB_TEST_CAD = '1'
ctest --test-dir .local/rc21-native-build --output-on-failure
& $env:LAB_CAD_PYTHON -m pytest tests/cad tests/integration/test_project_assets.py
```

For version restoration, open a disposable project and save a version snapshot. Change an engineering dimension and save the project file again. Restore the first snapshot from the File menu. Verify that the prior dimension returns, the primary file keeps its newer bytes and the app requests a save on exit. Choose **Save & Continue** and verify that only the primary file is updated. The headless recovery test creates two disposable projects with distinct saved study records and calls the project-ID recovery entry point. It verifies that study summaries belong to the recovered project, the live field is unavailable and Undo cannot apply the other project's parameters. The File menu recovery action targets the active project's recovery snapshot or a legacy autosave.

For the Windows ZIP, the follow-up scripts in the evidence archive stage the pinned executable and a verified copy of the standalone Python runtime, run the bundled capability probe, extract the archive to a fresh Unicode path and compare tracked payload sources with Git. The package assets probe uses the extracted interpreter and actual bundled project workflow to validate primary, recovery and version copies. The original and later audit archives retain their own reproduction instructions, fixtures, reports and checksums.

## Remaining qualification

The audit supports a restricted engineering evaluation. Exact-source remote CI was outside the local-only execution. Independent physical experiments, authentic measurement custody, prospective threshold approval and qualified review remain open. Hardware-in-the-loop, additional physical PC tiers, native interactive macOS, Windows signing and Apple notarization require external resources. Follow-up persistence and resource results do not add physical acceptance. Unsupported solver domains and workflows retain their existing refusal or DEVELOPMENT status.

The archived RC20 qualification report preserves the separate mathematical, numerical, CAD, scientific, interface, workflow, stability and package verdicts and their coverage limits. The RC21 application executable changed, so those earlier interactions retain their original source identity. RC21 adds the seven directly observed desktop controls and the exact software, platform and package checks recorded here.

## Local artifacts

- RC21 Windows package at `dist/AerodynamicsLab-F8-Astra-RC21-5b030133-win64.zip`.
- Evidence archive at `.local/results/astra-f8-followup/ASTRA_EVIDENCE_RC21_5b030133.zip`, with the post-write payload verification in `.local/results/astra-f8-followup/evidence-verified.json`.
- Machine-readable summary in [ASTRA-F8-FOLLOWUP.json](ASTRA-F8-FOLLOWUP.json). The bundle embeds this report, the original independent audit, its retest and the preserved RC20 evidence with individual payload digests.
