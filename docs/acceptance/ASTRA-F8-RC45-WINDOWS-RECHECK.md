# RC45 Windows package and live desktop recheck

RC45 source is `95d07f10b335911448d3099165e23aeb1ae3553e`. The unsigned Windows ZIP has 346,960,757 bytes, 12,707 entries and 12,705 manifest payloads. Every ZIP member passed CRC and the checked payload files matched SHA-256. All 354 compared production source files matched the clean checkout. The archive was freshly extracted under a Unicode path.

| Artifact | SHA-256 |
| --- | --- |
| AerodynamicsLab-F8-Astra-RC45-95d07f10-win64.zip | `dee6723fb579089fe7021afa2a25cea814e0e8700fe63529caa9516c443bd3ad` |
| AerodynamicsLab.exe | `eb9fa22edda61f84ce962913d429d355e74824f1f604412385311dc4effed207` |
| package_manifest.json | `72ea5ddf873a7e6c13b185d93b17d74bc83f5173994687e64a2d32ec39541f51` |
| SBOM_CycloneDX.json | `32920f6ce30d2b7787a17edddebba608710e6187037b042469d250ac4607f4fc` |

## Offline execution

An isolated system-only PATH launched the native application, exercised its bundled worker and reproduced the plate’s analytic mass of 1.1560278772782064 kg. STEP and DXF exports passed. A saved project contained six study records with four stale and two current. Version, recovery, transient flow, packaged propulsion and Development report checks passed. The nominal HIL software probe verified 450 frames in 150 ticks. The injected disconnect stopped at 0.04 seconds. The package used its own interpreter and no external controller firmware was exercised.

The bundled uncertainty worker refused all six invalid inputs, preserved squared distance 4/3 after rescaling and reported variance 3 for the linear covariance fixture. The variance indices stayed within their declared tolerance after a change in origin or units. The nine-outcome case reported one feasible result and a 120 s conditional mean. The cancelled-only case returned no endurance estimate. These are Development and software checks.

## Interactive project workflow

The Windows workbench created a synthetic Fixed-Wing Trainer from the menu and saved the project under a Unicode filename. A version snapshot kept revision 1 at a displayed wingspan of 1.65 m. The increment control showed 1.70 m in revision 2. Restoring the snapshot brought back revision 1 and 1.65 m. Opening the saved project after creating a blank CAD draft restored the same trainer identity and span. About opened and closed. File Exit closed the workbench. The project and 13 workbench captures bind ten menu and template controls to this archive. File-picker screenshots showing the host’s unrelated files were excluded from the evidence.

A second foreground session created an unsaved Tiltrotor VTOL draft and exercised the graphics modal. Low, Medium and High reported 0×, 2× and 4× active MSAA. The ambient occlusion control changed the driver-status display off and back on. Projection switched to orthographic and back. Closing settings and cancelling the template picker preserved the displayed draft identity and revision. The 13 captures under `interactive-templates/` bind ten scoped controls, four of which had no prior scoped observation in the current matrix.

A third foreground session opened the preserved trainer in an isolated test profile. Save Copy wrote a byte-for-byte duplicate. Fork created new project and revision IDs, linked both original IDs, and started at revision 1. All top-level document fields outside metadata matched the original. Both files reopened at the original 1.65 m span. After a 1.70 m edit, the Edit menu and feature-tree undo and redo controls returned the expected geometry at revisions 3 through 6. Cancel preserved the unsaved 1.70 m revision 6. Discard then allowed opening the fork without modifying the original file. The three projects and 13 workbench captures under `interactive-project-lineage/` support nine control rechecks, eight newly scoped in the current matrix.

## Renderer measurements

The Intel Core Ultra 7 155U host used integrated Intel graphics, driver 32.0.101.6790 and a 1920 × 1200 display at 60 Hz. Other regression work was active. Each case measured 600 frames after warmup in the visible compositor-paced workbench. Each setting was run twice.

| Fixture and graphics preset | Mean FPS in two runs | p95 frame time in ms | Peak working set in MiB |
| --- | ---: | ---: | ---: |
| 200 parts, low | 43.22 / 40.36 | 36.49 / 34.77 | 308.04 / 310.30 |
| 200 parts, high | 36.29 / 44.45 | 49.99 / 34.54 | 307.46 / 309.55 |
| 2,000 parts, low | 49.59 / 44.34 | 33.66 / 35.55 | 307.82 / 309.12 |
| 2,000 parts, high | 36.59 / 37.38 | 46.94 / 37.02 | 308.82 / 309.00 |

Both display presets rendered 9,896 triangles for the 200-part fixture and 60,400 for the 2,000-part fixture. Every measured loop updated selection 20 times with zero geometry rebuilds and GPU uploads. The measurements cover this host under concurrent load. They do not establish quiet-host performance, scanner throughput or additional hardware tiers.

## Release qualification still open

The Windows Release build passed all 18 registered native tests in 2,672.64 seconds. CTest collected and executed 18, with zero failures, skips or disabled tests and exit code zero. `rc45-current/windows-native-complete.xml` records every case. The engineering core was compiled into the native build and exercised by the registered engineering CTests.

The initial locked CAD sweep passed 73 of 81 tests. Eight reusable-worker tests were refused under the real memory-admission gate during concurrent work. The isolated retry passed all 81 CAD and project tests in 287.19 seconds, with one CadQuery warning. Its separate worker suite passed 36 tests in 136.60 seconds. Both completed with exit code zero and no skips. The retry uses the normal memory admission limits.

The locked backend environment reported 1,757 passes, 42 skips, zero failures and eight warnings in 5,487.02 seconds, with exit code zero. Pytest collected 1,795 executable items plus four collection skips. The XML contains 1,799 records including those four. The 42 skips cover optional CadQuery imports and seven opt-in Development replays. The CAD and project retry used the separate locked CAD environment. All 11 CadQuery-dependent acceptance cases additionally passed there in 119.51 seconds, with one CadQuery warning. `backend/all.xml` and `backend/all.log` retain the per-case outcomes and skip reasons. The two locked environments' counts overlap.

The seven opt-in replays were repeated using publisher files already in local custody. The first Windows run had three optional-reader failures and one native detector tolerance mismatch. With the isolated openpyxl 3.1.5 reader, 70 of the 71 tests across the seven files passed, including six of the original opt-in skips. The remaining P0A-011 native bitwise mismatch was reproduced. The historical Python 3.11.18 and emulated Skylake Server dispatch reproduced the committed eight-recording Development delta exactly on RC45. The strict historical command required the preserved CRLF checkout bytes of its frozen JSON. The plain Linux Git archive had LF bytes and failed that precondition. Both receipts are preserved. Native cross-CPU bitwise portability remains restricted under A82. These replays keep the historical Development status and do not supply independent physical evidence.

The [Linux package and native recheck](ASTRA-F8-RC45-LINUX-RECHECK.md) records the WSLg package evidence and CAD worker rerun. Signing, remote CI and independent physical acceptance remain open.

The offline receipts are in the local `rc45-current/extracted-replay/` and `runtime-uncertainty/` folders. Foreground and performance receipts are in `interactive-qualification/` and `performance/`. All paths are relative to the local audit workspace.
