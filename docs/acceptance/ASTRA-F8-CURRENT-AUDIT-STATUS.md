# Aerodynamics Lab audit and remediation status

The clean RC57 Windows build at `12ae284` passed all 18 native tests in 2,717.15 seconds. Its unsigned ZIP also passed the isolated install, 12,713 payload hashes and bundled native, CAD, mission, composite and atmosphere replays. The archive SHA-256 is `cb1544d5bed9e489d73d2f3d026d9d7561d089e65699622219c37551eb06dfda`. The clean Ubuntu WSL build of the same source passed all 17 native tests in 1,311.24 seconds. Package parity and complete regression have separate checks. [Windows RC57 package evidence](ASTRA-F8-RC57-WINDOWS-RECHECK.md)

The RC57 Windows workbench created and edited a rounded plate, saved it to a Unicode path and reopened it after switching projects. Reopening restored the authored parameters. Rebuilding produced exact CAD, and the exported STEP reimported as one valid solid with the expected nominal volume. [Foreground CAD and project workflow](ASTRA-F8-RC57-FOREGROUND-CAD.md)

The RC57 locked backend run reached the 96% progress marker before interruption. Its process and dependent RC58 queue were gone at the next check. The retained log has no terminal result, and the exact-source full backend and CAD/worker gates remain open. The restart uses the corrected RC58 source for full regression. The RC57 interruption receipt records removal of 658,399,230 bytes in disposable test files and 340 test symlinks.

Native startup, exact CAD and a 200-step mission ran in a route-free Ubuntu WSL namespace using the RC57 source and executable with a retained portable interpreter. The standalone RC58 package has a separate replay in its verification queue. [Network isolation evidence](ASTRA-F8-RC57-NETWORK-ISOLATION.md)

The original 57-solid N04 quad replay reproduced the historic Medium-grid solid volume and wall area. The clean RC57 core refused all five configurations including the refined limit. The finest grid sampled every solid while still encountering 63 split bricks. The viscous method's unsupported regime remains restricted. [Archived quad domain verification](ASTRA-F8-N04-ARCHIVED-CFD-DOMAIN.md)

The original quad's N08 component mass and gravity passed the workbench and three grid comparisons in the supported frame screen. Displacement varied by a factor of 2.36, and the solver withheld factors of safety. Full assembly loading and stiffness remain open. [Archived quad structural replay](ASTRA-F8-N08-ARCHIVED-QUAD-MASS.md)

RC57 source `12ae284` corrects two CFD findings. The fixture's exposed-area reference now measures the exterior union. The viscous solver clears the published convergence flag when final numerical admission fails. The ten-shape suite and 13-case reference replay passed. The aligned sparse-frame flow stopped at the iteration limit. The diagnostics fix at `e4a8884` distinguishes missing package payloads from links. The follow-up at `1d12b9d` preserves a converged potential-flow fallback in saved studies. The current register records 218 findings, including 201 scoped regression-verified repairs, six partial repairs and 11 restrictions. [Ten-shape CFD audit](ASTRA-F8-TEN-SHAPE-CFD-AUDIT.md) · [Saved participant convergence](ASTRA-F8-CONFORMAL-PARTICIPANT-CONVERGENCE.md) · [Package integrity fault checks](ASTRA-F8-RC57-WINDOWS-RECHECK.md)

**RC56 at `2cdbdc58` is under restricted engineering evaluation.** The Windows build passed the complete 18-test native suite in 2,554.28 seconds, with zero errors, skips or failures. The clean candidate's executable SHA-256 is `0b37ce88f699159b13918517cfc0fb5dcd480208f6a2d9aedca39ee148e6d438`. The evidence is in `rc56-current/windows-ctest.xml` and `windows-build-identity.json`. Installer, Linux and backend results have separate verification gates.

The original December 15 N03 project, STEP and solver request reproduce the mass and geometry discrepancy. On the candidate, the native controller and serialized worker input agree with the measured stadium volume and nominal mass before and after reopening. Eight separate CAD checks passed. The 28-entry archive `ASTRA_EVIDENCE_2cdbdc58_ORIGINAL_ROUNDED_PLATE.zip` passed entry and checksum verification and has SHA-256 `46e543ac6886fa3a0f80b75cb3dadcb938fc7af3f2754c4975dfcf051b5d407e`. [Original rounded-plate audit](ASTRA-F8-N03-ORIGINAL-PROJECT-REPLAY.md)

## Earlier software and qualification receipts

**Restricted engineering evaluation.** The unsigned Windows RC49 ZIP at `3c72e49` passed archive, installer, native launch and bundled OCCT checks. Both RC48 archives at `1448c86` passed integrity and extracted offline workflows on Windows and Ubuntu WSLg. The RC48 native suites passed 18 Windows tests and 17 Linux tests using the verified RC47 binaries, whose native build inputs match. The RC48 full locked Python run ended before producing a final result. Exact-source remote CI remains unrun. There are zero independent physical acceptances. [CAD and mass-property replay](ASTRA-F8-CAD-AND-MASS-REPLAY.md) · [EWIS route and export](ASTRA-F8-EWIS-ROUTE-AND-EXPORT.md)

RC48 Windows ZIP SHA-256 is `7d1221cb0ca5eac466fa80a19188d94dcf857f56ef0357286a676b19ece6048b`. Its verified archive has 12,707 entries. The Linux AppDir SHA-256 is `7c002e09e50f8d7a5a0632296b4ade18149a38c62c4e2f069602568f3422ca01`, with 13,851 verified entries. Archive, offline replay and native test receipts are under `rc48-current/`.

The Windows ZIP installation fix at `3c72e49` passed the eight-case locked Windows source-binding suite and the normal installation path from RC49. Installation verified all 12,705 payload files after launching the installed app and its bundled worker. The ZIP SHA-256 is `4ec45bb0f938dce28056c73e99252d00b06d6226bbaaa6d9a77c93643e9cb55f`. [Windows ZIP installation and recovery](ASTRA-F8-WINDOWS-INSTALLER-RECOVERY.md)

The Linux RC50 archive at `6187c78` passed its 13,852-file comparison and native launch through the corrected AppRun. Windows RC49 and Linux RC48 and RC50 reproduced the same CAD fixture and nominal RK4 telemetry. A separate release inventory check found that RC50’s bundled SBOM omitted its 86 Python distributions and native executable hash. [Bundled runtime origins and Linux launcher](ASTRA-F8-BUNDLED-RUNTIME-ORIGINS.md)

Linux RC51 at `1e2bc30` corrected the resource paths, passed a fresh 13,852-file extraction check and ran its exact AppRun and bundled workers under Ubuntu WSLg. Subsequent source repairs corrected false lock discrepancies, backward fractional simulation endpoints and ignored mission settings. The 64-test mission regression, 13 production command cases and both archive metadata replays passed. [Mission execution and bundle inventory](ASTRA-F8-MISSION-AND-BUNDLE-INVENTORY.md)

Subsequent source repairs correct off-axis laminate stiffness and a false passing transverse-compression reserve in the worker. Eight analytical command cases and 25 relevant regressions passed. [Off-axis stiffness and first-ply reserve](ASTRA-F8-COMPOSITE-LAMINATE-REPLAY.md)

The unsigned Windows RC52 ZIP at `60da9a2` passed installer verification, a fresh native launch and all 12,713 installed payload checks. It also passed the bundled OCCT replay, 13 packaged mission cases and reconciliation of all 72 directly installed distributions. The archive SHA-256 is `04d766e2c1bc1e6a8ede62e1c902717779cab114f533b5ae91edf669845f6daf`. RC52 includes the mission and inventory repairs. The composite correction at `4115d3b` is verified separately in source. The RC52 package and worker receipts are under `.local/results/astra-f8-remaining/rc52-current/`.

The native source at `1a1e3b7` corrects the manufacturing reserve, coupled CLT moduli and a Hashin compression index. All nine native fixture cases, the linked core regression and the complete 18-test Windows CTest suite passed. The locked F1–F8 acceptance suite passed 56 cases on the clean production tree before the native repair. The later `810dda0` repair corrected nonlinear matrix compression and first-ply event reporting and passed its three targeted native replays. [Native composite replay](ASTRA-F8-NATIVE-COMPOSITE-REPLAY.md)

The atmosphere repair at `2cdbdc5` restores the native pressure and temperature profiles above 47 km geopotential and accepts the Python geometric altitude corresponding to the exact 32 km geopotential endpoint. The independent reference replay completed 32 native and 23 Python cases. Native phase 8 and seven focused Python tests passed. The register tracks 214 findings with 197 scoped repairs, six partial repairs and 11 restrictions. The repair awaits exact installed-release verification. [Atmosphere replay](ASTRA-F8-ATMOSPHERE-REPLAY.md)

The Section 28 reference replay verified the native linear conformal H8 operators for five admitted elements and four refused cases, with a second implementation of the stiffness condensation, stress, energy and lumped mass. Phase 6A repeated the recorded cantilever and distorted affine patch results. The comparison measured conditioning near the admitted Poisson-ratio limit and recorded the warped element's quadrature sensitivity. [Conformal H8 element verification](ASTRA-F8-CONFORMAL-H8-VERIFICATION.md)

The extracted Windows RC47 package at `1c421c1` passed archive integrity and the 42-case CAD and assembly worker replay. The RC48 release scripts use hash-verified RC47 executables with their new source payloads after confirming the native build inputs match. The backend dependency audit passed on `1c421c1`. The CAD audit still reports CVE-2026-137940 in Pillow 13.0.0 and lists no fixed version. The lock identities and scan results are in `rc47-current/lock-audits/`. [Pillow advisory](https://github.com/advisories/GHSA-rr9w-vmjp-9cg9)

On 28 December 2026, the official advisory still listed no patched version and the package index listed 13.0.0 as the latest release. The locked Matplotlib distribution requires Pillow. [Pillow advisory](https://github.com/advisories/GHSA-rr9w-vmjp-9cg9) · [Pillow release history](https://pypi.org/project/Pillow/#history)

The RC47 Development replay against the locally preserved datasets passed 70 tests on the host. The UAV-FD comparison differed at the bit level in the recorded host environment. The documented Skylake Server emulation reproduced the frozen Development result bit for bit with the same candidate source and data. These receipts carry no independent physical acceptance. [Publication and reference protocol](P0A-011.md)

The [145-section F8 assignment coverage](ASTRA-F8-ASSIGNMENT-COVERAGE.md) tracks the owner’s later, comprehensive audit and repair prompt, with links to its preserved section ledger and outstanding requirements.

## Original 34-section assignment

The original audit examined repository `71618ed48e9fb174e21effa4b7d88483a60500ca` and frozen package source `ceec0e34245b709c4cb5fd7d98413334630baf47`. The original `dist/AerodynamicsLab-RC-win64.zip` was verified at 1,214,678,076 bytes with SHA-256 `1ab644016277feb99f2e0628095092a85a4f44ed0870b480c6d6d961d1ee4d46`. The ZIP is absent from `dist/`, and a workspace search by filename did not find it. The original audit evidence ZIP is still present and was rehashed.

All original named deliverables are in `.local/results/independent-71618ed-1215/Aerodynamics-Lab-Independent-Audit-71618ed.zip`. The archive contains 931 entries and passed a complete ZIP integrity check. Its SHA-256 is `2f74a2b6314f3cb4efed1bddb88a6bcab8b173cbd5f77a2d058561052938e7ac`. The eight named report, CSV, JSON and assignment-index files match their preserved local copies byte-for-byte. The index covers all 34 assignment sections, the main report contains all 29 requested report sections, and the archive contains screenshots, logs and test projects.

The first audit recorded 685 interface sites, with 72 exercised and explicit classifications for the remainder. It reported 19 confirmed defects, two improvement findings and three suspected findings. The [current consolidated defect register](ASTRA_COMPLETE_DEFECT_REGISTER_CURRENT.json) embeds the original 24 finding records under their own IDs and preserves their reproduction steps, confidence, application identity and original evidence locators.

## Current local remediation evidence

| Register disposition | Findings |
| --- | ---: |
| Fixed and regression-verified | 184 |
| Partially repaired | 6 |
| Detected and restricted | 11 |
| Total across the expanded audit | 201 |

The RC47 Windows locked backend recorded 1,788 passes and 42 skips. F8-04 met its software criteria for coupled convergence, saved solver and mesh identity and RK4 result digests. The verified flow repairs preserve conformal pressure scaling, refuse unsupported CAD flow ports and link VTK, VTS, PVD and conformal VTU exports to their CFD source. The restart correction verifies mesh and configuration identity before loading a saved RANS state. Of the 24 original findings, 22 have verified repairs and two remain partial.

[Reproduce the RC45 checks](ASTRA_FINAL_REPRODUCTION_GUIDE.md).

The cleanup receipt verified removal of 34 generated paths totaling 26,782,384,891 bytes of file content. It covers duplicate runtime staging, an AppDir staging copy and reproducible npm dependency copies and caches. Existing installers, retained runtime copies, fixture data, original logs and lockfiles were kept. Where an older installer was already unavailable, the retained extracted installation was verified before its duplicate was removed. `rc45-current/cleanup-evidence.json` records the counted removals and retained inputs. The journal for another verified duplicate failed to write after deletion. That removal is excluded from the recorded total. Host free-space readings are tracked separately.

The paired desktop replay verified reproducible ordering of standalone exact CAD meshes and restored a new Windows-authored study to current after rebuilding its mesh on Ubuntu WSL (N06, F8-04). The older Windows study with a different legacy triangle order stayed stale on WSL. The RC26 package from `c426c1e6e1aa7ecaa06ff27bed75eefc89daa791` includes the verified Windows atomic replacement repair and passed independent ZIP integrity, runtime and study-history verification. The RC27 package from `854b4099f2dceac74aed31946e0853931adef12e` includes the Fine Conformal Flow action, the rounded part density inspector, the conformal pressure scale and CAD-port refusal, and the viscous export lineage repair. RC28 from `1c15dad0458d3c71eb4dbf9d821b2c4d52456aa2` adds traceable conformal VTU export and participant convergence restoration, with independent extraction and offline replay. RC29 from `073a9bafb31ce54edca706c3c59a745057120529` independently verifies the shared propulsion ceiling repair in the extracted offline worker.

- [RC23 package, offline and regression verification](ASTRA-F8-RC23-REMAINING.md)
- [Recovery identity and study lineage](ASTRA-F8-RECOVERY-LINEAGE.md)
- [Study report export](ASTRA-F8-STUDY-REPORT.md)
- [Solver endurance and historical documents, including full Windows and WSL native regression](ASTRA-F8-SOLVER-ENDURANCE.md)
- [CAD failure diagnostics, Windows and WSL worker evidence](ASTRA-F8-CAD-FAILURE-DIAGNOSTICS.md)
- [CAD feature diagnostics and UI08 disposition](ASTRA-F8-CAD-FEATURE-DIAGNOSTICS.md)
- [Seven original worker findings replayed against the frozen package and current source](ASTRA-F8-ORIGINAL-WORKER-REPLAY.md)
- [Seven original desktop findings and the worker status repair](ASTRA-F8-ORIGINAL-NATIVE-REPLAY.md)
- [Study history status and original native solver replay](ASTRA-F8-STUDY-STATUS.md)
- [CAD rebuild authority, failed cut replay and quad solver limits](ASTRA-F8-CAD-AUTHORITY.md)
- [Scientific display and historical CAD worker replay](ASTRA-F8-SCALAR-AND-CAD-REPLAY.md)
- [Windows profile activation and path-alias replay](ASTRA-F8-WINDOWS-PROFILE-LAUNCH.md)
- [Historical version restore and study-file verification](ASTRA-F8-VERSION-CONFLICT.md)
- [Catalogue material consistency and rounded-part axis replay](ASTRA-F8-CATALOG-REPLAY.md)
- [Structural material admission and paired cantilever verification](ASTRA-F8-STRUCTURAL-ADMISSION-AND-BEAM.md)
- [Pitch presentation and VTOL actuator input replay](ASTRA-F8-PITCH-AND-VTOL-FORCING.md)
- [Pressure study attribution replay](ASTRA-F8-PRESSURE-LINEAGE-REPLAY.md)
- [Exact solid appearance and structural field replay](ASTRA-F8-EXACT-APPEARANCE-AND-FIELD.md)
- [Scientific viewport legend replay](ASTRA-F8-LEGEND-REPLAY.md)
- [Save shortcut and project state replay](ASTRA-F8-SAVE-SHORTCUT-REPLAY.md)
- [Structural subset safety ratio and Results panel scaling](ASTRA-F8-STRUCTURAL-SUBSET-AND-RESULTS-SCALE.md)
- [Ring duct and hex mount exact geometry consistency](ASTRA-F8-RADIAL-PRESET-GEOMETRY.md)
- [Airfoil, revolved part and screening preset identity](ASTRA-F8-PART-PRESET-IDENTITY.md)
- [Study status after a change in analysis mesh](ASTRA-F8-STUDY-MESH-IDENTITY.md)
- [Quad frame screening and presentation invariance](ASTRA-F8-QUAD-FRAME-SCREENING.md)
- [Quad frame component mass and gravity integration](ASTRA-F8-QUAD-COMPONENT-MASS.md)
- [Quad viscous mesh refusal and repair guidance](ASTRA-F8-QUAD-VISCOUS-MESH-DIAGNOSTICS.md)
- [Editable tapered shell and exact CAD](ASTRA-F8-TAPERED-SHELL-EXACT-CAD.md)
- [Exact fixed-pitch propeller CAD and STEP interchange](ASTRA-F8-FIXED-PITCH-PROPELLER-CAD.md)
- [Structural mass and gravity for exact single solids](ASTRA-F8-CLIPPED-SOLID-MASS.md)
- [Standalone part structural loads and aerodynamic evidence](ASTRA-F8-STANDALONE-PART-LOADS.md)
- [Exact propeller CAD with spanwise twist](ASTRA-F8-TWISTED-PROPELLER-CAD.md)
- [Stock quad conformal flow with separate cut-cell fragments](ASTRA-F8-QUAD-CONFORMAL-FLOW.md)
- [Stock quad RANS convergence diagnosis and small-cell integration](ASTRA-F8-QUAD-RANS-CONVERGENCE.md)
- [Full body-frame inertia in fixed-wing screening](ASTRA-F8-FIXED-WING-INERTIA.md)
- [Fixed-wing environmental inputs and air-relative initialization](ASTRA-F8-FIXED-WING-ENVIRONMENT.md)
- [Custom control graph host verification](ASTRA-F8-CONTROL-HOST-STIMULUS.md)
- [Pressure lineage validation after Save and Open](ASTRA-F8-PRESSURE-LINEAGE-VALIDATION.md)
- [Rounded-plate study portability](ASTRA-F8-ROUNDED-PLATE-MESH-PORTABILITY.md)
- [Elastic stiffness over clipped extrusion cells](ASTRA-F8-CLIPPED-EXTRUSION-STIFFNESS.md)
- [Rechecking exact CAD study meshes after opening a project](ASTRA-F8-EXACT-STUDY-MESH-RECHECK.md)
- [Reproducible standalone exact mesh ordering](ASTRA-F8-PORTABLE-EXACT-MESH.md)
- [RC25 package and Windows recovery replacement](ASTRA-F8-RC25-WINDOWS-RECOVERY.md)
- [RC26 package and A30/A33 individual defect rechecks](ASTRA-F8-RC26-SCOPED-RECHECK.md)
- [Stock quad viscous refusal action and extended convergence tests](ASTRA-F8-VISCOUS-REPAIR-ACTION.md)
- [Rounded part exact geometry and density verification](ASTRA-F8-ROUNDED-PART-DENSITY.md)
- [Conformal surface pressure scale and structural lineage](ASTRA-F8-CONFORMAL-PRESSURE-SCALE.md)
- [CAD flow boundary refusal and saved history](ASTRA-F8-CAD-FLOW-BOUNDARY-REFUSAL.md)
- [Viscous CFD export lineage](ASTRA-F8-VISCOUS-EXPORT-LINEAGE.md)
- [RC27 standalone Windows package and offline replay](ASTRA-F8-RC27-OFFLINE-RECHECK.md)
- [Conformal RANS VTU export on Windows and WSL](ASTRA-F8-CONFORMAL-VTU-EXPORT.md)
- [Conformal participant convergence and saved history](ASTRA-F8-CONFORMAL-PARTICIPANT-CONVERGENCE.md)
- [RC28 standalone Windows package and offline replay](ASTRA-F8-RC28-OFFLINE-RECHECK.md)
- [Project thrust ceiling and static operating-point screening](ASTRA-F8-SHARED-PROPULSION-LIMIT.md)
- [RC29 standalone package and shared thrust ceiling replay](ASTRA-F8-RC29-OFFLINE-RECHECK.md)
- [Static propulsion and battery resistance declaration isolation](ASTRA-F8-BENCH-RESISTANCE-ISOLATION.md)
- [Potential screening VTU and study lineage](ASTRA-F8-POTENTIAL-SCREENING-VTU.md)
- [RC30 standalone package and potential screening replay](ASTRA-F8-RC30-OFFLINE-RECHECK.md)
- [Cross-platform mesh identity for sampled aircraft assemblies](ASTRA-F8-ASSEMBLY-MESH-PORTABILITY.md)
- [RANS checkpoint restart identity and stock-quad convergence replay](ASTRA-F8-RANS-RESTART-IDENTITY.md)
- [RC31 offline Windows candidate](ASTRA-F8-RC31-OFFLINE-RECHECK.md)
- [Timed conformal VTU series and lineage](ASTRA-F8-TRANSIENT-VOLUME-EXPORT.md)
- [RC32 offline Windows candidate](ASTRA-F8-RC32-OFFLINE-RECHECK.md)
- [Saved timed-flow replay and repeated study switches](ASTRA-F8-SAVED-TRANSIENT-REPLAY.md)
- [RANS execution reporting and stock-quad controls](ASTRA-F8-RANS-EXECUTION-REPORTING.md)
- [RC33 offline Windows candidate](ASTRA-F8-RC33-OFFLINE-RECHECK.md)
- [Software HIL transport and link-loss evidence](ASTRA-F8-HIL-SOFTWARE-EVIDENCE.md)
- [Decoded IMU input and refused co-simulation steps](ASTRA-F8-HIL-WIRE-INPUT.md)
- [RC34 offline Windows candidate](ASTRA-F8-RC34-OFFLINE-RECHECK.md)
- [Saved transient pressure display, replay and export](ASTRA-F8-TIMED-PRESSURE-DISPLAY.md)

- [Fresh new-sketch defaults, exact CAD and undo](ASTRA-F8-NEW-SKETCH-DEFAULTS.md)
- [Hover battery mass and UTF-8 report replay](ASTRA-F8-HOVER-CAPACITY-AND-REPORT.md)
- [RC37 Windows package, RC36 interface replay and current regression](ASTRA-F8-RC37-OFFLINE-RECHECK.md)
- [Pinned UAV-FD replay precision limits](ASTRA-F8-UAV-FD-REPLAY-PRECISION.md)

- [Backend, CAD and web dependency audit](ASTRA-F8-RC37-DEPENDENCY-AUDIT.md)

- [RC37 worker, clean-checkout fixture and Linux WSLg checks](ASTRA-F8-RC37-PLATFORM-AND-FIXTURE.md)

- [Expanded workflow control replay and reconciled defect count](ASTRA-F8-RC37-EXTENDED-REPLAY.md)
- [Quoted reviewer and Unicode local vault replay, and bundled thermal clearance checks](ASTRA-F8-VAULT-AND-CLEARANCE.md)
- [Vault persistence, signed tolerance stack, and seaplane planing with RC38 package recheck](ASTRA-F8-FOLLOWUP-VAULT-TOLERANCE-PLANING.md)
- [RC40 package replay and the current source census](ASTRA-F8-RC40-REPLAY-AND-RECONCILIATION.md)
- [Covariance admission and the RC41 cross-platform analytical recheck](ASTRA-F8-COVARIANCE-AND-RC41-ANALYTICAL-RECHECK.md)

- [Cancelled, unresolved and censored endurance outcomes](ASTRA-F8-ENDURANCE-OUTCOME-ADMISSION.md)
- [Unequal-grid Richardson order and grid convergence estimates](ASTRA-F8-UNEQUAL-GRID-ORDER.md)

- [RC45 package, foreground project workflow and measured graphics performance](ASTRA-F8-RC45-WINDOWS-RECHECK.md)

## Open requirements

| Findings | Remaining evidence or capability |
| --- | --- |
| S01, UI02 | Additional Windows accounts, hosts and driver configurations for the historical second-instance exception. |
| N02, N09 | Project thrust now bounds the RPM-dependent screening estimate and the authoritative worker's aggregate allocation. A thrust-only declaration preserves the independent battery resistance margin. Matched hardware and measured propulsion, controller and flight-condition evidence remain open. The fixed-wing screening input transport is verified under A22. |
| D15, N08 | The stock quad has an unconverged conformal pressure screening route. At 18 m/s the cold second-order run missed the residual limits. First-order met those limits while loads continued changing. Starting second-order from that state lost the residual limits again. The structured viscous action still refuses split cells. Converged flow, rotational loads, resolved CAD overlaps, structural stiffness and validated joints and load transfer remain open. |
| N06 | Potential screening VTU and its original study lineage passed on Windows and WSL. Nine sampled assembly meshes now match exactly, and the new stock-quad study stays current on WSL. Timed volume export now passes for a short, stationary RANS study. Reopened RC32 timed studies reproduce all original exported bytes on the verified Windows and WSL fixtures. Two study occurrences survived 48 alternating replays on each platform. Longer or moving cases and broader mesh, historical and platform coverage remain open. |

Broader propeller and shell topology edits, stiffness integration for non-extruded boundaries, and physical stress and displacement validation remain open. Actual target-controller behavior and independent MISRA-C/MC/DC assessment remain separate qualification requirements associated with the verified A33 software defect.

The eleven restricted items retain their model or evidence constraints. Source, hardware, external experiment custody, prospective threshold and qualified review receipts remain necessary for physical qualification. Additional physical PC tiers, native macOS, release-system tests and signing remain open. All 20 measured campaigns retain DEVELOPMENT status. The current CAD audit fails on Pillow CVE-2026-137940, for which the recorded upstream advisory identified no patched release. The web test dependency repair passed the unchanged dependency gate. The original audit's limitations and the later source-specific verification records provide the evidence for these dispositions.

The latest P0D-018 readiness check found zero serial ports on this Windows host. The source build verified both directions of the local MAVLink exchange, refused missing or invalid replies, and halted internal simulation on loss of commands. The native fixture verified software fault handling in the Windows desktop. The internal controller now consumes decoded IMU samples and stops before invalid-frame plant updates. Actual controller firmware, synchronization, device latency, saturation and physical disconnect remain unmeasured. The local RC34 extraction reproduced the software checks. See the [RC34 package receipt](ASTRA-F8-RC34-OFFLINE-RECHECK.md).
