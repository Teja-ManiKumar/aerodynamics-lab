# Aerodynamics Lab RC20 qualification

**Windows engineering evaluation candidate. Release qualification withheld.** The strict detector replay remains failed. Exact-source remote CI and independent physical acceptance remain open. A89 was corrected after RC18 during final worker regression. The rebuilt executable differs from RC18 solely in COFF timestamp and PE checksum fields. Earlier desktop tests retain their original RC18 identity. [Native comparison](rc20/native-equivalence.json)

Source `384b05a1778551fd11263c27c4d9d1fc42e143e5`. Windows 11 build 26300, Intel(R) Core(TM) Ultra 7 155U, 15.49 GiB RAM and Intel Graphics driver 32.0.101.6790. [Host and signature receipt](rc20/host.json)

## Baseline and remediation

The original F8 archive was rejected for the reproduced second-instance access violation, rounded-plate STEP geometry and unsupported convergence claim. The preserved baseline binds the original package, executable, source reconciliation and fault context. [Baseline audit](ASTRA_BASELINE_PRODUCT_AUDIT.md)

The register retains 54 historical entries and 90 audit findings. Four historical identifiers have direct baseline symptom evidence across three distinct observations. S01 and UI02 refer to the same access violation. N04 used the archived surface and N08 reproduced an assembly mass discrepancy. Other reproductions are scoped to their observed revisions. [Defect register](ASTRA_COMPLETE_DEFECT_REGISTER.json)

| Disposition | Historical entries | Audit findings |
| --- | ---: | ---: |
| `DETECTED_AND_RESTRICTED` | 3 | 7 |
| `FIXED_AND_REGRESSION_VERIFIED` | 0 | 79 |
| `NOT_REPRODUCED` | 38 | 0 |
| `PARTIALLY_REPAIRED` | 13 | 4 |

## Coverage

| Inventory | Records | Exercised | Scope |
| --- | ---: | ---: | --- |
| Product entry records | 2100 | 2054 | Full capability matrix, including adapters and repeat entry points. Exercise excludes placeholders, regardless of refusal test. |
| Distinct named product entries | 2077 | 2032 | Named operations grouped within layer, source file, workspace and control type. CLI subcommand sites kept distinct. Anonymous IDs and repeated labels can still group unrelated actions. This is a proxy for product capabilities, not a count of unique workflows. |
| Interface records | 751 | 749 | UI candidates excluding disabled no-version text and the display-only tooltip swatch. Disabled feature choices remain blocked. |
| Interface records exercised on RC18 | 753 | 749 | Controls exercised on RC18, whose native image differs from RC20 only in PE timestamp and checksum fields. Bundled Python changed. |
| Interface records directly exercised on RC20 | 753 | 12 | Controls directly tested in extracted RC20 or RC20 instrumented workbench. |
| Distinct scientific entries | 653 | 653 | Conservative list of scientific model candidates and helpers, including unvalidated functions. A limited fixture never validates the whole entry. |
| Independent numerical comparisons | 34 | 33 | Each predeclared numerical comparison. The quadratic counterexample is a failed first-order predictor, successfully diagnosed. It is outside the supported first-order regime. |
| Owner-listed workflow steps | 20 | 20 | Owner-listed workflow steps. See working/workflows.csv. An isolated test does not prove the assembled journey. |

The interface denominator includes disabled empty-menu text and a tooltip swatch. The two transient sliders lack a supported frame producer. The interface matrix records action delivery, persistence and engineering effects wherever measured. [Interface matrix](ASTRA_COMPLETE_UI_CONTROL_TEST_MATRIX.csv) · [Capability matrix](ASTRA_COMPLETE_PRODUCT_CAPABILITY_MATRIX.csv) · [Scientific matrix](ASTRA_COMPLETE_SCIENTIFIC_CAPABILITY_EVIDENCE_MATRIX.csv) · [Workflow records](working/workflows.csv)

## Scientific and engineering verdicts

| Area | Observed result and limits |
| --- | --- |
| Mathematics | Thirty-three independent comparisons cover the analytical fixtures in the scientific matrix. The quadratic counterexample identifies a limit of first-order uncertainty. |
| Numerical accuracy and CAD | Two seven-face OCCT solids passed validity. The plate volume was 0.00013565394526365572 m³ analytically, and the two builds agreed within 2.72e-20 m³. A previous rectangular substitution produced an 85.55 g baseline error on a different plate. |
| Material ownership | The final material change from CFRP at 1550 kg/m³ to aluminum 6061-T6 at 2700 kg/m³ changed mass from 0.210264 to 0.366266 kg. Mass agreed with the independent uniform-density calculation within 1.2e-16 kg. |
| Multiphysics | The conformal record retained partial status when flow reached its iteration limit. The nonlinear structural study converged and remained physically unqualified. |
| Applicability | The HIL probe decoded synthetic packets and enumerated ports. Real device signals, independent experiments and accepted measured cases remain unavailable. |
| Persistence | The extracted workbench saved the exact plate and two studies. RC20 restored study summaries on reopening and marked the scalar field unavailable. RC18 also exercised a project switch before reopening. |
| Interface and graphics | In the RC18 fit checks, the decorated window fit its work area at 125% scaling. Material, wire and simulation labels were readable with scrolling. Maximize and restore worked. Windows Snap worked at half width, with little room left for the viewport. Restoring the wider frame recovered the view. Other display configurations remain open. |
| Visualization | Observed units, scalar fields and camera rendering on Windows. WSL rendered part and fixed-wing software GL scenes. A missing field retained an unavailable state. |

The replay produced 22/23 identical parsed campaign results and 3 byte-identical outputs. A82 differs across 22 serialized fields including two digests. Maximum float difference 7.3274719625260332e-15. All recorded decisions agree, including two healthy false alarms. The detector and all 20 campaigns remain DEVELOPMENT with zero independent physical acceptances. [Replay detail](rc20/campaigns.json) · [Exact comparison](rc20/detector/summary.json)

## Exact-source regression

| Suite | Collected | Passed | Failed | Skipped | Receipt |
| --- | ---: | ---: | ---: | ---: | --- |
| Windows engineering core | 16 | 16 | 0 | 0 | [exit 0, 1037.58 s](rc20/core-suite.json) |
| Windows native | 18 | 18 | 0 | 0 | [exit 0, 842.33 s](rc20/native-suite.json) |
| Locked backend | 1730 | 1697 | 0 | 33 | [exit 0, 1763.41 s](rc20/backend.json) |
| CAD and project | 76 | 76 | 0 | 0 | [exit 0, 121.88 s](rc20/cad-project.json) |
| CAD-dependent acceptance | 5 | 5 | 0 | 0 | [exit 0, 19.06 s](rc20/cad-acceptance-skips.json) |
| Worker subset | 36 | 36 | 0 | 0 | [exit 0, 67.72 s](rc20/workers.json) |
| Publisher probes | 71 | 70 | 1 | 0 | [exit 1, 86.28 s](rc20/external-probes.json) |
| Opt-in SIT workbook | 10 | 10 | 0 | 0 | [exit 0, 21.94 s](rc20/sit-reader.json) |
| Ubuntu under WSL | 17 | 17 | 0 | 0 | [exit 0, 1798.31 s](rc20/linux-test.json) |

Execution totals equal the collected cases less recorded skips. The backend, CAD/project and worker suites overlap. Skip reasons, durations, executable scope and interrupted attempts appear in the verification JSON. npm reported 148 passing unit tests. All five governance commands succeeded. The canonical plan has 150 tasks, 81 done and 69 open. The source registry contains 70 sources and 20 development campaigns. Backend, CAD and npm audits reported zero known vulnerabilities at test time. [Test and platform receipts](ASTRA_FINAL_VERIFICATION_RESULTS.json)

## Stability and performance

On RC18 all 30 ordinary cycles, 21 second-launch probes and 20 explicit multi-instance operations returned zero. Each explicit secondary opened and canceled the file chooser. Two observed activation checks restored the same primary. The host handoff interrupted the first primary and secondary 13 before terminal receipts. Secondary 13 was rerun and the replacement primary closed cleanly.

- primary was sampled for 11.56 minutes, with 780/784 responsive samples and peak working set 255.8 MiB.
- primary-resume was sampled for 15.62 minutes, with 1,092/1,092 responsive samples and peak working set 223.6 MiB.

The telemetry covers memory, handles, threads, child processes and observable GPU usage. The OS application log and disposable profile contained no recorded workbench error in the test interval. [Scoped crash record](rc18/crash-scan.json) The RC18 and RC19 bundled workers refused startup during low memory headroom. The scope of each timing is given with its receipt. [Lifecycle and telemetry](rc18/session/summary.json)

- The quiet 60-frame regression measured 60.00 FPS with 200 parts at 311.16 MiB peak working set. [Raw benchmark results](rc20/backend-graphics/observation.json)
- The quiet 60-frame regression measured 59.95 FPS with 2,000 parts at 310.65 MiB peak working set. [Raw benchmark results](rc20/backend-graphics/observation.json)
- 200 parts with median display-paced throughput 60.00 FPS on F8 and 60.00 FPS on RC20. [Benchmark](rc20/bench-suite.json)
- 2,000 parts with median display-paced throughput 60.01 FPS on F8 and 60.00 FPS on RC20. [Benchmark](rc20/bench-suite.json)

| Instrumented workload | Median ms | p95 ms | p99 ms |
| --- | ---: | ---: | ---: |
| initialize | 315.197 | 315.197 | 315.197 |
| first frame | 346.404 | 346.404 | 346.404 |
| load | 11.929 | 11.929 | 11.929 |
| plate regenerate | 2.549 | 3.952 | 4.750 |
| conformal mesh | 349.774 | 349.774 | 349.774 |
| study total | 261.789 | 261.789 | 261.789 |
| publish after busy | 7.281 | 7.281 | 7.281 |
| cancel to join | 93.326 | 100.611 | 100.611 |
| airliner gpu elapsed ms | 7.385 | 9.357 | 9.759 |
| multirotor gpu elapsed ms | 5.088 | 6.478 | 6.688 |
| plate gpu elapsed ms | 6.592 | 7.458 | 7.883 |
| field gpu elapsed ms | 4.017 | 5.103 | 5.763 |

Detailed render timing used a hidden OpenGL context and instrumented build. [Workload samples](rc20/workloads/results.json)

The bundled reusable CAD worker reached readiness in a median 6343.57 ms across three starts. [Worker timings](rc20/worker-timing/observed.json)

## Package and remaining requirements

`AerodynamicsLab-F8-Astra-RC20-384b05a1-win64.zip` contains 12,707 entries across 346,765,528 bytes. All 12,705 payload hashes and CRCs passed. All 354 packaged source comparisons matched the commit. RC20 ran outside the checkout in a Unicode path with installation writes denied. RC19 and RC20 remained independently runnable in their versioned installations after RC20 extraction. RC17 also ran during and after RC18 extraction. [Archive receipt](rc20/archive-confirmed.json) · [Bundled runtime](rc20/runtime-suite.json) · [RC20 coexistence](rc20/versions/summary.json) · [RC18 extraction overlap](rc18/versions/summary.json)

| Identity | SHA-256 |
| --- | --- |
| Windows ZIP | `27cc67bacea19ddd5095b3db686a24a01ce48694668e07880574bc5165f200bc` |
| AerodynamicsLab.exe | `90d1a9721bbb8bdba1b01cbf08039ae70efa303dc78a29c8de15cefea308990d` |
| package_manifest.json | `823f5ff0fc29d7d39b137ce049f809bc1cfed8e6832f383afe23c294fc733942` |
| SBOM_CycloneDX.json | `b3b5807129c6eedf5a9ead7aa664d3022ae978d15e8c0549e0e10b615dfbec29` |
| SHA256SUMS.txt | `6fd5e0c1244ada423e7c7f19ba1bb7e154030ade17f367cf56e7ccf0c5411e73` |

Installer runtime staging exit 0, 818.61 s. Integrity mutations exit 0, 585.98 s. Legacy browser integration exit 0, 129.83 s. The Windows executable is unsigned. Ubuntu evidence comes from WSL. macOS evidence covers staging only. [Verification results](ASTRA_FINAL_VERIFICATION_RESULTS.json)

The exact RC20 source has no matching pull-request or push runs. The open jobs are macos-native, desktop-foundation, packaged-app, python-tests, web-build and windows-worker. Independent experiments with authentic source custody, qualified review and prospective thresholds remain open. Additional hardware tiers, real HIL, signing and macOS notarization require external access. [Exact-source CI query](rc20/ci.json) · [Owner requirement audit](requirements.json) · [Reproduction guide](ASTRA_FINAL_REPRODUCTION_GUIDE.md)

## Extracted RC20 desktop and packaged CAD verification

The extracted RC20 executable entered Sketch, created a rounded plate, increased length to 250 mm, built exact OCCT geometry, changed the catalog material from CFRP to aluminum, and rebuilt exact geometry. Both CAD jobs reported completed, valid seven-face B-reps with 296 display triangles. Independent analytic volume error was 2.71e-20 m³, with maximum mass error 1.11e-16 kg. The actual saved project revision 5 contains the nonlinear FEA COMPLETED/CONVERGED and conformal coupled PARTIAL/NOT_CONVERGED records, both DEVELOPMENT/UNVALIDATED, with request, configuration, mesh, output and result hashes. Results displayed the coupled iteration limit and fields. Save As and subsequent Ctrl+S succeeded. Ctrl+O reopened the exact project and restored both study summaries. The scalar overlay reported Field Not Solved after reopening. The ordinary desktop process exited with code zero. The broad interaction tests belong to RC18; the native executable sections match RC20 byte-for-byte.
[RC20 desktop interaction record](rc20/session/summary.json).

The legacy browser test initially failed on a Docker subprocess invoked through the Windows client. The unchanged browser test passed with the subprocess routed to the WSL Docker client. Authenticated integration and cleanup also passed. The native desktop uses its own offline package. [Initial browser receipt](rc20/legacy/final-browser.log) · [Successful browser retry](rc20/legacy/wsl-retry2-browser.log) · [Authenticated integration](rc20/legacy/final-auth.log) · [Cleanup](rc20/legacy/wsl-retry2-cleanup.log)

## Separate acceptance verdicts

| Qualification area | Verdict | Evidence scope |
| --- | --- | --- |
| Software correctness | Restricted evaluation | Scoped regression, interface observations and retained defect dispositions. |
| Mathematical verification | Scoped pass | Independent analytical fixtures; the first-order uncertainty counterexample limits the model. |
| Numerical accuracy | Restricted | Synthetic comparisons and development replays. The strict archived detector replay fails. |
| Scientific applicability | Restricted | Supported input domains, explicit assumptions and unvalidated measured comparisons. |
| Multiphysics integrity | Restricted | Scoped balance and load-transfer checks; the coupled flow study reached its iteration limit. |
| CAD integrity | Scoped pass | Two exact, valid plate B-reps and numerical volume/mass references; broader construction limits remain. |
| Material and component ownership | Scoped pass | Catalog density propagated to the actual CAD builds; unsourced values remain estimates. |
| Product workflow correctness | Restricted | Production workflow evidence includes authoring, save/reopen and result lineage at the identified builds. |
| Professional interface quality | Restricted | RC18 broad interactive observations and RC20 representative workflow; narrow window space remains limited. |
| Graphics quality | Restricted | Observed native rendering at the tested display and graphics configurations. |
| Scientific visualization | Restricted | Field values, units, stale data and missing data have scoped evidence. Iteration-limited fields remain unqualified. |
| Persistence | Scoped pass | Revision, save, fork and reopen receipts; two exact RC20 study records persisted. |
| Desktop stability | Scoped pass | Recorded lifecycle and response samples on one Windows host. |
| Resource management | Restricted | Admission, retirement, workspace race and cleanup receipts. Low-memory refusals remain applicable. |
| Performance | Restricted | Measured workloads on the identified host; additional hardware tiers remain untested. |
| Offline operation | Scoped pass | Extracted standalone runtime, worker, native workflows and isolated network checks. |
| Package integrity | Scoped pass | Exact ZIP contents, checksum mutations and extracted runtime evidence. Release is unsigned. |
| Platform qualification | Incomplete | Windows local tests and Ubuntu WSL; macOS staging and external exact-source CI remain open. |
| Independent physical evidence | Withheld | Zero accepted campaigns under the prospective independent-evidence rules. |

## Evidence index

- [Original F8 audit](ASTRA_BASELINE_PRODUCT_AUDIT.md)
- [Defect register](ASTRA_COMPLETE_DEFECT_REGISTER.json) and [implementation report](ASTRA_REMEDIATION_IMPLEMENTATION_REPORT.md)
- [Product capability matrix](ASTRA_COMPLETE_PRODUCT_CAPABILITY_MATRIX.csv), [interface matrix](ASTRA_COMPLETE_UI_CONTROL_TEST_MATRIX.csv) and [scientific evidence matrix](ASTRA_COMPLETE_SCIENTIFIC_CAPABILITY_EVIDENCE_MATRIX.csv)
- [Language, architecture and dependency audit](ASTRA_LANGUAGE_DEPENDENCY_AND_ARCHITECTURE_AUDIT.md)
- [Verification results](ASTRA_FINAL_VERIFICATION_RESULTS.json) and [reproduction guide](ASTRA_FINAL_REPRODUCTION_GUIDE.md)
- [Owner requirement dispositions](requirements.json) and [matrix references](rc20/matrix-references.json)
