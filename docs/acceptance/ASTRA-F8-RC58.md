# Aerodynamics Lab RC58 evaluation

**Restricted engineering evaluation. Release blocked.** The original F8 package from `ceec0e3` was unsuitable for unrestricted acceptance. The archived independent audit of `71618ed` recorded 19 confirmed observations, three suspected issues and two improvements. The register retains all 24 with their subsequent dispositions. It does not count historical observations as fresh reproductions.

RC58 uses `c855327925b63971ea467ad426dea6736d8b0fe3` on [draft PR 200](https://github.com/Teja-ManiKumar/aerodynamics-lab/pull/200). [CI attempt 3](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/52767728680/attempts/3) tested synthetic merge `e22618fb2f881dbd7e542a3e28942f3a22e825f5`. Both trees were `a2abcea913797acf8664591d35d9541409c43074`. The base was `3cd987b6ce36a4e5071d58aff0aede76d293aeee`. Subsequent reporting commits have separate CI results on the PR.

Five jobs passed, including macOS native after a retry. The [desktop audit](https://github.com/Teja-ManiKumar/aerodynamics-lab/actions/runs/52767728680/job/163324440144) found [CVE-2026-137940](https://github.com/advisories/GHSA-rr9w-vmjp-9cg9) in Pillow 13.0.0. GitHub listed no patched version at the time of the check. A130 remains restricted. Keep the locked audit enabled.

## What changed

The [register](ASTRA_COMPLETE_DEFECT_REGISTER_CURRENT.json) preserves 218 earlier findings. A167–A193 cover 27 groups of desktop defects and A194–A202 cover nine source and packaging findings. The 36 groups have 35 scoped repairs verified and one partial result. Across all 254 records, 236 have verified repairs, seven have partial repairs and 11 remain restricted. Each record lists its tested scope, evidence, fixes and limitations.

The inventory counts source locations, including shared controls at their call sites. It does not measure the number of distinct user workflows.

| Matrix | Coverage on the reconciled inventory |
| --- | --- |
| Product | 2,140 sites including UI, with 863 partial, 1,233 untested and 44 inapplicable |
| UI | 775 controls, all with partial evidence across builds |
| Scientific | 660 evidence rows across 658 locations, with 72 partial and 588 untested |

The original queue of 377 controls produced **372 passing interactions and two partial results** across 23 Windows observation packets. Three controls have a separate native OpenGL replay at `bfe99d9`. Right-drag orbit, middle-drag pan and holding Alt over a pressure field still need physical input verification. Six additional Twin controls passed on the RC58 executable. Its focused retests also exercised scrolling to a fastener in a 200-part assembly and editing impact inputs through undo and redo. Only these supplemental checks use the clean RC58 binary. A historical interaction never proves every input, persistence, device or package path.

## Local verification

| Suite | Terminal result | Elapsed seconds |
| --- | --- | ---: |
| Windows Release, GCC 16.2 | 18 of 18 CTest passed | 1,038.40 |
| Ubuntu WSL Release, GCC 15.2 | 17 of 17 CTest passed | 1,530.95 |
| Locked backend, Python 3.11 | 1,874 passed, 43 skipped cases and four collection skips, exit 0 | 3,985.38 |
| CAD and project assets, first run | 113 passed, three worker admission refusals due to insufficient memory, exit 1 | 119.19 |
| CAD worker lifecycle | 36 passed, exit 0 | 81.19 |
| Complete CAD and project retry | 116 passed, one disconnected-wire warning, exit 0 | 108.94 |

The retry used unchanged code, tests and resource limits. The groups overlap. Backend JUnit includes 1,921 records. The 47 skips include 33 CAD cases, four collection skips, seven external dataset cases and three Linux launcher cases. The five governance checks passed. The archived results preserve the first failure and the retry independently.

## Acceptance by area

| Area | Verdict and evidence |
| --- | --- |
| Software correctness | Scoped pass for the suites above. The dependency gate remains red. |
| Mathematical verification | Selected native and Python checks passed. Earlier [thermal oracles](ASTRA-F8-RC57-THERMAL-REFERENCES.md) retain their original source. |
| Numerical accuracy | The packaged atmosphere boundary at 32,000 geopotential metres yielded 868.015776620215 Pa and refused the adjacent out-of-range input. Five paired mission comparisons had maximum reported difference zero. No general accuracy improvement is inferred. |
| Scientific applicability | DEVELOPMENT only. Uncalibrated maps, split cells and unresolved overlap regimes remain limited. |
| Multiphysics integrity | Partial. Conformal flow hit its iteration limit and the structural part was unconstrained or disconnected. The impact run retained MASS_MISMATCH and Accepted=NO. |
| CAD integrity | The installed worker returned the expected plate mass of 1.1560278772782064 kg. This covers one fixture. |
| Material and component ownership | Partial. Selected component properties and input changes were observable. Estimated properties still require evidence. |
| Product workflows | Partial. The Windows queue covers ordinary interactions, refusals, navigation and edits across builds. |
| Professional interface | The comparison dialog, long list and study state have direct visual checks. Physical input and comprehensive layout coverage remain open. |
| Graphics | Native rendering observed on the local host. No certification across GPUs, scaling settings or monitors. |
| Scientific visualization | Obsolete fields and the impact banner cleared on edits and undo. Screen values remain advisory. |
| Persistence | Scoped checks include Unicode save, revision hashes, history and reload. Wider recovery testing remains open. |
| Desktop stability | Sampled launches and foreground sessions completed. No sustained soak qualification. |
| Resource management | Memory refusal was observed and the group subsequently passed. The installer preserved the project and removed temporary staging. |
| Performance | The isolated installation took 238.391 s. Suite timings above include test overhead. No frame-rate or real-time guarantee. |
| Offline operation | Extracted Linux native launch, bundled CAD, RK4 and mission dispatch passed with loopback only, no routes and a failed connection control. Windows ran bundled workers without a service. |
| Package integrity | Both unsigned archives passed payload checks. The Windows positive subset and ten negative controls produced the expected diagnostics. |
| Platform qualification | Windows and Ubuntu WSL x86-64 have local results. macOS CI does not qualify a physical Mac, signing or other hardware tiers. |
| Independent physical evidence | Zero of 20 campaigns accepted. External custody and independent review remain required. |

## Candidate identities

Both files live under `dist/`. The Windows installer was exercised in a disposable location. It refused an existing target without altering the project. Linux was assembled with a clean native binary and refreshed resources, using verified unchanged runtime members from RC57. Both have extracted runtime checks. Neither has signing or release approval.

| Artifact | Bytes | Entries | SHA-256 |
| --- | ---: | ---: | --- |
| `AerodynamicsLab-F8-Astra-RC58-c8553279-win64.zip` | 352210374 | 12720 | `fca4ba6210adc264300c6264ea19fadc46e764096bc5d4143f436ffd8fc19714` |
| `AerodynamicsLab-F8-Astra-RC58-c8553279-linux-x64.tar.gz` | 522003767 | 13856 | `16732fd5b3a46e2c8a07cd9577190050a4ff7fc9efd1c7e57ebcc58a6088424d` |

The Windows executable is `8047dc51ee0c82c9930e839156ae4286505100578852ee0b0c6d3962be0043c7`. Linux is `a10eacc477cebbdadd7a648a4d299a14beed58107595ae94c933ada2caf027aa`.

Local evidence lives under `.local/results/astra-f8-remaining/rc58-current/`. See `archive-metadata.json` for manifest, notice and SBOM hashes, `ASTRA_FINAL_VERIFICATION_RESULTS.json` for regression details and `ASTRA_WORK_LEDGER.json` for the packet index. The [reproduction guide](ASTRA_FINAL_REPRODUCTION_GUIDE.md) separates checkout, package and foreground verification.
