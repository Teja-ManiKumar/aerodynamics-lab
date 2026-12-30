# Astra desktop study report follow-up

The repair is in local source `34ef5a4b90f0fe342295fdc8dc2aeb6a4fec7ef7`. This extends the [RC23 qualification](ASTRA-F8-RC23-REMAINING.md) and the [recovery and study lineage follow-up](ASTRA-F8-RECOVERY-LINEAGE.md). The RC23 Windows ZIP still identifies production source `1e3850d6b04d5dde69d40645c6bc2ce2c2541bd8`.

## A100 saved study lineage omitted from HTML export

The baseline Windows workbench reopened the saved two-study rounded-plate project and completed the File menu's **Export Traceable HTML Engineering Report** action. The HTML stated “No verification records supplied” and omitted both study IDs and both result hashes. The baseline executable SHA-256 was `5872c42649fd292643f768367850c75d53af60031444064cbe8d973576da0996`.

The native export now reads the current project's persisted evidence records. Each report row carries its study and revision IDs, input identity, execution and iterative convergence status, and available request, result, upstream, mesh and related digests. A record with an unmatched input identity cannot appear as current. Historical Python screening uses the same convergence interpretation as the Results panel. The HTML renderer escapes observations, keeps detailed rows readable, and stamps the report `DEVELOPMENT`.

The repaired Windows native workbench CTest passed in 173.87 s. Its regression covers recovered studies, contradictory historical convergence flags, downstream IDs and hashes, project isolation and stale evidence after a geometry edit. All 10 report renderer and SDK tests passed. Contract, registry, master plan, scientific dossier and capability checks passed.

The rebuilt executable launched. The Windows Computer Use helper reported `foreground window did not report a process id` during the post-repair walkthrough. The repaired export was exercised through a headless workbench probe linked to the rebuilt native library. It opened the same input and sent the File menu's report request through the production worker over local IPC. All three exports completed. An independent HTML parser checked the resulting row contents against the original project.

| Probe output | Observed result |
| --- | --- |
| Reopened project | Both rows were `CURRENT`. The upstream study remained `NOT_CONVERGED`, the structural child remained `CONVERGED`, and the child's source study ID and full upstream result digest matched the upstream row. |
| Edited project | Both historical rows were `STALE` after a 5 mm increase in plate length. Their original input and result digests survived. |
| New project | Zero study records. Neither previous project study ID appeared. |

The report parser checked `DEVELOPMENT` and the physical qualification disclaimer in all three outputs. The probe covers the saved study report path for N06 and F8-04. Wider historical migration, coupled geometry coverage and long-run resource evidence remain open.

## Evidence and audit status

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_34ef5a4_STUDY_REPORT.zip` contains 14 evidence files and a manifest. The archive SHA-256 is `2a8212a0e3ce5db8e31835a29ab5207eb6ec092982ef2071f15341300d51847f`. An archive integrity check and individual file digest checks passed. It contains the failing menu export, passing worker exports, exact synthetic fixture, probe source, verification script and test results.

A100 is fixed and regression-verified. Adding it to the previous local tally gives 92 verified fixes, 13 partial findings, 10 restrictions and 38 historical findings that retain their original reproduction disposition. These counts describe the 153-item defect register. Physical qualification, additional hardware and OS coverage, independent review and release approval remain open.
