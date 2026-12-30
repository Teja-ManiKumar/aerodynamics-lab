# Study history status and original native solver replay

The production source is `712e4fcfd4a2d9602c17f6ca23498765e86da874`. This extends the [original desktop replay](ASTRA-F8-ORIGINAL-NATIVE-REPLAY.md) and the [study report verification](ASTRA-F8-STUDY-REPORT.md).

## A105 older study presented as current after returning to earlier inputs

The Windows trainer replay ran the same screening with standard, titanium and restored standard fasteners. Its saved revision 4 and revision 6 studies share an engineering input digest. Revision 4 is recorded as `STALE`, and revision 6 is recorded as `CURRENT`. The original Results & Lineage code inferred currency from the digest alone. It labeled both revisions current after the standard fasteners were restored.

Results & Lineage now uses the corresponding document evidence record's status. A record explicitly marked current still requires a matching active engineering input. The HTML report uses the same status check. An earlier occurrence remains stale when a subsequent edit returns to identical inputs.

A headless Windows probe reopened the exact recovered trainer project and used ImGui's text log to capture the production Results & Lineage panel. The baseline panel displayed revisions 6, 5 and 4 as `CURRENT`, `STALE` and `CURRENT`. The repaired panel displayed `CURRENT`, `STALE` and `STALE`. Study occurrence IDs matched the saved document. Both report requests retained the saved statuses and result digests. The Windows native regression failed on the previous status logic after restoring the original arm length, then passed on the repaired source in 300.39 seconds. It verifies the labels during editing and after saving and reopening with a new current occurrence. Contract, registry, master plan, scientific dossier and capability checks passed.

The Windows desktop executable linked from the final CMake objects. The previous executable was open and Windows prevented replacement at the original path. The linker wrote the new executable to the evidence directory. The panel was verified through its production renderer and headless ImGui. The rebuilt desktop executable had no interactive retest.

## Original native solver scenarios

| Finding | Windows replay |
| --- | --- |
| D05 | At a 29 mm quad arm length, the static evidence reported the rotor clearance failure and a thrust-to-weight estimate of 2.185. The 3.2-second screening completed with identical physical configuration and output digests whether the aggregate input label was `FAIL` or `DEVELOPMENT`. The static clearance verdict remains a failure. The Storm Wind trainer reported a separate structural limit. Both aggregate labels produced the same configuration and output digests and the same thrust-demand termination at time zero. This isolates the old aggregate-label cap from the modeled propulsion inputs. |
| D01 | The exact original `Quad sample 2.json` completed flight replay. After clearing replay, all three assembled, exploded and reassembled states had identical engineering and analysis-mesh digests. Each structural command refused the incomplete structural participation map, with no field or new evidence occurrence. This adds evidence for state isolation. The original legacy project's numerical A/B/A comparison remains open. |
| D15 | A fresh default quad had a valid closed surface with zero degenerate triangles and zero open edges. Both default Medium F4 calls refused the mesher's multi-fragment split-cell condition in six bricks. A separate Fine run refused the same condition in 22 bricks. Neither resolution published CFD results. The original invalid-surface symptom is repaired. The default quad's native viscous workflow remains incomplete. |

The D05 replay uses the production desktop flight entry point with the original two configurations. Its flight output digests describe software behavior. They supply no physical flight clearance or qualification.

## Local evidence

`.local/results/astra-f8-remaining/ASTRA_EVIDENCE_712e4fc_STUDY_STATUS.zip` contains 32 evidence files and a manifest. SHA-256 `3122d244a1518580660f67d62ee5793ba320f85a23ec411bb3b01eaecf210dd8`. ZIP integrity and per-file digests passed. The archive includes the original audit captures, both exact project documents, the rendered panel text, report requests, native test receipts, and solver probe code and logs. Exact-source remote CI, new packaged acceptance and physical evaluation remain open.
