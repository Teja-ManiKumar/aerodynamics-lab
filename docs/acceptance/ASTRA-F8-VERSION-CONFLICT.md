# Historical version restore and study-file verification

The production repair is in `4a11acf95096de070be1a7a5a4a11cdf09a11dba`.

## A108 historical version restore bypassed a recovery conflict

Two workbench sessions opened the same project. One autosaved a wingspan edit, advancing its recovery generation from 1 to 2. The other restored an immutable historical version. On the old build, restore adopted generation 2 even though the working copy came from history. Its next save succeeded and replaced the committed recovery snapshot with generation 3, which contained the historical design. The previous generation's snapshot still existed on disk.

Restoring a version of the current project now preserves the session's expected recovery generation. Repeating the sequence left the historical session at generation 1. Its save reported a stale-session conflict, and the generation 2 pointer stayed byte-for-byte identical. The native regression also covers a newer saved primary, refusal of both stale autosave and stale explicit save, and successful save after explicitly restoring the newer recovery snapshot.

The old implementation failed the generation assertion. An intermediate green run used a fixture identical to the last autosave and stopped at the autosave assertion because the write was correctly skipped. The final regression uses a distinct historical revision. The full Windows native suite passed in 193.49 seconds. Contract, registry, master-plan, scientific dossier and capability matrix checks passed.

## Additional project and solver replays

| Finding | Current-source verification |
| --- | --- |
| UI01 | The saved trainer was edited to `alu_6061_t6` using the catalogue inputs. The native workbench saved and reopened it at 68.9 GPa, with the same project ID and engineering digest and a clear unsaved-state flag. |
| UI04 | Opening the original trainer, the archived aluminium plate, then the trainer again restored the correct 1, 2 and 1 study occurrences by ID, with their original convergence labels and no revived live fields. A second sequence repeated the isolation with newly saved studies on both projects. |
| UI05 | A real local VLM and wingbox run immediately marked its new trainer study current and direct. Its input and result digests survived save and reopen. The earlier study retained its stale state. |
| UI07 | After a native structural solve on a rounded plate, the native viscous solve saved a distinct current record with aerodynamic coefficients. Its metrics omitted the previous structural displacement and stress. Both occurrences survived reopening with their own result digests. |

The verification used headless Windows workbenches and the actual local workers and native solvers. The Windows Computer Use session failed to initialize, so Ctrl+S and foreground dialog behavior were not repeated. Exact-source remote CI, installer acceptance and physical validation remain open.

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_4a11acf_VERSION_CONFLICT.zip` contains 28 evidence files and a manifest. SHA-256 `fda9b208af860b11f89e67f62ee5793ba320f85a23ec411bb3b01eaecf210dd8`. Entry digests and ZIP integrity passed. The archive includes the before and after recovery pointers, the archived input and saved project files, the headless probe sources, and the regression receipts.
