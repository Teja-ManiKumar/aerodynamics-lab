# Astra recovery and study lineage follow-up

Source `2d93536cf23d722a4c8745ffe8ff7f90ff49a56e`. This local follow-up extends the [RC23 qualification](ASTRA-F8-RC23-REMAINING.md) and the [RC23 register](ASTRA_COMPLETE_DEFECT_REGISTER_RC23.json). The RC23 Windows ZIP contains the earlier production source `1e3850d6b04d5dde69d40645c6bc2ce2c2541bd8`.

## A99 recovery generation identity

Before the repair, a committed recovery pointer declaring generation 2 returned the document from generation 1 in both Python and C++. Python also returned the document when the pointer carried a different revision ID. The native workbench separately read the pointer for the asset directory after the core had verified the document. A pointer change between those reads could select a directory belonging to another generation. The mismatch in both readers was reproduced. The intervening-write race was identified in review.

The repair checks that the pointer, generation manifest and snapshot agree on generation and document revision where applicable. It returns the asset root selected during the same verified native recovery read. The workbench uses that root and now reads the project recovery snapshot once when restoring the last session. The tests verify that invalid metadata leaves the previous output intact, valid pointers still recover, and recovered snapshots return their matching asset directories.

The locked Python regression passed 42 document architecture, asset, worker locking and historical audit tests. Windows passed `engineering_document` and `native_cad_tests`, with the workbench using redirected state. A fresh Ubuntu WSL engineering-core build from the same source passed `engineering_document`. Contract export, registry, master plan, scientific dossier and capability checks passed. A99 is **fixed and regression-verified** within this scope.

## N06 and F8-04 study lineage

A disposable native rounded-plate study ran Conformal 3D and then nonlinear FEA using the retained pressure field. Both studies used the same engineering input. The structural record stored the exact distinct upstream study ID and the full upstream result digest. The upstream coupled study remained `NOT_CONVERGED` while the child structural run recorded its own `CONVERGED` status. After save and reopen, both records and their relationship survived and the live field cleared. The actual document and the instrumented workbench run are in the archive.

The test adds positive coupled-field and restoral evidence. Applicability outside the tested geometry, broader historical migrations, full export coverage and long-run resource qualification remain open.

## I01 and UI11 damage display

The current Windows development executable repeated the historical part/Nonlinear FEA/Damage smoke sequence in isolated state. The captured legend showed `Peak FI = 8.996e-12`, `Global Scalar Only` and `No per-face map`. The display retained the small positive value. The screenshot and Windows OCR lines are retained. Wider UI clipping and display scaling coverage remain open under UI12. The original reproduction classifications remain recorded in the RC23 register.

## Evidence and remaining scope

The 18-file evidence archive is `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_2d93536_RECOVERY_LINEAGE.zip`, SHA-256 `ca9cca2416c9c233018fef1961532001c455786c160d72d919d1400d2037e5e6`. Its CRCs and individual file digests were independently compared against the inputs. The archive preserves the initial failures, passing tests, source-bound smoke result, GUI frame and synthetic lineage document.

Counting A99 with the preserved RC23 register gives 91 verified fixes, 13 partial findings, 10 restrictions and 38 historical findings that retain their original reproduction disposition. This follow-up records local software evidence. The physical qualification, additional hardware and OS coverage, and independent-review gates remain open.
