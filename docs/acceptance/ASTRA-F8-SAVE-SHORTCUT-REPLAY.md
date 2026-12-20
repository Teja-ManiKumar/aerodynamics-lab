# Save shortcut and project state replay

The Windows workbench probes ran historical source `ff09785281a42a6ff1bbea2ab15c61cdc152f9a0` and current source `7a7fec4448dcfb9a28f19e3f9d96b84d3e687a66` with a fresh trainer document. The same Ctrl+S events reached the normal production shortcut handler. A test wrapper recorded the save dialog arguments and returned a disposable project path, allowing the actual save routines to run without a native modal dialog.

| Dialog argument | Historical | Current |
| --- | --- | --- |
| Default filename | Save Aerodynamics Lab Project | project.v2.json |
| Filter description | json | JSON Project |
| Extension | project.v2.json | json |

Both versions saved through the returned path and again after increasing the wingspan by 0.10 m. The original header had no explicit save state. The current header displayed `DRAFT(unsaved)`, `SAVED`, `MODIFIED*`, and `SAVED` at the four corresponding workflow stages. A second Ctrl+S updated the existing document without requesting a new dialog. Saved documents had revision 2. The original fix entered at `ffcaf82450d398bddc5258ab2cd114b15c04106e`.

This verifies UI13's dialog argument order and project state display at the production shortcut and drawing boundaries. Native modal interaction remains outside this particular replay.

The 16-entry archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_7a7fec4_SAVE_SHORTCUT.zip` contains the exact before and after argument receipts, four UI text snapshots on each revision, saved documents and probe scripts. All item hashes and ZIP integrity passed. SHA-256 `48efa3101f4e622a120226d9561b51ab034d786420cb57b66907cbd6a837d29c`.
