# Vault persistence, tolerance admission and planing estimates

## A134 signed tolerance stack

The baseline native library accepted direction flags of 0 and 2 and returned a passing RSS clearance verdict. It accepted a negative tolerance magnitude as valid and returned passing RSS verdicts for an infinite nominal or an infinite permissive specification. The valid reference chain used housing limits of 11.9–12.3 mm and rotor limits of 10.6–11.2 mm. Its exact interval is 0.7–1.7 mm and its independent-contributor RSS radius is `sqrt(13)/10 mm`. A 0.8 mm lower specification passes the RSS screen, while the worst-case gap remains 0.7 mm.

Commit `d8948afaf3a4a328b00da3f42714ff685cb715ca` refuses unsupported signs, negative tolerance magnitudes, nonfinite inputs and nonfinite intervals before computing a verdict. The solver reports the one-sided capability index when the RSS width is positive and the index is finite. The deterministic zero-width case has no capability index. The public function still performs a scalar signed stack. Its RSS interpretation assumes independent contributors whose individual half-widths represent three standard deviations.

The independent oracle passed on Windows and Ubuntu WSL. It reproduced the expected values to within `1e-13` in the general-purpose fixture. The existing Windows enterprise suite passed with cases for invalid input, overflow, the exact-zero width and a small finite spread.

## A135 local vault history

The baseline desktop fixture opened the same saved project in two successive processes with one isolated state root. It created revision B and one ECO, then restarted and saw revision A with zero ECOs. The worker's native IPC cache was removed at shutdown. Both worker results reported success.

Commit `23806206946172cf2b2d45f3f601fb4298d68bd1` puts the vault in the local state directory under the project's UUID and serializes worker actions through the existing exclusive file-lock implementation. In the exact-build Windows workbench replay, restart preserved revision B, its content hash, one ECO and the offline sync pack. Opening a different project under the same state root started a separate vault with revision A and zero ECOs. The focused vault and ECO test run passed **5 tests**, including a competing checkout regression.

RC38 predates the persistence correction. Its independently extracted Windows GUI passed the quoted-reviewer and Unicode-state check with the real bundled Python worker. The captured request, output and vault revision all retained the reviewer text. Archive SHA-256 `d1717ef8405d5d6a31a3db95e71780cce08c329b4ad8dc2329e8f664aa6b1226` identifies the 346,957,604-byte unsigned evaluation ZIP. Its 12,705 manifest payloads and all ZIP CRCs passed. The extracted smoke test, exact plate CAD and six-study replay passed. Its native test receipt is partial because the process ended before the full report was written.

## A136 seaplane planing

The baseline GUI reported `73.9% Agree` for lift estimates of 964.5 N and 511.0 N. The calculation reduced the stated disagreement using a 1.8 multiplier and the larger result as its denominator. The implementation prescribed a free-surface profile and integrated local load estimates.

Commit `ae2de38b9f2c98515ab831834fcabed727ce68b4` labels this workflow a Development planing screen and reports the absolute difference as a percentage of the local Savitsky-form reference. The corrected Windows panel displayed the same lift estimates and **88.7% difference of reference**. The focused native suite passed on Windows and WSL. It checked the percentage by an independent ratio expression and verified refusal of unsupported trim, infinite speed and out-of-range resolution. Physical applicability remains unvalidated.

## A137 compact suite panel

On the extracted RC38 window, the local vault's six actions ran past the edge of the panel. The fixed-width replay found the Sync Pack action at x=537–652 against the right clipping boundary at 546. Commit `bb5648b6c5f77be39792b73f0a0cc6388f1c84a4` moves the last three actions to a second row and renders the planing estimates on separate lines. The paired replay at the same panel width placed the whole Sync Pack control within the clipping boundary at x=258–373. The action succeeded and wrote a 1,067-byte pack.

## A138 Unix offline worker payload

The first RC37 Linux archive write ended early. Its truncated bytes and hash were preserved. A rebuilt archive passed gzip integrity, extracted successfully and supplied a runnable bundled Python with CAD dependencies. Its production project worker still failed at startup with `ModuleNotFoundError: No module named 'app'`. The Unix recipes omitted the local application service modules used by the standalone worker.

Commit `68cb173d294d6c091ff6578aef0cb86489c55a4a` shares the offline service payload list across Windows, Linux and macOS packaging. The relocated Linux AppDir and macOS resource-layout fixture each ran the packaged project-create entry point, with the service modules and lock present. The combined package regression passed **7 tests**. The existing RC37 Linux package's own interpreter also created a project and built the exact rounded plate after the committed service payload was supplied in an isolated overlay. Its STEP and DXF exports existed and its mass matched the analytic value of **1.1560278772782064 kg**. The new full Linux candidate build and independent extraction have separate receipts.

## Related workflow evidence

The Windows workbench activated five previously unexercised controls across vault lifecycle promotion, the reference polyhedral box flow and its VTU export, the planing screen, and hygrothermal screening. The reference flow exported 1,000 cells and 2,650 faces and displayed 2.60% mass imbalance in the recorded GUI configuration. Vault promotion put revision A into `IN_REVIEW`. The nearby Class-A STEP worker completed in both ASCII and Unicode state paths. These traces support the named execution paths and output handling under Development fixtures.

The matrices now record scoped evidence for **351 of 769 controls**, **389 of 2,123 product entry sites** and **40 of 655 scientific fixture rows**. The coverage receipts preserve the individual observed source for each follow-up. Full source regression and full workflow coverage remain open.

The combined checkpoint is `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_68cb173d_AUDIT_CHECKPOINT.zip`. Its SHA-256 is `c6fb3177fe2a922187df3ffbb24e4cd3de44f49171e6fde6dc5bc3123102b15b`. All 130 ZIP entries passed CRC checks, and all 128 indexed payloads matched their SHA-256 checksums. The checkpoint includes the earlier RC37 and vault-clearance archives, the verified RC38 receipt, the updated matrices and register, the new regression and workflow evidence, and the replay scripts.
