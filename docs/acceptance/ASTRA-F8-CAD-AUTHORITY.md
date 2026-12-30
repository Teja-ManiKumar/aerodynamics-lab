# CAD rebuild authority and quad solver limits

The production source is `b6bd39fe5b1fdce4d407f3925dfed4c5749bb894`. This extends the [original native solver replay](ASTRA-F8-STUDY-STATUS.md) and [CAD failure diagnostics](ASTRA-F8-CAD-FAILURE-DIAGNOSTICS.md).

## A106 previous exact solid still available during a rebuild

The Windows replay built an exact 60 × 40 × 12 mm plate with Open CASCADE. A second build request for the same revision left the old analysis mesh marked authoritative while the new worker result was pending. The **Simulation Setup** panel still displayed *Authoritative Assembled CAD Ready*. The workbench started a nonlinear FEA study with the prior mesh and published a study before the replacement B-Rep was consumed.

The rebuild now updates its display and analysis scenes after entering the pending state and before dispatching the worker. A worker admission failure refreshes both scenes and retains the previous exact B-Rep in history. Simulation Setup reads the analysis scene's current geometry authority. In the repaired replay the engineering digest remained identical, the active geometry became a preview, and the panel displayed *Preview Only*. The same structural command refused and published no study. The native regression also verifies preservation of historical geometry and refusal after a same-revision rebuild cannot start in native-only mode.

## S02 circular cut and downstream solvers

Cutting from the plate's top face with a 50 mm radius removed the whole plate. The real worker identified `feat_1`, operation `extrude_cut`, stage `boolean_cut`, and advised reducing the cut depth or profile size. The active live volume went to zero. The earlier 0.0000288 m³ exact part remained in history. The embedded screening, native structural, native viscous and conformal coupled commands each explicitly refused the preview. No study was published.

Reducing the cut radius to 5 mm produced a valid exact solid of 0.000027857522203923066 m³, in agreement with the analytic plate-minus-bore volume. After a second failed oversized cut, switching to the detached fixed-wing template let a structural study publish for its own analysis mesh. That study reported convergence with `MASS_MISMATCH` and no factor of safety. It serves as a software control for the project change. The geometry used by the original audit's embedded solve remains unknown.

## Quad structural and viscous limitations

The archived legacy quad and a fresh default quad generate the same analysis mesh with 57 solids and 47 without explicit material assignments. The nonlinear structural solver requires complete participation mapping when some solids are excluded. This explains the `INCOMPLETE_STRUCTURAL_PARTICIPATION_MAP` refusal in D01. A populated structural map and admissible structural comparison remain open.

D15's Medium and Fine refusals arise in the cut-cell mesher. It rejects grid bricks when their clipped open faces form multiple disconnected groups. The previous replay recorded six affected bricks at Medium and 22 at Fine. The default quad is still outside the verified viscous meshing envelope.

## Verification

The headless Windows probe used the production workbench, the locked CAD runtime and ImGui text logging for the production Simulation Setup panel. The rebuilt desktop executable linked locally. This follow-up did not repeat an interactive desktop walkthrough. The Windows native suite passed in 278.90 seconds on a fresh test directory. An earlier attempt stopped at an existing historical-version save assertion before the new CAD case. Both test receipts are included. The selected locked CAD Python run passed 23 tests. Contract export, registry, master plan, scientific dossier and capability checks passed.

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_b6bd39f_CAD_AUTHORITY.zip` contains 26 evidence files and a manifest. SHA-256 `a9d5db24edf0667b4a908e3706b106e4f99cb6d569a0e365519126c1a2f60045`. ZIP integrity and individual file digests passed. Its contents include the frozen audit screenshots and project, the real worker geometry receipts, both panel logs and native probes, and the test receipts.
