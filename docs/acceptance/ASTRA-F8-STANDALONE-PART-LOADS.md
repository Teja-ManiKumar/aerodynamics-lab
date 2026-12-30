# Standalone part structural loads and aerodynamic evidence

The Windows workbench applied a wing-derived lift estimate to standalone solids that had no solved pressure field. On the four-blade propeller, 6.643753 N of assumed lift turned a 4.907488 N downward gravity force into a 1.736265 N upward net load. The same estimate appeared alongside drag, thrust-to-weight and a polar in the live summary. Additional displays included airframe-specific quantities derived from template inputs.

The standalone part path now reports its supported mass properties and environment. The nonlinear solver applies gravity and other supported body loads when it has no pressure field. The conformal structural fallback also excludes the legacy lift estimate for standalone solids. The inspector, orthographic SVG and traceable HTML report omit or label unavailable aircraft metrics. An actual pressure-loaded study retains its source attribution and qualification. The part has no bus-voltage series for the source comparison, and harness export requires an available current estimate.

## Paired native replay

| Project | Mesh mass (kg) | Previous assumed lift (N) | Previous total vertical load (N) | Repaired total vertical load (N) |
| --- | ---: | ---: | ---: | ---: |
| Fixed-pitch propeller, exact four-blade B-rep | 0.111205449 | 6.643753 | +1.736265 | −4.907488 |
| Exact tapered shell | 1.322023604 | 4.552201 | −53.788601 | −58.340802 |
| Rounded plate, after a geometry edit invalidated the pressure cache | 28.639149023 | 9.177237 | −1254.666261 | −1263.843498 |

The three repaired values match the mesh mass times the declared 4.5-g gravity acceleration. The FEA results record explicit nodal and body loads, and the edited plate carries no upstream CFD study ID. A fresh CFD run on the plate supplied a pressure-loaded result of −1260.447256 N in both builds. The saved coupled study carries the fresh CFD study ID, that study's result digest, and UNVALIDATED physical status. The default fixed-wing comparison produced the same analytical lift, drag, thrust-to-weight and ten polar samples in both builds.

The before-and-after replay used the native workbench's solver and save workflows. The visual check captured ImGui draw-path text for the propeller and shell. Both projects exported their orthographic drawing and produced an HTML engineering report with unavailable lift and drag coefficients. The former wing-load behavior has links to the broader A09 load-admissibility finding and UI03/N06 study attribution. Physical qualification, mounted assembly loads and the broader coupled-study coverage remain open.

## Verification record

The baseline `b315e1fb3d870accd85e428ec4ee965005446dd8` failed the new native test that checks for unavailable live aerodynamic values on a rounded part. The first test runs after the repair found older assertions that required a synthetic polar and finite flight readiness for every template. The revised tests assert that standalone parts have no polar or sampled flight margin and preserve the existing expectations for aircraft.

The final Windows native CAD suite passed in 111.06 seconds on source `5c04e7bf42c89111fe1ea11ccd3eb7d493a25b8d`. The desktop smoke, ten report and SDK tests, and five repository consistency checks passed. The paired runtime result covers the nonlinear standalone and CFD-loaded paths. A zero-airspeed conformal replay on the rounded plate reproduced −274.523425 N from 27.993599 kg of mesh mass under 1-g gravity, with a converged structural field and explicit tractions and body forces. The native suite exercises the pressure-coupled conformal path and verifies unavailable bus telemetry and harness export on the part path.

The local evidence archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_5c04e7b_STANDALONE_PART_LOADS.zip` contains 57 entries. Its SHA-256 is `7ea2b8a26f6e09702db9d06079ed5c4f7d92b9259baa247723a63f81d6e9ad27`. ZIP integrity and manifest hashes passed. Exact-source remote CI and a new packaged candidate remain open.
