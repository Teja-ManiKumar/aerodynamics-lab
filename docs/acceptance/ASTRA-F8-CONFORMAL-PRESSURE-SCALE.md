# Conformal surface pressure scale and structural lineage

On baseline `7b099d0`, the conformal flow solver normalized its surface Cp field against its own freestream. The workbench then turned those coefficients back into pascals for structural loading using a dynamic pressure derived from the separate evidence panel's atmosphere. The pressure values used by the internal conformal structural participant and by a later nonlinear FEA could therefore disagree with the mapped pressure of the recorded source.

## Paired verification

The probe used the normal workbench entry points on a 420 × 240 × 120 mm rounded plate at 18 m/s, 20 °C and input altitude 3,500 m. The RANS configuration retains its existing reference static pressure of 101,325 Pa. The model continues to be a development screen. A separate triangle calculation integrated the gauge pressure represented by the published Cp values against the oriented surface area vectors.

| Quantity | Baseline | Repaired |
| --- | ---: | ---: |
| Cp pressure scale carried by the workbench | 137.2547274 Pa | 195.0652142 Pa |
| Conformal load resultant X | −19.6155952 N | −27.8775118 N |
| Conformal load resultant Y | 0.4263146 N | 0.6058746 N |
| Conformal load resultant Z | 46.4176633 N | 65.9683758 N |
| Norm of error against the independent triangle integral | 21.2255000 N | 0.000000866 N |

The native conformal solvers now return the actual divisor used for surface Cp. The workbench uses it for the internal structural transfer and retains it with the live pressure field. A downstream nonlinear structural study sourced from that field produced the same resultant within 10⁻⁶ N of the triangle integration. A separate potential-flow case at 0.5 m/s verified that the stored divisor includes its 1 Pa numerical floor.

The coupled parent and structural child remained distinct occurrences. The child retained the parent's exact occurrence ID, result digest and pressure scale. The saved parent reported `PARTIAL / NOT_CONVERGED`, and the nonlinear child reported its own `COMPLETED / CONVERGED` state. The Windows desktop reopened both records with the source link intact and the live pressure and stress arrays cleared. The independent HTML report rendered both scales and their source identifiers. Changing only the child scale to the original value plus 1 Pa produced a lineage mismatch in the report. Older records lacking the new metadata remain readable.

## Verification and limits

Source `d1810c7675ebe0db9c2832c8b7633773e2742b71` passed Windows native CAD, G04/G30 solvers, arbitrary 3D solvers and engineering-document CTests in 182.91 seconds. Thirty Python SDK, report and document tests passed. Desktop render smoke and five repository consistency checks passed. This fixes the reproduced pressure scaling error. The test supports the mapped surface field on the named geometry and solver modes. Broader N06/F8-04 workflow and physical qualification remain open. RC26 predates the repair.

Ubuntu WSL built the same production source and passed the same focused probe. The two platforms agreed on the reported pressure scale, normalized load transfer, engineering input digest, analysis mesh digest, and saved convergence and execution states. Each child referenced its own parent occurrence and digest. The fresh Windows and WSL full result digests differed.

Local Windows archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_d1810c7_CONFORMAL_PRESSURE_SCALE.zip` contains 23 entries. ZIP integrity and every entry digest passed. SHA-256 `6358fc731c5d4c955d03cec5dd71633745e986a8931de0073988e2d435da8b09`.

The eight-entry WSL archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_d1810c7_PRESSURE_SCALE_WSL.zip` passed ZIP integrity and every entry digest. SHA-256 `285c3cdbf9e50097bd8fb8dfe9f11d3301805b770c84a1d76402bd0b8bb123`.
