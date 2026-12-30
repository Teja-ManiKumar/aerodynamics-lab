# Original quad structural mass and frame screening

The December 15 archive preserves the `Quad sample 2.json` inputs and the native FEA trace for the pressure-loaded aircraft. That trace records a 55.98485988781053 kg structural mesh and a 3.511999994516373 kg design mass, a ratio of 15.941. The historic nonlinear solver used 216 elements with an equivalent composite material. Separately, the five-body H8 benchmark reproduced the full-cell envelope error as 9.92 kg for an independently known 2.635 kg of material. The corrected benchmark fitted the grids to the closed rectilinear bodies and recovered 2.635 kg and shared-face connectivity without changing density. [Historical H8 reproduction and repair](../review/astra-f8-rc20/ASTRA_REMEDIATION_IMPLEMENTATION_REPORT.md)

The clean Windows RC57 build `12ae2844cfb0687d11e6574c6db4f90f8010b2ac` reopened the archive member in an isolated profile. It refused the saved composite damage law for the mixed-material frame and saved no new study. Explicitly selecting Total Lagrangian (Isotropic) enabled the defined frame screen. The rebuilt project contains 57 regions. The frame screen includes 26 and excludes the remaining 31. The mass calculation clips material volume in participating cells, multiplies each contribution by its catalog density and integrates gravity from the resulting nodal mass. [Earlier workbench and independent OCCT check](ASTRA-F8-QUAD-COMPONENT-MASS.md)

The replay independently integrated signed volumes from the rebuilt engineering triangles and multiplied the included component volumes by the recorded catalog densities. The result was 1.109135250649687 kg, including 1.091241282395332 kg for the composite frame parts and 0.017893968254355 kg for the aluminum standoffs. All four runs reproduced the mass and the −48.946055426 N vertical gravity resultant at 4.5 g. The benchmark checks use the sum of the participating components, with overlaps still counted at the component level.

| Run | Elements | Structural mass (kg) | Maximum displacement (mm) | Peak von Mises stress (MPa) |
| --- | ---: | ---: | ---: | ---: |
| Workbench frame screen | 120 | 1.10913525065 | 0.002327333 | 0.178869 |
| 6 × 12 × 3 | 120 | 1.10913525065 | 0.002327333 | 0.178869 |
| 12 × 24 × 6 | 456 | 1.10913525065 | 0.004542147 | 0.168858 |
| 16 × 24 × 10 | 844 | 1.10913525065 | 0.005503085 | 0.270406 |

The four results converged under the nonlinear solver's iteration criteria. Maximum displacement grew by a factor of about 2.36 across the tested grids, and peak stress varied. The solver withheld engineering acceptance and factors of safety. Whole-aircraft mass representation, component joints, carried loads, pressure transfer and physical stiffness remain open. The frame calculation addresses component mass and self-weight within its declared scope. [Original frame and load scope](ASTRA-F8-QUAD-FRAME-SCREENING.md)

The receipt and replay are in `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_12ae2844_ARCHIVED_QUAD_MASS.zip`, SHA-256 `5e26d203010686b7aef5abec12f577a404e97522ab1c66d2f4e1ac89d3744988`. `replay-n08.py` verifies the original archive, opens the saved project from a disposable profile and checks the exact candidate libraries, independent integration and refusal. The archive includes the full Windows CTest XML and the machine-readable verification checkpoint.
