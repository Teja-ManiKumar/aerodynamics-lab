# Off-axis laminate stiffness and first-ply reserve

The production `composites-layup` command at `5cf4d99` overstated 27° ply longitudinal stiffness and understated 45° shear stiffness. Its first-ply reserve also passed a 170 MPa transverse compression load against a nominal compressive strength of 240 MPa, despite the resulting 1.412 reserve falling below the screen's 1.5 threshold.

The eight independent command fixtures used one nominal 0.15 mm T700 epoxy ply. The stiffness reference used rotated plane-stress compliance with 135 GPa longitudinal modulus, 9.2 GPa transverse modulus, 5.1 GPa shear modulus and a 0.30 Poisson ratio. Extensional and bending stiffness follow `A11 = t × Q̄11` and `D11 = t³ × Q̄11 / 12` for this symmetric single layer. The uniaxial reserve reference divides the nominal tensile or compressive strength by the magnitude of the applied transverse stress.

| Quantity | Before | After | Independent reference |
| --- | ---: | ---: | ---: |
| 27° longitudinal modulus, GPa | 33.17 | 24.60 | 24.60 |
| 45° shear modulus, GPa | 2.49 | 8.30 | 8.30 |
| 40 MPa tensile reserve | 1.306 | 1.550 | 1.550 |
| 170 MPa compressive reserve | 1.584 | 1.412 | 1.412 |
| 230 MPa compressive reserve | 1.055 | 1.043 | 1.043 |

The repair at `4115d3b689980f57f0e9b7ad52616c4e7d3f8c86` uses the stress rotation and its work-conjugate engineering strain transform. It finds the earliest positive load multiplier at which any active Tsai-Wu or Hashin criterion reaches one. Each criterion retains both its linear and quadratic stress terms. All eight offline command fixtures and 25 composite, CAD and F4 regression cases passed. The aligned 0° and 90° controls preserved their reported results. The 170 MPa compression case now fails the reserve screen, and the 40 MPa tensile case passes.

The scope is nominal material data, elastic lamination and proportional mechanical load. The software reports free thermal cure warp separately. Thermal residual stress, applied load history, manufacturing defects and physical strength acceptance need independent evidence.

Receipts are in `.local/results/astra-f8-remaining/rc52-current/`, including `composite-cli-oracle.py`, `composite-cli-before.json`, `composite-cli-after.json` and `composite-and-f4.xml`.
