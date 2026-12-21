# Conformal potential-screening volume export and study identity

The conformal workbench already computed a potential screening field for the normal Coarse and Standard route. Its volume data were discarded after the solve, and the Results volume export was limited to RANS. The previous RANS export evidence in `ASTRA-F8-CONFORMAL-VTU-EXPORT.md` records that restriction.

The workbench retains the valid potential pressure and velocity field and offers **Export Potential Screening (.vtu)** in Results. A separate field-and-mesh digest is stored on the original coupled study occurrence. The export verifies that digest before writing the snapshot and includes the engineering input, study, result, analysis-mesh, computational-mesh and potential-field identities. The HTML report carries the field-and-mesh digest after reopening the saved project.

The potential model uses incompressible screening at its recorded constant density of 1.225 kg/m³ and absolute reference pressure of 101,325 Pa. Its exported values include absolute pressure, velocity, solver cell volume and volume fraction. Its qualification remains DEVELOPMENT / UNVALIDATED. RANS exports retain their separate solver label and pressure, velocity, density, temperature and Mach fields.

## Paired desktop verification

The 420 × 240 × 120 mm rounded-plate fixture was solved at 18 m/s through the normal Conformal 3D action on Windows and Ubuntu WSL. On each platform the Results panel exposed the potential export action and VTK independently read all 948 cells. All six numerical columns matched the retained field and mesh values exactly, including pressure, three velocity components, cell volume and volume fraction. Both platforms produced the same potential field-and-mesh SHA-256 `5e2b68675b5e29e5f2fe697965fe26c8aaff774eaba2e126499c12774ad53263`.

| Platform | Study occurrence | Potential VTU SHA-256 |
| --- | --- | --- |
| Windows | `c0cd8b98-4bd0-4335-98cc-2e46e186aec2` | `650fb66592c25ff50f7077b7822b4222f7600af7ecff68124f604f677da6b206` |
| Ubuntu WSL | `02d4ff4f-e442-42b7-b3b7-d79d99aab742` | `2fc354a739ed23e9b298ad24f87e2c3a6ea217c6f63be951956ec79696959ca7` |

Each platform exported identical bytes from its original occurrence after a pressure-fed nonlinear structural study. A controlled retention check temporarily disabled the RANS availability flag after the ordinary coupled solve. Potential export remained possible with its original identity and identical bytes. This checks independence from RANS field availability without claiming a physically observed RANS failure. Altered potential pressure, altered mesh volume, edited engineering inputs and saved-only study records were refused. The saved field digest remained available in the reopened study and in its rendered HTML report.

Source `19dcd497bbcb2b4d4e04681ac0a2d877fe1f35e6` passed all three selected Windows CTests in 159.13 seconds. The Ubuntu WSL core regression passed in 3.83 seconds. The regressions verify the polyhedral export, refusal of altered fields and meshes, retention during a conformal solve and field clearing on reopen. Contract, registry and master-plan checks passed.

Four Windows-saved assembly projects were also reopened on Windows and Ubuntu WSL. Windows reproduced all four original analysis mesh digests. The fixed-wing project also matched on WSL. The stock quad, VTOL and quad with a rotated catalogue motor had identical mesh counts across platforms and different digests. Those three differences still need geometry-level comparison before portability can be claimed.

Broader assembly tessellation equivalence, actual transient volume histories, converged nonzero-speed stock-quad flow and physical qualification remain open under N06 and D15.
