# Ring duct and hex mount exact geometry consistency

The normal Windows workbench created four part projects with width 120 mm, length 240 mm, extrusion thickness 30 mm and bore radius 25 mm. Each radial preset was tested with aluminium and CFRP. The corresponding Open CASCADE worker returned valid solids on the baseline and repaired revisions.

## A110 procedural geometry differs from the exact preset

| Aluminium part | Baseline procedural mass | Exact OCCT mass | Repaired procedural mass |
| --- | ---: | ---: | ---: |
| Ring duct | 6.412619 kg | 0.75704529 kg | 0.75704523 kg |
| Hex mount | 2.173757 kg | 0.59855590 kg | 0.59855584 kg |

The original ring displayed a 240 mm diameter tube with a 120 mm axial span and lacked closed end caps and an inside surface. Its exact geometry used a 120 mm outer diameter and a 30 mm axial extrusion. The original hex mount used an arm-shaped box and added cylinder instead of a six-sided extrusion. Both procedural results reported authoritative mass despite the mismatch.

The repair at `f0e7e138d1a07e2e8a020be788bd553cfc628ea6` constructs the actual circular or regular-hexagonal extrusion, including the circular bore and closed caps. The exact worker and native mesh use the same effective bore dimensions. Invalid or overlapping radial patterns and a bore intersecting the hex sides refuse the unsupported layout. This preserves the existing exact CAD definitions. The normal Save/Open path regenerates the same procedural masses for both materials.

## Structural mesh and mass controls

Eight nonlinear structural runs used the four procedural and four exact meshes. The measured independent mesh masses differed from the corresponding CAD masses by less than 0.23%. All eight passed the mesh mass check and produced a converged structural field. Every result retained `UNQUALIFIED` and withheld its factor of safety. The repair extends the mass and geometry evidence under N03, UI14 and A30 to these two shapes and two material choices. Arbitrary topology, partial-cell stiffness accuracy and physical validation remain open.

The Windows native suite passed in 202.50 seconds. The additional native assertions verify the analytical volume, mass, closed surface, material resolution and invalid pattern refusal for the two radial presets, including zero-bore inputs. Contract export, registry, master plan, scientific dossier and capability checks passed.

The 35-entry archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_f0e7e13_RADIAL_PRESETS.zip` includes the paired worker outputs, saved documents, probe sources, solver receipts and tests. Its SHA-256 is `0fcf94f8452c449bbe4e3800ddd65f832c7d71a55067a6aeb8814ab5a04307d6`. ZIP integrity and all entry hashes passed. This is local Windows source verification; installer and remote CI receipts remain open.
