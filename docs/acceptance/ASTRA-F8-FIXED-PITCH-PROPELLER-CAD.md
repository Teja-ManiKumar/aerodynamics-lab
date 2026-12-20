# Exact fixed-pitch propeller CAD and STEP interchange

Open **Custom Propeller** as a standalone part. Set the tip diameter, root chord, hub length, shaft bore radius, blade section angle and blade count. Select **Author Fixed-Pitch Propeller**, then **Build OCCT Solid**. Undo and Redo cover the conversion. Existing projects open with their authored preview. The exact build becomes available after explicit conversion.

The saved feature history contains an extruded hub, one loft per blade and an optional through-cut for the shaft. The blade loft joins scaled sections of a NACA 4412-derived polygon at the requested constant section angle. The tip chord is 55% of the root chord. The new solid supplies CAD bounds and mass properties. It has no measured propulsion map.

| Windows replay | Section angle | Shaft bore radius (mm) | Exact mass (kg) | Reimported tip diameter (mm) |
| --- | ---: | ---: | ---: | ---: |
| Two blades, aluminum | 18° | 8 | 0.167050867 | 239.999907 |
| Two blades, saved, reopened and rebuilt | 18° | 8 | 0.167050867 | 239.999907 |
| Three blades, aluminum | 36° | 8 | 0.237436917 | 240.000035 |
| Four blades, catalog CFRP | −12° | 0 | 0.111410502 | 300.000490 |
| Five blades, aluminum | 36° | 8 | 0.287111043 | 240.000035 |
| Six blades, aluminum | 36° | 8 | 0.311948531 | 240.000035 |

The normal workbench build returned one valid solid and a closed, connected mesh in every case. Independent reimport verified one valid solid per STEP file. Point tests checked material at each blade position, air between adjacent blades, and the requested shaft bore or solid hub. Reimported mass agreed with the worker result within 0.000000012 kg. The largest measured diameter deviation was about 0.49 µm.

The four-blade nonlinear structural run converged numerically and integrated 0.720486293 kg for a 0.111410502 kg solid. It reported `MASS_MISMATCH` and withheld the factor of safety. N03 and UI14 gain fixed-pitch CAD coverage. Spanwise twist, structural qualification and measured propulsion validation remain open.

## Verification record

The Windows native CAD CTest passed 1 of 1 in 121.91 seconds on source `31ca6e27213abcc4d18b3db72ec973bbf97a5f7b`. The targeted locked CAD and project-assets suites passed 18 tests. The Windows desktop smoke and five repository consistency checks passed. The native replay ran the actual authoring, worker, Save/Open, and structural analysis paths. An ImGui draw-path capture verified the inspector controls.

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_31ca6e2_FIXED_PITCH_PROPELLER.zip` contains 35 entries. Its SHA-256 is `bce261585a249641d8485b13734f0fb42581cfe2018243910ee92b6e631fc700`. ZIP integrity and all manifest hashes passed. Exact-source remote CI and a new packaged candidate remain open.
