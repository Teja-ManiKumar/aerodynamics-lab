# Airfoil rib, revolved part and screening preset identity

The Windows workbench replay used four aluminium part presets with 240 mm length, 120 mm width, 30 mm thickness and 8 mm bore inputs. It exercised the native analysis mesh, the local Open CASCADE worker, Save/Open and structural solver dispatch.

## A111 inconsistently generated part geometry

| Preset | Observed baseline | Verified current behavior |
| --- | --- | --- |
| Revolved part | The exact job failed. The workbench retained an authoritative procedural estimate based on two overlapping cylinders. | The native mesh and OCCT result represent the same closed annulus. Native mass 3.64806741 kg, OCCT mass 3.64806765 kg. |
| Airfoil rib | The original open-sided surface reported 0.363917 kg. The worker returned a different extruded profile at 0.864973 kg. | Both paths build the same NACA 2412-derived polygon rib and through-bore. Native mass 1.55145238 kg, OCCT mass 1.55145285 kg. |
| Custom propeller | The exact worker returned the same 0.864973 kg generic extrusion as for the baseline airfoil. | The procedural rotor preview remains available for screening. Exact build and four detailed solver entry points refuse without authored blade and hub geometry. |
| Custom body shell | The exact worker returned the same 0.864973 kg generic extrusion as for the baseline airfoil. | The procedural shell preview remains available for screening. Exact build and four detailed solver entry points refuse without authored outer and inner surfaces. |

Native and exact part meshes reported masses within 0.00005% for the two supported shapes. All four structural runs produced converged fields with mesh mass within 0.2% of the corresponding part mass. They remained unqualified and withheld factors of safety. Reopening regenerated the same analytic masses. The native regression also covers zero-bore inputs and refuses a rib bore that crosses the profile.

The headless probe reopened the preview-only presets and injected archived generic worker surfaces as if they belonged to the current revisions. Both remained previews. The production Simulation Setup panel gave the required geometry reason for each. No new exact mesh or solver result was published in those refusal paths.

## D15 default quad at Coarse resolution

The stock quad reproduced its 57-solid, 3,676-triangle analysis mesh. On the selectable Coarse tier, the native viscous solver refused for severe solid-volume underrepresentation and published zero fields or studies. Previous Medium and Fine tests refused for split cut cells. The three results document different failure modes across the available grid tiers. D15 remains partial.

The supported preset cases extend N03 and UI14 geometry and mass evidence. Exact propeller and shell construction, arbitrary topology and physical validation remain open.

## Verification record

The Windows evidence is bound to source commit `0fe42905b88ab14a0b327d3fa097efdbe191fd09`. Native CTest passed 1 of 1 in 161.42 seconds. The locked CAD and project-assets suite passed all 79 tests. The rebuilt desktop smoke test exited successfully. Contract export, registry, master plan, scientific dossier and capability matrix checks passed.

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_0fe4290_PART_PRESET_IDENTITY.zip` contains 39 entries and passed ZIP integrity and manifest hash checks. Its SHA-256 is `7d4e7e53a5d9d8bb429b5bf925dc62cb4acc5c0af374a57a0609768cebb45c80`. Remote CI and a packaged-candidate replay for this source remain open.
