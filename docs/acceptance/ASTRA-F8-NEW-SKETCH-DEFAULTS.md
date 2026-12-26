# New CAD sketch dimensions and undo

The RC35 workbench disabled both **Author Pitched Propeller** and **Author Tapered Body Shell** after the user selected a new template from a 400 × 240 × 120 mm rounded plate. The native menu changed the sketch type while retaining dimensions from the plate. The reused hub length and radial wall thickness were outside the supported template bounds. The paired baseline cases capture the disabled controls with the old dimensions still displayed.

Source `c36a2528210981eb2f354a8765ac80c7e508e98a` initializes a fresh part using the New Sketch menu. The propeller starts at 240 × 48 × 12 mm with two blades and 18° pitch. The tapered shell starts at 240 × 48 × 5 mm. Each of the six New Sketch commands creates one undo entry. The inspector still offers profile changes to the active part. Existing geometric admission rules continue to reject invalid input.

## Before and after

1. Open a copy of the recorded oversized rounded-plate fixture.
2. Choose **Sketch → New Custom Propeller Blade** or **Sketch → New Custom Body Shell** and inspect the new envelope and authoring action.
3. Author the profile, rebuild its OCCT B-Rep and export STEP.
4. Reopen the original fixture for the other branch.

The source-linked Windows ImGui fixture exercised both authoring buttons. The resulting feature lists were independently passed through the locked OCCT worker, exported to STEP and reimported. Both STEP files contained one valid solid. The mass comparisons use the project catalogue density of 1,550 kg/m³.

| Template | Reimported volume (m³) | Worker mass (kg) | Absolute mass difference (kg) |
| --- | ---: | ---: | ---: |
| Pitched propeller | 0.00007685814066381015 | 0.1191301180542136 | 2.53 × 10⁻¹¹ |
| Tapered shell | 0.00014178485167726 | 0.21976652009987818 | 1.25 × 10⁻¹³ |

The Windows native CAD and arbitrary-geometry CTests passed in 274.72 seconds on the development build. Its regression changes from a large plate to each new template, preserves an intentionally invalid chord refusal, restores the exact prior plate and pitch in one undo, and checks redo. A fresh Freeform sketch has its default extrusion and one undo restores the previous shell's revolve. Tests exercise local CAD authoring and model input admission. Geometry, material behaviour and performance in flight remain independently unqualified.

The Ubuntu WSL native CAD and arbitrary-geometry CTests also passed on the same four source inputs in 1,328.36 seconds. Contract, registry, master-plan, scientific dossier and capability-matrix checks passed. The source-bound archive records both baseline cases, the two authoring replays, the STEP files and their independent checks, and both native test receipts. Physical acceptance remains open.
