# Exact propeller CAD with spanwise twist

Open **Custom Propeller** as a standalone part. Set the tip diameter, root chord, hub length, optional shaft bore, blade count and **Root Section Angle**. Set **Root-to-Tip Twist** to a signed change in angle. The inspector displays the resulting **Tip Section Angle**. Root and tip angles must each lie between −36° and +36°. Select **Author Propeller**, then **Build OCCT Solid**. The twist control is an authoring setting. Selecting **Author Propeller** stores the signed angle with the resulting blade features.

Open CASCADE makes each twisted blade from five sections at 0%, 25%, 50%, 75% and 100% of the authored span. It rotates each section about its radial workplane axis and scales it from full root chord to 55% chord at the tip. The lofts fuse into one solid with the hub. The shaft bore is an exact through-cut. A zero twist uses the existing constant-angle loft. An explicit station or guide input mixed into the single-sketch twisted operation is refused.

The Windows replay exercised positive and negative twist, two material densities, two through six blades, bores and a solid hub, and the full 72° change between the endpoint limits. All CAD builds produced one valid solid and a closed, connected analysis mesh. Independent STEP reimport checked the shaft bore at three axial positions, the presence of the solid hub in the bore-free case, mass, tip diameter and three interior sections on each blade. Angles were recovered from the reimported geometry's chord endpoints. Across 72 measurements the largest angle error was 0.000083°, and the largest reimported diameter deviation was 0.000561 mm. The STEP mass agreed with the worker mass within 0.00003% in every replay.

The 240 mm two-blade model with 30° root angle and −15° tip angle retained its exact feature recipe, design identity and 0.168944564 kg mass after reopening and rebuilding. The first replay exposed a signed-zero change in the workplane axis when the document was saved. Normalizing that zero at authoring preserved the feature recipe and design identity. The fixed-angle control reproduced the previous worker mass and reimported STEP volume.

These are measurements of authored geometry. Spanwise loads, rotational structural behavior, fatigue, measured propulsion performance and independent physical acceptance remain open.

## Verification record

The Windows native CAD suite passed in 124.46 seconds on source `d018a1d9c92fb6a34b400131e20ce3a253f96fce`. The 40 targeted CAD, project and document tests, the desktop smoke and five repository consistency checks passed. The locked CAD test replayed both twist directions about a nonzero workplane origin. The native draw-path capture verified both angle controls and the displayed tip angle. The typed document validator accepted the saved feature graphs.

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_d018a1d_TWISTED_PROPELLER.zip` contains 50 entries. Its SHA-256 is `91a9fa35aefc97dbfdade0d115c68ecca1ee27b0ce736819a1f5c335b0027587`. ZIP integrity and all manifest hashes passed. Exact-source remote CI and a new packaged candidate remain open.
