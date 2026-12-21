# Rounded part geometry and density verification

## UI14 material provenance

On Windows source `567b91e`, the trainer's inspector showed the inactive custom body's density under its airframe material. The standalone part used the **Airframe Material** label for its structural material selection. The inspector gave no advance indication of unassigned material on a secondary solid.

Source `f5737742ac178388a296b3d1aaab33fe22a22591` distinguishes the active custom part's density and source from the airframe catalogue value. The standalone selector is labeled **Structural Material**. When a secondary solid lacks a material, the inspector identifies the affected solid IDs and provenance. A saved and reopened project with an unassigned housing refused the Python VLM + Wingbox, native nonlinear FEA, and conformal coupled entry points before dispatch. No new study or live field appeared.

The desktop replay selected aluminium in the standalone selector. The inspector updated to 2,700 kg/m³, and the default plate's mass changed from approximately 0.201 kg to 0.351 kg. **Build OCCT B-Rep** completed and the workbench displayed the exact-body badge and the same mass. The headless panel probe exercised an aluminium trainer, a user density override, the catalogue density and the unresolved-material case.

## N03 rounded plate geometry and solver transport

The [baseline audit](../review/astra-f8-rc20/ASTRA_BASELINE_PRODUCT_AUDIT.md) establishes that 1.241575 kg came from the incorrect rectangular worker recipe at 1,580 kg/m³. The correct geometry is a 453 × 145 × 12 mm stadium with a 16 mm through bore. The analytic volume is 0.0007316632134672193 m³.

The current workbench built the exact solid twice with identical geometry. The analytic volume, Open CASCADE payload, workbench and independent STEP reimport agreed. The second material reused the same analysis mesh identity while changing the engineering input and result digests. Each exact mesh passed to the normal nonlinear FEA entry point. Save, Open and exact CAD rebuild restored the same study occurrence to current for both cases. Changing density had marked the prior study stale.

| Density input | Exact CAD mass (kg) | Integrated structural mass (kg) | Gravity at 4.5 g (N) |
| --- | ---: | ---: | ---: |
| Explicit 1,580 kg/m³ | 1.1560278773 | 1.1553410150 | −50.98511234 |
| Catalogue 2,700 kg/m³ | 1.9754906764 | 1.9743169244 | −87.12645780 |

The structural mass differed from the B-Rep mass by 0.0594% in both cases. The vertical load matched the integrated mass and prescribed acceleration. Both solves retained their unqualified screening labels and withheld the factor of safety. Each regenerated STEP contained one valid solid and independently yielded the expected three extents and volume.

The recorded N03 geometry transport and UI14 density-provenance defects are verified at their original reproduction scope. General propeller and shell topology changes, stiffness at non-extruded boundaries, and physical stress and displacement acceptance remain open.

## Verification

Windows native CAD, AMR/sparse and engineering-document CTests passed in 185.60 seconds. The desktop render smoke and all five repository consistency checks passed. This is local source evidence. RC26 remains the latest independently verified package and predates this inspector change.

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_f573774_ROUNDED_DENSITY.zip` contains 32 entries. ZIP integrity and every entry digest passed. SHA-256 `5ecc5e101b5c2e2f061301ae9dd24c33e66a6b24399cefd0cc6d51d2ca03e485`.
