# Quad viscous mesh refusal and repair guidance

## D15 resolution limits

The Windows workbench used the original 57-solid, 3,676-triangle quad analysis surface. Its Coarse tier represented roughly 0.4% of the reference solid volume. The Medium and Fine tiers detected disconnected groups of open faces in 6 and 22 grid cells. The viscous solver has one fluid state per Cartesian cell and declines cells with this topology.

An additional core probe used the same analysis mesh across 12 configurations. Disabling thin-feature alignment at 44 × 24 × 18 reduced the split-cell count from 22 to 4 but still refused. Increasing the grid to the cut-cell mesher's effective limit of 96 × 64 × 64 gave every component an interior grid sample. The solid-volume error fell to 13.75%, but the wall-area error was 25.69% and 63 cells still triggered the split guard. This verifies that repairing the volume representation alone would leave the topology problem open.

| Grid | Components without an interior grid point | Solid-volume error | Observed refusal |
| --- | ---: | ---: | --- |
| 24 × 14 × 12 | 55 | 99.6% | Severe solid-volume underrepresentation |
| 32 × 18 × 14 | 48 | 86.3% | 6 split cells |
| 44 × 24 × 18 | 38 | 76.1% | 22 split cells |
| 96 × 64 × 64 | 0 | 13.75% | 63 split cells |

## Workbench diagnostics

Simulation Setup shows the attempted grid, solid-volume and wall-area errors, the unresolved component count, and up to eight corresponding CAD solid IDs when available. For a split-cell refusal it shows the affected count and up to eight sampled grid cell centers in analysis coordinates. The text guides inspection of gaps and overlaps in those areas. A geometry or solver-input edit clears the previous diagnostics. Changing presentation preserves them.

The Windows replay checked all three tiers on the fresh quad, repeated Medium after a 6-DoF replay on the audit's archived quad, and repeated it in exploded view. The refusals emitted no new studies or flow fields. A separate 400 × 240 × 120 mm rounded plate passed through the normal workbench entry point and published a field without a mesh refusal. D15 remains partial for usable viscous flow on the stock quad.

## Verification record

Windows native and engineering AMR and sparse CTests passed together in 209.26 seconds on source `8d5860d3ece0702838aaa0e49583143f12d528e8`. The first CTest run stopped at a historical-version save assertion. The clean sequential rerun passed. The rebuilt desktop completed a viscous startup smoke test, and the captured frame showed the Medium split-cell locations in Simulation Setup. The production ImGui logs captured the exact panel text at all three tiers and for the archived quad. All five repository consistency checks passed.

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_8d5860d_QUAD_VISCOUS_MESH_DIAGNOSTICS.zip` contains 28 entries. Its SHA-256 is `c9a9625312ddae681e91b043e9bcf82e836adf3a43872b8cd5f565554bd5d717`. ZIP integrity and the file manifest were independently checked. Package and remote CI verification remain open.
