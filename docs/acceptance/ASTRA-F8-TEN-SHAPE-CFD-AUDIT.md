# Section 25 · CFD geometry admission and solver status

The replay covered every production Phase F8 geometry predicate and three additional grid configurations. The `2cdbdc58` baseline passed its ten fixture predicates while using an incorrect exposed-area reference and publishing contradictory convergence flags on a rejected sparse frame. The repair at `12ae284` restores the reference and rejects convergence when the domain fails numerical admission.

## Independent construction of the reference

The independent script partitions box assemblies at every coordinate plane of the solids, integrates occupied cells once, and sums only faces adjacent to the exterior. This accounts for intersections and shared contacts. The union of the five frame boxes has **0.00097664 m³ of solid and 0.10352 m² of exposed wall**. Summing the separate boxes and removing both contact faces at each joint gives the same area. The former 0.102752 m² test value removed a second set of four contact patches. The solver's measured wall area is 0.09766621 m². Its discrepancy against the corrected independent area is 5.6547%.

The cylinder and sphere use their smooth closed-form volume and area. The NACA 0012 section comes from the prescribed thickness law and original chord stations, integrated by independent trapezoids and perimeter segments, then extruded over the span. The production torus uses a 10-sided planar section swept around 16 segments. Its faceted volume and smooth area are compared separately. The fine torus is also checked against its smooth analytic volume. The common 10% fixture gate follows the solver verification study's existing geometry limits. The open surface and the two insufficient grids have explicit refusal expectations.

| Shape | Independent reference volume deviation | Independent boundary-area deviation | Intended claim |
| --- | ---: | ---: | --- |
| 1 · Box | 2.0473% | 6.5514% | Geometry |
| 2 · Intersecting boxes | 2.0473% | 6.6761% | Union geometry |
| 3 · Cylinder | 4.8565% | 3.4854% | Geometry |
| 4 · Sphere | 7.6194% | 4.2838% | Geometry |
| 5 · Thin plate | 0.6649% | 0.7287% | Aligned geometry |
| 6 · Extruded wing | 2.4302% | 0.6312% | Faceted geometry |
| 7 · Toroidal duct | 2.2879% | 4.4894% | Faceted volume and smooth area |
| 7 · Refined duct | 9.5761% | 4.2985% | Smooth-reference geometry |
| 8 · Body and two fins | 1.4309% | 4.0569% | Union geometry |
| 9 · Open container | Refused | Four open edges | Surface rejection |
| 10 · Aligned sparse frame | 1.2138% | 5.6547% | Geometry and numerical admission |

The geometric checks also require the expected number of represented components, zero unresolved components, one fluid region, valid bounds and containment, closure, valid cut cells, volume and wall-area consistency, and domain resolution. The production mesh cases check connectivity, sealing, positive cell volumes, absence of inverted or degenerate cells, and fluid fractions in (0, 1]. The grid observations include each component count, measured volume, area and status. The coarse torus failed admission despite a positive represented volume. The refined torus's error against its input polyhedron decreased from 2.288% to 0.811%. Its remaining smooth-shape discrepancy comes primarily from the fixed input facets.

## Convergence refusal and regression

The 8 × 8 × 6 unaligned frame captured 12 cut cells and missed three of five components. It returned a 0.000388344668 m³ represented volume and 0.042169627 m² wall area. The residual-only status formerly said it had converged while validity was false. The final convergence flag now requires numerical admission. The diagnostic residuals are preserved. Phase F8 requires the coarse frame to return the specific unresolved-component refusal, with invalidity, numerical refusal and no iterative, spatial or physical acceptance.

The aligned 20 × 20 × 12 frame resolved all five components. Its 354 cut cells accounted for 0.000964785816 m³. The 20-iteration solve hit the iteration limit with reported continuity residual 0.949464, momentum residual 0.970156, and mass imbalance 0.120144%. The mesh passed the representation predicates. The flow failed iterative convergence, and scientific solution qualification remains open. The five-box assembly is a synthetic fixture. The original historical multicomponent assembly has its own [convergence investigation](ASTRA-F8-QUAD-RANS-CONVERGENCE.md).

## Reproduction

The standalone production regression compiled both changed translation units in Release mode against the same clean base library. It linked the repository's unchanged `test_mms_vv.cpp` and ran `--f8-fast`. It exited zero in 75.391 seconds and reported `shapes=10/10` and `frame_flow_converged=0`. The approved domain-resolution and explicit refusal predicates were exercised by the same test entry point as the native suite. The raw output, compiler flags, source hashes, linked archive and driver hashes are in `f8-production-regression.json`.

Under `.local/results/astra-f8-remaining/rc56-current/`, `replay-f8-grid.py` instruments the production Phase F8 fixture and links the production CFD and mesh code. `verify-domain-shapes.py` checks 13 observed configurations, independently derives geometry references, verifies unchanged solution measurements before and after the repair, and checks both corrected dispositions. The before and after grid receipts are `f8-shape-observations.csv` and `f8-shape-observations-after.csv`. The independent summary is `f8-grid-audit.json`. The fixture group passed ten of ten admission and refusal checks. No independent physical acceptance is associated with the fixture group.
