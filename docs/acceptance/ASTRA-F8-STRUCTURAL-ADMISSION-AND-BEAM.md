# Structural material admission and cantilever verification

The local verification source is `7a7fec4448dcfb9a28f19e3f9d96b84d3e687a66`.

## F8-03 structural material admission

The Windows workbench first solved an aluminium rounded plate at 68.9 GPa. Inserting a disposable housing introduced two unresolved solids. After Save and Open, both solids still reported `UNASSIGNED_SOLID_GLOBAL_FALLBACK`, and the original single-part study was stale.

| Workbench entry point | Baseline `8085ab2` | Repaired `7a7fec4` |
| --- | --- | --- |
| Python VLM + Wingbox | Dispatched the whole scene with a single 68.9 GPa material and published a screening field. | Refused before worker dispatch. |
| Native nonlinear FEA | Dispatched and published a stress field with a mass-mismatch indication. | Refused before native dispatch. |
| Conformal 3D coupled solve | Dispatched. The structural stage reported `UNCONSTRAINED_RIGID_BODY_OR_DISCONNECTED_PART`. | Refused before native dispatch. |
| Native viscous CFD | Dispatched and reported the mesh-resolution limit `UNRESOLVED_SUBGRID_COMPONENT`. | Dispatched and reported the same mesh-resolution limit. |

The three refusals name the first unassigned solid and its material provenance. They produced no replacement structural field or study. The assigned single-part control produced the same result digest on both revisions. General structural and CFD support for arbitrary assemblies remains unverified. Older study records can still contain the results those builds recorded.

## F8-02 conformal cantilever

The same probe invoked each source's production Phase 6A verification routine. The historical library was built from the exact engineering-core tree at `ff09785281a42a6ff1bbea2ab15c61cdc152f9a0`. The repair entered at `ffcaf82450d398bddc5258ab2cd114b15c04106e` with static condensation of the Taylor C3D8I incompatible modes. The current library uses engineering-core tree `58d4494b8a92621d4196f7d570610fd67428a89b`.

| L/h = 20 cantilever | Historical H8 | Current C3D8I |
| --- | ---: | ---: |
| Coarse displacement error vs Timoshenko | 52.903495% | 2.262241% |
| Medium displacement error | 23.006240% | 1.248002% |
| Fine displacement error | 11.224462% | 0.833503% |
| Maximum affine patch error | 4.34 × 10⁻¹⁹ m | 6.51 × 10⁻¹⁹ m |
| Negative controls passed | 14/14 | 14/14 |

The historical routine passed its own 20% limit on fine-grid displacement error. The current routine requires less than 2%. The paired result verifies the recorded numerical benchmark and its negative controls.

## Local receipts

The Windows native CAD CTest passed in 213.43 seconds. Twelve structural-envelope Python tests passed. The rebuilt development app exited successfully on `--smoke-test`. Contract, registry, master-plan, scientific dossier and capability matrix checks passed. These runs used the production Windows workbench headlessly and the actual Python worker for the material baseline. The smoke command exercised app startup. Interactive workflow replay, remote CI, installer qualification and physical acceptance remain open for this source.

The 27-entry archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_7a7fec4_STRUCTURAL_ADMISSION_AND_BEAM.zip` includes the probes, saved documents, actual worker request and response, test logs and source identities. All entry digests and ZIP integrity passed. Archive SHA-256 `8357151a3419c7900cbfc1c9783c155808496d2c0a5d21e02bf5218c8d7c4b58`.
