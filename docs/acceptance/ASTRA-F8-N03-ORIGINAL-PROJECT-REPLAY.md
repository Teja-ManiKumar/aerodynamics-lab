# Section 24 · Original rounded plate, solver input and rectangular control

**The historical discrepancy is reproducible from the preserved files.** The original project, exported STEP and worker request survive in the independent December 15 retest at source `1f7a4c52aaafb2f226d01cc63c7b5286b31d52e1`. Their SHA-256 identities are in the replay receipt. The original project remained read-only. The current native workbench opened an isolated byte-identical copy. The volume and solver-input repair passed on candidate `2cdbdc583e7b9344fc663e779133285bef5fb132`.

## Original project and independent references

The saved part-studio specifies a rounded plate, one unpatterned centered bore, a 453 mm length, 145 mm width, 12 mm thickness and 8 mm bore radius. The density is 1,580 kg/m³. The imported legacy document carries this value as an unverified estimate. The retest's STEP contains a 16 mm diameter through bore. The 14 mm radius in the historical modernization narrative conflicts with both the saved parameters and the original STEP.

For overall dimensions L and W, the stadium cross section is a web of length L − W plus two semicircles of radius W/2. Subtract the circular bore before multiplying by thickness and density. A separate four-edge rectangular sketch uses the full L × W area less the same bore.

| Case | Volume (m³) | Mass (kg) |
| --- | ---: | ---: |
| Rounded reference at nominal dimensions | 0.000731663213467 | 1.156027877278 |
| Original independently reread STEP | 0.000731663213467 | 1.156027877278 |
| Current rounded recipe using saved floating-point dimensions | 0.000731663215797 | 1.156027880960 |
| Independent rectangular through-bore STEP control | 0.000785807256842 | 1.241575465810 |
| Historical solver request | Proxy geometry | 1.241580000000 |

The archived solver request contained 46 vertices and 84 triangles spanning 537.1 × 165.6446 × 13.2 mm. Its mass matched the bored rectangle to the request's printed precision, overstating the stadium mass by 7.4005%. The historical code required an active freeform sketch before it consumed the exact CAD cache. The saved part uses the rounded preset. This sent a proxy to the analysis path even after the exact export succeeded. Current mesh selection checks the corresponding valid exact body and uses its geometric mass. The exact-recipe worker and direct native input serializer now agree at the historical scale. [Earlier density and structural integration evidence](ASTRA-F8-ROUNDED-PART-DENSITY.md)

The STEP checks measured a single valid connected solid, principal lengths, bore and outer arc areas, center of mass and all nine centroidal inertia entries. The bore check sampled the upper and lower openings and mid-depth. A corner witness rejected the rounded body and lay inside the rectangular control. The original STEP has its long axis along Y and the regenerated worker STEP along X. The independent inertia check accounts for this axis permutation. The residual difference in exact volume follows the stored single-precision dimensions.

## Native reopen and solver dispatch

The production workbench controller opened a scratch copy of the original project, regenerated the exact body through the local OCCT worker, rebuilt both scenes, serialized the production analysis request, saved to a new file, reopened it and repeated the build. The controller driver linked the release engine and core from the clean candidate checkout. This headless check measures the geometry used for display and analysis. [Historical visual replay](ASTRA-F8-ROUNDED-PART-DENSITY.md)

| Representation | Triangles | Integrated volume (m³) | Relative volume difference |
| --- | ---: | ---: | ---: |
| Initial rounded preview | 832 | 0.000731304325399 | −0.0491% |
| Exact-body display tessellation | 368 | 0.000731228490509 | −0.0594% |
| Analysis surface and serialized worker input | 368 | 0.000731228490509 | −0.0594% |

All six sampled surfaces, spanning the original and reopened projects, had one connected component and no open or nonmanifold edges after welding identical positions. Each had Euler characteristic zero and a continuous through bore. The curved tessellation's shorter length falls within the bound calculated from the arc sample spacing. The reported mass comes from the exact solid. The workbench and both dispatches used 1.156027877278 kg, and the analysis mesh SHA-256 stayed `8cdb6384bcda201f07d2a3d16a255b17bef6d684a38f31d6fcaa46a845f48f53`. The serialized vertices and connectivity matched the analysis scene exactly. Save and reopen preserved all four geometry and payload comparisons.

Eight locked CAD checks passed, including the distinct rectangular and stadium oracles in the F8 suite and the stadium fallback and refusal tests. This verification addresses the original part, preview, exact body, mass, tessellation and solver transport. Applicability of a structural stress solution and the physical grade of the saved material require separate evidence. [Current native replay and scripts](../../.local/results/astra-f8-remaining/rc56-current/n03-historical-verification.json)
