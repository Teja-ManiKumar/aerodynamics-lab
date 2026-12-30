# Catalogue material consistency and rounded-part axis replay

The production source is `8085ab24eacdbedfe2b864ee7c3d3a20e5c46607`. Both material probes used the same saved trainer and the locked CAD runtime.

## N05 native and Python solver material disagreement

The trainer fixture retained the legacy pair of 42 GPa and 240 MPa with the `cfrp_quasi_iso` selection. Those values are preserved in a separate [original audit comparison](ASTRA-F8-ORIGINAL-NATIVE-REPLAY.md). In the baseline replay, the native structural solve used 45 GPa. The actual embedded Python job request used 42 GPa and 240 MPa, and its maximum displacement was 0.00002437 mm. Saving and reopening kept the contradictory material values in the working document.

The repaired workbench refreshes known material properties from the catalogue during geometry rebuild and preserves explicit material fields in the serialized engineering input. The Python request uses the same catalogue lookup as the native solver. In the repaired replay the native and Python solvers used 45 GPa and the Python request received 500 MPa. The embedded displacement was 0.00002275 mm, with the same analysis and computational mesh digests. This retains `UNVALIDATED_CUSTOM`. The corrected values survived Save and Open. The earlier evidence occurrence retained its original input digest and became stale. The newer study remained current after reopening. An unresolved catalogue ID refused screening before dispatch.

An intermediate regression verified the runtime correction and exposed that explicitly saved default-CFRP values could survive the document merge. Updating the serialized input corrected that separate path. The full Windows native suite passed in 190.61 seconds. All 24 selected document and solver Python tests passed, along with contract, registry, master-plan, scientific dossier and capability checks. The relinked development executable passed its render smoke command.

## UI09 rounded-plate preview and exact build

The probe reopened the exact disposable document from the original D03 desktop replay and rebuilt its rounded 453 × 145 × 12 mm part through the normal OCCT worker path. Both the procedural preview and the exact B-Rep presentation mesh placed the long axis along X, width along Y and thickness along Z. The exact tessellated mesh spanned about 452.755 mm in X. Independent STEP readback recovered exact bounds of 453 × 145 × 12 mm, volume of 0.000731663213467 m³ and one valid solid. The native cache recorded that exact volume and a mass of 1.13407798087 kg at the supplied 1,550 kg/m³. This verifies the reported rounded-plate axis case. Broader topology and density qualification remain open under N03 and UI14.

Verification used the Windows workbench headlessly and the actual local Python and OCCT workers. No new interactive walkthrough, installer acceptance or physical validation was performed.

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_8085ab2_CATALOG_REPLAY.zip` contains 32 evidence files and a manifest. SHA-256 `91e9ae76f2d74bc80c6d419991ea976acba55d76eef2610bec289e8391abcdec`. Entry digests and ZIP integrity passed. The archive contains the saved projects, solver requests and responses, native and Python test receipts, exact worker geometry and STEP.

## RC57 material catalogue and override replay

All six catalogue entries matched across the linked native lookup and Python loader for density, Young’s modulus, Poisson ratio, yield, ultimate strength, thermal expansion, conductivity, heat capacity, and both service-temperature bounds. IDs, names, categories, version `1.0` and `UNVERIFIED_ESTIMATE` status also matched. The Python catalogue carries parameter provenance and uncertainty. The native material card carries its source and estimate status. Those evidence fields have different coverage.

Each material was assigned to a standalone rounded plate and saved and reopened. The analysis region retained the material ID, density, Young’s modulus and Poisson ratio. The saved project retained the selection, modulus and yield strength. All six headless captures of the actual inspector matched the catalogue density, displayed modulus, yield and source. Both implementations accepted the declared temperature endpoints and refused a 0.1 °C excursion outside each endpoint. The native code refused a missing thermal conductivity and an unknown material ID.

The synthetic 1,625 kg/m³ density override changed the engineering input digest. Its numeric value and explicit `UNVERIFIED_ESTIMATE:synthetic_catalog_audit` source survived save and reopen, and the inspector displayed that source. The broader assembly material assignments and physical properties remain open. [Vehicle material assignment limits](ASTRA-F8-RC57-PROJECT-TEMPLATES.md)

The six-entry `ASTRA_EVIDENCE_12ae2844_CATALOG_MATERIAL_PARITY.zip` under `.local/results/astra-f8-remaining/` contains all values, seven inspector transcripts and the linked replay source. Its verified SHA-256 is `58346a751a364445c2dfc5f0bd9cbf54a7209d5b9add3840cd077dcc98542b40`.
