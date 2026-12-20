# Exact solid appearance and structural field replay

The paired workbench and renderer probes used the archived production OCCT worker result for the 453 × 145 × 12 mm rounded plate, with an 8 mm bore. The analysis mesh contained 368 triangles and had digest `bcf794387240dcccf56998c817deeb6aab12e6e19a4f7905eaf2c9ef1d896bcf` on both historical and current builds. Current production source is `7a7fec4448dcfb9a28f19e3f9d96b84d3e687a66`.

## UI06 exact custom part stress display

The historical build at `88c241554247f41b27a76cf0b00c9548f28c5820` solved the exact solid, producing 368 surface stress values with a maximum of 0.0362688 MPa. Selecting von Mises shading produced 378 display vertices, all with zero scalar values. The custom-part branch returned before applying the surface fields.

The current build produced 368 values with a maximum of 0.0357411 MPa. Its presentation scene had 292 finite positive stress values among the 378 display vertices, with maximum 0.0357411 MPa. The premature return was removed at `bc7db8ec2134266174100ba9ebfa864dcd0e6aba`. The underlying solver flagged a mass mismatch and withheld its factor of safety. This verifies field transport for the exact solid and preserves the unqualified structural status.

## UI10 finish controls

The historical shader at `ff09785281a42a6ff1bbea2ab15c61cdc152f9a0` and the current shader rendered the same exact solid into an 800 × 600 OpenGL framebuffer. Camera, tessellation and lighting settings were fixed within each five-frame sequence. The probe varied one material property at a time, then repeated the starting finish.

| Change | Historical differing RGB pixels | Current differing RGB pixels |
| --- | ---: | ---: |
| Roughness 0.12 → 0.90 | 0 | 43,203 |
| Metalness 0 → 1 | 0 | 43,638 |
| Repeat initial finish | 0 | 0 |
| Tint change | 43,638 | 43,638 |

The tint control confirms that the historical drawing path could respond to a presentation input. The current finish responds to roughness and metalness, and both sequences preserved the exact analysis and presentation mesh identities. The historical shader calculated roughness and metalness from the base tint. The repair at `ffcaf82450d398bddc5258ab2cd114b15c04106e` introduced the custom PBR shader uniform and material controls. The probe exercised the production appearance and viewport path directly in a hidden window. Additional interactive display scales remain open.

The 24-entry archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_7a7fec4_EXACT_APPEARANCE_AND_FIELD.zip` has the measured frames, solver and rendering logs, exact cached OCCT mesh and both probe sources. ZIP integrity and all item hashes passed. Archive SHA-256 `813a2671bb2e9267da816f2a7b99a6bac181275f5f140651b267428741907f44`.
