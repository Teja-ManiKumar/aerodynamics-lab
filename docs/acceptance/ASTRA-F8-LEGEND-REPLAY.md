# Scientific viewport legend replay

The display-boundary probes ran historical production workbenches and the current source `7a7fec4448dcfb9a28f19e3f9d96b84d3e687a66`. A transparent linker wrapper captured the actual ImGui draw-list text, then forwarded each call to the production drawing routine. Screenshots were read back from the 1360 × 840 framebuffer.

## N07 wall y+ scaling

The same 9,280 synthetic VTOL surface values repeated 2.4, 18, 74.5, 188 and 240 on both revisions. The historical application at `88c241554247f41b27a76cf0b00c9548f28c5820` drew a fixed legend with maximum 120.00, midpoint 60.00 and minimum 0.00. The current viewport drew 240.00, 121.20 and 2.40, with zero clipped and zero NaN samples. The historical transfer-function change entered at `a460ad445b8981a779d3bafdbb1a793da383d5e1`. The existing [scalar and CAD replay](ASTRA-F8-SCALAR-AND-CAD-REPLAY.md) also verifies the current display path with a real viscous result and separate pressure isosurface label.

## UI11 small global damage

The synthetic trainer field supplied the recorded positive global failure index of 1.195 × 10⁻⁷ with 3,440 surface samples. Both the `a460ad4` and current applications classified it as Global Scalar Only. The historical viewport drew `Peak FI = 0.000`; the current viewport drew `Peak FI = 1.195e-07` and explicitly indicated that a per-face map was unavailable. The first formatting repair entered in `bc7db8ec2134266174100ba9ebfa864dcd0e6aba`. The earlier scalar replay demonstrated the same scientific notation with a real composite structural result. These new cases isolate the rendering boundary using synthetic inputs.

The 12-entry archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_7a7fec4_LEGEND_REPLAY.zip` contains the four captured frames, the draw-list outputs and replay scripts. ZIP integrity and all individual entry hashes passed. SHA-256 `523eb4d4aa49185a5b5ecbbc80e7400bec72cce24897be6082bdefe852c3e67f`. Historical build receipts are preserved with [pitch and VTOL forcing](ASTRA-F8-PITCH-AND-VTOL-FORCING.md) and [pressure study attribution](ASTRA-F8-PRESSURE-LINEAGE-REPLAY.md).
