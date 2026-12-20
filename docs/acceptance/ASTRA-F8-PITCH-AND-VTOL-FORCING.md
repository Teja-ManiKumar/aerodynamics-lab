# Pitch presentation and VTOL actuator input replay

The paired Windows probes used historical source `88c241554247f41b27a76cf0b00c9548f28c5820` and current production source `7a7fec4448dcfb9a28f19e3f9d96b84d3e687a66`. Both findings have existing repairs starting at `a460ad445b8981a779d3bafdbb1a793da383d5e1`.

## N01 pitch presentation and analysis identity

The workbench rebuilt its stock FixedWing trainer and Airliner at neutral pitch, at a presentation pitch input of +0.9 and −0.8 respectively, then at neutral again. In the historical build the pitch edit changed both presentation and analysis meshes while leaving the engineering input digest unchanged. The current build changed only presentation for the same input sequence. Returning to neutral restored the starting digests on both revisions. A separate 0.13 m wingspan edit changed both the engineering input and analysis mesh digests on both revisions.

## N10 VTOL viscous CFD actuator placement

A transparent linker wrapper captured the actual viscous solver configuration from the workbench before forwarding the same arguments to the production solver. With the stock VTOL, changing the inherited multirotor arm length from 0.30 m to 0.42 m moved the historical actuator centers by 0.12 m despite an identical analysis mesh. All historical axes stayed vertical at a 75° duct tilt. With zero rotor RPM the historical build still supplied four 2 N disks.

The current configuration used the installed rotor centers, axes and radii exactly. The inherited arm length edit left all four disks identical. At 75° tilt the two front axes were approximately (0.966, 0, 0.259) and the rear axes remained vertical. Zero rotor RPM dispatched zero disks. A paired closed-box surface control held geometry fixed at the solver boundary while preserving the workbench's installed rotor list. It reproduced the same actuator configuration results.

The coarse stock geometry reached the current solver and refused for unresolved subgrid components or severe solid-volume underrepresentation. The paired box solves reached the 16-iteration limit. This evidence verifies actuator placement and admission. The aerodynamic performance of the full VTOL remains unvalidated.

## Local receipts

The 13-entry archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_7a7fec4_PITCH_AND_VTOL_FORCING.zip` includes both probes, the historical build receipt, exact recorded input digests and solver configurations. All entry digests and ZIP integrity passed. Archive SHA-256 `632e014472167222779f78e37d7905db58fb14261cc4cb32f65b84eeb2d40a76`. The production tree is the same Windows native tree used in the [structural admission follow-up](ASTRA-F8-STRUCTURAL-ADMISSION-AND-BEAM.md).
