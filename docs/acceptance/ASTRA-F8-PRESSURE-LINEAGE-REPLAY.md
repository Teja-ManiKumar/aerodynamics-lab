# Pressure study attribution replay

The Windows workbench replay compared historical source `a460ad445b8981a779d3bafdbb1a793da383d5e1` with production source `7a7fec4448dcfb9a28f19e3f9d96b84d3e687a66`. The historical rounded plate with a bore was refused for open boundary edges, so the paired experiment used a bore-free rounded plate (400 × 240 × 120 mm), enlarged to 420 mm in length after the initial 40-iteration fluid study.

## UI03 pressure attribution

Both builds published an exploratory viscous CFD field, then cleared it after the geometry edit. The ensuing nonlinear structural study in both builds used `Integrated_Lift_Elliptical_NoCp`. The historical Results lineage still credited the original CFD study ID and marked the structure as pressure-loaded. The current build left the upstream ID empty and the pressure-loaded flag false. The original CFD row was stale in both saved documents.

A second fluid run followed by a structural solve exercised the actual pressure-loaded path. The structural child in the current document preserved the new fluid study ID and that study's result SHA-256. Its load source was `CFD_Surface_Pressure_MomentConservingTransfer`. The fresh fluid study contained no structural stress or displacement metrics. Its iterative status was non-converged and the structural response remained unqualified for physical use.

The source history identifies `bc7db8ec2134266174100ba9ebfa864dcd0e6aba` as the change that derives the CFD study relationship from the dispatched pressure load rather than scanning prior study rows. This paired replay verifies the specific historical erroneous attribution. Broader coupled geometry and migration coverage remain open under N06 and F8-04.

The 14-entry archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_7a7fec4_PRESSURE_LINEAGE.zip` contains both probe runs, their saved evidence records, historical build receipts, the initial bore-related refusal and the verification script. ZIP integrity and all entry digests passed. SHA-256 `12cbb46b2dbdaa3cf2ab8b0d277e2075a1b40d8c13e3239e93f6ed5c1d0c0da4`.
