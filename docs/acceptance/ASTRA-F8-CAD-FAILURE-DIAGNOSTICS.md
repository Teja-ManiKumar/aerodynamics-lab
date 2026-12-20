# Astra CAD failure diagnostics

The repair is in local source `1f0d89805b2cc3c6b617379e967e9b03fa556f2b`. It extends the UI08 coverage in the [RC23 audit](ASTRA-F8-RC23-REMAINING.md).

## A102 complete Boolean cut loses its feature identity

A 60 × 40 × 12 mm plate rebuilt as an exact Open CASCADE solid. A subsequent 100 × 80 mm cut extruded through the full thickness removed the entire solid. The baseline worker refused the result, but returned a generic geometry error and an empty feature ID, operation, and stage. The native worker marked the rebuild failed and invalidated the previous exact geometry. Its failure message could identify the feature index only.

A cut that leaves zero solid bodies now reports the original feature ID, operation and `boolean_cut` stage, along with advice to reduce the cut depth or profile size. Other invalid feature results carry their feature identity and the `brep_validation` stage. The worker continues to withhold failed geometry.

The red regression failed specifically on the missing feature ID. The same real worker request passed on the repaired source. A native IPC probe consumed the structured failure, found no active exact geometry, and retained the previous exact volume as history. Shrinking the cut profile to 20 × 10 mm restored an exact solid of `0.0000264 m³`, equal to the analytic plate-minus-hole volume. The resulting native cache cleared its failed-feature marker.

The selected Windows CAD and acceptance run passed 22 tests. It covered disconnected-wire diagnostics, the complete-cut refusal, corrected topology, existing freeform geometry and source governance. The staged packaging test was deselected for this source-only verification. Contract export, source registry, master plan, scientific dossier and capability checks passed.

Ubuntu WSL independently ran the same complete-cut worker request and recovered the same feature ID, operation, stage and actionable message. The reduced cut again produced exactly `0.0000264 m³` in the reported volume. The worker source digest matched the Windows-tested source.

## Evidence and remaining scope

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_1f0d898_CAD_FAILURE.zip` contains 13 evidence files and a manifest. Its SHA-256 is `279307eddb21faa32875f1cd7fc908b7d942cc6dd4532e4f5c08807d8a9b9103`. Archive and file integrity checks passed. The archive preserves the fixture, failing and passing CAD checks, and before/after native IPC probes.

The WSL worker evidence archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_1f0d898_CAD_FAILURE_WSL.zip` contains nine evidence files and a checked manifest, with SHA-256 `50a205c02b1155b2abf66991e6be5d7ca9e71f8fbb4c1270568278831dee52f0`.

A102 is fixed and regression-verified. UI08 gains direct evidence for a failed Boolean result and recovery through a valid edit. Wider CAD feature and topology combinations remain partial. The local tally is now 94 verified fixes, 13 partial findings, 10 restrictions and 38 historical findings that retain their original reproduction disposition, across 155 audit records. Physical qualification, independent review and release approval remain open.
