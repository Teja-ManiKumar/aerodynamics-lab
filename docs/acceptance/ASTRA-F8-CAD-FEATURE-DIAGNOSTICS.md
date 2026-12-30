# Astra CAD feature diagnostics across operations

Source `fa7f64dffdbaa71c4add3b3c3544218d4d0f0bbb` extends [A102](ASTRA-F8-CAD-FAILURE-DIAGNOSTICS.md) and the original UI08 diagnostic requirement.

## A103 failures outside the sketch and Boolean handlers

Five independent worker requests used a valid base plate followed by an invalid revolve angle, loft offset, sweep path, fillet radius or shell thickness. Each baseline request returned an error and withheld the geometry, but its failure record omitted the feature identity, operation and stage. All five new regression cases failed on the missing feature ID.

The repair wraps each active CAD feature's execution in a shared structured diagnostic boundary. It preserves existing sketch, workplane, wire, revolve, prism and Boolean stages, and identifies failures during B-rep validation and topology tracking. Its original kernel or input-validation detail survives. The feature operations themselves are preserved; the whitespace change reflects the exception boundary.

The selected Windows CAD suite and related acceptance checks passed 32 tests. The staged packaging case was deselected for this source-only change. Ubuntu WSL independently ran the same five actual worker requests. Every failure receipt matched the corresponding Windows receipt and no result or export was published. A separate Windows request with contradictory fixed sketch constraints was refused at the `sketch_constraints` stage, identifying `conflicting-sketch` and reporting a 0.03 m residual.

Contract export, source registry, master plan, scientific dossier and capability checks passed. The existing native inspector consumes the structured failed-feature ID and message. This path was exercised by the earlier identified-revolve diagnostic and A102 native IPC reproduction and recovery. The current A103 tests exercise the actual worker output on both operating systems; a new interactive inspector walkthrough was not performed.

## Evidence and disposition

The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_fa7f64d_FEATURE_DIAGNOSTICS.zip` contains 37 evidence files plus a manifest. SHA-256 `6bbe790a9adc2abb231fa8c01e2b1a6da11853585220c68c977a675e7abaf2eb`. Archive CRCs and per-file digests passed independently. The archive preserves red and green test results, exact selected requests, failure payloads and the source-bound WSL verification.

A103 is fixed and regression-verified. UI08's reported sketch and Boolean diagnostic behavior is also regression-verified across the prior native IPC and inspector observations, A102 exact rebuild, and these new worker checks. Its previous partial disposition remains in the immutable RC23 register. Wider geometry topology, solver validity and all other physical acceptance restrictions remain open under their corresponding findings. This receipt does not establish a new packaged release.
