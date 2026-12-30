# Preserved Astra F8 RC20 audit

These reports were copied from the verified local evidence archive for source
`384b05a1778551fd11263c27c4d9d1fc42e143e5`. They retain the historical audit's
observations and verdicts.

The repository copy of the remediation report has one trailing space removed
from an otherwise blank line. The original archive retains the exact bytes.

- [Baseline report](ASTRA_BASELINE_PRODUCT_AUDIT.md)
- [Defect register](ASTRA_COMPLETE_DEFECT_REGISTER.json)
- [Product capability matrix](ASTRA_COMPLETE_PRODUCT_CAPABILITY_MATRIX.csv)
- [Interface control matrix](ASTRA_COMPLETE_UI_CONTROL_TEST_MATRIX.csv)
- [Scientific evidence matrix](ASTRA_COMPLETE_SCIENTIFIC_CAPABILITY_EVIDENCE_MATRIX.csv)
- [Language and architecture audit](ASTRA_LANGUAGE_DEPENDENCY_AND_ARCHITECTURE_AUDIT.md)
- [Verification results](ASTRA_FINAL_VERIFICATION_RESULTS.json)
- [Remediation report](ASTRA_REMEDIATION_IMPLEMENTATION_REPORT.md)
- [Acceptance report](ASTRA_FINAL_PRODUCT_ACCEPTANCE_REPORT.md)
- [Reproduction guide](ASTRA_FINAL_REPRODUCTION_GUIDE.md)
- [Owner prompt dispositions](requirements.json)
- [Coverage denominators](working/denominators.json)

Evidence paths inside the historical files are relative to the extracted
archive root. The original evidence ZIP is
`.local/results/astra-f8/ASTRA_EVIDENCE_RC20_384b05a1.zip`, with SHA-256
`1a441958a131bfef2f6200cbcbb29b0ba28f562929c8dbbe0cf31987a701dd18`.
It contains the linked observations, logs, fixtures and scripts.

The next candidate's evidence is in the
[RC21 qualification report](../../acceptance/ASTRA-F8-FOLLOWUP.md) and
[additional local checks](../../acceptance/ASTRA-F8-RC21-LOCAL-CHECKS.md).
The [exact detector replay report](../../acceptance/ASTRA-F8-RC21-REPLAY.md)
records the later successful strict reproduction and the remaining native
portability restriction. The final consolidated ZIP is
`.local/results/astra-f8-followup/ASTRA_EVIDENCE_RC21_FINAL_5b030133.zip`.
Its verified SHA-256 and payload counts are in the
[final receipt](../../acceptance/ASTRA-F8-RC21-REPLAY.json).
The [final local verdict](../../acceptance/ASTRA-F8-FINAL-LOCAL-VERDICT.md)
and [combined defect register](../../acceptance/ASTRA_COMPLETE_DEFECT_REGISTER_RC21.json)
include the complete set of RC21 follow-up dispositions. The
[closeout evidence receipt](../../acceptance/ASTRA-F8-FINAL-LOCAL-EVIDENCE.json)
identifies the single verified archive containing the final register, verdict
and preceding evidence chain.
The original archive and the newer RC21 archives are retained in the local
workspace with their verified checksums.
