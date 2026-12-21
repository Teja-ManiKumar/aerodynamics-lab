# Pressure lineage after Save and Open

The Windows baseline at `88041cef80bb29c1b40206b93e9c1f9dc0ca4076` preserved a structural study's recorded CFD study ID and upstream result digest after Save and Open. When the digest belonged to a different result, its HTML report presented the two values without flagging the mismatch. The regression reproduced the missing warning with a saved v2 project.

The repaired workbench resolves the recorded ID among the studies in the document and compares the reported upstream digest with the referenced result. It flags missing, ambiguous or incompatible source records and discrepancies in recorded engineering inputs or analysis meshes when both values are present. A study that calculated pressure internally can have no external link. Both the Results & Lineage panel and the HTML report use this check. They keep the original IDs, digests, project freshness and solver convergence separate from the lineage status.

## Windows replay

| Case | Observed result |
| --- | --- |
| Fresh 420 × 240 × 120 mm rounded plate | The viscous solver published an unconverged pressure field after 40 iterations. Two nonlinear structural solves converged. They retained distinct study IDs, the same structural result digest and links to the same CFD occurrence after Save and Open. The report marked both links as matching their recorded source. |
| Archived four-study project | The project copy matched the archived bytes. The pressure-fed structural study retained the reference to the current CFD occurrence. The unrelated stale CFD study and the uncoupled structural result remained separate. |
| Disposable conflicting copy | Only the linked child's upstream digest differed within the evidence records. Windows File > Open restored the studies. Results & Lineage showed the digest mismatch separately from the child's `CONVERGED` status. Desktop File > Export Traceable HTML Engineering Report succeeded and included the same warning. |

The headless worker rendered all three report requests. An independent HTML parser matched all 11 study rows and their recorded identities against the requests and project files. Desktop and headless exports of the conflict case differed only in the generation timestamp and request-spec digest. Save and Open restored study history. The freshly reopened workbench had no live pressure field.

The production Windows native CAD CTest passed in 152.30 seconds. The desktop smoke test, 30 Python report and document tests and the contract, registry, master plan, scientific dossier and capability matrix checks passed.

## Windows endurance

One process completed 240 Conformal 3D and pressure-fed nonlinear FEA cycles, alternating two rounded plates with dimensions 240 × 48 × 12 mm and 550 × 240 × 80 mm, with bore radii of 8 mm and 25 mm respectively. Every cycle checked the pressure link before and after Save and Open, checked the report request and replaced the project. An independent comparison of the saved projects and process logs verified 480 distinct study occurrences. Within each geometry, the CFD and structural result digests repeated across all 120 cycles. Each coupled parent published an unconverged pressure field and each structural child reported convergence.

The run took 238.86 seconds and reached a peak working set of 46.17 MiB. Sampled private use peaked at 21.23 MiB. The last 60 project resets used 159–160 process handles. These measurements cover one Windows 11 host and two OpenMP threads.

## Ubuntu WSL

A separate build of the same source reproduced the fresh, archived and conflicting cases. The worker exported all three HTML reports, and the independent parser matched the 11 rows with their request and project records. The fresh Linux runs repeated result digests within the build. Windows and WSL produced different fresh result digests.

On the same archived Windows project bytes, both builds computed the same engineering input digest. WSL rebuilt a different analysis mesh. The three previously current studies were therefore marked `STALE` on WSL, while their result digests, pressure attribution and original convergence outcomes were preserved. The original archived file remained byte-identical. This replay establishes cross-platform record attribution for the tested case. Reproducing the same analysis mesh across builds remains open.

N06 and F8-04 remain partial. Additional historical versions, larger and more varied coupled geometries, other export formats and broader platform and session coverage remain open. The unconverged pressure fields and structural responses are development evidence.

Verified source `4d8cf1aaf6bef27eb18fcc36b8ec4ab1a6b8f1cb`. The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_4d8cf1a_PRESSURE_LINEAGE_VALIDATION.zip` contains 299 entries. Archive integrity and individual file digests passed. Archive SHA-256 `b99232e11b6130f7a46459a29c56ec51abbfbdaa85d69b75e296e7b77423a1de`.
