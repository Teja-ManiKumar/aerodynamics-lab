# Structural subset safety ratio and Results panel scaling

## A109 yield ratio with incomplete assembly loading

The existing two-body mass fixture represents a 2 kg participating structural body and a separately carried 7.5 kg nonstructural assembly mass. The core solver correctly excluded the second body's mesh and withheld assembly acceptance because mount reactions and load transfer were unavailable. The recursive structural solve nevertheless returned an available finite factor of safety for that incomplete assembly.

A new assertion of the existing assembly-participation contract failed against the baseline at `99f05e9d7d6cdc389b2cf0f1ad7e6146dfd8f305`. The repair at `cb1defb27b0db5f9295bf3a21a944ece173abd64` withholds the ratio after structural exclusions and reports `UNAVAILABLE_INCOMPLETE_ASSEMBLY_LOADS` if a ratio would otherwise be available. The separate incorrect-mass control retains its more specific reason, `UNAVAILABLE_UNVERIFIED_MESH_MASS`. The fixture still verifies the participating mass, center of mass, omission of the other region's mass and complete assembly history. It publishes no full-assembly surface stress field.

The native CAD and engineering AMR/sparse suites passed in a combined 214.63 seconds after this change. The default quad still lacks a complete material participation map and qualified joint loads. A17 and D01 retain their broader limitations.

The 16-entry archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_cb1defb_STRUCTURAL_SUBSET.zip` contains the failing assertion, passing engineering/native reports and checks. Its SHA-256 is `4f92b427d0926a5e4cfa5ed44c28ae20a17fbf8fa7f6a6876c48e8f22911ff8d`.

## UI12 Results and Lineage panel

The current source opened the saved four-study rounded-plate document from the earlier pressure-lineage replay. It retained the original study and source IDs, including stale and partial occurrences. The same production Results panel was rendered with Segoe UI, the production theme and synthetic 100%, 150% and 200% font/style scaling. Two dock widths approximated the original 1200 and 1536 pixel desktop configurations.

| Scale | Panel width | Baseline horizontal overflow | Final horizontal overflow |
| --- | ---: | ---: | ---: |
| 100% | 336 / 420 px | 0 / 0 px | 0 / 0 px |
| 150% | 336 / 420 px | 0 / 0 px | 0 / 0 px |
| 200% | 336 / 420 px | 87 / 3 px | 0 / 0 px |

The baseline clipped the color-map selection, section titles and evidence controls. Source `e91e5530ba43193b8ad2fc587cc63f11e7f5d0d2` gives the range controls their available width, adapts long control labels, wraps evidence text and retains vertical scrolling. The twelve final panel captures cover both widths and three scales with the normal and optional manual-range/sampled-margin controls. The optional controls use synthetic margin counts solely for presentation testing. Each text receipt contains all four original study IDs, the upstream fluid ID and the original study statuses. All twelve final measurements had zero horizontal overflow.

The final source passed the isolated native CAD and engineering AMR/sparse CTests in 209.53 seconds, along with the contract, registry, master-plan, scientific dossier and capability checks. This verifies the original Results-panel scope at the tested dimensions using production rendering in a hidden window. Other desktop panels and real monitor configurations remain separate release coverage.

The 73-entry archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_e91e553_RESULTS_SCALE.zip` contains the measured frames, UI logs, actual saved study fixture, replay scripts and final test results. Its SHA-256 is `dfd18b5cf7de72fa5d3edfcd80101318e122f0a73bbbd8423462c7633b12ec5f`. Both archives passed ZIP and item hash verification.
