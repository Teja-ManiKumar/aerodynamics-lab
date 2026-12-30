# Hover endurance capacity and declared battery mass

Source `bf0ae7e5683d4d69f1a977de814036f38e96b66a` repairs the capacity-to-mass handoff in the development hover-endurance uncertainty report. The sampler already changed pack capacity, but it passed the original aircraft mass to the hover solver for every draw. The declared model scales the mass of the design's battery part in proportion to candidate capacity. The repair applies the change once, using the mass of a design part named `battery`. A design without a separately identified battery part retains fixed aircraft mass in this sweep. The report states both cases.

On the bundled 16 Ah quad with a 1.55 kg battery part, the Windows baseline reported 291.0081187 W at all three capacities. Direct solver calls used each scaled battery mass in the otherwise identical model. The selected fixture produced the following values.

| Capacity (Ah) | Coupled aircraft mass (kg) | Repaired power (W) | Before warning (s) | Repaired warning (s) |
| --- | ---: | ---: | ---: | ---: |
| 14.4 | 3.553 | 283.7454280 | 3,480 | 3,570 |
| 16.0 | 3.708 | 291.0081187 | 3,870 | 3,870 |
| 17.6 | 3.863 | 300.2985317 | 4,260 | 4,140 |

All repaired powers agreed with independent solver calls within 1 × 10⁻¹² relative tolerance. The warning times agreed at the 30 s model timestep. The new regression reproduced the baseline failure and passed alongside a strengthened thrust-to-mass equivalence check on Windows and Ubuntu WSL. The Windows check also covers an unallocated battery part name. The five governance checks passed. The sampling assumptions and all resulting forecasts remain development evidence. The stated mass/capacity relation is an estimate and the fixture supplies zero independent physical acceptances.

## Redirected Windows report output

The report CLI wrote its JSON and Markdown files and then failed when Python tried to print Greek symbols through a Windows code-page-1252 pipe. Source `bf0a60ff5dd7682bd496d4b476809b5ccc3121b0` selects UTF-8 at the CLI entry point. The same Windows pipe configuration returned exit 0 for eight seeded samples. The complete decoded Markdown matched the written file and retained its physical-evidence wording. This repository CLI is outside the standalone Windows packaging allowlist.
