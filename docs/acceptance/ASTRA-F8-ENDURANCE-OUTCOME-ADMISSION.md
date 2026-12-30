# Endurance sample accounting

## A141 reproduction

The archived RC42 and RC43 Windows ZIPs were extracted separately. Their isolated interpreters loaded the uncertainty code from their own package roots. A synthetic evaluator returned nine records. One completed record gave 120 seconds. Two cancelled evaluations and one unrecognized outcome carried a stale feasible flag and 999 seconds. The five remaining cases covered an unsupported request, a numerical failure, an infeasible request, a censored result and a missing response.

Both packages counted four successes, so their reported conditional mean was (120 + 3 × 999) / 4 = 779.25 seconds. With only a cancelled record, the prior implementation returned a nominal and mean endurance of 999 seconds. Four regression checks failed before correction.

## Repair and evidence

Commit `5ded44649463def4a7a7c9396ac2345f34f1e844` checks the outcome label before using the success flag or numerical value. Legacy callbacks with an omitted label can still supply a boolean feasibility flag and finite duration. Both cancellation spellings have the same disposition. Unknown labels and missing responses receive separate counts. A malformed censor time counts as a numerical failure. Differing valid censor times leave the shared time unspecified. The Markdown report lists the categories even when some samples succeed.

Five focused tests passed. The exact-source Windows and WSL replays each reported nine requested and nine evaluated draws. One resolved success gave 120 seconds for the conditional mean and both percentiles. The feasible fraction was 1/9, and the feasible-or-censored fraction was 2/9. The cancelled-only estimate and edge differences were unavailable. The tests exercised synthetic worker returns. Physical acceptance remains zero.

The local audit workspace contains `sample-classification/before.xml`, `sample-classification/focused.xml`, `rc44-current/endurance-admission.py`, `rc44-current/rc42-samples.json`, `rc44-current/rc43-samples.json`, `rc44-current/sample-fixed.json` and `rc44-current/sample-wsl-fixed.json`. The isolated package runs establish the earlier defect. The source fixtures verify the correction.

The post-repair focused run completed 60 tests in 992.28 seconds. The extended run completed 67 tests in 1,235.56 seconds. The runs overlap. The RC45 checkout repeated the five outcome regressions, passed all five governance checks, and replayed the nine-record comparison under Windows and WSL. The exact-source XML and synthetic fixtures are in `rc45-current/`.
