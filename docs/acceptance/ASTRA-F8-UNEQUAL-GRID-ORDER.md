# Unequal-grid Richardson order and convergence estimates

## A142

At `b4aa48d24da79c7f9380547e8500aa83c2884776`, the native static library marked the exact second-order sequence (2.1, 2.144, 3.296) as divergent. Its reported order was −7.87411338. An independent driver exercised 24 synthetic sequences and 19 missed at least one bound. Each run used the actual order and spatial GCI functions.

For the manufactured response f(h) = 2 + 0.1 hᵖ, let the three successive grid spacings be 1, r₂₁ and r₂₁ r₃₂. Subtracting the medium and fine responses and dividing the coarse-to-medium difference by this result eliminates the coefficient and offset. With a = ln(r₂₁), b = ln(r₃₂), the difference ratio is (exp(bp) − 1) / (1 − exp(−ap)). This ratio increases with p. For p > 0 its logarithmic derivative is b / (1 − exp(−bp)) − a / (exp(ap) − 1). The first term exceeds 1/p and the second is smaller than 1/p. The zero-order limit is b/a. A negative root maps to a positive root by reciprocating the ratio and exchanging the two intervals.

The old fixed-point iteration could terminate with a large residual. Commit `95d07f10b335911448d3099165e23aeb1ae3553e` uses a bounded solve in log space. For a positive ratio R above b/a, the root lies between 0 and ln(1 + R) / b. Equal grids retain the direct logarithmic expression. Oscillating sequences remain unqualified for monotone extrapolation. The original zero-difference refusal remains in force.

## Reference replay

The independent driver used powers 0.5, 1, 2 and 3 for grid ratios (2,2), (2,1.3), (1.2,3), (1.3,2.5), (1.1,1.5) and (2.6,1.1). The exact extrapolated value was 2 and the fine-grid convergence index was 125/21 percent. Absolute tolerance was 1e-8 for both the order and extrapolated value, and 1e-7 percentage points for the fine-grid index.

The repaired translation unit linked ahead of the previous library matched all 24 fixtures. The full production qualification gate stayed closed in all 24 cases. The maximum recorded order error was 0.0 at the driver print precision. The native regression also contains an inverse-grid sequence with known order −1. These checks concern the order estimator and its use in the scalar grid study. A real flow still requires its own measured mesh sequence, convergence, conservation and model evidence.

The local evidence directory `order-replay/` holds the driver, historical build identity, raw before-and-after outputs and paired receipt. The full CTest, package and external approval gates have separate evidence.

## Linked RC45 library

The clean release library from `95d07f10b335911448d3099165e23aeb1ae3553e` reproduced all 24 reference cases. An expanded driver checked 55 cases with zero mismatches. It recovered 24 positive orders and classified 24 negative orders as divergent. The other seven inputs exercised constant outputs, oscillations, unit refinement ratio, nonfinite observations, nonfinite refinement, subtraction overflow and a near-zero denominator. All seven withheld a spatial GCI. Production acceptance stayed false in all 55 synthetic cases.

The independent analytical reference program also returned eleven in-bound cases and one explicit first-order limitation for the Gaussian-square case. The candidate receipts are `order-replay/candidate.json`, `rc45-current/order-extensions/extended.json`, `rc45-current/order-extensions/extended.log` and `rc45-current/analytical-reference/windows.json`.
