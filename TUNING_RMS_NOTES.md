# Tuning `max_residual_rms_m`

## Conditions

- 60 s stationary run, tag at ~(0, 0), well-conditioned position
- 8 known anchors; 4 anchors minimum to solve (4–7 processed per solve)
- 534 solves; z fixed at 0.25 m, so only x/y are analysed
- All values in metres

## RMS statistics

| Statistic | Value |
|---|---|
| Mean | 0.364 |
| Median | 0.363 |
| Std dev | 0.084 |
| 90th / 95th / 99th percentile | 0.438 / 0.482 / 0.645 |
| Min | 0.013 at (−0.092, 0.157), 4 anchors |
| Max | 1.152 at (0.862, −0.073), 5 anchors |

## Position statistics

| Statistic | x | y |
|---|---|---|
| Mean | −0.084 | −0.155 |
| Median | −0.114 | −0.164 |
| Std dev | 0.163 | 0.094 |

- 2D RMS spread around the mean position: 0.188
- Distance from the true position (0, 0): mean 0.238, median 0.212

## Conclusions

### Effect of RMS threshold

Higher RMS goes with a worse fix, but the link is only moderate (correlation 0.40 between RMS and distance from the median position).

| Threshold | Solves kept | Mean distance from median, kept | Mean distance from median, rejected |
|---|---|---|---|
| 0.40 | 419 / 534 (78%) | 0.099 | 0.241 |
| **0.45** | **491 / 534 (92%)** | **0.105** | **0.417** |
| 0.50 | 514 / 534 (96%) | 0.115 | 0.506 |

**Selected value: `max_residual_rms_m = 0.45`.** It rejects about 8% of solves, and those rejected solves are on average about 4× further from the cluster than the kept ones. A threshold of 0.40 rejects many more good solves for little gain. A threshold of 0.50 lets more outliers through.

### RMS is not meaningful with only 4 anchors

A 4-anchor solve gives 3 TDoA differences for 2 unknowns (x, y), so the solver can fit them almost exactly and the residual is close to zero no matter how good the fix is. The lowest-RMS solve of the run (0.013) was a 4-anchor solve. **The RMS check does not protect 4-anchor solves.** To filter those, use a minimum anchor count of 5, or accept that 4-anchor fixes are not validated by the RMS check.

### Constant offset

The whole position cluster sits about 0.2 m from (0, 0), mostly toward −y. The offset is consistent across the run, so it is a systematic error rather than noise. Its most likely cause is error in the surveyed anchor positions; antenna-delay calibration is a secondary suspect. No RMS threshold can remove it, so it has to be fixed at the source.
