# December 11, 2026 stationary recording

Supporting data for the values in [calibration.md](../calibration.md).

5 min at the surveyed point (0, 0, 0.203) in A2230, `testing/calibrate_tdoa_sigma.py --duration 300 --true-position 0 0 0.203`. All anchors were on, but anchors 7 and 9 never appeared in any pair. The tag was not yet in its final mount and was partly blocked by the robot body. The recording was replayed through the tag's own processing at each parameter value.

**Pair validation (`TOF_TOLERANCE_M`):** the anchors' measured distances to each other are off by up to ~0.9 m (see the anchor offsets below), so 0.3 m dropped valid pairs.

| Tolerance | Pairs per cycle | Cycles with a pose | 95th percentile error | Poses > 1 m off |
|---|---|---|---|---|
| 0.2 m | 3.39 | 80.3% | 1.16 m | 7.0% |
| 0.3 m (old) | 3.89 | 93.1% | 1.01 m | 5.2% |
| 0.7 m to 5 m | 4.36 | 97.6% | 0.91 m | 3.9% |

Nothing more is accepted above 0.7 m. 1.0 m leaves margin for other positions.

**Huber scale:** 0.3 m to 2 m and plain least squares gave the same positions (to the mm). With this data, the scale only matters for rare solves far from the truth. In simulation, small scales (≤ 0.4 m) made the solver converge to wrong minima more often, so 1.0 m is kept.

**Alpha guards:** 300 ppm instead of 150 ppm, and 5 to 50 ppm instead of 10 ppm, changed nothing.

**Published covariance:** with `TOF_TOLERANCE_M` = 1.0 m.

| Pairs | Actual RMS error x / y | Published std, 0.2 m floor and ×4 (old) | Published std, 0.3 m floor and ×2 (new) |
|---|---|---|---|
| 3 | 0.56 / 0.43 m | 1.03 / 0.94 m | 0.75 / 0.70 m |
| 4 | 0.45 / 0.30 m | 0.44 / 0.34 m | 0.45 / 0.38 m |
| 5 or more | 0.38 / 0.25 m | 0.37 / 0.29 m | 0.39 / 0.34 m |

Median NEES 1.33 (old 1.75), poses beyond a 4σ gate 0.2% (old 0.8%).

**Anchors:** these limit accuracy more than any solver parameter.
- The solved position sits at about (-0.26, +0.11) m instead of (0, 0), for the whole run.
- The pair biases (0.44 m RMS) are mostly a fixed offset per anchor: 0.12 m RMS is left after fitting one offset per anchor. Relative offsets (zero mean): 6 +0.52, 3 +0.39, 4 +0.05, 8 -0.03, 5 -0.07, 2 -0.19, 0 -0.27, 1 -0.40 m.
- The clean anchors repeat the previous run at the same point (anchor 8 vs 0: +0.24 m, previously +0.26 m). So they look like anchor position or antenna delay errors, not NLOS. A per-anchor correction could remove most of the 0.3 m offset, but should be checked at a second surveyed point first.
- Anchor 3 is very noisy (~0.5 m pair noise against ~0.06-0.10 m for clean pairs).
