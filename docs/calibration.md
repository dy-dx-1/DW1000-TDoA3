# Calibration
This document lists the solver's calibrated parameters, their purpose, and how and when they were calibrated. See [code_implementation.md](code_implementation.md#position-uncertainty) for how they are used.

## Covariance noise model (`src/solver.py`)
These constants affect how the solver evaluates the covariance of every pose. 

| Parameter | Value | Purpose | Calibrated |
|---|---|---|---|
| `TDOA_SIGMA_M` | 0.06 m | Standard deviation of one TDoA pair's range difference | November 2026, ETS A2230 |
| `PAIR_CORRELATION` | 0.34 | Correlation between the noise of two pairs of the same cycle, which share the reference anchor's packet | December 2026, ETS A2230 |

Both were calibrated on stationary recordings with `testing/calibrate_tdoa_sigma.py`. Recalibrate them for a new anchor layout or environment, or if the EKF often rejects UWB poses.

## `max_residual_rms_m`
Set in `SOLVER` in `config.py`; `None` (disabled) by default, and it cannot be used with the `"ros2"` output.

Calibrated value: 0.45 m (November 2026), chosen from a 60 s stationary run. See [`TUNING_RMS_NOTES.md`](../TUNING_RMS_NOTES.md) for the analysis.
