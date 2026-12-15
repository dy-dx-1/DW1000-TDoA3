# Calibration
This document lists the solver's calibrated parameters, their purpose, and how and when they were calibrated. See [code_implementation.md](code_implementation.md#position-uncertainty) for how they are used. The recordings and analyses behind these values are in [calibration_notes](calibration_notes/).

## Covariance noise model (`src/solver.py`)
These constants affect how the solver evaluates the covariance of every pose. 

| Parameter | Value | Purpose | Calibrated |
|---|---|---|---|
| `TDOA_SIGMA_M` | 0.06 m | Standard deviation of one TDoA pair's range difference | December 2026, ETS A2230 |
| `PAIR_CORRELATION` | 0.34 | Correlation between the noise of two pairs of the same cycle, which share the reference anchor's packet | December 2026, ETS A2230 |

Both were calibrated on stationary recordings with `testing/calibrate_tdoa_sigma.py` (see [the December 11 recording](calibration_notes/DEC11_STATIONARY_RECORDING.md)). Recalibrate them for a new anchor layout or environment, or if the EKF often rejects UWB poses.

Note that when testing with actual runs, the solver's bad-cycle inflation (88% of cycles) dominated, so this didn't do much. The bad-cycle inflation may be lowered if anchor & EKF calibration improves , which would allow us to trust UWB more.   

## Other solver and pair parameters
| Parameter | Value | Purpose | Calibrated |
|---|---|---|---|
| `TOF_TOLERANCE_M` (`src/tdoa3_tag.py`) | 1.0 m | Max gap between an anchor-to-anchor TOF report and the surveyed anchor distance before a pair is dropped | December 2026, ETS A2230 (was 0.3 m), see [notes](calibration_notes/DEC11_STATIONARY_RECORDING.md) |
| `HUBER_F_SCALE_M` (`src/solver.py`) | 1.0 m | Residual above which a pair's influence is capped | December 2026, ETS A2230 (was 0.7 m), see [notes](calibration_notes/DEC11_STATIONARY_RECORDING.md) |
| `MAX_ALPHA_ERROR_PPM`, `MAX_ALPHA_MEDIAN_DEVIATION_PPM`, `ALPHA_HISTORY` (`src/tdoa3_tag.py`) | 150 ppm, 10 ppm, 8 | Reject clock ratios that are too large or that jump | Tested December 2026, but no changes ever triggered a guard. See [notes](calibration_notes/DEC11_STATIONARY_RECORDING.md) |
| `max_residual_rms_m` | 0.45 m without EKF, None with EKF | Reject solves where the TDOA pairs disagree significantly. | 0.45 m (November 2026), chosen from a 60 s stationary run, see [notes](calibration_notes/TUNING_RMS_NOTES.md) |

## ROS output covariance (`src/outputs/ros2_output.py`)
| Parameter | Value | Purpose | Calibrated |
|---|---|---|---|
| `MIN_VARIANCE_M2` | (0.30 m)² | Floor on the published x/y variance, for errors the solver's covariance doesn't model (anchor biases, NLOS) | December 11, 2026, ETS A2230 |
| `LOW_REDUNDANCY_INFLATION` | 2.0 | Variance factor for poses with only one spare pair (3 pairs in 2D) | December 11, 2026, ETS A2230 |

Fitted so the published std matches the actual errors against a surveyed point with NEES (see [the December 11 recording](calibration_notes/DEC11_STATIONARY_RECORDING.md)). 
Recalibrate whenever the solver's noise model is updated (tag mounting/anchor calibration/solver setup).

## Maximum localization frequency (`LOCALIZATION_FREQUENCY`, `src/config.py`)
Highest setting before localization quality degrades significantly. The actual rate is lower than the setting because of the processing time between listening windows.

| Condition | Max recommended setting | Actual rate | Calibrated |
|---|---|---|---|
| Stationary | 25 (20 conservative, 30 hard limit) | ~19 Hz (~16 Hz at 20) | November 27, 2026, see [notes](calibration_notes/STATIONNARY_FREQ_ANALYSIS.md) |
| Low speed (normal Doody setting) | ? | ? | Not calibrated |
| High speed (high speed Doody setting) | ? | ? | Not calibrated |

The moving cases are not calibrated yet: the tag was not in its final setup, so a representative test couldn't be done.

## Anchors
Anchor position and antenna delay errors limit accuracy more than any solver parameter. See [the December 11 recording](calibration_notes/DEC11_STATIONARY_RECORDING.md) for the per-anchor offsets measured so far.
