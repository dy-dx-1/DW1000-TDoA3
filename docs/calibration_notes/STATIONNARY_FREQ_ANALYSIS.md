# Stationary tag: maximum LOCALIZATION_FREQUENCY

Date: 2026-11-27

## Goal

Find the highest `LOCALIZATION_FREQUENCY` (`src/config.py`) before localization quality degrades
significantly compared to the 10 Hz reference. Degradation is judged by the number of anchors seen,
aggregated and processed per solve.

## Method

- The tag was kept stationary, with 8 anchors, the same setup for every run.
- Each run lasted about 10 s at a fixed `LOCALIZATION_FREQUENCY`. The CSV output was renamed after the set rate (`tag_<rate>.csv`).
- Metrics per run:
  - **Actual rate:** rows ÷ run duration.
  - **Mean `known_anchors` / `aggregated_data_size` / `processed_data_pairs`.**
  - **Runs with ≥6 pairs:** share of solves with 6 or more processed pairs (7 is the maximum with 8 anchors).
  - **No fix:** share of rows with a blank position.
  - **Spread:** distance of each fix from the median position (median and 90th percentile). This is only meaningful because the tag was stationary.
  - **Anchor 0 as reference:** share of fixes that used anchor 0 as the reference anchor.

## Results

| Set (Hz) | Actual rate | Seen / aggregated | Processed (mean) | vs 10 Hz | Runs with ≥6 pairs | No fix | Spread, median / p90 (m) | Anchor 0 as reference |
|---|---|---|---|---|---|---|---|---|
| 10  | 9.0 Hz  | 8 / 8 | 6.27 | —     | 93% | 0%    | 0.086 / 0.39 | 76% |
| 15  | 12.7 Hz | 8 / 8 | 6.09 | −3%   | 84% | 0%    | 0.128 / 0.51 | 72% |
| 20  | 16.2 Hz | 8 / 8 | 5.85 | −7%   | 72% | 0.7%  | 0.160 / 0.45 | 68% |
| 25  | 19.4 Hz | 8 / 8 | 5.65 | −10%  | 62% | 0%    | 0.214 / 0.50 | 63% |
| 30  | 22.2 Hz | 8 / 8 | 5.54 | −12%  | 56% | 0%    | 0.240 / 0.60 | 49% |
| 40  | 27.6 Hz | 8 / 8 | 4.80 | −23%  | 29% | 2.5%  | 0.300 / 0.77 | 35% |
| 50  | 33.1 Hz | 8 / 8 | 4.17 | −33%  | 15% | 11%   | 0.332 / 0.76 | 31% |
| 60  | 37.7 Hz | 8 / 8 | 3.72 | −41%  | 9%  | 18%   | 0.335 / 0.94 | 35% |
| 100 | 52.6 Hz | 8 / 8 | 3.30 | −47%  | 5%  | 26%   | 0.364 / 0.82 | 37% |

## Observations

1. **Seen and aggregated counts tell you nothing about rate.** They stay at 8 at every rate because `aggregated_data_size` counts
   anchors that have any history, and the history carries over between cycles (`aggregate_raw_pkts`).
   The only step that degrades is aggregated → processed, because `_tdoa_from_ref` only builds pairs from anchors that sent a
   fresh message during the current listening window (`self.fresh_anchors`).
2. **The tag never reaches the rate you set.** About 10–12 ms of processing runs after each listening window
   (`RECORDING_DURATION = 1/LOCALIZATION_FREQUENCY`). The radio is not listening during that time, so the share of
   time spent listening drops from about 89% at the 10 setting to about 50% at the 100 setting. Packets that arrive while it is not listening are lost.
3. **The tag can use at most about 130–140 fresh pairs per second.** Processed pairs × actual rate is about 57 pairs/s at 10 Hz and stays around
   120–140 pairs/s from the 30 setting upward. With at most 7 pairs per solve, that limit is reached at about 20 Hz actual. Above
   that, each solve gets fewer pairs.
4. **Processed pairs decline slowly up to the 30 setting,** about 2–3% per 5 Hz step. Fixes never fail and the p90 spread
   stays around 0.45–0.6 m.
5. **Between the 30 and 40 settings (about 22 → 28 Hz actual) they fall off a cliff.** Processed pairs go from −12% to −23%, the
   share of runs with ≥6 pairs halves, and failed fixes start appearing. Everything gets steadily worse from there.
6. **The rising spread is mostly a calibration problem, not a rate problem.** Solutions are offset by a fixed amount depending on the reference
   anchor (15 Hz run):

   | Reference anchor | Typical position (m) |
   |---|---|
   | 0 | (−0.05, −0.14) |
   | 8 | (0.3, −0.05) |
   | 4 | (0.2, 0.1) |
   | 3 | (0.45, 0.3) |

   As the rate goes up, anchor 0 is used as reference less often (76% of fixes at 10 Hz, 49% at 30 Hz), so more fixes land on these
   shifted positions and the spread grows.

## Conclusions

- **Maximum recommended setting: `LOCALIZATION_FREQUENCY = 25`** (about 19 Hz actual). It loses about 10% of processed pairs
  compared to 10 Hz, with no failed fixes.
- **Conservative setting: `LOCALIZATION_FREQUENCY = 20`** (about 16 Hz actual). It loses about 7% of pairs.
- **Hard limit:** a setting of about 30 (22 Hz actual). Above it, processed pairs and fix availability fall off quickly.
- Always use the **actual** rate when reasoning about timing. It is well below the set value because of the processing time between windows.

## Follow-ups

- **Check the calibration of anchors 3, 4 and 8** (antenna delay and surveyed position). Fixing the offset that depends on the reference
  anchor should tighten the spread at every rate, so higher rates would cost less accuracy.
- **Shorten or overlap processing** (for example, keep listening while solving) to make better use of listening time and raise the actual rate
  for a given setting.
