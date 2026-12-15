# Code implementation

This document describes how the tag is configured, what each output produces, and how a position is computed from the anchors' packets. See [theoretical_principles.md](theoretical_principles.md) for the underlying TDoA3 principles and [calibration.md](calibration.md) for the calibrated solver constants.

## Configuration 
`config.py` controls all user-relevant configuration parameters. Anchors and their positions may be defined here in the `ANCHORS` dictionary. During operation, if the tag hears from an anchor that was not defined in `config.py`, it will add it to its internal anchor dictionary **if and only if** the anchor also broadcasts its position. Anchor position broadcasts are overwritten by `config.py` if a value is already present there. In other words, anchor positions may be configured in the firmware or in `config.py`; if there is a conflict, the `config.py` value takes precedence.

All internal computations and anchor positions are in meters. `UNITS` (`"m"`, `"cm"` or `"mm"`) sets the position units for console, CSV, and dynamic outputs, and covariance units for CSV. Console/CSV coordinates are rounded to `DECIMALS` decimals; dynamic output retains full precision. ROS 2 positions and covariance remain in meters and m², as expected by ROS. Firmware anchor positions are always in meters.

## Solver settings
`SOLVER` in `config.py` controls the position solve:
- `mode_2d`: solves x and y only, with z fixed at `antenna_height_m` (in meters). This is more stable when the tag's height is known.
- `max_residual_rms_m`: rejects poses whose TDoA pairs disagree by more than this RMS, in meters (`None` disables it). The RMS is the typical mismatch between the measured pairs and the solved position; high values mean no single position explains all pairs (outlier pair, NLOS, wrong solution).
    - To set it, record a stationary run, look at the typical RMS, and set the threshold a few times above it. See [calibration.md](calibration.md#other-solver-and-pair-parameters) for the current value.
    - Enabling it requires at least 4 pairs per pose (instead of 3), so fewer poses come out with sparse anchor coverage.
    - It cannot be combined with `"ros2"`: bad cycles already get an inflated covariance there (see [Position uncertainty](#position-uncertainty)), which lets the EKF weigh them down instead of losing them.

## Outputs
`OUTPUTS` in `config.py` controls where each localization update result's is sent. Any combination of the following is allowed:
- `"console"`: prints the number of TDoA pairs and the position to the terminal.
- `"csv"`: saves every cycle to a CSV file (see below).
- `"dynamic"`: sends positions over UDP to `utils/dynamic_MIST.py` for live display. When `"ros2"` is also enabled, only the EKF output (`ROS2["ekf_topic"]`, `/mobile_manip/sensors/fused_odometry` by default) is sent, in `UNITS`, as tag `TAG_ID`: the raw UWB positions are too noisy to be worth displaying next to it.
- `"ros2"`: publishes poses with covariance for a ROS 2 EKF (see [ROS 2 output](#ros-2-output)).

Each run of the `"csv"` output writes a new file, `tag_<id>.csv`, in the working directory (`tag_<id>_<n>.csv` if that file already exists, so previous runs are never appended to). Each row holds the timestamp, the known-anchor count, the aggregated-data size (number of anchor entries in that cycle's `aggregated_data`), the processed-pair count, the position, the reference anchor and the covariance entries `cov_xx`, `cov_yy`, `cov_xy`. Positions are in `UNITS` rounded to `DECIMALS`, and covariances are in `UNITS`² with 4 significant digits. Pose columns are blank for cycles without a solved position.

Rows are buffered and written every `CSV_SAVE_INTERVAL_SECONDS` (default 3600 s, set in `src/outputs/csv_output.py`), or once `LOCALIZATION_FREQUENCY * CSV_SAVE_INTERVAL_SECONDS` rows are buffered, and when the tag's context manager closes. A row takes roughly 400 bytes of Python memory, so the default interval buffers about 30 MB at 20 Hz. Lower `CSV_SAVE_INTERVAL_SECONDS` to reduce RAM use and the data lost on an unclean exit; raise it to reduce disk writes.

## ROS 2 output
The `"ros2"` output publishes every solved position as a `geometry_msgs/msg/PoseWithCovarianceStamped`, for instance for `robot_localization`'s EKF. It is optional: ROS is only imported when `"ros2"` is in `OUTPUTS`.
- Tested with ROS 2 **Jazzy** on **Ubuntu 24.04** (Jetson, Python 3.10).
- Requires `source /opt/ros/jazzy/setup.bash` before running the code, and a venv created with `--system-site-packages` (see the [README](../README.md#ros-2)).

### ROS 2 message
`ROS2` in `config.py` sets the node name, the topic (`/mobile_manip/sensors/uwb/pose` by default), the `frame_id` (`map` by default, the frame of the anchor coordinates) and the EKF output topic forwarded by the `"dynamic"` output.
- **Position:** in meters, as expected by ROS, regardless of `UNITS` and `DECIMALS`. In 2D mode, z is `antenna_height_m`.
- **Orientation:** not measured, set to the identity quaternion.
- **Covariance:** the solver's covariance (see [Position uncertainty](#position-uncertainty)) for the solved axes (x, y in 2D; x, y, z in 3D), with each variance floored at (30 cm)² so the EKF never trusts UWB more than that (the solver's covariance only models line-of-sight noise, about 5 cm; NLOS and per-anchor biases make errors of tens of cm). When the solve used at most one pair more than the solved axes (3 pairs in 2D, 4 in 3D), the block is then multiplied by 2, because a biased pair barely shows in so few residuals. Both values were fitted so the published std matches the actual errors of a stationary recording at a surveyed point (December 2026), and are set in `src/outputs/ros2_output.py`. The unmeasured axes get a variance of 1000 m² (unknown).
- **Timestamp:** the host time at the middle of the listening window, which is when the pose's packets were received on average. The same stamp is used by every output. The pose is published after the window ends and the solve finishes, so it arrives about half a listening window (`1/(2·LOCALIZATION_FREQUENCY)` s) plus processing time after its stamp, which is printed at startup. For `robot_localization` to fuse the pose at its stamp rather than on arrival, set `smooth_lagged_data: true` with a `history_length` longer than this delay. 
- Cycles without a solved position publish nothing. A warning is printed when publishing pauses, and a message when it resumes.

The output assumes that the anchor coordinate frame is `map` and that the UWB antenna is at `base_link` (no lever arm or static transform).

### Constant velocity EKF for testing
`testing/ekf_uwb_test.yaml` runs a minimal `robot_localization` EKF that fuses only the UWB x, y, which makes it a constant-velocity filter:
```bash
ros2 run robot_localization ekf_node --ros-args -r __ns:=/mobile_manip -r odometry/filtered:=sensors/fused_odometry --params-file testing/ekf_uwb_test.yaml
```
The `/mobile_manip` namespace and the `odometry/filtered` remap make its output `/mobile_manip/sensors/fused_odometry`, the same topic as the robot's EKF, so the `"dynamic"` output displays it without changing `ROS2["ekf_topic"]`. Use `ros2 topic hz` / `ros2 topic echo` on the pose topic to check the rate, stamp, frame and covariance. A high rate of rejected poses (`pose0_rejection_threshold`) means the covariance is too small for the actual errors (see [Position uncertainty](#position-uncertainty)).

Recordings made with `TDOA3_Tag.save_runs()` can be replayed through any output, including ROS, without hardware: `src/synthetic_main.py` runs a `SyntheticTag` (`src/tdoa3_tag_synthetic.py`), which runs the real tag's code on the recorded batches. Set `RECORDING_FREQUENCY_HZ` to the recording's frequency (from its file name), so the EKF receives the poses at the recorded pace.

## Instantiating the tag
Create a `TDOA3_Tag` with the tag ID and, optionally, the DW1000 SPI bus and chip-select values (both default to 0), the anchor positions in meters (default: `ANCHORS`) and the output names (default: `OUTPUTS`). Use it as a context manager (`with TDOA3_Tag(...) as tag:`) so the outputs and the radio are closed when the block exits.

At initialization, the class copies the configured `ANCHORS` and creates its working state:
- `history` keeps a bounded deque of recent messages per anchor (`HISTORY` messages), while `fresh_anchors` tracks which anchors sent a message in the latest batch. These are used by the aggregation and processing steps below.
- `alpha_history` keeps recent clock-correction coefficients per reference anchor to reject sudden outliers during data processing.
- `TOF_ref_anchors` stores the geometric time of flight between configured anchor pairs, used to validate reported ranging data and reject physically impossible TDoA measurements. It is updated through `update_ref_TOFs()` when a new anchor with a known position is added.
- `initial` is set to the centroid of the configured anchor positions when at least one anchor is configured. It is the starting estimate used by the position solver.

## Main localization loop
The `TDOA3_Tag` class is the main coordinator and is used to derive the different elements of the TDoA equation. It offers continuous localization through the `TDOA3_Tag.run()` method. 

`TDOA3_Tag.run()` is an infinite loop that: 
1. Captures as many UWB packets as possible from the anchors for a duration corresponding to `LOCALIZATION_FREQUENCY` in `config.py`
    - Relevant function: `DW1000.listen()`
2. Aggregates the raw data per anchor in a dictionary: `{anchor_id: [msg, ..., msg]}` where `msg = {seq, rx, tx, remote_data}`
    - Relevant function: `TDOA3_Tag.aggregate_raw_pkts()`
3. Processes the raw data into TDoA measurements for anchor pairs in a list: `[(TDOA, anchor_1_pos, anchor_2_pos), ...]`
    - Relevant function: `TDOA3_Tag.process_anchor_data()`
4. Solves the position and its covariance from the TDoA measurements, as a `TDOA3_Pose` (or `None` if no position could be solved)
    - Relevant functions: `TDOA3_Tag.multilaterate()`, `solver.multilaterate()`
5. Sends a `CycleUpdate` (timestamp, counts and the `TDOA3_Pose`) to every output in `OUTPUTS`
### Data aggregation step: `TDOA3_Tag.aggregate_raw_pkts()`
This function takes a list of received raw packets, `[(raw_packet, local_rx_time), ...]`, and creates a dictionary of relevant data for each anchor.

We iterate through all raw packets. Each one is passed through `TDOA3_Tag.interpret_anchor_msg()` to check its relevance and extract the following:
- Anchor ID 
- Transaction SEQ number
- Transmission time in the anchor's clock 
- Remote anchor data reported by the anchor
    - This is the latest information the anchor had about other anchors, in a dictionary of shape `{remoteAnchorId: (seq, rx_ts, r_tof), ...}`.
        - `seq`: SEQ of the last message the remote anchor sent
        - `rx_ts`: Reception time of that message in the reporting anchor's clock (not the remote anchor's)
        - `r_tof`: Measured ToF to the reporting anchor in radio ticks
- Anchor position 

Then, anchors that were not defined in `config.py` are added to the tag's internal `anchors` dictionary if their firmware position is included in the message. If no position is shared, the anchor is ignored and an error is printed in the terminal.

As during initialization, whenever a new anchor is added, `self.update_ref_TOFs()` is called to keep the distance information between anchors up to date.

The extracted information is added to the internal `self.history` dictionary, shaped as `{anchor_id: [msg, ..., msg]}`, where `msg = {seq, rx, tx, remote_data}`. Each value is a `deque` with a maximum length set by the `HISTORY` constant. This keeps recent messages available for processing. In theory, only the two most recent messages are needed to compute the required values. However, retaining a longer history increases the chance of finding messages with matching `SEQ` values, which is necessary in `process_anchor_data()`.

We also add the IDs of anchors heard in the current batch to the internal set `self.fresh_anchors`, which is refreshed on each call of `aggregate_raw_pkts()`. This lets us keep older anchor data while tracking which anchors transmitted recently.

### Data processing step: `TDOA3_Tag.process_anchor_data()` and `TDOA3_Tag._tdoa_from_ref()`
The processing step converts the aggregated messages into TDoA measurements paired with the positions of the anchors involved. `process_anchor_data()` tries each anchor that sent a message in the latest batch as the reference anchor, using `_tdoa_from_ref()` to build measurements from it. It returns the set of measurements from the reference that produced the most valid pairs, along with that reference anchor's ID; if none can be formed, the result is an empty list and `None`.

Choosing a reference anchor gives a compact set of independent measurements. With three anchors A, B, and C, let $t_A$, $t_B$, and $t_C$ denote the tag's reception times for their messages. We can use the two differences relative to A: $\Delta t_{AB}=t_A-t_B$ and $\Delta t_{AC}=t_A-t_C$. The third pair adds no independent information because $\Delta t_{BC}=t_B-t_C=\Delta t_{AC}-\Delta t_{AB}$. In general, $n$ anchors provide at most $n-1$ independent pairwise differences; all other pairs can be expressed as combinations of those. The code tries each recently heard anchor as the reference and keeps the one that yields the most valid measurements.

For a reference anchor, `_tdoa_from_ref()` first checks that its two newest messages are consecutive according to the wrapping SEQ counter, as this is *required* to evaluate `alpha`. It uses their tag-side reception times and anchor-side transmission times to estimate `alpha`, the conversion from reference-anchor clock ticks to tag-clock ticks. It rejects the reference if the estimate is zero or outside the configured error bounds, or if it differs too much from the recent median; accepted values are added to that anchor's `alpha_history`.

Now that the clock correction coefficient is known, we build TDoA pairs with respect to the reference anchor. The function then considers each remote-anchor report in the reference's newest message. A report is used only when:
- The tag also *independently* received the exact reported remote message, identified by its SEQ, in its retained history.
- The report includes a measured time of flight, and that measurement agrees with the geometric reference distance within the validation tolerance (`TOF_TOLERANCE_M`, 1 m, in `src/tdoa3_tag.py`).

For each surviving pair, the reference anchor's reported reception time and measured time of flight are used to estimate the remote anchor's transmission time in the reference clock: $\widehat{tx}_2 = rx_{2 \to 1} - TOF_{2 \to 1}$. Subtracting this from the reference transmission time gives the transmit-time difference, $\Delta TX = tx_1 - \widehat{tx}_2$. The tag's reception timestamps give the reception-time difference, $\Delta RX = rx_1 - rx_2$. The TDoA in tag-clock ticks is then $\Delta TDoA = \Delta RX - \alpha\Delta TX$, where $\alpha$ converts the reference-clock transmit-time difference into tag-clock ticks.

The timestamps have finite widths and can wrap around. `wrap_diff()` computes a difference modulo the counter range, but by itself cannot distinguish aliases if the true 32-bit transmit-time difference spans more than half that range. `unwrap_delta()` resolves this ambiguity by selecting the modular alias of $\Delta TX$ closest to the independent estimate $\Delta RX/\alpha$. The function rejects measurements whose absolute TDoA exceeds the geometric time of flight between the anchors, since that would imply a path-length difference greater than the distance between them.

Each accepted result is converted from DW1000 clock ticks to seconds and returned as `(TDoA, reference_anchor_position, remote_anchor_position)`.

### Position solve: `solver.multilaterate()`
The position is the one that best explains all TDoA measurements, found by nonlinear least squares from the centroid of the anchors. A Huber loss (`HUBER_F_SCALE_M` = 1 m in `src/solver.py`) limits the influence of a pair with a very large residual. It is set above the normal pair errors (up to ~0.4 m with anchor biases): lower values made the solver converge to wrong positions more often, and the EKF's gate already rejects outlier poses. At least 3 pairs are needed (4 with `max_residual_rms_m`), and the pose is rejected if the solve fails, gives a non-finite result, or its covariance cannot be computed (degenerate anchor geometry).

### Position uncertainty
Every solved pose comes with a covariance: the expected position error, in m². It is computed automatically each cycle and is what the EKF uses to decide how much to trust each UWB pose.
1. **Geometry:** how much each pair's range difference changes when the position moves (the Jacobian of the residuals). Pairs whose hyperbolas cross at shallow angles constrain the position poorly.
2. **Pair noise:** each pair's range difference has a standard deviation `TDOA_SIGMA_M`. All pairs reuse the reference anchor's packet, so their noise is partly shared, with correlation `PAIR_CORRELATION`. It would be 0.5 if only the tag's reception timestamps were noisy; the anchors' own timestamp and time-of-flight noise lowers it.
3. **Position noise:** the pair noise is propagated through the unweighted least-squares solve, with the matching "sandwich" formula $(J^TJ)^{-1}J^TRJ(J^TJ)^{-1}$.
4. **Bad-cycle inflation:** when the pairs disagree more than `TDOA_SIGMA_M` predicts during a cycle, the covariance is scaled up by that ratio (never down).

The covariance is therefore not a fixed number: it grows near the edges of the anchor setup, with fewer pairs, and on noisy cycles, which is when the EKF should trust UWB less.

`TDOA_SIGMA_M` and `PAIR_CORRELATION` are constants in `src/solver.py`. Their values, and how and when they were calibrated, are in [calibration.md](calibration.md).

Biases, such as non-line-of-sight paths or anchor antenna-delay errors, are not noise and are not represented in the covariance.
