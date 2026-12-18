# DW1000-TDoA3
An implementation of Bitcraze's TDoA3 positioning algorithm for a DW1000-based UWB tag, such as the Bitcraze Loco Positioning Deck, with Bitcraze Loco Positioning Nodes serving as anchors.

## Usage 
0. You must have at least 4 anchors set up. It's [recommended](https://www.bitcraze.io/documentation/repository/lps-node-firmware/master/protocols/tdoa3_protocol/) that 5-10 anchors are in range of the tag at any point in the space.
1. Ensure all anchors are on the same firmware and in TDOA3 mode
   - You can use `utils/config_loco_node.py` to change their mode/position if needed 
2. Prepare the virtual environment (**if using ROS 2 output, see [ROS 2](#ros-2) instead**):
```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```
3. Set relevant parameters in `src/config.py`: the tag's ID and SPI connection, the anchor positions (in meters), the solver settings, the localization frequency and the outputs.
4. Run `src/main.py` (or `src/synthetic_main.py` to replay a recording without hardware, see [Recordings and the synthetic tag](#recordings-and-the-synthetic-tag))

### Outputs
`OUTPUTS` in `config.py` controls where each localization result is sent. Any combination is allowed:
- `"console"`: prints the position to the terminal.
- `"csv"`: saves every cycle to a new `tag_<id>.csv` file in the working directory.
- `"dynamic"`: sends positions over UDP to `utils/dynamic_MIST.py` for live display. 
  - With `"ros2"` also enabled, it sends the EKF-filtered position instead of the raw UWB position.
- `"ros2"`: publishes poses with covariance for a ROS 2 EKF.

Positions are in `UNITS` (`"m"`, `"cm"` or `"mm"`), except for ROS 2, which is always in meters.

### ROS 2
The `"ros2"` output was tested with ROS 2 **Jazzy** on **Ubuntu 24.04**.
1. Install ROS 2 Jazzy following the [official instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). `ros-jazzy-ros-base` is enough on a headless computer. Also install `python3-venv`, and `ros-jazzy-robot-localization`.
2. Create the virtual environment on top of ROS, so that `rclpy` (installed by apt, not pip) is visible inside it:
```bash
source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install -r requirements.txt
```
3. Add `"ros2"` to `OUTPUTS`, set the topic and frame in `ROS2` in `config.py`, and run `src/main.py` from a terminal where `/opt/ros/jazzy/setup.bash` was sourced.

#### On the A2230 Doody's
- The robots must start pointing along X (the `map` frame's x axis).
- When testing, if the EKF was started without the UWB running, the drift accumulated until the UWB is turned on can be reset in the EKF, so the heading hasn't drifted. This requires putting the robot at (0, 0), pointing along X and running:
```bash
ros2 topic pub --once /mobile_manip/set_pose geometry_msgs/msg/PoseWithCovarianceStamped "{header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0}, orientation: {z: 0.0, w: 1.0}}, covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,1e-6,0,0,0, 0,0,0,1e-6,0,0, 0,0,0,0,1e-6,0, 0,0,0,0,0,0.01]}}"
```
- Why: the A2230 EKF never measures heading directly. Wheel odometry and the T265 only give speeds and turn rate, and UWB only gives x, y. The heading is the sum of the turn rates, and it is only corrected by combining UWB positions with motion. While the robot is still, turning in place or without UWB, it drifts. A wrong heading turns the measured speeds the wrong way, so they disagree with the UWB poses (a weak correction) until the heading is corrected. The EKF starts with a large heading variance, but it is still best to start from a known heading: a linearized EKF converges poorly from a large heading error.

## Other scripts
Run them from the repository root, in the same virtual environment.

### `utils/`
Standalone UWB tools for DW1000 and Bitcraze setups, described in [`utils/README.md`](utils/README.md) (they have their own `utils/requirements.txt`):
- `config_loco_node.py`: changes anchor settings (mode, position, radio) over UWB, without a Crazyflie or USB connection.
- `dynamic_MIST.py`: live web display of positions, fed by the `"dynamic"` output.

### `testing/`
- `ekf_uwb_test.yaml`: a minimal constant-velocity `robot_localization` EKF that fuses only the UWB poses, to test the `"ros2"` output (see [Code implementation](docs/code_implementation.md#constant-velocity-ekf-for-testing)):
```bash
ros2 run robot_localization ekf_node --ros-args -r __ns:=/mobile_manip -r odometry/filtered:=sensors/fused_odometry --params-file testing/ekf_uwb_test.yaml
```
- `calibrate_tdoa_sigma.py`: records 60 s with the tag kept still (or loads a recording with `--pkl`) and reports the solver's noise parameters (see [Calibration](docs/calibration.md)). Run `python testing/calibrate_tdoa_sigma.py --help` for its options.
- `check_stationnary_std_dev.py`: runs the tag until Ctrl-C and prints the per-axis standard deviation of the positions, for a quick stationary precision check.

### Recordings and the synthetic tag
Raw anchor packets can be recorded and replayed without hardware, through the real tag's code and any output:
1. Record with the tag: in `src/main.py`, replace `tag.run()` with `tag.save_runs(n)`. It saves `n` listening windows to `<n>_<frequency>_raw_datas.pkl`, with `LOCALIZATION_FREQUENCY` rounded to an integer in Hz: for example `600_10_raw_datas.pkl` for 60 s at 10 Hz (see the docstring of `src/main.py`).
2. Replay anywhere with `src/synthetic_main.py`, which runs a `SyntheticTag` (`src/tdoa3_tag_synthetic.py`) instead of the real tag. Set these at the top of the file:
    - `RECORDING_PATH`: the `.pkl` recording.
    - `RECORDING_FREQUENCY_HZ`: the frequency from the file name, to replay at the recorded pace. `None` replays as fast as possible.
    - `REPLAY_OUTPUTS`: the outputs to replay to, `OUTPUTS` from `config.py` by default.

Recordings made by `calibrate_tdoa_sigma.py` (`calibration_<date>_<frequency>.pkl`) can be replayed the same way.

## How it works
`src/main.py` starts a `TDOA3_Tag` (`src/synthetic_main.py` a `SyntheticTag` replaying a recording), whose `run()` loop listens to the anchors, computes a position every cycle and sends it to the selected outputs:

![Application overview: entry points, the localization loop and the outputs](docs/images/architecture.svg)

Each cycle turns the raw anchor packets into TDoA pairs for the solver (details in [Code implementation](docs/code_implementation.md#main-localization-loop)):

![TDoA3 computation pipeline: listen, aggregate per anchor, process into TDoA pairs](docs/images/tdoa3_pipeline.svg)

## Documentation
- [Theoretical principles](docs/theoretical_principles.md): TDoA and Bitcraze's TDoA3 algorithm.
- [Bitcraze protocol](docs/bitcraze_protocol.md): Understanding the anchors' TDoA3 messages.
- [Code implementation](docs/code_implementation.md): configuration, solver settings, output formats, the localization loop and the position uncertainty model.
- [Calibration](docs/calibration.md): the current calibration parameters.

## Future improvements 
As of december 2026, these are some potential future improvements that can be made: 
- Processing takes long enough that we miss packets & the real output rate is lower than the set one. Could do either/combinations of: 
  - Keep radio listening during solves to avoid missing packets 
  - Rewrite in C++ for faster compute  
  - Don't use `time.sleep()`, instead check with `time.monotonic()` to keep intervals constant
- Improve anchor calibration (biases were apparent while calibrating the solver parameters, especially anchors {3, 4, 8} in A2230 at ETS).
  - Initial stationary testing excluded anchors 7 and 9; also the tag was not at its final setup position:
    - Anchors 0, 1, and 8 were the most consistent (~5-6 cm pair noise). Anchor 8 had a repeatable +0.24 to +0.26 m offset relative to anchor 0, suggesting an anchor-position or antenna-delay error.
    - Pairs involving anchors 6 and 3 were noisy (about 0.34-0.51 m), while anchor 2 varied with 0.14-0.48 m noise, likely due to the robot body. These anchors also showed run-to-run bias change 
  - Then recalibrate `TDOA_SIGMA_M` and `PAIR_CORRELATION` (see [Calibration](docs/calibration.md)). Until then, the ROS output reports at least 30 cm standard deviation (1.4x for 3-pair solves), based on the December 11 recording in `src/outputs/ros2_output.py`.
- Estimator improvements from the [Bitcraze Loco Positioning System](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/loco-positioning-system/kalman_measurement_models/). Both are secondary to better anchor calibration, and both would need a different estimator than the Doody's ROS EKF:
  - **Tightly coupled EKF:** the Crazyflie's EKF adds each TDoA pair to the estimate as its own scalar update, instead of first solving a position and fusing that pose like we do with `robot_localization`. This uses the measurements better and removes our minimum pair requirement (`MIN_PAIRS` in `src/solver.py`), since even a single pair updates the estimate. `robot_localization` only accepts poses, twists, odometry and IMU messages, so this would need our own EKF.
  - **Robust M-estimation (iteratively reweighted least squares):** inside that EKF, Bitcraze can optionally reweight each measurement during the update (Geman-McClure cost), which lowers the trust in outliers dynamically. Our solver already damps outlier pairs with a Huber loss, but its scale had almost no effect on our results (see [the December 11 recording](docs/calibration_notes/DEC11_STATIONARY_RECORDING.md)).
- Evaluate if removing alpha guards in `tdoa3_tag.py`: they add conditional checks that have never triggered through my testing. I'm still debating wether to keep them. 

## Outstanding items before deployment 
Initial deployment in Winter 2027 was postponed due to the SPI connection being too instable with the cable length needed on the doodys. In the future, the plan is to use a raspberry pi zero as direct SPI interface to the tags, and then relay either the solved positions or the TDOA pairs to the jetson through a more robust protocol like I2C. The latter would also allow for a custom tightly coupled EKF. 

When the new set up is in place, the following items are left to do as they depend on it: 
- Measure and fix `antenna_height` param in config 
- Update all anchors firmware
- Recalibrate anchor positions
- Rerun stationary calibration for all params & recheck for anchor biases  
	-  Refit `TDOA_SIGMA_M`, `PAIR_CORRELATION`, the covariance floor (`MIN_VARIANCE_M2`) and `LOW_REDUNDANCY_INFLATION` using NEES
	- Then update documentation to match conclusions (params calibrated, biases still apparent?)
- EKF tuning 
- Qualitatively determine max localization frequency at slow and high speeds 
- Individually run each tag (at the same positions) to confirm if they all have same perf or hardware dependent
	- Careful with conditions: no people in corridor, LOS, check for outliers (use filter?)