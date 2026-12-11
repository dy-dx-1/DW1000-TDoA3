"""
Config file for code deployment. Controls: 
- Tag SPI connection 
- Anchor definition 
- Localization frequency 
- Units
- Output control
"""
################################## TAG CONFIGURATION ####################################
TAG_ID  = 10 
SPI_BUS = 0   # SPI bus for the DW1000 connection
SPI_CS  = 0   # SPI chip select for the DW1000 connection

################################## ANCHOR CONFIGURATION ##################################
# Edit anchor_dict to define or override specific anchor positions instead of the ones set in their firmware
# All anchors you use MUST have a position defined either in their firmware OR on here. 
    # The code will prioritise position information defined here, if it isn't present, it will use the firmware definition of the anchor
# Positions in ANCHORS are always in meters, matching firmware positions.
ANCHORS = {
    0: (-1.482, -2.771, 2.737),
    1: (-1.454, 2.829, 1.908),
    2: (2.689, 9.408, 1.268),
    3: (7.852, 4.481, 2.054),
    4: (7.887, 0.505, 2.29),
    5: (7.777, -3.364, 2.14),
    6: (2.41, -4.38, 2.3),
    7: (3.765, 6.231, 2.195),
    8: (-1.473, 6.343, 2.75),
    9: (-1.177, 9.418, 2.26)}
"""
MIST = {1: (4.736, 2.194, 1.213), 
           2: (1.373, 5.520, 2.190), 
           3: (1.372, 0.150, 0.128), 
           4: (4.736, 2.194, 0.302), 
           5: (0.793, 2.971, 2.190), 
           6: (4.582, 6.040, 1.460), 
           7: (0.223, 0.458, 2.190), 
           8: (5.045, 4.194, 1.070)} # Expected format is {anchor_id: (x, y, z)}

ETS = {
    0: (-1.482, -2.771, 2.737),
    1: (-1.454, 2.829, 1.908),
    2: (2.689, 9.408, 1.268),
    3: (7.852, 4.481, 2.054),
    4: (7.887, 0.505, 2.29),
    5: (7.777, -3.364, 2.14),
    6: (2.41, -4.38, 2.3),
    7: (3.765, 6.231, 2.195),
    8: (-1.473, 6.343, 2.75),
    9: (-1.177, 9.418, 2.26)}

# EXPERIMENTAL: ETS with the per-anchor range offsets of the Dec 11 2026 recording at (0, 0) absorbed (docs/calibration.md).
# Each anchor is moved along the line from (0, 0, 0.203) by its offset, so the correction is exact at (0, 0) only:
# < 5 cm off within ~2 m of it, up to ~0.2-0.5 m per anchor near (0, 3) to (1, 6). # 7 and 9 unchanged (never heard in the recording).
ETS_BIAS_CORRECTED = {
    0: (-1.382, -2.585, 2.567),
    1: (-1.298, 2.525, 1.725),
    2: (2.636, 9.223, 1.247),
    3: (8.176, 4.666, 2.13),
    4: (7.939, 0.508, 2.304),
    5: (7.714, -3.337, 2.124),
    6: (2.64, -4.797, 2.5),
    7: (3.765, 6.231, 2.195),
    8: (-1.467, 6.318, 2.74),
    9: (-1.177, 9.418, 2.26)}
"""
################################## UNIT CONFIGURATION ##################################
# All internal computations and anchor positions are in meters. 
# UNITS applies to console, CSV, and dynamic output ONLY. ROS remains in meters. 
UNITS    = "m"  # Any of: "m", "cm", "mm"
DECIMALS = 3    # Output coordinates are rounded to this number of decimals (in UNITS), 0 for whole numbers (doesn't apply to ROS or dynamic output)

################################## SOLVER CONFIGURATION ##################################
SOLVER = {
    "mode_2d": True,             # Solve x,y only, with z fixed at antenna_height_m. More stable when the tag's height is known
    "antenna_height_m": 0.203,   # Height of the tag's antenna, in meters (regardless of UNITS). Only used when mode_2d is True
    "max_residual_rms_m": None,  # Reject poses whose TDOA pairs disagree by more than this RMS, in meters. None = disabled
                                 # When enabled, at least 4 TDOA pairs are needed per pose (see README)
                                 # Just a minor improvement for pure TDOA testing. Not used with ROS EKF as the info is implicit to covariance.
                                 # 2026-11-19 CALIBRATION VALUE: 0.45
}

################################## OUTPUT CONTROL ##################################
LOCALIZATION_FREQUENCY = 10       # Update frequency in Hz, stationnary max: 20Hz 
OUTPUTS = ["ros2", "dynamic"]     # Output controllers to enable, any of: "console", "csv", "dynamic", "ros2"
                                  # Enabling "ros2" and "dynamic" at the same time will send only the ROS EKF output (not the raw UWB pose) to dynamic, as tag_id

################################## ROS 2 OUTPUT ##################################
# Only used when "ros2" is in OUTPUTS. Needs a ROS 2 install (see README)
ROS2 = {
    "node_name": "uwb_tdoa3_tag",
    "topic": "/mobile_manip/sensors/uwb/pose",  # Absolute topic name of the published geometry_msgs/PoseWithCovarianceStamped
    "frame_id": "map",                          # Frame of the anchor coordinates
    "ekf_topic": "/mobile_manip/sensors/fused_odometry",  # EKF output (nav_msgs/Odometry) forwarded to "dynamic" when both
                                                     # "ros2" and "dynamic" are enabled
}

################################## VERIFICATIONS ##################################
assert isinstance(TAG_ID, int) 
assert UNITS in ["m", "cm", "mm"] 
assert all(choice in ["ros2", "dynamic", "csv", "console"] for choice in OUTPUTS)
if SOLVER["max_residual_rms_m"] is not None: 
    # RMS gate shouldn't be used with ROS EKF as the "bad solve" information will be represented in the covariance
    assert "ros2" not in OUTPUTS 