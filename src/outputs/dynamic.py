"""
Controller for the dynamic_MIST.py display from /utils.
Allows for dynamic display of the position on a different machine.
"""
import socket
import struct

from outputs.base import OutputController
from pose import CycleUpdate
from units import position_in_units
from config import OUTPUTS, ROS2, SOLVER

UDP_HOST = "127.0.0.1"
UDP_PORT = 5005

class DynamicDisplayController(OutputController):
    """
    Sends the latest position update in configured UNITS to a UDP socket for use with utils/dynamic_MIST.py.
    Coordinates are not rounded to DECIMALS.

    If ROS output was also enabled in config, we send the output of the EKF (ROS2["ekf_topic"]) instead of the raw pose, as tag_id.
    """
    def __init__(self, tag_id):
        self.tag_id = tag_id
        self.destination = (UDP_HOST, UDP_PORT)
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        # ROS redirection
        self._node = None
        self._owns_context = False

        if "ros2" in OUTPUTS:
            from nav_msgs.msg import Odometry
            from rclpy.signals import SignalHandlerOptions
            import rclpy

            def forward(msg: Odometry):
                filtered_pos = msg.pose.pose.position
                if SOLVER["mode_2d"]: 
                    # The antenna height is fixed, this just retrieves it cleanly if not configed in EKF 
                    position = position_in_units((filtered_pos.x, filtered_pos.y, SOLVER["antenna_height_m"]))
                else:
                    position = position_in_units((filtered_pos.x, filtered_pos.y, filtered_pos.z)) # EKF output is in meters
                packet = struct.pack("<ifff", self.tag_id, *position)
                self._socket.sendto(packet, self.destination)

            self._owns_context = not rclpy.ok()
            if self._owns_context:
                rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

            self._node = rclpy.create_node("ekf_to_dynamic")
            # Queue depth 1: we only spin once per localization cycle, slower than the EKF publishes (e.g. 50 Hz),
            # so a deeper queue would make us forward old messages. Only the latest one matters for the display
            self._node.create_subscription(Odometry, ROS2["ekf_topic"], forward, 1)
            print(f"[INFO] Forwarding EKF output ({ROS2['ekf_topic']}) to {UDP_HOST}:{UDP_PORT} as tag {self.tag_id}")

    def publish(self, update: CycleUpdate) -> None:
        if self._node is not None:
            import rclpy
            if rclpy.ok():
                rclpy.spin_once(self._node, timeout_sec=0.0)

        else: 
            if update.pose is None:
                return

            packet = struct.pack("<ifff", self.tag_id, *position_in_units(update.pose.position))
            self._socket.sendto(packet, self.destination)

    def close(self) -> None:
        try:
            if self._node is not None:
                self._node.destroy_node()
        finally:
            try:
                self._socket.close()
            finally:
                if self._owns_context:
                    import rclpy
                    if rclpy.ok():
                        rclpy.shutdown()
