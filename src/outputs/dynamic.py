"""
Controller for the dynamic_MIST.py display from /utils.
Allows for dynamic display of the position on a different machine.
"""
import socket
import struct

from outputs.base import OutputController
from pose import CycleUpdate
from units import position_in_units
from config import OUTPUTS

UDP_HOST = "127.0.0.1"
UDP_PORT = 5005

EKF_TOPIC = "/odometry/filtered"  # Output of ROS EKF (to send to dynamic when ros is enabled)

class DynamicDisplayController(OutputController):
    """
    Sends the latest position update in configured UNITS to a UDP socket for use with utils/dynamic_MIST.py.
    Coordinates are not rounded to DECIMALS.

    If ROS output was also enabled in config, we also send the output of the EKF (as tag_id*100).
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
                packet = struct.pack("<ifff", self.tag_id*100, filtered_pos.x, filtered_pos.y, filtered_pos.z)
                self._socket.sendto(packet, self.destination)

            self._owns_context = not rclpy.ok()
            if self._owns_context:
                rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

            self._node = rclpy.create_node("ekf_to_dynamic")
            self._node.create_subscription(Odometry, EKF_TOPIC, forward, 10)
            print(f"[INFO] Forwarding EKF output ({EKF_TOPIC}) to {UDP_HOST}:{UDP_PORT} as tag {self.tag_id*100}")

    def publish(self, update: CycleUpdate) -> None:
        if self._node is not None:
            import rclpy
            if rclpy.ok():
                rclpy.spin_once(self._node, timeout_sec=0.0)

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
