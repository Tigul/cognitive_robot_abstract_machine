"""
Announce the message type of the plan state topic to Orion-LD without publishing on it.

Orion-LD's DDS bridge (Fast DDS 3) cannot read the type a Fast DDS 2 publisher such as
ROS 2 Jazzy sends, so it drops their messages. Once a Fast DDS 3 participant, this node
running on ROS 2 Kilted, offers the type, the bridge reads messages from every
publisher.
"""

import rclpy
from diagnostic_msgs.msg import DiagnosticArray

rclpy.init()
node = rclpy.create_node("plan_state_type_announcer")
node.create_publisher(DiagnosticArray, "/coraplex/plan_state", 1)
rclpy.spin(node)
