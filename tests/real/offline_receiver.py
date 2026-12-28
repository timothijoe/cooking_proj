"""Load receiver logic with inert ROS types, without initializing a node."""
import importlib
from pathlib import Path
import sys
from unittest.mock import MagicMock, patch

modules = {name: MagicMock() for name in (
    'rclpy', 'rclpy.node', 'rclpy.clock', 'rclpy.qos', 'std_msgs.msg',
    'std_srvs.srv', 'marvin_msgs.msg', 'geometry_msgs.msg', 'tf2_ros',
)}
modules['rclpy.node'].Node = object
package = Path(__file__).resolve().parents[2] / 'ros2/arm_delta_cmd'
with patch.dict(sys.modules, modules), patch.object(sys, 'path', [str(package), *sys.path]):
    receiver = importlib.import_module('arm_delta_cmd.delta_ctrl_node')
    DeltaCtrlNode = receiver.DeltaCtrlNode
    ZStep = receiver.ZStep
