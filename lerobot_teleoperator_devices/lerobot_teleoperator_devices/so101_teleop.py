import logging
import threading
import time
from functools import cached_property

import rclpy
from lerobot.teleoperators import Teleoperator
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

import lerobot_teleoperator_devices.config_so101
from lerobot_teleoperator_devices.config_so101 import ROS2TeleopConfig, ROS2TeleopInterfaceConfig

logger = logging.getLogger(__name__)


class ROS2TeleopInterface:
    def __init__(self, config):
        self.config = config
        self.node = None
        self.executor = None
        self.thread = None
        self.positions: dict[str, float] | None = None
        self.is_connected = False

    def connect(self):
        if not rclpy.ok():
            rclpy.init()
        self.node = Node(self.config.node_name, namespace=self.config.namespace)
        self.sub = self.node.create_subscription(
            JointState, self.config.joint_states_topic, self._cb, 10
        )
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

        deadline = time.time() + self.config.connect_timeout_s
        while self.positions is None and time.time() < deadline:
            time.sleep(0.05)
        if self.positions is None:
            raise TimeoutError(
                f"No JointState received on '{self.config.joint_states_topic}' "
                f"within {self.config.connect_timeout_s}s."
            )
        self.is_connected = True

    def _cb(self, msg: JointState):
        self.positions = dict(zip(msg.name, msg.position))

    def disconnect(self):
        if self.node:
            self.node.destroy_node()
            self.node = None
        if self.executor:
            self.executor.shutdown()
            self.executor = None
        if self.thread:
            self.thread.join()
            self.thread = None
        self.is_connected = False


class ROS2Teleop(Teleoperator):
    config_class = ROS2TeleopConfig
    name = "ros2_teleop"

    def __init__(self, config: ROS2TeleopConfig):
        super().__init__(config)
        self.config = config
        self.ros2_interface = ROS2TeleopInterface(config.ros2_interface)

    @cached_property
    def action_features(self) -> dict[str, type]:
        return {f"{k}.pos": float for k in self.config.ros2_interface.joint_map} | {"gripper.pos": float}

    @cached_property
    def feedback_features(self) -> dict:
        return {}

    @property
    def is_connected(self) -> bool:
        return self.ros2_interface.is_connected

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass

    def connect(self, calibrate: bool = True) -> None:
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} already connected")
        self.ros2_interface.connect()

    def get_action(self) -> dict[str, float]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")
        cfg = self.config.ros2_interface
        pos = self.ros2_interface.positions

        action = {}
        for key, ros_name in cfg.joint_map.items():
            if ros_name not in pos:
                raise KeyError(f"Joint '{ros_name}' not in {cfg.joint_states_topic}: {list(pos)}")
            action[f"{key}.pos"] = pos[ros_name]

        g = pos[cfg.gripper_joint_name]
        span = cfg.gripper_close_position - cfg.gripper_open_position
        action["gripper.pos"] = min(max((g - cfg.gripper_open_position) / span, 0.0), 1.0)
        return action

    def send_feedback(self, feedback) -> None:
        pass

    def disconnect(self) -> None:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")
        self.ros2_interface.disconnect()


# Class name = config class name minus "Config" (same trick as your SO101ROS / AnninAR4 stubs)
class SO101ROSLeader(ROS2Teleop):
    pass