# Copyright 2024 The HuggingFace Inc. team. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import logging
import threading
import time

import rclpy
from control_msgs.action import GripperCommand
from lerobot.utils.errors import DeviceNotConnectedError
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import Executor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.publisher import Publisher
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


from functools import partial
import cv2
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from .config import ActionType, GripperActionType, ROS2InterfaceConfig, ROSCameraConfig

from sensor_msgs.msg import CompressedImage

from .config import ActionType, GripperActionType, ROS2InterfaceConfig
# from .moveit_servo import MoveIt2Servo
from typing import TYPE_CHECKING
if TYPE_CHECKING:
    from .moveit_servo import MoveIt2Servo

logger = logging.getLogger(__name__)


class ROS2Interface:
    """Class to interface with a MoveIt2 manipulator.

    This class supports both JointGroupPositionController and JointTrajectoryController
    from ros2_control for arm control, depending on the configuration:

    - ActionType.JOINT_POSITION:
      Uses JointGroupPositionController.
      Publishes Float64MultiArray messages to '/position_controller/commands'

    - ActionType.JOINT_TRAJECTORY:
      Uses JointTrajectoryController.
      Publishes JointTrajectory messages to '/arm_controller/joint_trajectory'

    The gripper control also supports both trajectory and action-based control
    via the gripper_action_type configuration option.
    """

    # def __init__(self, config: ROS2InterfaceConfig, action_type: ActionType, ros_cameras: dict[str, ROSCameraConfig] | None = None):
    def __init__(self, config, action_type, ros_cameras: dict[str, ROSCameraConfig] | None = None):
        self.config = config
        self.action_type = action_type
        self.robot_node: Node | None = None
        self.pos_cmd_pub: Publisher | None = None
        self.traj_cmd_pub: Publisher | None = None
        self.gripper_action_client: ActionClient | None = None
        self.gripper_traj_pub: Publisher | None = None
        self.executor: Executor | None = None
        self.moveit2_servo: MoveIt2Servo | None = None
        self.executor_thread: threading.Thread | None = None
        self.is_connected = False
        self._last_joint_state: dict[str, dict[str, float]] | None = None
        self.moveit2_servo:"MoveIt2Servo | None" = None
        self._last_gripper_goal = None
        self.ros_cameras = ros_cameras or {}
        self._images: dict[str, np.ndarray] = {}
        self._image_lock = threading.Lock()
        self._warned_encodings: set[str] = set()
        self._last_decode: dict[str, float] = {}

    def connect(self) -> None:
        if not rclpy.ok():
            rclpy.init()

        self.robot_node = Node("moveit2_interface_node", namespace=self.config.namespace)
        if self.action_type == ActionType.JOINT_POSITION:
            self.pos_cmd_pub = self.robot_node.create_publisher(
                Float64MultiArray, "/so101_manipulator_controller/commands", 10
            )
        elif self.action_type == ActionType.JOINT_TRAJECTORY:
            self.traj_cmd_pub = self.robot_node.create_publisher(
                JointTrajectory, "/so101_manipulator_controller/joint_trajectory", 10
                # JointTrajectory, "/arm_controller/joint_trajectory", 10 /so101_manipulator_controller/joint_trajectory
            )
        elif self.action_type == ActionType.CARTESIAN_VELOCITY:
            from .moveit_servo import MoveIt2Servo
            self.moveit2_servo = MoveIt2Servo(
                node=self.robot_node,
                frame_id=self.config.base_link,
                callback_group=ReentrantCallbackGroup(),
            )

        if self.config.gripper_action_type == GripperActionType.TRAJECTORY:
            self.gripper_traj_pub = self.robot_node.create_publisher(
                JointTrajectory, "/so101_hand_controller/joint_trajectory", 10
                # JointTrajectory, "/gripper_controller/joint_trajectory", 10
            )
        else:
            self.gripper_action_client = ActionClient(
                self.robot_node,
                GripperCommand,
                "/so101_hand_controller/gripper_cmd",
                callback_group=ReentrantCallbackGroup(),
            )
            self._goal_msg = GripperCommand.Goal()

        self.joint_state_sub = self.robot_node.create_subscription(
            JointState,
            "/so101_follower_joint_states",
            self._joint_state_callback,
            10,
        )

        for cam_name, cam_cfg in self.ros_cameras.items():
            if cam_cfg.topic.endswith("/compressed"):
                self.robot_node.create_subscription(
                    CompressedImage,
                    cam_cfg.topic,
                    partial(self._compressed_callback, cam_name),
                    qos_profile_sensor_data,
                )
            else:
                self.robot_node.create_subscription(
                    Image,
                    cam_cfg.topic,
                    partial(self._image_callback, cam_name),
                    qos_profile_sensor_data,
                )

        # Create and start the executor in a separate thread
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.robot_node)
        self.executor_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.executor_thread.start()
        time.sleep(3)  # Give some time to connect to services and receive messages
        
        for cam_name, cam_cfg in self.ros_cameras.items():
            deadline = time.time() + cam_cfg.timeout_s
            while self.get_image(cam_name) is None and time.time() < deadline:
                time.sleep(0.05)
            if self.get_image(cam_name) is None:
                raise TimeoutError(
                    f"No image on '{cam_cfg.topic}' within {cam_cfg.timeout_s}s. "
                    "Is kinect2_bridge running?"
                )

        self.is_connected = True

    def _compressed_callback(self, cam_name: str, msg: "CompressedImage") -> None:
        # decode at half resolution (960x540) to save time, result is BGR
        img = cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
        if img is None:
            return
        cfg = self.ros_cameras[cam_name]
        img = cv2.resize(img, (cfg.width, cfg.height), interpolation=cv2.INTER_AREA)
        img = np.ascontiguousarray(img[..., ::-1])   # BGR -> RGB

        if cfg.max_fps > 0:
            now = time.monotonic()
            if now - self._last_decode.get(cam_name, 0.0) < 1.0 / cfg.max_fps:
                return
            self._last_decode[cam_name] = now

        if not getattr(self, "_saved_frame", False):
            cv2.imwrite("/tmp/kinect_frame.png", img[..., ::-1])   # back to BGR for imwrite
            self._saved_frame = True

        with self._image_lock:
            self._images[cam_name] = img

    def _image_callback(self, cam_name: str, msg: "Image") -> None:
        channels = {"bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4, "mono8": 1}.get(msg.encoding)
        if channels is None:
            if msg.encoding not in self._warned_encodings:
                self._warned_encodings.add(msg.encoding)
                logger.error(f"Unsupported image encoding '{msg.encoding}' on {cam_name}")
            return

        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        img = raw[:, : msg.width * channels].reshape(msg.height, msg.width, channels)

        if msg.encoding == "bgr8":
            img = img[..., ::-1]
        elif msg.encoding == "bgra8":
            img = img[..., [2, 1, 0]]
        elif msg.encoding == "rgba8":
            img = img[..., :3]
        elif msg.encoding == "mono8":
            img = np.repeat(img, 3, axis=2)

        cfg = self.ros_cameras[cam_name]
        if (msg.width, msg.height) != (cfg.width, cfg.height):
            img = cv2.resize(np.ascontiguousarray(img), (cfg.width, cfg.height),
                             interpolation=cv2.INTER_AREA)
        else:
            img = np.ascontiguousarray(img)

        with self._image_lock:
            self._images[cam_name] = img

    def get_image(self, cam_name: str) -> np.ndarray | None:
        with self._image_lock:
            return self._images.get(cam_name)

    def send_joint_position_command(self, joint_positions: list[float], unnormalize: bool = True) -> None:
        """
        Send a command to the robot's joints.
        Args:
            joint_positions (list[float]): The target positions for the joints.
            unnormalize (bool): Whether to unnormalize the joint positions based on the robot's configuration.
        """

        joint_positions = [float(p) for p in joint_positions]

        if not self.robot_node:
            raise DeviceNotConnectedError("ROS2Interface is not connected. You need to call `connect()`.")

        if unnormalize:
            if self.config.min_joint_positions is None or self.config.max_joint_positions is None:
                raise ValueError(
                    "Joint position normalization requires min and max joint positions to be set."
                )
            joint_positions = [
                min(max(pos, min_pos), max_pos)
                for pos, min_pos, max_pos in zip(
                    joint_positions,
                    self.config.min_joint_positions,
                    self.config.max_joint_positions,
                    strict=True,
                )
            ]

        if len(joint_positions) != len(self.config.arm_joint_names):
            raise ValueError(
                f"Expected {len(self.config.arm_joint_names)} joint positions, but got {len(joint_positions)}."
            )

        if self.action_type == ActionType.JOINT_TRAJECTORY:
            if self.traj_cmd_pub is None:
                raise DeviceNotConnectedError("Trajectory command publisher is not initialized.")
            msg = JointTrajectory()
            msg.joint_names = self.config.arm_joint_names
            point = JointTrajectoryPoint()
            point.positions = joint_positions
            msg.points = [point]
            self.traj_cmd_pub.publish(msg)
        else:
            if self.pos_cmd_pub is None:
                raise DeviceNotConnectedError("Position command publisher is not initialized.")
            msg = Float64MultiArray()
            msg.data = joint_positions
            self.pos_cmd_pub.publish(msg)

    def servo(self, linear, angular, normalize: bool = True) -> None:
        if not self.moveit2_servo:
            raise DeviceNotConnectedError("ROS2Interface is not connected. You need to call `connect()`.")

        if normalize:
            linear = [v * self.config.max_linear_velocity for v in linear]
            angular = [v * self.config.max_angular_velocity for v in angular]
        self.moveit2_servo.servo(linear=linear, angular=angular)

    def send_gripper_command(self, position: float, unnormalize: bool = True) -> bool:
        """
        Send a command to the gripper to move to a specific position.
        Args:
            position (float): The target position for the gripper (0=open, 1=closed).
        Returns:
            bool: True if the command was sent successfully, False otherwise.
        """
        if not self.robot_node:
            raise DeviceNotConnectedError("ROS2Interface is not connected. You need to call `connect()`.")

        if unnormalize:
            # Map normalized position (0=open, 1=closed) to actual gripper joint position
            open_pos = self.config.gripper_open_position
            closed_pos = self.config.gripper_close_position
            gripper_goal = open_pos + position * (closed_pos - open_pos)
        else:
            gripper_goal = position

        if self.config.gripper_action_type == GripperActionType.TRAJECTORY:
            if self.gripper_traj_pub is None:
                raise DeviceNotConnectedError("Gripper command publisher is not initialized.")
            msg = JointTrajectory()
            msg.joint_names = [self.config.gripper_joint_name]
            point = JointTrajectoryPoint()
            point.positions = [float(gripper_goal)]
            msg.points = [point]
            self.gripper_traj_pub.publish(msg)
            return True
        else:
            # if not self.gripper_action_client:
            #     raise DeviceNotConnectedError("Gripper action client is not initialized.")

            # if not self.gripper_action_client.wait_for_server(timeout_sec=1.0):
            #     logger.error("Gripper action server not available")
            #     return False

            # self._goal_msg.command.position = float(gripper_goal)
            # if not (resp := self.gripper_action_client.send_goal(self._goal_msg)):
            #     logger.error("Failed to send gripper command")
            #     return False
            # result = resp.result  # type: ignore  # ROS2 types available at runtime
            # if result.reached_goal:
            #     return True
            # logger.error(
            #     f"Gripper did not reach goal. stalled: {result.stalled}, "
            #     f"effort: {result.effort}, position: {result.position}"
            # )
            # return False

            if not self.gripper_action_client:
                raise DeviceNotConnectedError("Gripper action client is not initialized.")
            if self._last_gripper_goal is not None and abs(gripper_goal - self._last_gripper_goal) < 0.01:
                return True                      # unchanged, nothing to send
            if not self.gripper_action_client.server_is_ready():
                logger.error("Gripper action server not available")
                return False
            self._last_gripper_goal = gripper_goal
            self._goal_msg.command.position = float(gripper_goal)
            self.gripper_action_client.send_goal_async(self._goal_msg)
            return True

    @property
    def joint_state(self) -> dict[str, dict[str, float]] | None:
        """Get the last received joint state."""
        return self._last_joint_state

    # def _joint_state_callback(self, msg: "JointState") -> None:
    #     self._last_joint_state = self._last_joint_state or {}
    #     positions = {}
    #     velocities = {}
    #     name_to_index = {name: i for i, name in enumerate(msg.name)}
    #     for joint_name in self.config.arm_joint_names:
    #         idx = name_to_index.get(joint_name)
    #         if idx is None:
    #             raise ValueError(f"Joint '{joint_name}' not found in joint state.")
    #         positions[joint_name] = msg.position[idx]
    #         velocities[joint_name] = msg.velocity[idx]

    #     if self.config.gripper_joint_name:
    #         idx = name_to_index.get(self.config.gripper_joint_name)
    #         if idx is None:
    #             raise ValueError(
    #                 f"Gripper joint '{self.config.gripper_joint_name}' not found in joint state."
    #             )
    #         positions[self.config.gripper_joint_name] = msg.position[idx]
    #         velocities[self.config.gripper_joint_name] = msg.velocity[idx]

    #     self._last_joint_state["position"] = positions
    #     self._last_joint_state["velocity"] = velocities

    def _joint_state_callback(self, msg: "JointState") -> None:
        name_to_index = {name: i for i, name in enumerate(msg.name)}
        has_vel = len(msg.velocity) == len(msg.name)

        positions, velocities = {}, {}
        names = list(self.config.arm_joint_names)
        if self.config.gripper_joint_name:
            names.append(self.config.gripper_joint_name)

        for joint_name in names:
            idx = name_to_index.get(joint_name)
            if idx is None:
                raise ValueError(f"Joint '{joint_name}' not found in joint state.")
            positions[joint_name] = msg.position[idx]
            velocities[joint_name] = msg.velocity[idx] if has_vel else 0.0

        # assign only after everything parsed successfully
        self._last_joint_state = {"position": positions, "velocity": velocities}

    def disconnect(self):
        if self.joint_state_sub:
            self.joint_state_sub.destroy()
            self.joint_state_sub = None
        if self.pos_cmd_pub:
            self.pos_cmd_pub.destroy()
            self.pos_cmd_pub = None
        if self.traj_cmd_pub:
            self.traj_cmd_pub.destroy()
            self.traj_cmd_pub = None
        if self.gripper_action_client:
            self.gripper_action_client.destroy()
            self.gripper_action_client = None
        if self.gripper_traj_pub:
            self.gripper_traj_pub.destroy()
            self.gripper_traj_pub = None
        if self.robot_node:
            self.robot_node.destroy_node()
            self.robot_node = None
        if self.moveit2_servo:
            self.moveit2_servo = None

        if self.executor:
            self.executor.shutdown()
            self.executor = None
        if self.executor_thread:
            self.executor_thread.join()
            self.executor_thread = None

        self.is_connected = False
