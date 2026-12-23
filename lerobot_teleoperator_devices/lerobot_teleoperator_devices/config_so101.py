from lerobot.teleoperators import TeleoperatorConfig
from dataclasses import dataclass, field


@dataclass
class ROS2TeleopInterfaceConfig:
    namespace: str = ""
    node_name: str = "lerobot_leader_node"   # must differ from the follower's "moveit2_interface_node"

    # Leader joint states topic. Must NOT be the follower's /joint_states.
    joint_states_topic: str = "/so101_leader_joint_states"

    # follower action key (no ".pos") -> joint name as published on the leader topic
    joint_map: dict[str, str] = field(default_factory=dict)

    # leader gripper joint, and its range, used to normalize to 0 (open) .. 1 (closed)
    gripper_joint_name: str = ""
    gripper_open_position: float = 0.0
    gripper_close_position: float = 1.0

    connect_timeout_s: float = 5.0


@dataclass
class ROS2TeleopConfig(TeleoperatorConfig):
    ros2_interface: ROS2TeleopInterfaceConfig = field(default_factory=ROS2TeleopInterfaceConfig)


@TeleoperatorConfig.register_subclass("so101_ros_leader")
@dataclass
class SO101ROSLeaderConfig(ROS2TeleopConfig):
    ros2_interface: ROS2TeleopInterfaceConfig = field(
        default_factory=lambda: ROS2TeleopInterfaceConfig(
            joint_states_topic="/so101_leader_joint_states",
            joint_map={   # keys = your follower's arm_joint_names
                "shoulder_pan":  "leader_shoulder_pan",
                "shoulder_lift": "leader_shoulder_lift",
                "elbow_flex":    "leader_elbow_flex",
                "wrist_flex":    "leader_wrist_flex",
                "wrist_roll":    "leader_wrist_roll",
            },
            gripper_joint_name="leader_gripper",
            gripper_open_position=1.542,
            gripper_close_position=0.0,
        )
    )