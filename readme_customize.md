# LeRobot ROS

This repository provides a generic ROS 2 interface for the [LeRobot](https://github.com/huggingface/lerobot) framework. It acts as a lightweight wrapper to connect any [ros2_control](https://control.ros.org/rolling/index.html) or [MoveIt](https://moveit.ai/) compatible robot arm with the LeRobot ecosystem.

A gamepad teleoperator for 6-DoF end-effector control and a keyboard teleoperator for joint position control is also provided.

**Supported control modes:**

- Joint position with ros2_control
  - Using [joint_trajectory_controller](https://control.ros.org/rolling/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)
  - Using [position_controllers](https://control.ros.org/rolling/doc/ros2_controllers/position_controllers/doc/userdoc.html)
- End-effector velocity with MoveIt 2
  - Using [Moveit Servo](https://moveit.picknik.ai/main/doc/examples/realtime_servo/realtime_servo_tutorial.html)
- Gripper control with ros2_control
  - Using [joint_trajectory_controller](https://control.ros.org/rolling/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)
  - Using [Gripper Action Controller](https://control.ros.org/jazzy/doc/ros2_controllers/gripper_controllers/doc/userdoc.html)

## Video Demo

[![lerobot-ros](https://markdown-videos-api.jorgenkh.no/url?url=https%3A%2F%2Fyoutu.be%2F8U8vDyi5IAs)](https://youtu.be/8U8vDyi5IAs)

## Prerequisites

### Software Requirements

Before getting started, ensure you have the following installed:

- [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) - This repo is only tested on Jazzy.
- [ros2_control](https://control.ros.org/rolling/index.html)
- If end-effector control is desired, then [MoveIt2](https://moveit.ai/install-moveit2/binary) needs to be installed

## Quickstart with Simulated SO-101

Below steps will allow you to perform keyboard teleoperation of a simulated SO-101 arm using Lerobot.

---

First, setup LeRobot and lerobot-ros in a virtual environment. Note that the Python version of the virtualenv must be compatible with your ROS version. For ROS 2 Jazzy, we use Python 3.12.

```bash
# Create and activate virtual env
conda create -y -n lerobot-ros python=3.12
conda activate lerobot-ros

conda create -y -n lerobot-ros310 python=3.10
conda activate lerobot-ros310
conda install -c conda-forge libstdcxx-ng -y # needed as rclpy requires GLIBCXX_3.4.30 symbols

# Source ROS
source /opt/ros/jazzy/setup.sh

# Install lerobot-ros packages (this will install a compatible version of lerobot as well)
git clone https://github.com/ycheng517/lerobot-ros
cd lerobot-ros
pip install -e lerobot_robot_ros
pip install -e lerobot_teleoperator_devices
pip install "lerobot[smolvla]"
```

Then, setup the Simulated SO-101 by following instructions in: https://github.com/Pavankv92/lerobot_ws

Finally, to run all programs:

```bash
# In terminal 1, run the Gazebo simulation
ros2 launch so101_description gazebo.launch.py

# In terminal 2, load the ros2 controllers and run MoveIt
ros2 launch so101_controller so101_controllers.launch.py
ros2 launch so101_moveit_config so101_moveit.launch.py

# In terminal 3, run lerobot with the ROS version of so101 and keyboard teleop
cd <YOUR lerobot-ros DIRECTORY>
python run_ros_teleop.py \
  --robot.type=so101_ros_follower \
  --robot.id=follower_arm \
  --teleop.type=so101_ros_leader \
  --teleop.id=leader_arm \
  --display_data=true
```
```bash
python run_xarm.py \
  --robot.type=XArm7 \
  --robot.id=follower_arm \
  --teleop.type=keyboard_joint \
  --teleop.id=keyboard \
  --teleop.arm_action_keys "['joint1.pos','joint2.pos','joint3.pos','joint4.pos','joint5.pos','joint6.pos','joint7.pos']" \
  --teleop.gripper_action_key "gripper.pos" \
  --display_data=true
```

#record data
```bash
python run_ros_record.py \
  --robot.type=so101_ros_follower --robot.id=follower_arm \
  --teleop.type=so101_ros_leader --teleop.id=leader_arm \
  --display_data=true \
  --dataset.repo_id=local/so101_orbbec_test \
  --dataset.single_task="Pick up the black block" \
  --dataset.num_episodes=50 \
  --dataset.episode_time_s=30 \
  --dataset.reset_time_s=6 \
  --dataset.fps=20 \
  --dataset.push_to_hub=false
  --resume=false
```
--dataset.repo_id=${HF_USER}/so101_kinect_test \

```bash
python run_ros_replay.py \
  --robot.type=so101_ros_follower --robot.id=follower_arm \
  --dataset.repo_id=local/so101_kinect_test \
  --dataset.episode=0
```

```bash
python run_ros_train.py \
  --dataset.repo_id=local/so101_esp32_cam_test \
  --policy.type=act \
  --policy.device=cuda \
  --policy.push_to_hub=false \
  --policy.use_amp=true\
  --batch_size=8 \
  --steps=20000 \
  --output_dir=outputs/train/so101_esp32cam_act_test \
  --job_name=so101_act_test \
  --wandb.enable=false
```

```bash
#on CPU
python run_ros_train.py \
  --dataset.repo_id=local/so101_esp32_cam_test \
  --policy.type=act \
  --policy.device=cpu \
  --policy.push_to_hub=false \
  --policy.use_amp=false \
  --batch_size=4 \
  --steps=7000 \
  --log_freq=10 \
  --save_freq=2000
  --num_workers=2 \
  --output_dir=outputs/train/so101_esp32cam_act_test2 \
  --job_name=so101_act_test \
  --wandb.enable=false
```

Add --policy.path=lerobot/smolvla_base instead of --policy.type=smolvla to start from the pretrained checkpoint, which needs far fewer steps.

```bash
python run_ros_inference.py \
  --robot.type=so101_ros_follower --robot.id=follower_arm \
  --policy.path=outputs/train/so101_act_test2/checkpoints/last/pretrained_model \
  --policy.device=cuda \
  --dataset.repo_id=local/eval_so101_smolvla_kinect_test \
  --dataset.single_task="Pick up the black block" \
  --dataset.num_episodes=1 \
  --dataset.episode_time_s=180 \
  --dataset.fps=20 \
  --dataset.push_to_hub=false
```

```bash
python run_ros_train.py --help | grep -i policy
```

Once you have teleoperation working, you can use all standard LeRobot features as usual.

## Robot Integration Guide

This section describes how to integrate other ROS-based robots with Lerobot.

### Arm Control Modes

Currently the repo supports the following arm control modes:

**Option 1: Joint Position Control**

This option uses [position_controllers](https://control.ros.org/rolling/doc/ros2_controllers/position_controllers/doc/userdoc.html) in `ros2_control`. It requires the robot to have:

- `position_controllers/JointGroupPositionController` for the robot arm joints
- `joint_state_broadcaster/JointStateBroadcaster` for joint state feedback

This option is enabled by setting `action_type` to `ActionType.JOINT_POSITION` in robot config.

**Option 2: Joint Trajectory Control**

This option uses [joint_trajectory_controller](https://control.ros.org/rolling/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html) in `ros2_control`. It requires the robot to have:

- `joint_trajectory_controller/JointTrajectoryController` for the robot arm joints
- `joint_state_broadcaster/JointStateBroadcaster` for joint state feedback

This option is enabled by setting `action_type` to `ActionType.JOINT_TRAJECTORY` in robot config.

**Option 3: End-Effector Control**

This option uses [Moveit Servo](https://moveit.picknik.ai/main/doc/examples/realtime_servo/realtime_servo_tutorial.html) in MoveIt. It requires the robot to have:

- The `moveit_servo` node for real-time end-effector control
- `joint_trajectory_controller/JointTrajectoryController` for robot arm control
- `joint_state_broadcaster/JointStateBroadcaster` for joint state feedback

This option is enabled by setting `action_type` to `ActionType.CARTESIAN_VELOCITY` in robot config. See: [ar4_ros_driver](https://github.com/ycheng517/ar4_ros_driver) for an example of using `moveit_servo`.

### Gripper Control Modes

The repo supports two gripper control modes that can be configured via the `gripper_action_type` setting:

**Trajectory Control (`GripperActionType.TRAJECTORY`)**

- Uses `JointTrajectoryController` from ros2_control
- Publishes `JointTrajectory` messages to `/gripper_controller/joint_trajectory`

**Action Control (`GripperActionType.ACTION`)**

- Uses `GripperActionController` from ros2_control
- Sends action goals to `/gripper_controller/gripper_cmd`
- Provides feedback on whether the gripper reached its target position

### Code Changes to Lerobot-ros

Extend the `ROS2Robot` class in [robot.py](./lerobot_robot_ros/lerobot_robot_ros/robot.py).
This class can be a simple pass-through. It's just is needed to satisfy lerobot device discovery requirements.

```python
class MyRobot(ROS2Robot):
  pass
```

Then, create a config class for your robot by sub-classing `ROS2Config` in [config.py](./lerobot_robot_ros/lerobot_robot_ros/config.py).
The name of this class must be the same as your robot class, suffixed by `Config`.
You may override joint names, gripper configurations, and other parameters as needed.
An example config class for joint velocity control may look like this:

```python
from dataclasses import dataclass, field
from lerobot.common.robots.config import RobotConfig
from lerobot.common.robots.config import ROS2Config, ROS2InterfaceConfig

@RobotConfig.register_subclass("my_ros2_robot")
@dataclass
class MyRobotConfig(ROS2Config):
    action_type: ActionType = ActionType.JOINT_POSITION

    ros2_interface: ROS2InterfaceConfig = field(
        default_factory=lambda: ROS2InterfaceConfig(
            base_link="base_link",
            arm_joint_names=[
                "joint_1",
                "joint_2",
                "joint_3",
                "joint_4",
                "joint_5",
                "joint_6",
            ],
            gripper_joint_name="gripper_joint",
            gripper_open_position=0.0,
            gripper_close_position=1.0,
            max_linear_velocity=0.05,  # m/s
            max_angular_velocity=0.25,  # rad/s
        )
    )
```
Because it doesn't automatically scan your custom lerobot-ros extension folder, the Python file you just edited is never actually imported. Since the file is never imported, the @RobotConfig.register_subclass decorator never runs, and the CLI parser doesn't know your new robot exists!
The Fix
We just need to create a tiny "Launcher" script that forces Python to load your custom ROS file before it starts the Teleoperation CLI.
Step 1: Create a Launcher Script
In your ~/workspaces/lerobot-ros folder, create a new file named run_ros_teleop.py:
code
Bash
nano run_ros_teleop.py
Paste this exact code inside:
code

```python
import sys
from importlib.metadata import entry_points

# 1. Force Python to import your custom config file so the @register_subclass decorators fire!
import lerobot_robot_ros.robot 

# 2. Dynamically find the exact function that the 'lerobot-teleoperate' terminal command uses
eps = entry_points(group='console_scripts')
teleop_ep = [ep for ep in eps if ep.name == 'lerobot-teleoperate'][0]
main_func = teleop_ep.load()

# 3. Run the standard LeRobot teleoperate CLI
if __name__ == "__main__":
    main_func()
'''

(Save and exit: Ctrl+O, Enter, Ctrl+X).


Step 2: Run Your Custom Script

Instead of typing lerobot-teleoperate, you will now run your new Python wrapper script with the exact same arguments!
code
Bash
python run_ros_teleop.py \
  --robot.type=so101_ros_follower \
  --robot.id=my_awesome_follower_arm \
  --teleop.type=keyboard \
  --teleop.id=my_awesome_leader_arm \
  --display_data=true
Because your script imports lerobot_robot_ros.robot first, so101_ros_follower will now be successfully injected into the list of valid choices, and LeRobot will start communicating with your MoveIt/ROS 2 pipeline!

## License

This project is licensed under the Apache 2.0 License - see the [LICENSE](LICENSE) file for details.