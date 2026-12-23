conda activate lerobot-ros
source /opt/ros/jazzy/setup.sh
cd ~/workspaces/lerobot-ros

python run_xarm.py \
  --robot.type=xarm7 \
  --robot.id=my_awesome_follower_arm \
  --teleop.type=keyboard_joint \
  --teleop.id=my_awesome_leader_arm \
  --teleop.arm_action_keys "['joint1.pos','joint2.pos','joint3.pos','joint4.pos','joint5.pos','joint6.pos','joint7.pos']" \
  --teleop.gripper_action_key "gripper.pos" \
  --display_data=true \
  --ros-args -r /joint_trajectory_controller/joint_trajectory:=/xarm7_traj_controller/joint_trajectory
