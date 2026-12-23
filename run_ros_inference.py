import sys
from importlib.metadata import entry_points

import lerobot_robot_ros
import lerobot_robot_ros.config
import lerobot_robot_ros.robot

lerobot_robot_ros.SO101ROSFollower = lerobot_robot_ros.robot.SO101ROSFollower

args = sys.argv[1:]
if not any(a.startswith("--policy.path") for a in args):
    sys.exit("Missing --policy.path=<checkpoint>/pretrained_model")
if any(a.startswith("--teleop.") for a in args):
    print("Warning: --teleop.* given. The policy should drive the arm, not the leader.")
if not any(a.startswith("--dataset.repo_id=") and "eval_" in a for a in args):
    print("Warning: use a --dataset.repo_id containing 'eval_' for evaluation runs.")

eps = entry_points(group="console_scripts")
main_func = [ep for ep in eps if ep.name == "lerobot-record"][0].load()

if __name__ == "__main__":
    main_func()