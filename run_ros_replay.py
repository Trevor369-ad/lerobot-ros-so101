from importlib.metadata import entry_points

import lerobot_robot_ros
import lerobot_robot_ros.config
import lerobot_robot_ros.robot

lerobot_robot_ros.SO101ROSFollower = lerobot_robot_ros.robot.SO101ROSFollower

eps = entry_points(group="console_scripts")
main_func = [ep for ep in eps if ep.name == "lerobot-replay"][0].load()

if __name__ == "__main__":
    main_func()