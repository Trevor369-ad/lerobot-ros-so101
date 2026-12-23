# import sys
# from importlib.metadata import entry_points

# # 1. Force Python to import your custom config file so the @register_subclass decorators fire!
# import lerobot_robot_ros.robot 

# # 2. Dynamically find the exact function that the 'lerobot-teleoperate' terminal command uses
# eps = entry_points(group='console_scripts')
# teleop_ep = [ep for ep in eps if ep.name == 'lerobot-teleoperate'][0]
# main_func = teleop_ep.load()

# # 3. Run the standard LeRobot teleoperate CLI
# if __name__ == "__main__":
#     main_func()


# import sys
# from importlib.metadata import entry_points

# # 1. Import your custom files
# import lerobot_robot_ros.robot
# import lerobot_robot_ros.config
# import lerobot_robot_ros

# # 2. THE FIX: Manually expose the hardware class to the base package 
# # so LeRobot's dynamic importer can find it!
# lerobot_robot_ros.SO101ROSFollower = lerobot_robot_ros.robot.SO101ROSFollower

# # 3. Dynamically find the teleop command
# eps = entry_points(group='console_scripts')
# teleop_ep = [ep for ep in eps if ep.name == 'lerobot-teleoperate'][0]
# main_func = teleop_ep.load()

# if __name__ == "__main__":
#     main_func()

import sys
from importlib.metadata import entry_points

# 1. Import the custom modules (this runs the @register_subclass decorators)
import lerobot_robot_ros
import lerobot_robot_ros.config
import lerobot_robot_ros.robot
import lerobot_teleoperator_devices
import lerobot_teleoperator_devices.config_so101
import lerobot_teleoperator_devices.so101_teleop

# 2. Expose the classes on the top-level package so LeRobot's dynamic importer finds them
lerobot_robot_ros.SO101ROSFollower = lerobot_robot_ros.robot.SO101ROSFollower
lerobot_teleoperator_devices.SO101ROSLeader = lerobot_teleoperator_devices.so101_teleop.SO101ROSLeader

# 3. Run lerobot-teleoperate
eps = entry_points(group='console_scripts')
teleop_ep = [ep for ep in eps if ep.name == 'lerobot-teleoperate'][0]
main_func = teleop_ep.load()

if __name__ == "__main__":
    main_func()