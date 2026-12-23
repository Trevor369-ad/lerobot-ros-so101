import sys
from importlib.metadata import entry_points

# --- NEW FIX: Hide ROS arguments from LeRobot's strict parser ---
import draccus
orig_parse = draccus.parse

def patched_parse(*args, **kwargs):
    # Get the arguments LeRobot is trying to parse
    cli_args = kwargs.get('args')
    if cli_args is None:
        cli_args = sys.argv[1:]
        
    # If it sees --ros-args, cut them off so LeRobot ignores them
    if '--ros-args' in cli_args:
        cli_args = cli_args[:cli_args.index('--ros-args')]
        
    kwargs['args'] = cli_args
    return orig_parse(*args, **kwargs)

# Overwrite the strict parser with our patched, forgiving one
draccus.parse = patched_parse
# ----------------------------------------------------------------

# 1. Force Python to load and register the custom ROS configs
import lerobot_robot_ros.config 
import lerobot_teleoperator_devices.config_keyboard_joint

# 2. Fix the missing hardware class error
import lerobot_robot_ros
from lerobot_robot_ros.robot import ROS2Robot

class XArm7(ROS2Robot):
    pass

lerobot_robot_ros.XArm7 = XArm7

# 3. Dynamically find the LeRobot CLI command
def get_lerobot_main():
    eps = entry_points(group="console_scripts")
    for ep in eps:
        if ep.name == "lerobot-teleoperate":
            return ep.load()
    raise RuntimeError("Could not find 'lerobot-teleoperate' installed in this environment.")

if __name__ == "__main__":
    # Start the teleoperation script
    main_func = get_lerobot_main()
    sys.exit(main_func())