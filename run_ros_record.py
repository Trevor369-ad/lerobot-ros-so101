from importlib.metadata import entry_points

# 1. Import the custom modules (runs the @register_subclass decorators)
import lerobot_robot_ros
import lerobot_robot_ros.config
import lerobot_robot_ros.robot
import lerobot_teleoperator_devices
import lerobot_teleoperator_devices.config_so101
import lerobot_teleoperator_devices.so101_teleop

# 2. Expose each class on the package where its config lives
lerobot_robot_ros.SO101ROSFollower = lerobot_robot_ros.robot.SO101ROSFollower
lerobot_teleoperator_devices.SO101ROSLeader = (
    lerobot_teleoperator_devices.so101_teleop.SO101ROSLeader
)

# 3. Run lerobot-record
eps = entry_points(group="console_scripts")
record_ep = [ep for ep in eps if ep.name == "lerobot-record"][0]
main_func = record_ep.load()

if __name__ == "__main__":
    main_func()