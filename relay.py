import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory

class TrajectoryRelay(Node):
    def __init__(self):
        super().__init__('lerobot_xarm_relay')
        
        # 1. Listen to what LeRobot is shouting
        self.subscription = self.create_subscription(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            self.relay_callback,
            10
        )
        
        # 2. Forward it to where the xarm7 is listening
        self.publisher = self.create_publisher(
            JointTrajectory,
            '/xarm7_traj_controller/joint_trajectory',
            10
        )
        self.get_logger().info('✅ Relay Active: Forwarding LeRobot to XArm7!')

    def relay_callback(self, msg):
        # The moment we receive a message from LeRobot, pass it to the arm
        self.publisher.publish(msg)
        self.get_logger().info(f'Forwarded trajectory! Joint 1 is aiming for: {msg.points[0].positions[0]:.2f}')

def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryRelay()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
