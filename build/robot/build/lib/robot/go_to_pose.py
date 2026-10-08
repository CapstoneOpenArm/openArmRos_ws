import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

class GoToPose(Node):
    def __init__(self):
        super().__init__('go_to_pose')
        # replace with your controller's topic
        self.pub = self.create_publisher(
            JointTrajectory,
            '/left_joint_trajectory_controller/joint_trajectory', 10)
        self.timer = self.create_timer(1.0, self.send_once)

    def send_once(self):
        self.timer.cancel()
        msg = JointTrajectory()
        # replace with the names from /joint_states
        msg.joint_names = [f'openarm_left_joint{i}' for i in range(1, 8)]
        pt = JointTrajectoryPoint()
        pt.positions = [0.0, 0.3, 0.0, -0.8, 0.0, 0.5, 0.0]  # radians
        pt.time_from_start = Duration(sec=4)   # slow = safer
        msg.points.append(pt)
        self.pub.publish(msg)
        self.get_logger().info('Sent target')

def main():
    rclpy.init()
    rclpy.spin(GoToPose())

if __name__ == '__main__':
    main()