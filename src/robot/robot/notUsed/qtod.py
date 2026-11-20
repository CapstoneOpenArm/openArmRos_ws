
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, Vector3
# from tf_transformations import euler_from_quaternion

import math



class QtoD(Node):

    def __init__(self):
        super().__init__('qtod')

        # Subscribers
        self.right_sub = self.create_subscription(
            PoseStamped,
            '/endeffector/right/ee_pose',
            self.right_callback,
            10
        )

        self.left_sub = self.create_subscription(
            PoseStamped,
            '/endeffector/left/ee_pose',
            self.left_callback,
            10
        )

        # Publishers
        self.right_pub = self.create_publisher(
            Vector3,
            '/endeffector/right/ee_orientation_deg',
            10
        )

        self.left_pub = self.create_publisher(
            Vector3,
            '/endeffector/left/ee_orientation_deg',
            10
        )

        self.get_logger().info('EE Orientation to Degree node started.')

    def quaternion_to_euler_deg(self, orientation):

        x = orientation.x
        y = orientation.y
        z = orientation.z
        w = orientation.w
    
        # Roll (X-axis rotation)
        sinr_cosp = 2.0 * (w * x + y * z)
        cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    
        roll = math.atan2(sinr_cosp, cosr_cosp)
    
        # Pitch (Y-axis rotation)
        sinp = 2.0 * (w * y - z * x)
    
        pitch = math.asin(max(-1.0, min(1.0, sinp)))
    
        # Yaw (Z-axis rotation)
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    
        yaw = math.atan2(siny_cosp, cosy_cosp)
    
        # Convert radians to degrees
        return (
            math.degrees(roll),
            math.degrees(pitch),
            math.degrees(yaw)
        )


    def right_callback(self, msg):

        roll, pitch, yaw = self.quaternion_to_euler_deg(
            msg.pose.orientation
        )

        output = Vector3()
        output.x = roll
        output.y = pitch
        output.z = yaw

        self.right_pub.publish(output)

    def left_callback(self, msg):

        roll, pitch, yaw = self.quaternion_to_euler_deg(
            msg.pose.orientation
        )

        output = Vector3()
        output.x = roll
        output.y = pitch
        output.z = yaw

        self.left_pub.publish(output)


def main(args=None):

    rclpy.init(args=args)

    node = QtoD()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
