
#!/usr/bin/env python3

import cv2
import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from vision_msgs.msg import Detection2D
from vision_msgs.msg import Detection2DArray
from vision_msgs.msg import ObjectHypothesisWithPose

from cv_bridge import CvBridge


class CVNode(Node):

    def __init__(self):
        super().__init__('cv_node')

        # --------------------------------------------------
        # Parameters
        # --------------------------------------------------

        self.declare_parameter(
            'rgb_topic',
            '/camera/camera/color/image_raw'
        )

        self.declare_parameter(
            'depth_topic',
            '/camera/camera/aligned_depth_to_color/image_raw'
        )

        self.declare_parameter('min_target_area', 500)
        self.declare_parameter('min_obstacle_area', 1000)

        self.declare_parameter('min_obstacle_depth', 0.15)
        self.declare_parameter('max_obstacle_depth', 1.00)

        # Target HSV threshold (default: green object)
        self.declare_parameter('target_hsv_lower', [35, 60, 40])
        self.declare_parameter('target_hsv_upper', [85, 255, 255])

        # --------------------------------------------------
        # Camera and processing
        # --------------------------------------------------

        self.bridge = CvBridge()

        self.rgb_frame = None
        self.depth_frame = None

        self.rgb_sub = self.create_subscription(
            Image,
            self.get_parameter('rgb_topic').value,
            self.rgb_callback,
            10
        )

        self.depth_sub = self.create_subscription(
            Image,
            self.get_parameter('depth_topic').value,
            self.depth_callback,
            10
        )

        # --------------------------------------------------
        # Publishers
        # --------------------------------------------------

        self.target_info_pub = self.create_publisher(
            Detection2DArray,
            '/cv/target_info',
            10
        )

        self.target_found_pub = self.create_publisher(
            Bool,
            '/cv/target_found',
            10
        )

        self.obstacle_info_pub = self.create_publisher(
            Detection2DArray,
            '/cv/obstacle_info',
            10
        )

        self.get_logger().info('CV node initialized')

    # ======================================================
    # Camera callbacks
    # ======================================================

    def rgb_callback(self, msg):

        try:
            self.rgb_frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

            self.process_frame(msg.header)

        except Exception as e:
            self.get_logger().error(
                f'RGB processing error: {e}'
            )

    def depth_callback(self, msg):

        try:
            self.depth_frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='passthrough'
            )

        except Exception as e:
            self.get_logger().error(
                f'Depth processing error: {e}'
            )

    # ======================================================
    # Main processing pipeline
    # ======================================================

    def process_frame(self, header):

        if self.rgb_frame is None:
            return

        target_msg = self.detect_target(
            self.rgb_frame,
            header
        )

        obstacle_msg = Detection2DArray()
        obstacle_msg.header = header

        if self.depth_frame is not None:
            obstacle_msg = self.detect_obstacles(
                self.depth_frame,
                header
            )

        # Publish target information
        self.target_info_pub.publish(target_msg)

        # Publish target detection status
        found_msg = Bool()
        found_msg.data = len(target_msg.detections) > 0

        self.target_found_pub.publish(found_msg)

        # Publish obstacle information
        self.obstacle_info_pub.publish(obstacle_msg)

    # ======================================================
    # Target detection
    # ======================================================

    def detect_target(self, frame, header):

        output = Detection2DArray()
        output.header = header

        hsv = cv2.cvtColor(
            frame,
            cv2.COLOR_BGR2HSV
        )

        lower = np.array(
            self.get_parameter('target_hsv_lower').value,
            dtype=np.uint8
        )

        upper = np.array(
            self.get_parameter('target_hsv_upper').value,
            dtype=np.uint8
        )

        mask = cv2.inRange(hsv, lower, upper)

        kernel = np.ones((5, 5), np.uint8)

        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_OPEN,
            kernel
        )

        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_CLOSE,
            kernel
        )

        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        min_area = self.get_parameter(
            'min_target_area'
        ).value

        for contour in contours:

            area = cv2.contourArea(contour)

            if area < min_area:
                continue

            x, y, w, h = cv2.boundingRect(contour)

            detection = self.create_detection(
                x, y, w, h,
                'target',
                1.0
            )

            output.detections.append(detection)

        return output

    # ======================================================
    # Obstacle detection (depth image)
    # ======================================================

    def detect_obstacles(self, depth, header):

        output = Detection2DArray()
        output.header = header

        min_depth = self.get_parameter(
            'min_obstacle_depth'
        ).value

        max_depth = self.get_parameter(
            'max_obstacle_depth'
        ).value

        min_area = self.get_parameter(
            'min_obstacle_area'
        ).value

        # Convert depth to meters
        if depth.dtype == np.uint16:
            depth_m = depth.astype(np.float32) / 1000.0
        else:
            depth_m = depth.astype(np.float32)

        # Ignore invalid depth values
        valid = np.isfinite(depth_m) & (depth_m > 0)

        mask = (
            valid &
            (depth_m >= min_depth) &
            (depth_m <= max_depth)
        ).astype(np.uint8) * 255

        kernel = np.ones((5, 5), np.uint8)

        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_OPEN,
            kernel
        )

        num_labels, labels, stats, centroids = (
            cv2.connectedComponentsWithStats(
                mask,
                connectivity=8
            )
        )

        for i in range(1, num_labels):

            x, y, w, h, area = stats[i]

            if area < min_area:
                continue

            detection = self.create_detection(
                x, y, w, h,
                'obstacle',
                1.0
            )

            output.detections.append(detection)

        return output

    # ======================================================
    # Detection message helper
    # ======================================================

    def create_detection(
        self,
        x, y, w, h,
        class_name,
        confidence
    ):

        detection = Detection2D()

        detection.bbox.center.position.x = float(x + w / 2)
        detection.bbox.center.position.y = float(y + h / 2)

        detection.bbox.size_x = float(w)
        detection.bbox.size_y = float(h)

        hypothesis = ObjectHypothesisWithPose()

        hypothesis.hypothesis.class_id = class_name
        hypothesis.hypothesis.score = float(confidence)

        detection.results.append(hypothesis)

        return detection


def main(args=None):

    rclpy.init(args=args)

    node = CVNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
