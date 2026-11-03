#!/usr/bin/env python3
"""ROS 2 (rclpy) version of the pyrealsense2 + OpenCV color/depth viewer.

Does the same thing as the original script:
  - streams 640x480 depth (z16) and color (bgr8) at 30 FPS
  - colorizes depth with COLORMAP_JET
  - shows color + depth side by side in an OpenCV window (press 'q' to quit)

Plus the ROS parts:
  - publishes /camera/color/image_raw   (sensor_msgs/Image, bgr8)
  - publishes /camera/depth/image_raw   (sensor_msgs/Image, 16UC1, millimetres)
  - publishes /camera/depth/image_colormap (sensor_msgs/Image, bgr8)
"""

import numpy as np
import cv2
import pyrealsense2 as rs

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
# from cv_bridge import CvBridge

DMIN, DMAX = 300, 4000  # mm range shown in the depth colormap, adjust to your scene
def colorize_depth(depth):
    d8 = ((np.clip(depth, DMIN, DMAX).astype(np.float32) - DMIN)
          / (DMAX - DMIN) * 255).astype(np.uint8)
    vis = cv2.applyColorMap(d8, cv2.COLORMAP_JET)
    vis[depth == 0] = 0  # no-data pixels -> black
    return vis

class RealSenseViewer(Node):
    def __init__(self):
        super().__init__('realsense_viewer')

        # Parameters
        self.declare_parameter('width', 848)
        self.declare_parameter('height', 480)
        self.declare_parameter('fps', 30)
        self.declare_parameter('depth_alpha', 0.03)
        self.declare_parameter('show_window', True)
        self.declare_parameter('frame_id', 'camera_link')
        self.declare_parameter('rotate_180', True)

        width = self.get_parameter('width').value
        height = self.get_parameter('height').value
        fps = self.get_parameter('fps').value
        self.depth_alpha = self.get_parameter('depth_alpha').value
        self.show_window = self.get_parameter('show_window').value
        self.frame_id = self.get_parameter('frame_id').value

        # Publishers
        # self.bridge = CvBridge()
        self.color_pub = self.create_publisher(Image, 'camera/color/image_raw', 10)
        self.depth_pub = self.create_publisher(Image, 'camera/depth/image_raw', 10)
        self.colormap_pub = self.create_publisher(Image, 'camera/depth/image_colormap', 10)

        # Configure depth and color streams
        self.pipeline = rs.pipeline()
        config = rs.config()
        config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
        config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)

        # Start streaming
        self.pipeline.start(config)
        self.get_logger().info(
            f'RealSense started ({width}x{height} @ {fps} FPS). Press "q" in the window to quit.')

        # Replaces the `while True` loop: poll at the camera frame rate
        self.timer = self.create_timer(1.0 / fps, self.process_frames)

    def process_frames(self):
        # Wait for a coherent pair of frames: depth and color
        ok, frames = self.pipeline.try_wait_for_frames(timeout_ms=100)
        if not ok:
            return
        self.rotate_180 = self.get_parameter('rotate_180').value

        depth_frame = frames.get_depth_frame()
        color_frame = frames.get_color_frame()
        if not depth_frame or not color_frame:
            return

        # Convert images to numpy arrays
        depth_image = np.asanyarray(depth_frame.get_data())
        color_image = np.asanyarray(color_frame.get_data())
        if self.rotate_180:
            color_image = cv2.rotate(color_image, cv2.ROTATE_180)
            depth_image = cv2.rotate(depth_image, cv2.ROTATE_180)
        
        # Apply colormap on depth image (convert to 8-bit per pixel first)
        # depth_colormap = cv2.applyColorMap(
        #     cv2.convertScaleAbs(depth_image, alpha=self.depth_alpha),
        #     cv2.COLORMAP_JET)
        depth_colormap = colorize_depth(depth_image) 

        # # Publish to ROS topics
        # stamp = self.get_clock().now().to_msg()

        # color_msg = self.bridge.cv2_to_imgmsg(color_image, encoding='bgr8')
        # depth_msg = self.bridge.cv2_to_imgmsg(depth_image, encoding='16UC1')
        # colormap_msg = self.bridge.cv2_to_imgmsg(depth_colormap, encoding='bgr8')
        # for msg in (color_msg, depth_msg, colormap_msg):
        #     msg.header.stamp = stamp
        #     msg.header.frame_id = self.frame_id

        # self.color_pub.publish(color_msg)
        # self.depth_pub.publish(depth_msg)
        # self.colormap_pub.publish(colormap_msg)

        # Display images using OpenCV
        if self.show_window:
            images = np.hstack((color_image, depth_colormap))
            cv2.imshow('RawImage', images)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                self.get_logger().info('Quit requested.')
                rclpy.shutdown()

    def destroy_node(self):
        # Stop streaming
        try:
            self.pipeline.stop()
        except RuntimeError:
            pass
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RealSenseViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()