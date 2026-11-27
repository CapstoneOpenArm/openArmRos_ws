#!/usr/bin/env python3
"""ROS 2 (rclpy) version of realsense_record.py's capture pipeline.

Frames are produced exactly like the recorder does:
  - 848x480 depth (z16) + color (bgr8) at 30 FPS (parameters)
  - depth ALIGNED to the color stream (rs.align), so depth pixel (x, y) is the
    same point as color pixel (x, y)
  - both images rotated 180 degrees by default (camera mounted upside down),
    applied before publishing/preview
  - depth colormap = same colorize_depth() (JET, 300-4000 mm, no-data = black)
  - auto_exposure_priority disabled to keep 30 FPS in low light
  - only the newest frameset is used (backlog dropped, no lag)

Publishes:
  /camera/color/image_raw        sensor_msgs/Image  bgr8
  /camera/depth/image_raw        sensor_msgs/Image  16UC1, raw z16 values
                                 (millimetres when depth_scale == 0.001, the D4xx default;
                                  the node logs the real depth_scale at startup)
  /camera/depth/image_colormap   sensor_msgs/Image  bgr8

Optional OpenCV preview (color | depth colormap side by side), press 'q' to quit.

Images are built without cv_bridge, so there is no cv_bridge/NumPy dependency.
"""

import numpy as np
import cv2
import pyrealsense2 as rs

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

DMIN, DMAX = 300, 4000  # mm range shown in the depth colormap, adjust to your scene


def colorize_depth(depth):
    d8 = ((np.clip(depth, DMIN, DMAX).astype(np.float32) - DMIN)
          / (DMAX - DMIN) * 255).astype(np.uint8)
    vis = cv2.applyColorMap(d8, cv2.COLORMAP_JET)
    vis[depth == 0] = 0  # no-data pixels -> black
    return vis


def to_image_msg(arr, encoding, stamp, frame_id):
    """numpy array -> sensor_msgs/Image (replaces cv_bridge.cv2_to_imgmsg)."""
    arr = np.ascontiguousarray(arr)
    msg = Image()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height, msg.width = arr.shape[:2]
    msg.encoding = encoding
    msg.is_bigendian = 0
    msg.step = arr.strides[0]
    msg.data = arr.tobytes()  # tobytes() copies, so the SDK buffer can be reused
    return msg


class RealSenseViewer(Node):
    def __init__(self):
        super().__init__('realsense_viewer')

        # Parameters (defaults match realsense_record.py)
        self.declare_parameter('width', 848)
        self.declare_parameter('height', 480)
        self.declare_parameter('fps', 30)
        self.declare_parameter('show_window', True)
        self.declare_parameter('frame_id', 'camera_link')
        self.declare_parameter('rotate_180', True)

        width = self.get_parameter('width').value
        height = self.get_parameter('height').value
        fps = self.get_parameter('fps').value
        self.show_window = self.get_parameter('show_window').value
        self.frame_id = self.get_parameter('frame_id').value
        self.rotate_180 = self.get_parameter('rotate_180').value

        # Publishers
        self.color_pub = self.create_publisher(Image, 'camera/color/image_raw', 10)
        self.depth_pub = self.create_publisher(Image, 'camera/depth/image_raw', 10)
        self.colormap_pub = self.create_publisher(Image, 'camera/depth/image_colormap', 10)

        # Configure depth and color streams
        self.pipeline = rs.pipeline()
        config = rs.config()
        config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
        config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        profile = self.pipeline.start(config)

        device = profile.get_device()
        depth_scale = device.first_depth_sensor().get_depth_scale()

        # Keep 30 fps in low light (otherwise color exposure can throttle the whole frameset)
        try:
            cs = device.first_color_sensor()
            if cs.supports(rs.option.auto_exposure_priority):
                cs.set_option(rs.option.auto_exposure_priority, 0)
        except RuntimeError:
            pass

        # Align depth pixels to color pixels (same as the recorder)
        self.align = rs.align(rs.stream.color)

        self.get_logger().info(
            f'RealSense started ({width}x{height} @ {fps} FPS, depth aligned to color, '
            f'rotate_180={self.rotate_180}, depth_scale={depth_scale}).')
        if abs(depth_scale - 0.001) > 1e-9:
            self.get_logger().warn(
                f'depth_scale is {depth_scale}, not 0.001: depth/image_raw is NOT in millimetres. '
                'Multiply raw values by depth_scale to get metres.')
        if self.show_window:
            self.get_logger().info('Press "q" in the preview window to quit.')

        # Replaces the `while True` loop: poll at the camera frame rate
        self.timer = self.create_timer(1.0 / fps, self.process_frames)

    def process_frames(self):
        # Wait for a coherent pair of frames: depth and color
        ok, frames = self.pipeline.try_wait_for_frames(timeout_ms=100)
        if not ok:
            return
        # Drop any backlog and keep only the newest frameset (no lag)
        while True:
            newer = self.pipeline.poll_for_frames()
            if not newer:
                break
            frames = newer

        frames = self.align.process(frames)
        depth_frame = frames.get_depth_frame()
        color_frame = frames.get_color_frame()
        if not depth_frame or not color_frame:
            return

        # Convert images to numpy arrays
        depth_image = np.asanyarray(depth_frame.get_data())  # uint16
        color_image = np.asanyarray(color_frame.get_data())  # uint8 BGR
        if self.rotate_180:  # camera mounted upside down: fix before publishing
            color_image = cv2.rotate(color_image, cv2.ROTATE_180)
            depth_image = cv2.rotate(depth_image, cv2.ROTATE_180)

        depth_colormap = colorize_depth(depth_image)

        # Publish to ROS topics (one shared stamp so the three images match)
        stamp = self.get_clock().now().to_msg()
        self.color_pub.publish(to_image_msg(color_image, 'bgr8', stamp, self.frame_id))
        self.depth_pub.publish(to_image_msg(depth_image, '16UC1', stamp, self.frame_id))
        self.colormap_pub.publish(to_image_msg(depth_colormap, 'bgr8', stamp, self.frame_id))

        # Display images using OpenCV
        if self.show_window:
            cv2.imshow('RealSense', np.hstack((color_image, depth_colormap)))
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
