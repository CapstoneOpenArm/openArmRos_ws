#!/usr/bin/env python3

import numpy as np
import cv2
import pyrealsense2 as rs

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

class CV(Node):
    def __init__(self):
        super().__init__('computer_vision_node')

        # Parameters
        self.declare_parameter('width', 640)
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