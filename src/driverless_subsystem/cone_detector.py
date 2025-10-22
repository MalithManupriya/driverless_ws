#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
from std_msgs.msg import Header

# Import generated messages
from driverless_subsystem.msg import Cone, ConeDetections

class ConeDetector(Node):
    def __init__(self):
        super().__init__('cone_detector')
        
        # Parameters for color detection
        self.declare_parameter('min_cone_area', 500)
        self.declare_parameter('camera_topic', '/camera/image_raw')
        
        # CV bridge
        self.bridge = CvBridge()
        
        # Publishers/Subscribers
        self.image_sub = self.create_subscription(
            Image, 
            self.get_parameter('camera_topic').value, 
            self.image_callback, 
            10
        )
        self.detection_pub = self.create_publisher(ConeDetections, '/perception/cones', 10)
        self.vis_pub = self.create_publisher(Image, '/perception/cones_visualization', 10)
        
        self.get_logger().info('Cone Detector initialized - using color-based detection')

    def image_callback(self, msg):
        try:
            # Convert ROS Image to OpenCV
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            
            # Detect cones using color segmentation
            detections = self.detect_cones_color(cv_image, msg.header)
            
            # Publish detections
            self.detection_pub.publish(detections)
            self.get_logger().info(f'Published {len(detections.cones)} cone detections