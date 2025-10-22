#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
from std_msgs.msg import Header

# Import custom messages
from driverless_msgs.msg import Cone, ConeDetection, ConeDetections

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
            
            # Create and publish visualization
            vis_image = self.create_visualization(cv_image, detections)
            vis_msg = self.bridge.cv2_to_imgmsg(vis_image, 'bgr8')
            vis_msg.header = msg.header
            self.vis_pub.publish(vis_msg)
            
        except Exception as e:
            self.get_logger().error(f'Error in image callback: {str(e)}')

    def detect_cones_color(self, image, header):
        """Detect cones using color segmentation"""
        detections = ConeDetections()
        detections.header = header
        
        # Convert to HSV color space
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        
        # Define color ranges for blue and yellow cones
        # Blue cones
        blue_lower1 = np.array([100, 150, 50])
        blue_upper1 = np.array([140, 255, 255])
        
        # Yellow cones
        yellow_lower1 = np.array([20, 100, 100])
        yellow_upper1 = np.array([30, 255, 255])
        
        # Create masks
        blue_mask = cv2.inRange(hsv, blue_lower1, blue_upper1)
        yellow_mask = cv2.inRange(hsv, yellow_lower1, yellow_upper1)
        
        # Process blue cones
        blue_cones = self.process_color_mask(blue_mask, Cone.BLUE, image.shape)
        detections.cones.extend(blue_cones)
        
        # Process yellow cones
        yellow_cones = self.process_color_mask(yellow_mask, Cone.YELLOW, image.shape)
        detections.cones.extend(yellow_cones)
        
        self.get_logger().info(f'Detected {len(blue_cones)} blue and {len(yellow_cones)} yellow cones')
        return detections

    def process_color_mask(self, mask, color, image_shape):
        """Process color mask to find cones"""
        cones = []
        min_area = self.get_parameter('min_cone_area').value
        
        # Find contours
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        for contour in contours:
            area = cv2.contourArea(contour)
            if area > min_area:
                # Get bounding box
                x, y, w, h = cv2.boundingRect(contour)
                
                # Create cone detection
                cone = Cone()
                cone.color = color
                cone.confidence = 0.8  # High confidence for color-based
                
                # Bounding box (using the new message structure)
                cone.bbox.x = x
                cone.bbox.y = y
                cone.bbox.width = w
                cone.bbox.height = h
                
                cones.append(cone)
        
        return cones

    def create_visualization(self, image, detections):
        """Create visualization image with detections"""
        vis_image = image.copy()
        
        for cone in detections.cones:
            # Choose color based on cone type
            if cone.color == Cone.BLUE:
                color = (255, 0, 0)  # Blue in BGR
                label = "BLUE"
            else:
                color = (0, 255, 255)  # Yellow in BGR
                label = "YELLOW"
            
            # Draw bounding box
            x, y, w, h = cone.bbox.x, cone.bbox.y, cone.bbox.width, cone.bbox.height
            cv2.rectangle(vis_image, (x, y), (x + w, y + h), color, 2)
            
            # Draw label
            label_text = f"{label} ({cone.confidence:.2f})"
            cv2.putText(vis_image, label_text, (x, y - 10), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
        
        return vis_image

def main():
    rclpy.init()
    node = ConeDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()