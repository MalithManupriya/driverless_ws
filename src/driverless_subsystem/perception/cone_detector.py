#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO
import cv2
import numpy as np
from std_msgs.msg import Header
from driverless_msgs.msg import ConeDetection, ConeDetections

class ConeDetector(Node):
    def __init__(self):
        super().__init__('cone_detector')
        
        # Parameters
        self.declare_parameter('model_path', 'src/driverless_subsystem/perception/trained_models/best.pt')
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('image_topic', '/camera/image_raw')
        
        # Load model
        model_path = self.get_parameter('model_path').value
        self.model = YOLO(model_path)
        self.confidence_threshold = self.get_parameter('confidence_threshold').value
        
        # CV bridge
        self.bridge = CvBridge()
        
        # Publishers/Subscribers
        self.image_sub = self.create_subscription(
            Image, 
            self.get_parameter('image_topic').value, 
            self.image_callback, 
            10
        )
        self.detection_pub = self.create_publisher(ConeDetections, '/perception/cones', 10)
        self.vis_pub = self.create_publisher(Image, '/perception/cones_visualization', 10)
        
        self.get_logger().info('Cone Detector initialized')

    def image_callback(self, msg):
        try:
            # Convert ROS Image to OpenCV
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            
            # Run inference
            results = self.model(cv_image, conf=self.confidence_threshold, verbose=False)
            
            # Process results
            detections = self.process_detections(results, msg.header)
            
            # Publish detections
            self.detection_pub.publish(detections)
            
            # Publish visualization
            vis_image = self.draw_detections(cv_image, results)
            vis_msg = self.bridge.cv2_to_imgmsg(vis_image, 'bgr8')
            vis_msg.header = msg.header
            self.vis_pub.publish(vis_msg)
            
        except Exception as e:
            self.get_logger().error(f'Error in image callback: {str(e)}')

    def process_detections(self, results, header):
        detections = ConeDetections()
        detections.header = header
        
        if len(results) > 0 and results[0].boxes is not None:
            boxes = results[0].boxes.cpu().numpy()
            
            for i, box in enumerate(boxes):
                detection = ConeDetection()
                
                # Bounding box coordinates
                x1, y1, x2, y2 = box.xyxy[0].astype(int)
                detection.bbox.x = x1
                detection.bbox.y = y1
                detection.bbox.width = x2 - x1
                detection.bbox.height = y2 - y1
                
                # Class and confidence
                detection.confidence = box.conf[0]
                class_id = int(box.cls[0])
                
                # Map class ID to cone color
                if class_id == 0:
                    detection.color = ConeDetection.BLUE
                elif class_id == 1:
                    detection.color = ConeDetection.YELLOW
                else:
                    continue  # Skip unknown classes
                
                detections.cones.append(detection)
        
        return detections

    def draw_detections(self, image, results):
        """Draw detections on image for visualization"""
        if len(results) > 0 and results[0].boxes is not None:
            boxes = results[0].boxes.cpu().numpy()
            
            for box in boxes:
                x1, y1, x2, y2 = box.xyxy[0].astype(int)
                confidence = box.conf[0]
                class_id = int(box.cls[0])
                
                # Choose color based on class
                color = (255, 0, 0) if class_id == 0 else (0, 255, 255)  # Blue or Yellow
                
                # Draw bounding box
                cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
                
                # Draw label
                label = f"{'Blue' if class_id == 0 else 'Yellow'}: {confidence:.2f}"
                cv2.putText(image, label, (x1, y1-10), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
        
        return image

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