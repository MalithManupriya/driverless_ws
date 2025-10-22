#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
from scipy.interpolate import CubicSpline
from driverless_msgs.msg import Cone, ConeDetections, ConeMap, Path
from geometry_msgs.msg import Point
from std_msgs.msg import Header

class MidlinePlanner(Node):
    def __init__(self):
        super().__init__('midline_planner')
        
        # Parameters
        self.declare_parameter('max_points', 20)
        self.declare_parameter('smoothing_factor', 0.1)
        
        # State
        self.blue_cones = []
        self.yellow_cones = []
        
        # Publishers/Subscribers
        self.cone_sub = self.create_subscription(
            ConeDetections, 
            '/perception/cones', 
            self.cone_callback, 
            10
        )
        self.midline_pub = self.create_publisher(Path, '/planning/midline', 10)
        
        # Timer for midline computation
        self.create_timer(0.1, self.compute_midline)  # 10 Hz
        
        self.get_logger().info('Midline Planner initialized')

    def cone_callback(self, msg):
        """Process incoming cone detections"""
        self.blue_cones = []
        self.yellow_cones = []
        
        for cone in msg.cones:
            # Create a point at the bottom center of the bounding box
            point = Point()
            point.x = float(cone.bbox.x + cone.bbox.width / 2)
            point.y = float(cone.bbox.y + cone.bbox.height)
            point.z = 0.0
            
            if cone.color == Cone.BLUE:
                self.blue_cones.append(point)
            elif cone.color == Cone.YELLOW:
                self.yellow_cones.append(point)
        
        self.get_logger().info(f'Received {len(self.blue_cones)} blue, {len(self.yellow_cones)} yellow cones')

    def compute_midline(self):
        """Compute midline from detected cones"""
        if len(self.blue_cones) < 2 or len(self.yellow_cones) < 2:
            self.get_logger().warn('Insufficient cones for midline computation')
            return
        
        try:
            # Sort cones by Y coordinate (assuming camera perspective)
            blue_sorted = sorted(self.blue_cones, key=lambda p: p.y, reverse=True)
            yellow_sorted = sorted(self.yellow_cones, key=lambda p: p.y, reverse=True)
            
            # Generate midline points
            midline_points = self.generate_midline_points(blue_sorted, yellow_sorted)
            
            # Publish midline
            self.publish_midline(midline_points)
            
        except Exception as e:
            self.get_logger().error(f'Error in midline computation: {str(e)}')

    def generate_midline_points(self, blue_cones, yellow_cones):
        """Generate midline points between blue and yellow cones"""
        midline_points = []
        max_points = self.get_parameter('max_points').value
        
        # Use the smaller number of cones from both sides
        num_points = min(len(blue_cones), len(yellow_cones), max_points)
        
        for i in range(num_points):
            try:
                blue_point = blue_cones[i]
                yellow_point = yellow_cones[i]
                
                # Calculate midpoint
                mid_x = (blue_point.x + yellow_point.x) / 2
                mid_y = (blue_point.y + yellow_point.y) / 2
                
                point = Point()
                point.x = mid_x
                point.y = mid_y
                point.z = 0.0
                
                midline_points.append(point)
            except IndexError:
                break
        
        return midline_points

    def publish_midline(self, midline_points):
        """Publish computed midline"""
        if len(midline_points) < 2:
            self.get_logger().warn('Not enough midline points to publish')
            return
            
        path_msg = Path()
        path_msg.header = Header()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'camera'
        
        path_msg.path = midline_points
        
        self.midline_pub.publish(path_msg)
        self.get_logger().info(f'Published midline with {len(midline_points)} points')

def main():
    rclpy.init()
    node = MidlinePlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()