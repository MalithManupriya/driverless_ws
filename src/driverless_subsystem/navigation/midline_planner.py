#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial import KDTree
from driverless_msgs.msg import ConeDetections, Path, Point2D
from geometry_msgs.msg import Pose2D
import matplotlib.pyplot as plt
from std_msgs.msg import Header

class MidlinePlanner(Node):
    def __init__(self):
        super().__init__('midline_planner')
        
        # Parameters
        self.declare_parameter('lookahead_distance', 5.0)
        self.declare_parameter('smoothing_factor', 0.1)
        self.declare_parameter('max_missing_cones', 3)
        
        # State
        self.blue_cones = []
        self.yellow_cones = []
        self.midline = []
        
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
            # Convert to 2D points (using bottom center of bounding box)
            point = Point2D()
            point.x = cone.bbox.x + cone.bbox.width / 2
            point.y = cone.bbox.y + cone.bbox.height
            
            if cone.color == ConeDetections.BLUE:
                self.blue_cones.append(point)
            elif cone.color == ConeDetections.YELLOW:
                self.yellow_cones.append(point)

    def compute_midline(self):
        """Compute midline from detected cones"""
        if len(self.blue_cones) < 3 or len(self.yellow_cones) < 3:
            self.get_logger().warn('Insufficient cones for midline computation')
            return
        
        try:
            # Sort cones by Y coordinate (assuming camera perspective)
            blue_sorted = sorted(self.blue_cones, key=lambda p: p.y, reverse=True)
            yellow_sorted = sorted(self.yellow_cones, key=lambda p: p.y, reverse=True)
            
            # Fit splines to boundaries
            blue_spline = self.fit_boundary_spline(blue_sorted)
            yellow_spline = self.fit_boundary_spline(yellow_sorted)
            
            # Generate midline points
            midline_points = self.generate_midline(blue_spline, yellow_spline)
            
            # Publish midline
            self.publish_midline(midline_points)
            
        except Exception as e:
            self.get_logger().error(f'Error in midline computation: {str(e)}')

    def fit_boundary_spline(self, points):
        """Fit cubic spline to boundary points"""
        if len(points) < 4:
            # Fallback to polynomial fit for few points
            return self.fit_polynomial(points)
        
        # Extract coordinates
        x = [p.x for p in points]
        y = [p.y for p in points]
        
        # Parameterize by arc length
        t = np.linspace(0, 1, len(points))
        
        # Fit cubic spline
        try:
            spline_x = CubicSpline(t, x)
            spline_y = CubicSpline(t, y)
            return (spline_x, spline_y)
        except:
            return self.fit_polynomial(points)

    def fit_polynomial(self, points):
        """Fallback to polynomial fitting"""
        x = [p.x for p in points]
        y = [p.y for p in points]
        
        # Fit 2nd order polynomial
        coeffs = np.polyfit(y, x, 2)  # x as function of y
        poly = np.poly1d(coeffs)
        return poly

    def generate_midline(self, blue_boundary, yellow_boundary):
        """Generate midline points between boundaries"""
        midline_points = []
        
        # Sample points along the track
        sample_points = 20
        y_range = np.linspace(0, 1, sample_points)
        
        for t in y_range:
            try:
                if isinstance(blue_boundary, tuple):  # Spline
                    blue_x = blue_boundary[0](t)
                    blue_y = blue_boundary[1](t)
                else:  # Polynomial
                    blue_y = t * 480  # Assuming image height
                    blue_x = blue_boundary(t)
                
                if isinstance(yellow_boundary, tuple):  # Spline
                    yellow_x = yellow_boundary[0](t)
                    yellow_y = yellow_boundary[1](t)
                else:  # Polynomial
                    yellow_y = t * 480
                    yellow_x = yellow_boundary(t)
                
                # Compute midpoint
                mid_x = (blue_x + yellow_x) / 2
                mid_y = (blue_y + yellow_y) / 2
                
                point = Point2D()
                point.x = mid_x
                point.y = mid_y
                midline_points.append(point)
                
            except Exception as e:
                continue
        
        return midline_points

    def publish_midline(self, midline_points):
        """Publish computed midline"""
        if len(midline_points) == 0:
            return
            
        path_msg = Path()
        path_msg.header = Header()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'camera'
        
        path_msg.points = midline_points
        self.midline_pub.publish(path_msg)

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