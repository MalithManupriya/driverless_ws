#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import Twist, Point
from driverless_msgs.msg import Path
from nav_msgs.msg import Odometry
import math

class PurePursuitController(Node):
    def __init__(self):
        super().__init__('pure_pursuit_controller')
        
        # Parameters
        self.declare_parameter('lookahead_distance', 2.0)
        self.declare_parameter('max_linear_velocity', 1.0)
        self.declare_parameter('max_angular_velocity', 1.0)
        self.declare_parameter('wheelbase', 0.3)
        
        # State
        self.current_path = None
        self.current_pose = None
        
        # Publishers/Subscribers
        self.path_sub = self.create_subscription(
            Path, '/planning/midline', self.path_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # Control timer
        self.create_timer(0.05, self.control_loop)  # 20 Hz
        
        self.get_logger().info('Pure Pursuit Controller initialized')

    def path_callback(self, msg):
        """Store the current path"""
        self.current_path = msg.path
        self.get_logger().info(f'Received path with {len(msg.path)} points')

    def odom_callback(self, msg):
        """Store current robot pose"""
        self.current_pose = msg.pose.pose

    def control_loop(self):
        """Main control loop"""
        if self.current_path is None or self.current_pose is None or len(self.current_path) < 3:
            return
        
        try:
            # Find lookahead point
            lookahead_point = self.find_lookahead_point()
            if lookahead_point is None:
                return
            
            # Calculate control commands
            linear_vel, angular_vel = self.calculate_controls(lookahead_point)
            
            # Publish control command
            self.publish_control(linear_vel, angular_vel)
            
        except Exception as e:
            self.get_logger().error(f'Control error: {str(e)}')

    def find_lookahead_point(self):
        """Find lookahead point on path"""
        lookahead_dist = self.get_parameter('lookahead_distance').value
        
        # Get current position
        current_x = self.current_pose.position.x
        current_y = self.current_pose.position.y
        
        # Find closest point on path
        min_dist = float('inf')
        closest_idx = -1
        
        for i, point in enumerate(self.current_path):
            dist = math.sqrt((point.x - current_x)**2 + (point.y - current_y)**2)
            if dist < min_dist:
                min_dist = dist
                closest_idx = i
        
        if closest_idx == -1:
            return None
        
        # Find point lookahead distance away
        target_idx = closest_idx
        for i in range(closest_idx, len(self.current_path)):
            point = self.current_path[i]
            dist = math.sqrt((point.x - current_x)**2 + (point.y - current_y)**2)
            if dist >= lookahead_dist:
                target_idx = i
                break
        
        # If no point found, use the last point
        if target_idx == closest_idx and len(self.current_path) > closest_idx + 1:
            target_idx = len(self.current_path) - 1
        
        return self.current_path[target_idx]

    def calculate_controls(self, lookahead_point):
        """Calculate linear and angular velocity commands"""
        # Get current pose
        current_x = self.current_pose.position.x
        current_y = self.current_pose.position.y
        
        # Extract orientation from quaternion
        q = self.current_pose.orientation
        yaw = math.atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))
        
        # Calculate lookahead point in vehicle coordinates
        dx = lookahead_point.x - current_x
        dy = lookahead_point.y - current_y
        lookahead_x = dx * math.cos(-yaw) - dy * math.sin(-yaw)
        lookahead_y = dx * math.sin(-yaw) + dy * math.cos(-yaw)
        
        # Pure Pursuit geometry
        L = math.sqrt(lookahead_x**2 + lookahead_y**2)
        if L == 0:
            return 0.0, 0.0
        
        # Calculate curvature
        curvature = 2.0 * lookahead_y / (L**2)
        
        # Convert to steering angle
        wheelbase = self.get_parameter('wheelbase').value
        steering_angle = math.atan(curvature * wheelbase)
        
        # Calculate velocities
        max_linear = self.get_parameter('max_linear_velocity').value
        max_angular = self.get_parameter('max_angular_velocity').value
        
        # Curvature-aware velocity
        linear_vel = max_linear * (1.0 - 0.5 * abs(curvature))
        angular_vel = steering_angle
        
        # Limit angular velocity
        angular_vel = max(-max_angular, min(max_angular, angular_vel))
        
        self.get_logger().info(f'Control: linear={linear_vel:.2f}, angular={angular_vel:.2f}')
        return linear_vel, angular_vel

    def publish_control(self, linear_vel, angular_vel):
        """Publish control command"""
        cmd_vel = Twist()
        cmd_vel.linear.x = linear_vel
        cmd_vel.angular.z = angular_vel
        self.cmd_pub.publish(cmd_vel)

def main():
    rclpy.init()
    node = PurePursuitController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()