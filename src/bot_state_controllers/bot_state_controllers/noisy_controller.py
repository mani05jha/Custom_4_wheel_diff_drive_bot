import rclpy
import math
import numpy as np
from rclpy.node import Node
from rclpy.time import Time
from rclpy.constants import S_TO_NS
from tf2_ros.transform_broadcaster import TransformBroadcaster
from tf_transformations import quaternion_from_euler
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry

class NoisyController(Node):
    def __init__(self):
        super().__init__("noisy_controller")
        self.declare_parameter("wheel_radius", 0.05)
        self.declare_parameter("wheel_seperation", 0.36)

        self.wheel_radius_noisy_ = self.get_parameter("wheel_radius").get_parameter_value().double_value + 0.0075
        self.wheel_seperation_noisy_ = self.get_parameter("wheel_seperation").get_parameter_value().double_value + 0.043

        self.get_logger().info(f"Using wheel radius {self.wheel_radius_noisy_}")
        self.get_logger().info(f"Using wheel seperation {self.wheel_seperation_noisy_}")

        self.joint_state_sub_ = self.create_subscription(JointState, "/joint_states", self.jointCallback, 10)
        self.odom_pub_ = self.create_publisher(Odometry, "/bot_controller/odom_noisy", 10)

        self.left_back_wheel_prev_pos_ = 0.0
        self.left_front_wheel_prev_pos_ = 0.0
        self.right_back_wheel_prev_pos_ = 0.0
        self.right_front_wheel_prev_pos_ = 0.0
        self.prev_time_ = self.get_clock().now()

        self.x_ = 0.0
        self.y_ = 0.0
        self.theta_ = 0.0

        self.odom_tf_stamped_ = TransformStamped()
        self.odom_tf_broadcaster_ = TransformBroadcaster(self)

    def jointCallback(self, msg):
        wheel_encoder_left_back = msg.position[0] + np.random.normal(0, 0.005)
        wheel_encoder_left_front = msg.position[1] + np.random.normal(0, 0.005)
        wheel_encoder_right_back = msg.position[2] + np.random.normal(0, 0.005)
        wheel_encoder_right_front = msg.position[3] + np.random.normal(0, 0.005)

        dp_left_back = wheel_encoder_left_back - self.left_back_wheel_prev_pos_
        dp_left_front = wheel_encoder_left_front - self.left_front_wheel_prev_pos_
        dp_right_back = wheel_encoder_right_back - self.right_back_wheel_prev_pos_
        dp_right_front = wheel_encoder_right_front - self.right_front_wheel_prev_pos_
        dt = Time.from_msg(msg.header.stamp) - self.prev_time_

        self.left_back_wheel_prev_pos_ = msg.position[0]
        self.left_front_wheel_prev_pos_ = msg.position[1]
        self.right_back_wheel_prev_pos_ = msg.position[2]
        self.right_front_wheel_prev_pos_ = msg.position[3]
        self.prev_time_ = Time.from_msg(msg.header.stamp)

        fi_left_back = dp_left_back / (dt.nanoseconds / S_TO_NS)
        fi_left_front = dp_left_front / (dt.nanoseconds / S_TO_NS)
        fi_right_back = dp_right_back / (dt.nanoseconds / S_TO_NS)
        fi_right_front = dp_right_front / (dt.nanoseconds / S_TO_NS)

        fi_left = ( fi_left_back + fi_left_front ) / 2
        fi_right = ( fi_right_back + fi_right_front ) / 2

        linear = (fi_right + fi_left) * self.wheel_radius_noisy_ / 2
        angular = (fi_right - fi_left) * self.wheel_radius_noisy_ / self.wheel_seperation_noisy_

        d_s = (((dp_right_back + dp_right_front) / 2.0) + ((dp_left_back + dp_left_front) / 2.0)) * self.wheel_radius_noisy_ / 2.0
        d_theta = (((dp_right_back + dp_right_front) / 2.0) - ((dp_left_back + dp_left_front) / 2.0)) * self.wheel_radius_noisy_ / self.wheel_seperation_noisy_
        self.theta_ += d_theta
        self.x_ += d_s * math.cos(self.theta_)
        self.y_ += d_s * math.sin(self.theta_)

        q = quaternion_from_euler(0, 0, self.theta_)
        odom_msg = Odometry()
        odom_msg.header.stamp = self.get_clock().now().to_msg()
        odom_msg.header.frame_id = "odom"
        odom_msg.child_frame_id = "base_footprint_noisy"
        odom_msg.pose.pose.position.x = self.x_
        odom_msg.pose.pose.position.y = self.y_
        odom_msg.pose.pose.position.z = 0.0
        odom_msg.pose.pose.orientation.x = q[0]
        odom_msg.pose.pose.orientation.y = q[1]
        odom_msg.pose.pose.orientation.z = q[2]
        odom_msg.pose.pose.orientation.w = q[3]
        odom_msg.twist.twist.linear.x = linear
        odom_msg.twist.twist.angular.z = angular
        self.odom_pub_.publish(odom_msg)

        self.odom_tf_stamped_.header.stamp = self.get_clock().now().to_msg()
        self.odom_tf_stamped_.header.frame_id = "odom"
        self.odom_tf_stamped_.child_frame_id = "base_footprint_noisy"
        self.odom_tf_stamped_.transform.translation.x = self.x_
        self.odom_tf_stamped_.transform.translation.y = self.y_
        self.odom_tf_stamped_.transform.translation.z = 0.0
        self.odom_tf_stamped_.transform.rotation.x = q[0]
        self.odom_tf_stamped_.transform.rotation.y = q[1]
        self.odom_tf_stamped_.transform.rotation.z = q[2]
        self.odom_tf_stamped_.transform.rotation.w = q[3]

        self.odom_tf_broadcaster_.sendTransform(self.odom_tf_stamped_)

def main(args=None):
    rclpy.init()
    nc = NoisyController()
    rclpy.spin(nc)
    nc.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()