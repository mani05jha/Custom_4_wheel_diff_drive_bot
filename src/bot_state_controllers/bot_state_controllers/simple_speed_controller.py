import rclpy
import math
import numpy as np
from rclpy.node import Node
from rclpy.time import Time
from rclpy.constants import S_TO_NS
from tf2_ros.transform_broadcaster import TransformBroadcaster
from tf_transformations import quaternion_from_euler
from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry


class SimpleSpeedController(Node):
    def __init__(self):
        super().__init__("simple_speed_controller")
        self.declare_parameter("wheel_radius", 0.05)
        self.declare_parameter("wheel_seperation", 0.36)

        self.wheel_radius_ = (
            self.get_parameter("wheel_radius").get_parameter_value().double_value
        )
        self.wheel_seperation_ = (
            self.get_parameter("wheel_seperation").get_parameter_value().double_value
        )

        self.get_logger().info(f"Using wheel radius {self.wheel_radius_}")
        self.get_logger().info(f"Using wheel seperation {self.wheel_seperation_}")

        self.wheel_cmd_pub_ = self.create_publisher(
            Float64MultiArray, "/simple_velocity_controller/commands", 10
        )
        self.vel_sub_ = self.create_subscription(
            TwistStamped, "/bot_controller/cmd_vel", self.velCallback, 10
        )
        self.vel_pub_ = self.create_publisher(
            TwistStamped, "/bot_controller/cmd_vel_out", 10
        )
        self.joint_state_sub_ = self.create_subscription(
            JointState, "/joint_states", self.jointCallback, 10
        )
        self.odom_pub_ = self.create_publisher(Odometry, "/bot_controller/odom", 10)

        self.speed_conversion_ = np.linalg.inv(
            np.array(
                [
                    [self.wheel_radius_ / 2.0, self.wheel_radius_ / 2.0],
                    [
                        self.wheel_radius_ / self.wheel_seperation_,
                        -self.wheel_radius_ / self.wheel_seperation_,
                    ],
                ]
            )
        )

        self.get_logger().info(f"The conversion matrix is {self.speed_conversion_}")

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

    def velCallback(self, msg):
        robot_speed = np.array([[msg.twist.linear.x], [msg.twist.angular.z]])
        wheel_speed = np.matmul(self.speed_conversion_, robot_speed)
        wheel_speed_msg = Float64MultiArray()
        wheel_speed_msg.data = [
            wheel_speed[1, 0],
            wheel_speed[1, 0],
            wheel_speed[0, 0],
            wheel_speed[0, 0],
        ]
        self.wheel_cmd_pub_.publish(wheel_speed_msg)

    def jointCallback(self, msg):
        try:
            dp_left_back = msg.position[0] - self.left_back_wheel_prev_pos_
            dp_left_front = msg.position[1] - self.left_front_wheel_prev_pos_
            dp_right_back = msg.position[2] - self.right_back_wheel_prev_pos_
            dp_right_front = msg.position[3] - self.right_front_wheel_prev_pos_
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

            fi_left = (fi_left_back + fi_left_front) / 2
            fi_right = (fi_right_back + fi_right_front) / 2

            linear = (fi_right + fi_left) * self.wheel_radius_ / 2
            angular = (fi_right - fi_left) * self.wheel_radius_ / self.wheel_seperation_

            vel_pub_data = TwistStamped()
            vel_pub_data.twist.linear.x = linear
            vel_pub_data.twist.angular.z = angular

            self.vel_pub_.publish(vel_pub_data)

            d_s = (
                (
                    ((dp_right_back + dp_right_front) / 2.0)
                    + ((dp_left_back + dp_left_front) / 2.0)
                )
                * self.wheel_radius_
                / 2.0
            )
            d_theta = (
                (
                    ((dp_right_back + dp_right_front) / 2.0)
                    - ((dp_left_back + dp_left_front) / 2.0)
                )
                * self.wheel_radius_
                / self.wheel_seperation_
            )
            self.theta_ += d_theta
            self.x_ += d_s * math.cos(self.theta_)
            self.y_ += d_s * math.sin(self.theta_)

            q = quaternion_from_euler(0, 0, self.theta_)
            odom_msg = Odometry()
            odom_msg.header.stamp = self.get_clock().now().to_msg()
            odom_msg.header.frame_id = "odom"
            odom_msg.child_frame_id = "base_footprint"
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
            self.odom_tf_stamped_.child_frame_id = "base_footprint"
            self.odom_tf_stamped_.transform.translation.x = self.x_
            self.odom_tf_stamped_.transform.translation.y = self.y_
            self.odom_tf_stamped_.transform.translation.z = 0.0
            self.odom_tf_stamped_.transform.rotation.x = q[0]
            self.odom_tf_stamped_.transform.rotation.y = q[1]
            self.odom_tf_stamped_.transform.rotation.z = q[2]
            self.odom_tf_stamped_.transform.rotation.w = q[3]

            self.odom_tf_broadcaster_.sendTransform(self.odom_tf_stamped_)

        except:
            pass


def main(args=None):
    rclpy.init()
    ssc = SimpleSpeedController()
    rclpy.spin(ssc)
    ssc.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
