#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

class KalmanFilter(Node):
    def __init__(self):
        super().__init__("kalman_filter")

        self.odom_noisy_sub_ = self.create_subscription(Odometry, "/bot_controller/odom_noisy", self.odomCallback, 10)
        self.odom_ekf_pub_ = self.create_publisher(Odometry, "/bot_controller/odom_kf", 10)
        self.imu_sub_ = self.create_subscription(Imu, "/bot_controller/imu_out", self.imuCallback, 10)

        self.current_ang_vel_ = 0.0 #Initial Estimate of current angular velocity
        self.current_ang_vel_variance_ = 1000.0 #Initial uncertainity on current angular velocity (higher value lower confidence)

        self.const_odom_motion_variance_ = 4.0 #uncertainity on Odom's angular velocity value (higher value lower confidence)
        self.const_imu_measurement_variance_ = 0.5 #uncertainity on Imu's angular velocity value (lower value higher confidence)

        self.data_imu_angular_z_ = 0.0 #Store Imu's angular velocity

        self.data_odom_last_angular_z_ = 0.0 #Store Odom's last angular velocity
        self.data_odom_motion_ = 0.0 #Odom motion (current - last)

        self.is_first_odom_ = True #Only one time use, do not implement Kalman filter if this is true

        self.kalman_odom_ = Odometry()

    def odomCallback(self, odom):
        self.kalman_odom_ = odom

        if self.is_first_odom_:
            self.data_odom_last_angular_z_ = odom.twist.twist.angular.z
            self.is_first_odom_ = False
            self.current_ang_vel_ = odom.twist.twist.angular.z
            return
        
        self.data_odom_motion_ = odom.twist.twist.angular.z - self.data_odom_last_angular_z_

        self.statePredict()
        self.measurementUpdate()

        self.data_odom_last_angular_z_ = odom.twist.twist.angular.z

        self.kalman_odom_.header.stamp = self.get_clock().now().to_msg()
        self.kalman_odom_.header.frame_id = "odom"
        self.kalman_odom_.child_frame_id = "base_footprint_kf"
        self.kalman_odom_.twist.twist.angular.z = self.current_ang_vel_
        self.odom_ekf_pub_.publish(self.kalman_odom_)

    def imuCallback(self, imu):
        self.data_imu_angular_z_ = imu.angular_velocity.z

    def statePredict(self):
        self.current_ang_vel_ = self.current_ang_vel_ + self.data_odom_motion_
        self.current_ang_vel_variance_ = self.current_ang_vel_variance_ + self.const_odom_motion_variance_

    def measurementUpdate(self):
        self.current_ang_vel_ = ((self.const_imu_measurement_variance_ * self.current_ang_vel_) + (self.current_ang_vel_variance_ * self.data_imu_angular_z_)) / (self.current_ang_vel_variance_ + self.const_imu_measurement_variance_)
        self.current_ang_vel_variance_ = (self.current_ang_vel_variance_ * self.const_imu_measurement_variance_) / (self.current_ang_vel_variance_ + self.const_imu_measurement_variance_)


def main(args=None):
    rclpy.init()
    kalman_filter = KalmanFilter()
    rclpy.spin(kalman_filter)
    kalman_filter.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()