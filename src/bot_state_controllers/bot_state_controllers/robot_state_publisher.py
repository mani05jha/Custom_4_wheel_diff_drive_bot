import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from urdf_parser_py.urdf import URDF
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from tf_transformations import quaternion_from_euler
from sensor_msgs.msg import JointState

class RobotStatePublisher(Node):
    def __init__(self):
        super().__init__("robot_state_publisher_custom")

        self.declare_parameter("robot_description", "")
        self.robot_description_ = self.get_parameter("robot_description").get_parameter_value().string_value

        self.static_tf_broadcaster_ = StaticTransformBroadcaster(self)
        # self.static_tf_stamped_ = TransformStamped()
        self.dynamic_tf_broadcaster_ = TransformBroadcaster(self)
        self.dynamic_tf_stamped_ = TransformStamped()

        self.robot_description_string_ = String()
        self.robot_description_string_.data = self.robot_description_
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.robot_description_publisher_ = self.create_publisher(String, "/robot_description", qos)
        self.robot_description_publisher_.publish(self.robot_description_string_)

        self.robot_ = URDF.from_xml_string(self.robot_description_)
        self.joint_mapping_ = {}
        for i in self.robot_.joints:
            self.joint_mapping_[i.name] = [i.parent, i.child, i.origin.xyz]
        self.get_logger().info(f"{self.robot_}")
        self.get_logger().info(f"{self.joint_mapping_}")        

        # for joint in self.robot_.joints:
        #     if joint.type == "fixed":
        #         self.static_tf_stamped_.header.stamp = self.get_clock().now().to_msg()
        #         self.static_tf_stamped_.header.frame_id = joint.parent
        #         self.static_tf_stamped_.child_frame_id = joint.child
        #         self.static_tf_stamped_.transform.translation.x = joint.origin.xyz[0]
        #         self.static_tf_stamped_.transform.translation.y = joint.origin.xyz[1]
        #         self.static_tf_stamped_.transform.translation.z = joint.origin.xyz[2]
        #         q = quaternion_from_euler(joint.origin.rpy[0], joint.origin.rpy[1], joint.origin.rpy[2])
        #         self.static_tf_stamped_.transform.rotation.x = q[0]
        #         self.static_tf_stamped_.transform.rotation.y = q[1]
        #         self.static_tf_stamped_.transform.rotation.z = q[2]
        #         self.static_tf_stamped_.transform.rotation.w = q[3]

        #         self.static_tf_broadcaster_.sendTransform(self.static_tf_stamped_)
        #         self.get_logger().info(f"Publishing Static Transform b/w {joint.parent} and {joint.child}")

        static_transforms = []

        for joint in self.robot_.joints:
            if joint.type == "fixed":
                tf_msg = TransformStamped()

                tf_msg.header.stamp = self.get_clock().now().to_msg()
                tf_msg.header.frame_id = joint.parent
                tf_msg.child_frame_id = joint.child

                tf_msg.transform.translation.x = joint.origin.xyz[0]
                tf_msg.transform.translation.y = joint.origin.xyz[1]
                tf_msg.transform.translation.z = joint.origin.xyz[2]

                q = quaternion_from_euler(*joint.origin.rpy)

                tf_msg.transform.rotation.x = q[0]
                tf_msg.transform.rotation.y = q[1]
                tf_msg.transform.rotation.z = q[2]
                tf_msg.transform.rotation.w = q[3]

                static_transforms.append(tf_msg)
        self.static_tf_broadcaster_.sendTransform(static_transforms)

        self.joint_states_subscriber_ = self.create_subscription(JointState, "/joint_states", self.joint_states_callback, 10)

    def joint_states_callback(self, msg):
        joint_states = msg
        for i in range(0, len(joint_states.name)):
            parent_link = self.joint_mapping_[joint_states.name[i]][0]
            child_link = self.joint_mapping_[joint_states.name[i]][1]
            x = self.joint_mapping_[joint_states.name[i]][2][0]
            y = self.joint_mapping_[joint_states.name[i]][2][1]
            z = self.joint_mapping_[joint_states.name[i]][2][2]
            self.dynamic_tf_stamped_.header.stamp = self.get_clock().now().to_msg()
            self.dynamic_tf_stamped_.header.frame_id = parent_link
            self.dynamic_tf_stamped_.child_frame_id = child_link
            self.dynamic_tf_stamped_.transform.translation.x = x
            self.dynamic_tf_stamped_.transform.translation.y = y
            self.dynamic_tf_stamped_.transform.translation.z = z
            q = quaternion_from_euler(0.0, joint_states.position[i], 0.0)
            self.dynamic_tf_stamped_.transform.rotation.x = q[0]
            self.dynamic_tf_stamped_.transform.rotation.y = q[1]
            self.dynamic_tf_stamped_.transform.rotation.z = q[2]
            self.dynamic_tf_stamped_.transform.rotation.w = q[3]

            self.dynamic_tf_broadcaster_.sendTransform(self.dynamic_tf_stamped_)
            # self.get_logger().info(f"Pubished Dynamic Tranform b/w {joint_states.header.frame_id} and {joint_states.name[i]}")

def main(args=None):
    rclpy.init()
    rsp = RobotStatePublisher()
    rclpy.spin(rsp)
    rsp.destroy_node()
    rclpy.shutdown()
    

if __name__ == "__main__":
    main()