#!/usr/bin/env python3
# Convert bristol_msgs/ConeArrayWithCovariance to geometry_msgs/PoseArray for projection/colorizing.
# QoS: RELIABLE.

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Header
from geometry_msgs.msg import PoseArray, Pose
from bristol_msgs.msg import ConeArrayWithCovariance

def qos_reliable(depth: int = 10) -> QoSProfile:
    return QoSProfile(depth=depth, reliability=QoSReliabilityPolicy.RELIABLE)

class ConesToPoseArray(Node):
    def __init__(self):
        super().__init__('cones_to_posearray')
        self.declare_parameter('input_topic', '/carmaker/Pandar40p/cone_detections')
        self.declare_parameter('output_topic', '/cones/poses')
        self.declare_parameter('override_frame', 'Cam_F')
        self.declare_parameter('log_every_n_msgs', 20)

        gp = lambda k: self.get_parameter(k).value
        self.input_topic = gp('input_topic')
        self.output_topic = gp('output_topic')
        self.override_frame = gp('override_frame')
        self.log_every_n = int(gp('log_every_n_msgs'))

        self.sub = self.create_subscription(
            ConeArrayWithCovariance, self.input_topic, self.cb, qos_reliable(50))
        self.pub = self.create_publisher(PoseArray, self.output_topic, qos_reliable(10))
        self.msg_count = 0

        self.get_logger().info(
            f"[cones_to_posearray] {self.input_topic} → {self.output_topic} (RELIABLE) frame='{self.override_frame}'")

    def cb(self, msg: ConeArrayWithCovariance):
        pa = PoseArray()
        pa.header = Header()
        pa.header.stamp = msg.header.stamp
        pa.header.frame_id = self.override_frame or msg.header.frame_id or 'Cam_F'

        def add(points):
            for c in points:
                p = Pose()
                p.position.x = float(c.point.x)
                p.position.y = float(c.point.y)
                p.position.z = float(c.point.z)
                pa.poses.append(p)

        add(msg.blue_cones)
        add(msg.yellow_cones)
        add(msg.orange_cones)
        add(msg.big_orange_cones)
        add(msg.unknown_color_cones)

        self.pub.publish(pa)
        self.msg_count += 1
        if self.msg_count % max(1, self.log_every_n) == 0:
            self.get_logger().info(f"Republished PoseArray: {len(pa.poses)} cones  frame='{pa.header.frame_id}'")

def main():
    rclpy.init()
    node = ConesToPoseArray()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__':
    main()
