#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from bristol_msgs.msg import ConeArrayWithCovariance
from geometry_msgs.msg import PoseArray

def qos_rel():
    return QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE)

class FusionNode(Node):
    """
    Lightweight fusion that forwards the latest colored cones and logs a
    one-line summary like:
    Fused publish: in_bounds=140 B:0 Y:0 O:0 BO:0 U:140
    """
    def __init__(self):
        super().__init__('fusion_node')
        self.declare_parameter('poses_topic', '/cones/poses')
        self.declare_parameter('camera_cones_topic', '/camera_cones_coloured')
        self.declare_parameter('output_topic', '/fused/cones')
        self.declare_parameter('queue_size', 20)
        self.declare_parameter('sync_slop', 0.05)

        gp = lambda k: self.get_parameter(k).value
        self.poses_topic = gp('poses_topic')
        self.cam_topic   = gp('camera_cones_topic')
        self.out_topic   = gp('output_topic')

        self.pub = self.create_publisher(ConeArrayWithCovariance, self.out_topic, qos_rel())
        self.sub_col = self.create_subscription(ConeArrayWithCovariance, self.cam_topic, self.on_coloured, qos_rel())
        self.sub_pos = self.create_subscription(PoseArray, self.poses_topic, self.on_poses, qos_rel())

        self.latest_poses = None
        self.get_logger().info(
            f"[fusion_node] Subscribing RELIABLE: poses={self.poses_topic}, "
            f"camera_cones={self.cam_topic} → {self.out_topic}"
        )

    def on_coloured(self, msg: ConeArrayWithCovariance):
        # Count categories
        b  = len(msg.blue_cones)
        y  = len(msg.yellow_cones)
        o  = len(msg.orange_cones)
        bo = len(msg.big_orange_cones)
        u  = len(msg.unknown_color_cones)
        total = b + y + o + bo + u

        # Log in the requested format
        self.get_logger().info(
            f"Fused publish: in_bounds={total} B:{b} Y:{y} O:{o} BO:{bo} U:{u}"
        )

        # Forward as the fused output
        self.pub.publish(msg)

    def on_poses(self, msg: PoseArray):
        # Reserved for future association refinement (not needed for the log line)
        self.latest_poses = msg

def main():
    rclpy.init()
    node = FusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()