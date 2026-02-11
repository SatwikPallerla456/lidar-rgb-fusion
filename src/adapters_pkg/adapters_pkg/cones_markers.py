#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, PoseArray
from std_msgs.msg import ColorRGBA

# bristol_msgs/msg/ConeArrayWithCovariance is assumed available in your workspace
from bristol_msgs.msg import ConeArrayWithCovariance

def rgba(r, g, b, a=1.0):
    return ColorRGBA(r=r, g=g, b=b, a=a)

COLOR_BLUE    = rgba(0.00, 0.447, 0.698, 1.0)
COLOR_YELLOW  = rgba(0.941, 0.894, 0.259, 1.0)
COLOR_ORANGE  = rgba(0.902, 0.624, 0.00, 1.0)
COLOR_BO      = rgba(0.835, 0.341, 0.00, 1.0)  # big orange; a bit deeper
COLOR_UNKNOWN = rgba(0.60, 0.60, 0.60, 0.7)  # grey

class ConesMarkers(Node):
    def __init__(self):
        super().__init__('cones_markers')

        # Parameters (frame + sizes)
        self.declare_parameter('frame_id', 'Cam_F')
        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value

        self.declare_parameter('cone_scale', 0.40)      # meters (sphere diameter)
        self.declare_parameter('big_cone_scale', 0.50)  # meters
        self.declare_parameter('pose_scale', 0.25)      # meters

        cone_scale      = float(self.get_parameter('cone_scale').value)
        big_cone_scale  = float(self.get_parameter('big_cone_scale').value)
        pose_scale      = float(self.get_parameter('pose_scale').value)

        # QoS: RELIABLE everywhere; publishers are TRANSIENT_LOCAL so RViz can latch
        qos_sub = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        qos_pub = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,  # <<< important for RViz
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Publishers (MarkerArray)
        self.pub_cam   = self.create_publisher(MarkerArray, 'viz/camera_cones', qos_pub)
        self.pub_fused = self.create_publisher(MarkerArray, 'viz/fused_cones', qos_pub)
        self.pub_poses = self.create_publisher(MarkerArray, 'viz/poses', qos_pub)

        # Subscribers
        self.sub_cam   = self.create_subscription(ConeArrayWithCovariance,
                                                  '/camera_cones_coloured',
                                                  self.on_camera_cones,
                                                  qos_sub)
        self.sub_fused = self.create_subscription(ConeArrayWithCovariance,
                                                  '/fused/cones',
                                                  self.on_fused_cones,
                                                  qos_sub)
        self.sub_poses = self.create_subscription(PoseArray,
                                                  '/cones/poses',
                                                  self.on_poses,
                                                  qos_sub)

        # Store scales
        self._cone_scale     = cone_scale
        self._big_cone_scale = big_cone_scale
        self._pose_scale     = pose_scale

        self.get_logger().info("[cones_markers] Publishing MarkerArray to /viz/camera_cones, /viz/fused_cones, /viz/poses (RELIABLE, TRANSIENT_LOCAL). Frame: %s" % self.frame_id)

    # -------- Helpers --------
    def _mk(self, ns: str, mid: int, p: Point, color: ColorRGBA, scale: float) -> Marker:
        m = Marker()
        m.header.frame_id = self.frame_id
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = ns
        m.id = mid
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position = p
        m.pose.orientation.w = 1.0
        m.scale.x = scale
        m.scale.y = scale
        m.scale.z = scale
        m.color = color
        m.lifetime = rclpy.duration.Duration(seconds=0.0).to_msg()  # forever (with TRANSIENT_LOCAL this latches)
        return m

    def _mk_array_from_cones(self, msg: ConeArrayWithCovariance, ns: str) -> MarkerArray:
        out = MarkerArray()
        mid = 0

        # blue
        for c in msg.blue_cones:
            out.markers.append(self._mk(ns, mid, c.point, COLOR_BLUE, self._cone_scale)); mid += 1
        # yellow
        for c in msg.yellow_cones:
            out.markers.append(self._mk(ns, mid, c.point, COLOR_YELLOW, self._cone_scale)); mid += 1
        # orange (small)
        for c in msg.orange_cones:
            out.markers.append(self._mk(ns, mid, c.point, COLOR_ORANGE, self._cone_scale)); mid += 1
        # big orange
        for c in msg.big_orange_cones:
            out.markers.append(self._mk(ns, mid, c.point, COLOR_BO, self._big_cone_scale)); mid += 1
        # unknown
        for c in msg.unknown_color_cones:
            out.markers.append(self._mk(ns, mid, c.point, COLOR_UNKNOWN, self._cone_scale)); mid += 1

        # also publish a DELETEALL to clear old ids beyond current mid (keeps RViz tidy)
        delete_all = Marker()
        delete_all.header.frame_id = self.frame_id
        delete_all.header.stamp = self.get_clock().now().to_msg()
        delete_all.action = Marker.DELETEALL
        out.markers.insert(0, delete_all)

        return out

    def _mk_array_from_poses(self, msg: PoseArray, ns: str) -> MarkerArray:
        out = MarkerArray()
        mid = 0

        delete_all = Marker()
        delete_all.header.frame_id = self.frame_id
        delete_all.header.stamp = self.get_clock().now().to_msg()
        delete_all.action = Marker.DELETEALL
        out.markers.append(delete_all)

        for pose in msg.poses:
            p = Point(x=pose.position.x, y=pose.position.y, z=pose.position.z)
            out.markers.append(self._mk(ns, mid, p, rgba(1.0, 1.0, 1.0, 0.9), self._pose_scale))
            mid += 1
        return out

    # -------- Callbacks --------
    def on_camera_cones(self, msg: ConeArrayWithCovariance):
        arr = self._mk_array_from_cones(msg, ns='camera')
        self.pub_cam.publish(arr)

    def on_fused_cones(self, msg: ConeArrayWithCovariance):
        arr = self._mk_array_from_cones(msg, ns='fused')
        self.pub_fused.publish(arr)

    def on_poses(self, msg: PoseArray):
        arr = self._mk_array_from_poses(msg, ns='poses')
        self.pub_poses.publish(arr)


def main():
    rclpy.init()
    node = ConesMarkers()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
