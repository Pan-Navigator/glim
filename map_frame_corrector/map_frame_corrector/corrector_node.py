"""
Corrected map->odom TF publisher.

Computes: map -> odom = (glim_map -> base_link) * inv(odom -> base_link)

This removes pitch/Z drift from GLIM's map frame by using the EKF's
corrected odom->base_link transform for gravity alignment, while
preserving GLIM's XY and yaw localization.

Prerequisites:
  - glim's map_frame_id is set to "glim_map" in config_ros.json
  - EKF (e.g. robot_localization) publishes odom -> base_link
"""

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time

import tf2_ros
from geometry_msgs.msg import TransformStamped

import numpy as np
from scipy.spatial.transform import Rotation


def transform_to_matrix(t: TransformStamped) -> np.ndarray:
    """Convert a TransformStamped to a 4x4 homogeneous matrix."""
    tr = t.transform.translation
    rot = t.transform.rotation
    mat = np.eye(4)
    mat[:3, :3] = Rotation.from_quat([rot.x, rot.y, rot.z, rot.w]).as_matrix()
    mat[:3, 3] = [tr.x, tr.y, tr.z]
    return mat


def matrix_to_transform(mat: np.ndarray, stamp, parent_frame: str, child_frame: str) -> TransformStamped:
    """Convert a 4x4 homogeneous matrix to a TransformStamped."""
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = parent_frame
    t.child_frame_id = child_frame

    t.transform.translation.x = float(mat[0, 3])
    t.transform.translation.y = float(mat[1, 3])
    t.transform.translation.z = float(mat[2, 3])

    q = Rotation.from_matrix(mat[:3, :3]).as_quat()
    t.transform.rotation.x = float(q[0])
    t.transform.rotation.y = float(q[1])
    t.transform.rotation.z = float(q[2])
    t.transform.rotation.w = float(q[3])

    return t


class MapFrameCorrectorNode(Node):
    def __init__(self):
        super().__init__('map_frame_corrector')

        self.declare_parameter('glim_map_frame', 'glim_map')
        self.declare_parameter('corrected_map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('rate', 50.0)
        self.declare_parameter('tf_timeout', 0.1)

        self.glim_map_frame = self.get_parameter('glim_map_frame').value
        self.corrected_map_frame = self.get_parameter('corrected_map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        rate = self.get_parameter('rate').value
        self.tf_timeout = Duration(seconds=self.get_parameter('tf_timeout').value)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        self.timer = self.create_timer(1.0 / rate, self.timer_callback)

        self.get_logger().info(
            f'Publishing corrected TF: {self.corrected_map_frame} -> {self.odom_frame} '
            f'using {self.glim_map_frame} (GLIM) and EKF {self.odom_frame} -> {self.base_frame}'
        )

    def timer_callback(self):
        now = Time()

        try:
            glim_map_to_base = self.tf_buffer.lookup_transform(
                self.glim_map_frame, self.base_frame, now, self.tf_timeout
            )
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            return

        try:
            odom_to_base = self.tf_buffer.lookup_transform(
                self.odom_frame, self.base_frame, now, self.tf_timeout
            )
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            return

        # map -> odom = (glim_map -> base_link) * inv(odom -> base_link)
        T_glim_map_base = transform_to_matrix(glim_map_to_base)
        T_odom_base = transform_to_matrix(odom_to_base)
        T_map_odom = T_glim_map_base @ np.linalg.inv(T_odom_base)

        stamp = glim_map_to_base.header.stamp

        corrected_tf = matrix_to_transform(
            T_map_odom, stamp,
            self.corrected_map_frame, self.odom_frame
        )

        self.tf_broadcaster.sendTransform(corrected_tf)


def main(args=None):
    rclpy.init(args=args)
    node = MapFrameCorrectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
