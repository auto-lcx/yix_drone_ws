#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped, Vector3, Quaternion
import tf2_ros
import tf2_geometry_msgs
from tf2_ros import TransformException
import numpy as np

class ArucoGlobalPose(Node):
    def __init__(self):
        super().__init__('aruco_global_pose')

        self.map_to_marker = TransformStamped()
        self.map_to_marker.header.frame_id = 'map'
        self.map_to_marker.child_frame_id = 'marker_frame_1'
        self.map_to_marker.transform.translation.x = 0.0   
        self.map_to_marker.transform.translation.y = 0.0   
        self.map_to_marker.transform.translation.z = 0.0   
        self.map_to_marker.transform.rotation.w = 1.0      
        ##？？？？
        self.tf_buffer = tf2_ros.Buffer()
        #必须赋值给变量
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # 订阅 /aruco_single/pose
        self.pose_sub = self.create_subscription(
            PoseStamped,
            '/aruco_single/pose',
            self.pose_callback,
            10
        )

        # 发布视觉位姿给飞控
        self.vision_pub = self.create_publisher(PoseStamped, '/mavros/vision_pose/pose', 10)

        self.get_logger().info('二维码里程计已经启动！')
    
    def pose_callback(self, msg):
        now = self.get_clock().now()

        try:
            # ========== 步骤2：从 /aruco_single/pose 构建 T_camera_marker ==========
            T_camera_marker = TransformStamped()
            T_camera_marker.header.stamp = msg.header.stamp
            T_camera_marker.header.frame_id = msg.header.frame_id   
            T_camera_marker.child_frame_id = 'marker_frame_1'
            trans = Vector3()
            trans.x = msg.pose.position.x
            trans.y = msg.pose.position.y
            trans.z = msg.pose.position.z
            T_camera_marker.transform.translation = trans
            T_camera_marker.transform.rotation = msg.pose.orientation

            # ========== 步骤3：取逆得到 T_marker_camera ==========
            T_marker_camera = self.inverse_transform(T_camera_marker)

            # ========== 步骤4：计算 base_link 在 map 系下的位姿 ==========
            # 构建 base_link 原点 (Pose)
            p_base_pose = PoseStamped()
            p_base_pose.header.frame_id = 'base_link'
            p_base_pose.header.stamp = now.to_msg()
            p_base_pose.pose.orientation.w = 1.0
            #p_camera是机体坐标系下base_link的坐标
            p_camera = self.tf_buffer.transform(p_base_pose, 'downward_camera_link',
                                                    timeout=rclpy.duration.Duration(seconds=0.1))
            #p_maker是marker坐标系下base_link的坐标
            p_marker_pose = tf2_geometry_msgs.do_transform_pose(p_camera.pose, T_marker_camera)
            p_marker = PoseStamped()
            p_marker.header = p_camera.header
            p_marker.pose = p_marker_pose
            p_marker.header.frame_id = 'marker_frame_1' 

            #p_map是marker坐标系下base_link的坐标
            p_map_pose = tf2_geometry_msgs.do_transform_pose(p_marker.pose, self.map_to_marker)
            p_map = PoseStamped()
            p_map.header.stamp = now.to_msg()
            p_map.header.frame_id = 'map'
            p_map.pose = p_map_pose

            # ========== 步骤5：发布结果 ==========
            # 发布 TF map -> base_link
            tf_msg = TransformStamped()
            tf_msg.header.stamp = now.to_msg()
            tf_msg.header.frame_id = 'map'
            tf_msg.child_frame_id = 'base_link'
            # 将 Point 转换为 Vector3
            trans = Vector3()
            trans.x = p_map.pose.position.x
            trans.y = p_map.pose.position.y
            trans.z = p_map.pose.position.z
            tf_msg.transform.translation = trans
            tf_msg.transform.rotation = p_map.pose.orientation
            self.tf_broadcaster.sendTransform(tf_msg)

            # 发布视觉位姿到飞控
            pose_msg = PoseStamped()
            pose_msg.header.stamp = now.to_msg()
            pose_msg.header.frame_id = 'map'
            pose_msg.pose = p_map.pose
            self.vision_pub.publish(pose_msg)

            self.get_logger().info(
                f'Published map->base_link: x={p_map.pose.position.x:.2f}, '
                f'y={p_map.pose.position.y:.2f}, z={p_map.pose.position.z:.2f}',
                throttle_duration_sec=1
            )
        except TransformException as e:
            self.get_logger().warn(f'TF transform failed: {e}', throttle_duration_sec=5)

    def inverse_transform(self, transform):
        """返回 TransformStamped 的逆变换"""
        from scipy.spatial.transform import Rotation as R

        t = transform.transform.translation
        q = transform.transform.rotation
        T = np.eye(4)
        T[:3, 3] = [t.x, t.y, t.z]
        r = R.from_quat([q.x, q.y, q.z, q.w])
        T[:3, :3] = r.as_matrix()
        T_inv = np.linalg.inv(T)

        inv = TransformStamped()
        inv.header.frame_id = transform.child_frame_id
        inv.child_frame_id = transform.header.frame_id
        inv.transform.translation.x = T_inv[0, 3]
        inv.transform.translation.y = T_inv[1, 3]
        inv.transform.translation.z = T_inv[2, 3]
        r_inv = R.from_matrix(T_inv[:3, :3])
        q_inv = r_inv.as_quat()
        inv.transform.rotation.x = q_inv[0]
        inv.transform.rotation.y = q_inv[1]
        inv.transform.rotation.z = q_inv[2]
        inv.transform.rotation.w = q_inv[3]
        return inv


def main(args=None):
    rclpy.init(args=args)
    node = ArucoGlobalPose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()