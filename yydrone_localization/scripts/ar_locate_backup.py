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

        # 需要用户根据实际标定填写：ArUco标记在 map 系下的固定位姿
        self.map_to_marker = TransformStamped()
        self.map_to_marker.header.frame_id = 'map'
        self.map_to_marker.child_frame_id = 'marker_frame_1'
        self.map_to_marker.transform.translation.x = 0.0   # 替换为真实 x
        self.map_to_marker.transform.translation.y = 0.0   # 替换为真实 y
        self.map_to_marker.transform.translation.z = 0.0   # 替换为真实 z
        self.map_to_marker.transform.rotation.w = 1.0      # 无旋转

        self.tf_buffer = tf2_ros.Buffer()
        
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
            # ========== 步骤1：获取 base_link 到 downward_camera_link 的变换 ==========(可优化)
            try:
                trans_cam_to_base = self.tf_buffer.lookup_transform(
                    'downward_camera_link',   # target
                    'base_link',               # source
                    now,
                    timeout=rclpy.duration.Duration(seconds=0.1)
                )
                # 返回的是 downward_camera_link -> base_link，取逆得到 base_link -> downward_camera_link
                T_base_camera = self.inverse_transform(trans_cam_to_base)
                got_tf = True
            except TransformException:
                self.get_logger().warn('base_link -> downward_camera_link 不在 TF 树中，使用手动定义的静态变换。请检查 SDF 关节定义。', throttle_duration_sec=5)
                # 手动定义 base_link -> downward_camera_link 的变换（从 SDF 中的 <pose> 获得）
                T_base_camera = TransformStamped()
                T_base_camera.header.frame_id = 'base_link'
                T_base_camera.child_frame_id = 'downward_camera_link'
                # 平移 (0, 0, -0.04)
                trans = Vector3()
                trans.x = 0.0
                trans.y = 0.0
                trans.z = -0.04
                T_base_camera.transform.translation = trans
                # 旋转：绕 y 轴转 90度 (从朝前变成朝下)，四元数 (0, 0.7071, 0, 0.7071)
                quat = Quaternion()
                quat.x = 0.0
                quat.y = 0.7071068
                quat.z = 0.0
                quat.w = 0.7071068
                T_base_camera.transform.rotation = quat
                got_tf = False

            # ========== 步骤2：从 /aruco_single/pose 构建 T_camera_marker ==========
            T_camera_marker = TransformStamped()
            T_camera_marker.header.stamp = msg.header.stamp
            T_camera_marker.header.frame_id = msg.header.frame_id   # 应为 downward_camera_link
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

            # base_link -> camera
            if got_tf:
                # 从 TF 树直接变换得到 PoseStamped
                p_camera = self.tf_buffer.transform(p_base_pose, 'downward_camera_link',
                                                    timeout=rclpy.duration.Duration(seconds=0.1))
            else:
                # 手动应用 T_base_camera
                p_camera_pose = tf2_geometry_msgs.do_transform_pose(p_base_pose.pose, T_base_camera)
                p_camera = PoseStamped()
                p_camera.header = p_base_pose.header
                p_camera.pose = p_camera_pose
                # 手动设置目标坐标系（do_transform_pose 不会改变 frame_id）
                p_camera.header.frame_id = 'downward_camera_link'

            # camera -> marker （手动应用 T_marker_camera）
            p_marker_pose = tf2_geometry_msgs.do_transform_pose(p_camera.pose, T_marker_camera)
            p_marker = PoseStamped()
            p_marker.header = p_camera.header
            p_marker.pose = p_marker_pose
            p_marker.header.frame_id = 'marker_frame_1'  # 手动设置

            # marker -> map （手动应用 map_to_marker）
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
        except Exception as e:
            self.get_logger().error(f'Unexpected error: {e}', throttle_duration_sec=5)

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