#!/usr/bin/env python3
import cv2
import cv2.aruco as aruco
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL
import time
import atexit

class DroneController(Node):
    def __init__(self, target_ids=[1, 2]):
        """
        :param target_ids: 需要检测的目标 ArUco ID 列表，例如 [1, 2]
        """
        super().__init__('drone_controller')
        self.target_ids = target_ids   # 目标 ID 列表

        # 服务客户端
        self.arming_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')
        # 不再使用 takeoff 服务，改用位置控制
        # self.takeoff_client = self.create_client(CommandTOL, '/mavros/cmd/takeoff')

        # 发布器
        self.raw_pub = self.create_publisher(PositionTarget, '/mavros/setpoint_raw/local', 10)

        # 订阅无人机状态
        self.state_sub = self.create_subscription(State, '/mavros/state', self.state_cb, 10)
        self.current_state = State()

        # 摄像头初始化
        self.cap = None
        self._init_camera()

        self.aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_6X6_50)
        self.aruco_params = aruco.DetectorParameters_create()

        # 等待服务（仅等待 arming 和 set_mode）
        self.get_logger().info('等待 MAVROS 服务...')
        self.wait_for_service(self.set_mode_client, '模式设置')
        self.wait_for_service(self.arming_client, '解锁')
        # self.wait_for_service(self.takeoff_client, '起飞')
        self.get_logger().info('服务已就绪')

        # 速度阶段定义：每个元素为 (vx, vy, duration_seconds)
        self.stages = [
            (0.2,  0.0, 20),   # 阶段1
            (0.0, -0.2, 20),   # 阶段2
            (-0.2, 0.0, 50),   # 阶段3
            (0.0,  0.2, 50),   # 阶段4
            (0.2,  0.0, 50),   # 阶段5
            (0.0, -0.2, 10),   # 阶段6
            (-0.2, 0.0, 30),   # 阶段7
            (0.0, -0.2, 20),   # 阶段8
            (0.2,  0.0, 20),   # 阶段9
            (0.0,  0.2, 10),   # 阶段10
            (-0.2, 0.0, 10),   # 阶段11
        ]

        self.current_stage = 0          # 当前阶段索引
        self.stage_start_time = None    # 当前阶段开始时间
        self.state = 'SEARCH'           # 主状态：SEARCH, PAUSE, LAND
        self.pause_start_time = None    # 悬停开始时间（用于PAUSE状态）
        self.fixed_yaw = 0.0
        self.timer = None

        # 注册退出清理
        atexit.register(self._cleanup)

    def _init_camera(self):
        """初始化摄像头"""
        if self.cap is not None:
            self.cap.release()
        self.cap = cv2.VideoCapture('/dev/video0', cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.get_logger().error("无法打开摄像头")
            return False
        self.get_logger().info("摄像头初始化成功")
        return True

    def _reinit_camera(self):
        """重新初始化摄像头（在读取失败时调用）"""
        self.get_logger().warn("尝试重新初始化摄像头...")
        if self._init_camera():
            self.get_logger().info("摄像头重新初始化成功")
            return True
        else:
            self.get_logger().error("摄像头重新初始化失败")
            return False

    def _cleanup(self):
        """程序退出时清理资源"""
        if self.cap is not None:
            self.cap.release()
            self.get_logger().info("摄像头已释放")
        cv2.destroyAllWindows()

    def wait_for_service(self, client, name):
        while not client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info(f'等待 {name} 服务...')

    def state_cb(self, msg):
        self.current_state = msg

    def set_mode(self, mode):
        req = SetMode.Request()
        req.custom_mode = mode
        future = self.set_mode_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        return future.result() and future.result().mode_sent

    def arm(self, value):
        req = CommandBool.Request()
        req.value = value
        future = self.arming_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        return future.result() and future.result().success

    # 移除原来的 takeoff 方法，改用位置控制起飞
    def takeoff_position(self, altitude=1.0, duration=10.0):
        """
        使用位置控制起飞，发送目标高度（NED 坐标系下 z = -altitude），持续 duration 秒
        :param altitude: 目标高度（米），正值表示向上
        :param duration: 保持目标高度的秒数
        """
        self.get_logger().info(f'使用位置控制起飞，目标高度 {altitude} 米，持续 {duration} 秒')
        start_time = time.time()
        # 发布位置设定点，频率 20 Hz
        while time.time() - start_time < duration:
            self.publish_position(0.0, 0.0, -altitude, yaw=0.0)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(0.05)  # 20 Hz
        self.get_logger().info('位置控制起飞阶段结束')

    def publish_position(self, x, y, z, yaw=0.0):
        """
        发布位置设定点（本地坐标系 NED）
        :param x: 目标位置 x（米，北向）
        :param y: 目标位置 y（米，东向）
        :param z: 目标位置 z（米，向下为正，所以上升为负）
        :param yaw: 偏航角（弧度）
        """
        target = PositionTarget()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = 'map'
        target.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        target.type_mask = (
            PositionTarget.IGNORE_VX | PositionTarget.IGNORE_VY | PositionTarget.IGNORE_VZ |
            PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ |
            PositionTarget.IGNORE_YAW_RATE
        )
        target.position.x = x
        target.position.y = y
        target.position.z = z
        target.yaw = yaw
        self.raw_pub.publish(target)

    def publish_velocity(self, vx, vy):
        """发布速度指令（机体坐标系，NED）"""
        target = PositionTarget()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = 'base_link'
        target.coordinate_frame = PositionTarget.FRAME_BODY_NED
        target.type_mask = (
            PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ |
            PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ |
            PositionTarget.IGNORE_YAW_RATE
        )
        target.velocity.x = vx
        target.velocity.y = vy
        target.velocity.z = 0.0
        target.yaw = self.fixed_yaw
        self.raw_pub.publish(target)

    def start_mission(self):
        """开始执行阶段任务"""
        self.current_stage = 0
        self.stage_start_time = self.get_clock().now()
        self.state = 'SEARCH'
        self.timer = self.create_timer(0.2, self.timer_callback)  # 5 Hz
        self.get_logger().info("开始执行预定义速度阶段")

    def detect_aruco(self):
        """
        检测ArUco，返回状态码和检测到的ID列表
        返回: (status, ids)
        status: 0=无检测, 1=非目标, 2=目标（属于 target_ids）
        """
        if self.cap is None:
            return 0, None

        # 重试读取帧（最多3次）
        for attempt in range(3):
            ret, frame = self.cap.read()
            if ret:
                break
            time.sleep(0.05)
        else:
            self.get_logger().warn("摄像头读取失败，尝试重新初始化")
            if self._reinit_camera():
                ret, frame = self.cap.read()
                if not ret:
                    return 0, None
            else:
                return 0, None

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_params)
        if ids is not None:
            # 检查是否有任一 ID 在目标列表中
            for id_val in ids.flatten():
                if id_val in self.target_ids:
                    return 2, ids.flatten()
            return 1, ids.flatten()
        return 0, None

    def timer_callback(self):
        now = self.get_clock().now()

        if self.state == 'SEARCH':
            # 检查当前阶段是否超时
            elapsed = (now - self.stage_start_time).nanoseconds / 1e9
            vx, vy, duration = self.stages[self.current_stage]
            if elapsed >= duration:
                # 阶段结束，执行检测
                status, _ = self.detect_aruco()
                if status == 2:
                    # 检测到目标，进入悬停
                    self.get_logger().info(f"阶段 {self.current_stage+1} 结束，检测到目标，悬停5秒")
                    self.state = 'PAUSE'
                    self.pause_start_time = now
                    self.publish_velocity(0.0, 0.0)
                else:
                    # 未检测到目标，直接进入下一阶段
                    self.get_logger().info(f"阶段 {self.current_stage+1} 结束，未检测到目标，进入下一阶段")
                    self.next_stage()
                return
            else:
                # 阶段进行中，继续发布当前速度
                self.publish_velocity(vx, vy)

        elif self.state == 'PAUSE':
            # 悬停等待5秒
            elapsed = (now - self.pause_start_time).nanoseconds / 1e9
            if elapsed >= 5.0:
                self.get_logger().info("悬停结束，继续下一阶段")
                self.next_stage()
            else:
                # 持续发布零速度保持悬停
                self.publish_velocity(0.0, 0.0)

        elif self.state == 'LAND':
            pass

    def next_stage(self):
        """切换到下一阶段，如果所有阶段完成则降落"""
        self.current_stage += 1
        if self.current_stage < len(self.stages):
            self.stage_start_time = self.get_clock().now()
            self.state = 'SEARCH'
            vx, vy, _ = self.stages[self.current_stage]
            self.get_logger().info(f"开始阶段 {self.current_stage+1}: vx={vx}, vy={vy}")
        else:
            # 所有阶段完成，开始降落
            self.get_logger().info("所有阶段完成，开始降落")
            self.state = 'LAND'
            if self.set_mode("LAND"):
                self.get_logger().info("降落指令已发送")
            else:
                self.get_logger().error("切换LAND模式失败")
            self.timer.cancel()

def main(args=None):
    rclpy.init(args=args, signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = DroneController(target_ids=[3, 6])   # 修改此处以指定目标 ID

    try:
        # 等待飞控连接
        while rclpy.ok() and not node.current_state.connected:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.get_logger().info('已连接飞控')

        # 切换到 OFFBOARD 模式（PX4）
        if not node.set_mode("OFFBOARD"):
            node.get_logger().error("设置OFFBOARD模式失败")
            return
        node.get_logger().info('已切换至 OFFBOARD 模式')

        # ---------- PX4 特殊要求：解锁前以 10Hz 持续发送零速度指令 5 秒 ----------
        node.get_logger().info('开始以 10Hz 发布零速度指令（持续 5 秒）...')
        start_time = time.time()
        while time.time() - start_time < 5.0:
            node.publish_velocity(0.0, 0.0)   # 仍然发送速度指令，保持 OFFBOARD 活跃
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(0.1)                 # 10Hz
        node.get_logger().info('零速度指令发布完成，准备解锁')

        # 解锁
        if not node.arm(True):
            node.get_logger().error("解锁失败")
            return
        node.get_logger().info("解锁成功")
        time.sleep(2)  # 等待解锁完成

        # 使用位置控制起飞（替代原来的 takeoff 服务）
        node.takeoff_position(altitude=1.0, duration=10.0)

        # 开始执行阶段任务（内部会启动 5Hz 定时器继续发布速度指令）
        node.start_mission()

        # 主循环，保持节点运行直到任务结束
        while rclpy.ok() and node.state != 'LAND':
            rclpy.spin_once(node, timeout_sec=0.1)

        node.get_logger().info("任务结束")

    except KeyboardInterrupt:
        node.get_logger().info("键盘中断，尝试降落...")
        node.set_mode("LAND")
        if node.cap:
            node.cap.release()
        time.sleep(2)
    finally:
        node._cleanup()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()