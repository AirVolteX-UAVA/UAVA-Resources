#!/usr/bin/env python3

import math

import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import ActuatorControl, PositionTarget, State
from mavros_msgs.srv import (
    CommandLong,
    SetMode,
    SetModeRequest,
)
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion
from yolov8_ros_msgs.msg import BoundingBoxes


class Mission:
    def __init__(self):
        """初始化节点、参数、订阅和发布。

        这一层只做准备工作，不做真正飞行动作。
        """
        rospy.init_node("MISSION_NODE")
        self.rate = rospy.Rate(20)

        # ----------------------------
        # 可调参数：后面测试时主要改这些
        # ----------------------------
        self.mavros_ns = rospy.get_param("~mavros_ns", "/mavros").rstrip("/")
        self.search_altitude = rospy.get_param("~search_altitude", 3.0)
        self.reacquire_altitude = rospy.get_param("~reacquire_altitude", 2.0)
        self.final_altitude = rospy.get_param("~final_altitude", 1.0)
        self.camera_offset_z = rospy.get_param("~camera_offset_z", 0.32)
        self.target_class_name = rospy.get_param("~target_class_name", "cylinder")
        self.conf_threshold = rospy.get_param("~conf_threshold", 0.70)
        # 【修改 2026-09-30】相机内参改为标定结果 cameraParams.Intrinsics：
        # FocalLength=[446.126467, 446.479444], PrincipalPoint=[642.489578, 351.591977]。
        self.center_pixel_x = rospy.get_param("~center_pixel_x", 642.489578)
        self.center_pixel_y = rospy.get_param("~center_pixel_y", 351.591977)
        self.fx = rospy.get_param("~fx", 446.126467)
        self.fy = rospy.get_param("~fy", 446.479444)
        self.cx = rospy.get_param("~cx", 642.489578)
        self.cy = rospy.get_param("~cy", 351.591977)
        self.image_width = rospy.get_param("~image_width", 1280.0)
        self.image_height = rospy.get_param("~image_height", 720.0)
        self.drop_zone_forward = rospy.get_param("~drop_zone_forward", 32.5)
        self.takeoff_altitude = rospy.get_param("~takeoff_altitude", 2.0)
        self.recon_zone_forward = rospy.get_param("~recon_zone_forward", 57.5)
        self.recon_scan_altitude = rospy.get_param("~recon_scan_altitude", 3.0)
        self.return_home_altitude = rospy.get_param("~return_home_altitude", 2.0)
        self.position_arrive_thresh = rospy.get_param("~position_arrive_thresh", 0.45)
        self.bucket_merge_radius = rospy.get_param("~bucket_merge_radius", 1.5)
        self.recon_bucket_merge_radius = rospy.get_param("~recon_bucket_merge_radius", 0.8)
        # 【修改 2026-09-30】末端对准时，把检测框匹配到当前目标桶的世界坐标关联半径。
        self.reacquire_associate_radius = rospy.get_param("~reacquire_associate_radius", 1.2)
        # 【修改 2026-09-30】桶位至少被检测到这么多次才视为"可靠目标"，用于过滤误检噪声。
        self.min_reliable_hits = rospy.get_param("~min_reliable_hits", 3)
        self.min_bucket_forward = rospy.get_param("~min_bucket_forward", 0.0)
        self.max_bucket_forward = rospy.get_param("~max_bucket_forward", 60.0)
        self.reacquire_center_thresh = rospy.get_param("~reacquire_center_thresh", 88.0)
        self.final_center_thresh = rospy.get_param("~final_center_thresh", 29.0)
        self.reacquire_stable_frames_need = rospy.get_param("~reacquire_stable_frames_need", 4)
        self.reacquire_stable_time = rospy.get_param("~reacquire_stable_time", 0.8)
        self.final_stable_frames_need = rospy.get_param("~final_stable_frames_need", 12)
        self.final_force_release_timeout = rospy.get_param("~final_force_release_timeout", 10.0)
        self.release_height_tolerance = rospy.get_param("~release_height_tolerance", 0.12)
        self.release_horizontal_speed_thresh = rospy.get_param("~release_horizontal_speed_thresh", 0.12)
        self.release_vertical_speed_thresh = rospy.get_param("~release_vertical_speed_thresh", 0.08)
        self.lost_target_timeout = rospy.get_param("~lost_target_timeout", 2.0)
        self.box_fresh_timeout = rospy.get_param("~box_fresh_timeout", 2.0)
        self.max_reacquire_retries = rospy.get_param("~max_reacquire_retries", 3)
        self.max_image_age = rospy.get_param("~max_image_age", 2.0)
        self.max_visual_step = rospy.get_param("~max_visual_step", 0.35)
        self.reacquire_visual_step = rospy.get_param("~reacquire_visual_step", 0.10)
        self.reacquire_correction_gain = rospy.get_param("~reacquire_correction_gain", 0.5)
        self.final_visual_step = rospy.get_param("~final_visual_step", 0.10)
        self.visual_deadband_px = rospy.get_param("~visual_deadband_px", 35.0)
        self.visual_update_speed_thresh = rospy.get_param("~visual_update_speed_thresh", 0.18)
        self.release_hold_time = rospy.get_param("~release_hold_time", 1.0)
        self.enable_servo_command = rospy.get_param("~enable_servo_command", True)
        self.visual_command_settle_time = rospy.get_param("~visual_command_settle_time", 0.0)
        # TODO(2026-07-22 flight log 机组2/log_31): 飞机实际朝向赛道约 180 度，
        # 但切入 OFFBOARD 时 EKF 航向约 208 度，导致机体实际转动约 33 度后才把
        # 估计航向对准 180 度。后续应增加航向有效性和起飞前航向误差检查。
        self.mission_yaw_mode = rospy.get_param("~mission_yaw_mode", "auto")
        self.fixed_mission_yaw_deg = rospy.get_param("~fixed_mission_yaw_deg", -90.0)
        self.scan_hold_duration = rospy.get_param("~scan_hold_duration", 3.0)
        self.scan_arrive_thresh = rospy.get_param("~scan_arrive_thresh", 0.45)
        self.scan_move_speed = rospy.get_param("~scan_move_speed", 2.0)
        self.scan_move_acceleration = rospy.get_param("~scan_move_acceleration", 2.0)
        self.scan_move_jerk = rospy.get_param("~scan_move_jerk", 2.0)
        self.track_half_width = rospy.get_param("~track_half_width", 4.0)

        # 【算法说明 2026-09-30】下面 4 个参数用于"限速前瞻"导航
        # publish_limited_position()（现在只剩慢降 OFFBOARD_SLOW_LAND 还在用它）。
        # 【修改 2026-09-30】长距离巡航(飞往扫描区/返航)已改用最小 jerk 五次曲线，
        self.cruise_speed = rospy.get_param("~cruise_speed", 6.0)      # 长距离巡航速度上限 (m/s)，最小 jerk 曲线用
        self.approach_speed = rospy.get_param("~approach_speed", 0.9)  # 靠近终点(<slow_nav_radius)时的低速上限 (m/s)
        self.slow_nav_radius = rospy.get_param("~slow_nav_radius", 3.0)  # 距终点多少米内切到低速 (m)
        self.nav_lookahead_time = rospy.get_param("~nav_lookahead_time", 1.5)  # 前瞻时间 (s)；前瞻距离 = 速度 × 该时间
        
        self.offboard_land_altitude = rospy.get_param("~offboard_land_altitude", 0.5)
        self.offboard_land_speed = rospy.get_param("~offboard_land_speed", 0.25)
        self.recon_bucket_hold_duration = rospy.get_param("~recon_bucket_hold_duration", 1.0)
        self.max_recon_buckets = rospy.get_param("~max_recon_buckets", 5)
        self.offboard_warmup_frames = rospy.get_param("~offboard_warmup_frames", 100)
        self.home_lock_samples = rospy.get_param("~home_lock_samples", 10)

        # 扫描点用 FLU 表达：
        # 第一个数是相对投放区中心的前后偏移，第二个数是左右偏移。
        # 真正发给 MAVROS 前，会统一转换成 local ENU 坐标。
        self.scan_offsets_flu = [
            # 【修改 2026-09-30】扫描顺序由"中左右"改为"左中右"，投放区、侦察区都改。
            ( 0.0,  2.0),   # 点0：左
            ( 0.0,  0.0),   # 点1：中
            ( 0.0, -2.0),   # 点2：右
        ]

        # 视觉中心误差阈值：后面投弹阶段会继续细化
        self.scan_center_thresh = rospy.get_param("~scan_center_thresh", 96.0)
        self.hover_stable_frames_need = rospy.get_param("~hover_stable_frames_need", 6)

        # ----------------------------
        # 飞机状态
        # ----------------------------
        self.current_state = State()
        self.current_pose = PoseStamped()
        self.current_odom = Odometry()
        self.current_velocity = TwistStamped()
        self.current_yaw = 0.0
        self.pose_received = False
        self.valid_pose_samples = 0

        self.connected = False
        self.armed = False
        self.mode = ""

        # 起飞和扫描用的参考点
        self.home_pose = None
        self.search_center_pose = None
        self.mission_yaw = 0.0

        # 任务状态机
        self.step = "WAIT_CONNECT"
        self.step_enter_time = rospy.Time.now()
        self.scan_index = 0
        self.hover_stable_count = 0
        self.center_stable_count = 0
        self.current_target_index = 0
        self.target_buckets = []
        # 侦察区目标单独保存，避免影响投放区 target_buckets/index。
        self.recon_buckets = []
        self.recon_bucket_index = 0
        self.recon_bucket_hold_start_time = rospy.Time(0)
        self.target_pose = None
        self.reacquire_retry_count = 0
        self.last_seen_target_time = rospy.Time(0)
        self.release_done_time = rospy.Time(0)
        self.release_hold_x = 0.0
        self.release_hold_y = 0.0
        self.release_hold_z = 0.0
        self.release_actuator_value = -1.0
        self.release_reason = ""
        self.release_continue_to_next_target = False
        self.last_land_request_time = rospy.Time(0)
        self.scan_hold_start_time = rospy.Time(0)
        # 投弹区和侦察区三点扫描共用的最小 jerk 轨迹状态。
        self.scan_trajectory_key = None
        self.scan_trajectory_start_time = rospy.Time(0)
        self.scan_trajectory_start_xyz = (0.0, 0.0, 0.0)
        self.scan_trajectory_target_xyz = (0.0, 0.0, 0.0)
        self.scan_trajectory_duration = 0.0
        self.offboard_warmup_done = False
        self.servo_closed_after_arm = False

        # YOLO 最新检测结果
        self.latest_boxes = []
        self.latest_boxes_stamp = rospy.Time(0)
        self.latest_boxes_receive_stamp = rospy.Time(0)
        self.latest_boxes_seq = 0
        # 【修改 2026-09-30】记录上次已处理过的检测帧序号，避免同一帧被重复合并、hits 虚高。
        self.last_memory_seq = -1
        self.last_visual_control_seq = -1
        self.last_reacquire_counted_seq = -1
        self.last_visual_command_time = rospy.Time(0)
        self.reacquire_center_since = rospy.Time(0)
        self.visual_target_x = None
        self.visual_target_y = None
        self.visual_target_z = None

        # 粗定位缓存：记录已经看见的桶
        self.bucket_memory = []
        self.bucket_memory_dirty = False
        # 【修改 2026-09-30】桶位持久 id 计数器，id 不随排序/切片改变。
        self.next_bucket_id = 0
        self.mission_geometry_logged = False

        # Diagnostic counters are log-only and never participate in flight decisions.
        now = rospy.Time.now()
        self.diag_last_step = self.step
        self.diag_last_step_time = now
        self.diag_mission_start_time = rospy.Time(0)
        self.diag_summary_logged = False
        self.diag_state_durations = {}
        self.diag_yolo_window_start = now
        self.diag_yolo_window_messages = 0
        self.diag_yolo_window_valid_messages = 0
        self.diag_yolo_window_empty_messages = 0
        self.diag_yolo_window_stale_messages = 0
        self.diag_yolo_window_stamp_fallbacks = 0
        self.diag_yolo_window_raw_boxes = 0
        self.diag_yolo_window_valid_boxes = 0
        self.diag_yolo_window_age_sum = 0.0
        self.diag_yolo_window_age_max = 0.0
        self.diag_yolo_total_messages = 0
        self.diag_yolo_total_valid_messages = 0
        self.diag_yolo_total_empty_messages = 0
        self.diag_yolo_total_stale_messages = 0
        self.diag_yolo_total_age_max = 0.0
        self.diag_visual_corrections = 0
        self.diag_reacquire_retries = 0

        # ----------------------------
        # 发布器
        # ----------------------------
        self.setpoint_pub = rospy.Publisher(
            f"{self.mavros_ns}/setpoint_raw/local", PositionTarget, queue_size=10
        )
        self.servo_pub = rospy.Publisher(
            f"{self.mavros_ns}/actuator_control", ActuatorControl, queue_size=1
        )

        # ----------------------------
        # 订阅器
        # ----------------------------
        self.state_sub = rospy.Subscriber(
            f"{self.mavros_ns}/state", State, self.state_cb
        )
        self.odom_sub = rospy.Subscriber(
            f"{self.mavros_ns}/local_position/odom", Odometry, self.odom_cb
        )
        self.pose_sub = rospy.Subscriber(
            f"{self.mavros_ns}/local_position/pose", PoseStamped, self.pose_cb
        )
        self.bbox_sub = rospy.Subscriber(
            "/yolov8/BoundingBoxes", BoundingBoxes, self.bbox_cb
        )

        # ----------------------------
        # 服务
        # ----------------------------
        set_mode_service = f"{self.mavros_ns}/set_mode"
        command_service = f"{self.mavros_ns}/cmd/command"
        rospy.loginfo(f"使用 MAVROS 命名空间: {self.mavros_ns}")
        rospy.wait_for_service(set_mode_service)
        rospy.wait_for_service(command_service)

        self.set_mode_srv = rospy.ServiceProxy(set_mode_service, SetMode)
        self.command_srv = rospy.ServiceProxy(command_service, CommandLong)

        # 上电后的第一件事：先把舵机收回到关闭状态。
        # 这样即使后面状态机还没开始跑，载荷也不会处在半开/全开位置。
        try:
            self.set_servo_close()
            rospy.loginfo("舵机已初始化为关闭状态")
        except Exception as exc:
            rospy.logwarn(f"舵机关闭初始化失败: {exc}")

        self.log_diagnostic_parameters()

    def log_diagnostic_parameters(self):
        """Print the parameters that are not available in the PX4 ULog."""
        rospy.loginfo(
            "[PARAM] "
            f"mavros_ns={self.mavros_ns} yaw_mode={self.mission_yaw_mode} "
            f"fixed_yaw={self.fixed_mission_yaw_deg:.2f}deg "
            f"takeoff={self.takeoff_altitude:.2f}m search={self.search_altitude:.2f}m "
            f"reacquire={self.reacquire_altitude:.2f}m final={self.final_altitude:.2f}m"
        )
        rospy.loginfo(
            "[PARAM_VISION] "
            f"class={self.target_class_name} conf={self.conf_threshold:.2f} "
            f"center=({self.center_pixel_x:.2f},{self.center_pixel_y:.2f}) "
            f"fx={self.fx:.3f} fy={self.fy:.3f} cx={self.cx:.3f} cy={self.cy:.3f} "
            f"max_image_age={self.max_image_age:.2f}s settle={self.visual_command_settle_time:.2f}s"
        )
        rospy.loginfo(
            "[PARAM_GATES] "
            f"reacquire_center={self.reacquire_center_thresh:.1f}px "
            f"reacquire_frames={self.reacquire_stable_frames_need} "
            f"reacquire_time={self.reacquire_stable_time:.2f}s "
            f"final_center={self.final_center_thresh:.1f}px "
            f"final_frames={self.final_stable_frames_need} "
            f"final_force_timeout={self.final_force_release_timeout:.1f}s "
            f"release_height={self.release_height_tolerance:.2f}m "
            f"release_vxy={self.release_horizontal_speed_thresh:.2f}m/s "
            f"release_vz={self.release_vertical_speed_thresh:.2f}m/s"
        )
        rospy.loginfo(
            "[PARAM_SCAN_MOTION] "
            f"speed={self.scan_move_speed:.2f}m/s "
            f"acceleration={self.scan_move_acceleration:.2f}m/s^2 "
            f"jerk={self.scan_move_jerk:.2f}m/s^3 "
            f"order={self.scan_offsets_flu}"
        )

    @staticmethod
    def wrap_degrees(angle_deg):
        return (angle_deg + 180.0) % 360.0 - 180.0

    def diagnostic_state_tick(self):
        """Observe state changes without changing state-machine behavior."""
        if self.step == self.diag_last_step:
            return
        now = rospy.Time.now()
        duration = max(0.0, (now - self.diag_last_step_time).to_sec())
        self.diag_state_durations[self.diag_last_step] = (
            self.diag_state_durations.get(self.diag_last_step, 0.0) + duration
        )
        p = self.current_pose.pose.position
        vx = self.current_velocity.linear.x
        vy = self.current_velocity.linear.y
        vz = self.current_velocity.linear.z
        rospy.loginfo(
            "[STATE] "
            f"{self.diag_last_step}->{self.step} old_dt={duration:.2f}s "
            f"pose=({p.x:.2f},{p.y:.2f},{p.z:.2f}) "
            f"vel=({vx:.2f},{vy:.2f},{vz:.2f}) "
            f"yaw_now={math.degrees(self.current_yaw):.2f}deg "
            f"mission_yaw={math.degrees(self.mission_yaw):.2f}deg "
            f"yaw_delta={self.wrap_degrees(math.degrees(self.current_yaw - self.mission_yaw)):.2f}deg "
            f"mode={self.mode} armed={self.armed} "
            f"target_index={self.current_target_index} retry={self.reacquire_retry_count}"
        )
        self.diag_last_step = self.step
        self.diag_last_step_time = now
        if self.step == "TAKEOFF_TO_START_ALT" and self.diag_mission_start_time == rospy.Time(0):
            self.diag_mission_start_time = now
        if self.step.endswith("_ALL_DONE"):
            self.log_mission_summary(now)

    def log_mission_summary(self, now=None):
        if self.diag_summary_logged:
            return
        if now is None:
            now = rospy.Time.now()
        total_time = 0.0
        if self.diag_mission_start_time != rospy.Time(0):
            total_time = max(0.0, (now - self.diag_mission_start_time).to_sec())
        durations = ",".join(
            f"{name}:{seconds:.1f}s"
            for name, seconds in sorted(self.diag_state_durations.items())
        )
        rospy.loginfo(
            "[MISSION_SUMMARY] "
            f"total_time={total_time:.2f}s "
            f"yolo_messages={self.diag_yolo_total_messages} "
            f"valid_messages={self.diag_yolo_total_valid_messages} "
            f"empty_messages={self.diag_yolo_total_empty_messages} "
            f"stale_messages={self.diag_yolo_total_stale_messages} "
            f"max_image_age={self.diag_yolo_total_age_max:.3f}s "
            f"visual_corrections={self.diag_visual_corrections} "
            f"reacquire_retries={self.diag_reacquire_retries} "
            f"state_durations={durations}"
        )
        self.diag_summary_logged = True

    def log_release_snapshot(self, label, actuator_value):
        p = self.current_pose.pose.position
        box = self.get_center_target_box()
        box_text = "none"
        if box is not None:
            box_text = (
                f"prob={box['prob']:.3f},cx={box['cx']:.1f},cy={box['cy']:.1f},"
                f"dx={abs(box['cx'] - self.center_pixel_x):.1f},"
                f"dy={abs(box['cy'] - self.center_pixel_y):.1f}"
            )
        rospy.loginfo(
            "[RELEASE] "
            f"label={label} actuator={actuator_value:.2f} "
            f"target_index={self.current_target_index} "
            f"pose=({p.x:.2f},{p.y:.2f},{p.z:.2f}) "
            f"vxy={self.horizontal_speed():.3f}m/s "
            f"vz={self.current_velocity.linear.z:.3f}m/s "
            f"image_age={self.image_age_seconds():.3f}s box={box_text}"
        )

    def state_cb(self, msg):
        """接收飞控状态。

        这里主要看三件事：
        1. 是否已经连上飞控
        2. 是否已经解锁
        3. 当前是不是 OFFBOARD
        """
        self.current_state = msg
        self.connected = msg.connected
        self.armed = msg.armed
        self.mode = msg.mode
        if not self.armed:
            self.servo_closed_after_arm = False

    def odom_cb(self, msg):
        """接收里程计。

        这里保存速度，后面判断飞机稳不稳会用到。
        """
        self.current_odom = msg
        self.current_velocity = msg.twist.twist

    def pose_cb(self, msg):
        """接收机体位姿。

        这里保存位置和姿态，后面做粗定位会用到 yaw。
        """
        self.current_pose = msg
        if not self.is_pose_valid(msg):
            self.valid_pose_samples = 0
            return

        self.pose_received = True
        self.valid_pose_samples += 1
        q = msg.pose.orientation
        _, _, self.current_yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])

    def bbox_cb(self, msg):
        """接收 YOLO 的检测框。

        这里只保存原始框，不在回调里做复杂状态切换。
        这样主循环更稳定，也更容易排查问题。
        """
        self.latest_boxes = []
        receive_stamp = rospy.Time.now()
        self.latest_boxes_receive_stamp = receive_stamp

        # Prefer the source image capture time; fall back when it is invalid.
        capture_stamp = msg.image_header.stamp
        stamp_fallback = False
        if (
            capture_stamp == rospy.Time(0)
            or capture_stamp > receive_stamp + rospy.Duration(0.1)
        ):
            capture_stamp = receive_stamp
            stamp_fallback = True
        self.latest_boxes_stamp = capture_stamp
        self.latest_boxes_seq += 1

        for box in msg.bounding_boxes:
            if box.Class != self.target_class_name:
                continue
            if box.probability < self.conf_threshold:
                continue

            center_x = 0.5 * (box.xmin + box.xmax)
            center_y = 0.5 * (box.ymin + box.ymax)
            area = max(1.0, float(box.xmax - box.xmin) * float(box.ymax - box.ymin))

            self.latest_boxes.append({
                "class": box.Class,
                "prob": float(box.probability),
                "xmin": int(box.xmin),
                "ymin": int(box.ymin),
                "xmax": int(box.xmax),
                "ymax": int(box.ymax),
                "cx": float(center_x),
                "cy": float(center_y),
                "area": float(area),
            })

        # 先按横向位置排序，方便后面按左/中/右理解
        self.latest_boxes.sort(key=lambda item: item["cx"])

        image_age = max(0.0, (receive_stamp - capture_stamp).to_sec())
        raw_count = len(msg.bounding_boxes)
        valid_count = len(self.latest_boxes)
        stale = image_age > self.max_image_age
        self.diag_yolo_window_messages += 1
        self.diag_yolo_window_raw_boxes += raw_count
        self.diag_yolo_window_valid_boxes += valid_count
        self.diag_yolo_window_age_sum += image_age
        self.diag_yolo_window_age_max = max(self.diag_yolo_window_age_max, image_age)
        self.diag_yolo_total_messages += 1
        self.diag_yolo_total_age_max = max(self.diag_yolo_total_age_max, image_age)
        if valid_count > 0:
            self.diag_yolo_window_valid_messages += 1
            self.diag_yolo_total_valid_messages += 1
        else:
            self.diag_yolo_window_empty_messages += 1
            self.diag_yolo_total_empty_messages += 1
        if stale:
            self.diag_yolo_window_stale_messages += 1
            self.diag_yolo_total_stale_messages += 1
        if stamp_fallback:
            self.diag_yolo_window_stamp_fallbacks += 1

        window_dt = (receive_stamp - self.diag_yolo_window_start).to_sec()
        if window_dt >= 1.0:
            age_avg = self.diag_yolo_window_age_sum / max(1, self.diag_yolo_window_messages)
            rospy.loginfo(
                "[VISION_HEALTH] "
                f"state={self.step} dt={window_dt:.2f}s "
                f"messages={self.diag_yolo_window_messages} "
                f"valid_messages={self.diag_yolo_window_valid_messages} "
                f"empty={self.diag_yolo_window_empty_messages} "
                f"stale={self.diag_yolo_window_stale_messages} "
                f"stamp_fallback={self.diag_yolo_window_stamp_fallbacks} "
                f"raw_boxes={self.diag_yolo_window_raw_boxes} "
                f"valid_boxes={self.diag_yolo_window_valid_boxes} "
                f"age_avg={age_avg:.3f}s age_max={self.diag_yolo_window_age_max:.3f}s"
            )
            self.diag_yolo_window_start = receive_stamp
            self.diag_yolo_window_messages = 0
            self.diag_yolo_window_valid_messages = 0
            self.diag_yolo_window_empty_messages = 0
            self.diag_yolo_window_stale_messages = 0
            self.diag_yolo_window_stamp_fallbacks = 0
            self.diag_yolo_window_raw_boxes = 0
            self.diag_yolo_window_valid_boxes = 0
            self.diag_yolo_window_age_sum = 0.0
            self.diag_yolo_window_age_max = 0.0

    def make_position_target(self, x, y, z, yaw):
        """生成一个位置控制指令。

        这是当前任务里最常用的基础动作。
        """
        msg = PositionTarget()
        msg.header.stamp = rospy.Time.now()
        # 和原来的 mission 代码保持一致：coordinate_frame=1。
        # 这个 1 是 MAVLink 的 LOCAL_NED 帧编号，但 MAVROS 在 ROS 侧会做 ENU/NED 转换。
        # 所以这里的 x/y/z 仍然按 MAVROS local ENU 位置来填。
        msg.coordinate_frame = 1
        msg.type_mask = (
            PositionTarget.IGNORE_VX
            | PositionTarget.IGNORE_VY
            | PositionTarget.IGNORE_VZ
            | PositionTarget.IGNORE_AFX
            | PositionTarget.IGNORE_AFY
            | PositionTarget.IGNORE_AFZ
            | PositionTarget.IGNORE_YAW_RATE
        )
        msg.position.x = x
        msg.position.y = y
        msg.position.z = z
        msg.yaw = yaw
        return msg

    def make_scan_trajectory_target(self, position, velocity, acceleration, yaw):
        """生成扫描段轨迹点，位置负责闭环，速度和加速度作为前馈。"""
        msg = PositionTarget()
        msg.header.stamp = rospy.Time.now()
        msg.coordinate_frame = 1
        msg.type_mask = PositionTarget.IGNORE_YAW_RATE
        msg.position.x, msg.position.y, msg.position.z = position
        msg.velocity.x, msg.velocity.y, msg.velocity.z = velocity
        (
            msg.acceleration_or_force.x,
            msg.acceleration_or_force.y,
            msg.acceleration_or_force.z,
        ) = acceleration
        msg.yaw = yaw
        return msg

    def publish_hold(self, x=None, y=None, z=None, yaw=None):
        """持续发布一个悬停点。

        如果不传参数，就默认悬停在当前位置。
        """
        if x is None:
            x = self.current_pose.pose.position.x
        if y is None:
            y = self.current_pose.pose.position.y
        if z is None:
            z = self.current_pose.pose.position.z
        if yaw is None:
            yaw = self.current_yaw

        self.setpoint_pub.publish(self.make_position_target(x, y, z, yaw))

    def is_pose_valid(self, pose):
        p = pose.pose.position
        q = pose.pose.orientation
        q_norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
        return (
            math.isfinite(p.x)
            and math.isfinite(p.y)
            and math.isfinite(p.z)
            and q_norm > 0.5
        )

    def have_home_lock_pose(self):
        return self.pose_received and self.valid_pose_samples >= self.home_lock_samples

    def publish_limited_position(self, target_x, target_y, target_z, yaw,
                                 cruise_speed=None, approach_speed=None,
                                 fixed_z=False):
        """向目标点限速前进（飞往扫描区 / 返航 / 慢降都用这个算法）。

        ── 一句话原理 ────────────────────────────────────────
        不把远处的终点直接交给 PX4，而是每周期(20Hz)只发一个「当前位置
        往前一小段」的中间点。飞机追这个中间点，中间点又跟着飞机往前移，
        像"用胡萝卜牵驴"，从而把速度间接压在上限附近，避免直接发远点
        导致的猛加速和过冲。这就是"限速前瞻(lookahead)"。
        ─────────────────────────────────────────────────────

        参数：
          cruise_speed   远距离巡航速度上限(默认 2.4 m/s)
          approach_speed 靠近终点(<slow_nav_radius)时的低速上限(默认 0.9 m/s)
          fixed_z        True=高度锁死在目标高度(返航定高用)，否则三维推进
        """
        if cruise_speed is None:
            cruise_speed = self.cruise_speed
        if approach_speed is None:
            approach_speed = self.approach_speed

        # ── 第 1 步：算「当前位置 → 终点」的方向向量和距离 ──
        current_x = self.current_pose.pose.position.x
        current_y = self.current_pose.pose.position.y
        current_z = self.current_pose.pose.position.z
        dx = target_x - current_x   # 终点相对当前的 x 分量
        dy = target_y - current_y   # y 分量
        dz = target_z - current_z   # z 分量
        if fixed_z:
            # 返航时只算水平距离，高度不参与推进（高度始终锁死在目标高度）
            dist = math.sqrt(dx * dx + dy * dy)
        else:
            # 正常三维推进，距离是三维直线距离
            dist = math.sqrt(dx * dx + dy * dy + dz * dz)

        # ── 第 2 步：已经到终点附近就原地悬停，不再推进 ──
        if dist < 1e-6:
            self.publish_hold(target_x, target_y, target_z, yaw)
            return

        # ── 第 3 步：选速度——远处用巡航速度，靠近终点(<3m)降速防过冲 ──
        speed = approach_speed if dist < self.slow_nav_radius else cruise_speed

        # ── 第 4 步：算「前瞻距离」——这就是限速的关键 ──
        # lookahead = 速度 × 前瞻时间。巡航 2.4×1.5≈3.6m，接近 0.9×1.5≈1.35m。
        lookahead = max(0.15, speed * self.nav_lookahead_time)

        # ── 第 5 步：中间点 = 当前位置 + 方向 × step ──
        # step 取 min(dist, lookahead)：快到时不超过终点，避免"冲过头"。
        step = min(dist, lookahead)
        scale = step / dist            # step 占全程的比例
        setpoint_x = current_x + dx * scale   # 沿方向推进 step 后的中间点 x
        setpoint_y = current_y + dy * scale   # 中间点 y
        # 定高(fixed_z)时 z 直接锁目标高度；否则 z 也按同一比例推进
        setpoint_z = target_z if fixed_z else current_z + dz * scale

        # ── 第 6 步：下面的 bearing 计算只用于打日志，不参与飞行决策 ──
        current_bearing = math.degrees(math.atan2(dy, dx))
        home_bearing = current_bearing
        if self.home_pose is not None:
            home_dx = target_x - self.home_pose.pose.position.x
            home_dy = target_y - self.home_pose.pose.position.y
            if abs(home_dx) + abs(home_dy) > 1e-6:
                home_bearing = math.degrees(math.atan2(home_dy, home_dx))
        rospy.loginfo_throttle(
            2.0,
            "[NAV] "
            f"state={self.step} current=({current_x:.2f},{current_y:.2f},{current_z:.2f}) "
            f"final=({target_x:.2f},{target_y:.2f},{target_z:.2f}) "
            f"setpoint=({setpoint_x:.2f},{setpoint_y:.2f},{setpoint_z:.2f}) "
            f"dist={dist:.2f}m speed={speed:.2f}m/s fixed_z={fixed_z} "
            f"bearing_home={home_bearing:.2f}deg bearing_now={current_bearing:.2f}deg "
            f"mission_yaw={math.degrees(self.mission_yaw):.2f}deg "
            f"yaw_now={math.degrees(self.current_yaw):.2f}deg "
            f"bearing_minus_mission={self.wrap_degrees(home_bearing - math.degrees(self.mission_yaw)):.2f}deg"
        )

        # ── 第 7 步：把中间点作为纯位置指令发出去（不夹带速度/加速度）──
        self.publish_hold(setpoint_x, setpoint_y, setpoint_z, yaw)

    def _send_servo_actuator(self, servo1_value, servo2_value):
        """发送两个舵机的归一化控制值。

        这里使用 MAV_CMD_DO_SET_ACTUATOR(187)。
        - param1 = Actuator 1 = 通道5（舵机1）
        - param2 = Actuator 2 = 通道6（舵机2）
        映射：-1.0 = 全关，1.0 = 全开。
        """
        # 【修改 2026-09-30】由单舵机(仅 param1)改为双舵机(param1+param2)，
        # 原 param2~param7 恒为 0，现 param2 承载通道6 的值。
        if not self.enable_servo_command:
            rospy.loginfo(
                f"仿真模式跳过舵机命令: servo1={servo1_value:.2f}, servo2={servo2_value:.2f}"
            )
            return "simulated_servo_disabled"

        cmd = CommandLong()
        cmd.broadcast = False
        cmd.command = 187
        cmd.confirmation = 0
        cmd.param1 = float(servo1_value)
        cmd.param2 = float(servo2_value)
        cmd.param3 = 0
        cmd.param4 = 0
        cmd.param5 = 0
        cmd.param6 = 0
        cmd.param7 = 0
        return self.command_srv(
            cmd.broadcast, cmd.command, cmd.confirmation,
            cmd.param1, cmd.param2, cmd.param3, cmd.param4,
            cmd.param5, cmd.param6, cmd.param7
        )

    def set_servo_close(self):
        """两个舵机全关（通道5、通道6 都 -1）。"""
        # 【修改 2026-09-30】原来只关通道5(-1.0)，现两个通道都关(-1.0,-1.0)。
        return self._send_servo_actuator(-1.0, -1.0)

    def set_servo_half_open(self):
        """半开：舵机1（通道5）开，舵机2（通道6）关。"""
        # 【修改 2026-09-30】原来半开=单舵机 0.0(中立)，现改为通道5开(+1.0)、通道6关(-1.0)。
        return self._send_servo_actuator(1.0, -1.0)

    def set_servo_full_open(self):
        """两个舵机全开（通道5、通道6 都 +1）。"""
        # 【修改 2026-09-30】原来只开通道5(1.0)，现两个通道都开(1.0,1.0)。
        return self._send_servo_actuator(1.0, 1.0)

    def ensure_servo_closed_after_arm(self):
        """解锁后再确认一次舵机全关，避免飞控上锁/解锁输出切换造成误开。"""
        if not self.armed or self.servo_closed_after_arm:
            return
        try:
            response = self.set_servo_close()
            rospy.loginfo(f"解锁后确认舵机全关: {response}")
        except Exception as exc:
            rospy.logwarn(f"解锁后舵机全关确认失败: {exc}")
        self.servo_closed_after_arm = True

    def prepare_manual_offboard(self):
        """预热 OFFBOARD setpoint，并等待人工解锁和人工切换 OFFBOARD。"""
        if self.home_pose is None:
            rospy.logwarn_throttle(2.0, "home_pose is not locked yet; skip OFFBOARD warmup")
            return

        if not self.offboard_warmup_done:
            rospy.loginfo(
                f"开始发送 {self.offboard_warmup_frames} 帧 OFFBOARD 预热 setpoint"
            )
            for _ in range(self.offboard_warmup_frames):
                self.publish_hold(
                    self.home_pose.pose.position.x,
                    self.home_pose.pose.position.y,
                    self.home_pose.pose.position.z,
                    self.mission_yaw,
                )
                self.rate.sleep()
            self.offboard_warmup_done = True
            rospy.loginfo("OFFBOARD 预热完成，请用遥控器人工解锁并切换到 OFFBOARD")

        self.publish_hold(
            self.home_pose.pose.position.x,
            self.home_pose.pose.position.y,
            self.home_pose.pose.position.z,
            self.mission_yaw,
        )
        self.ensure_servo_closed_after_arm()
        rospy.loginfo_throttle(
            2.0,
            f"等待人工启动: armed={self.armed}, mode={self.mode}"
        )

    def set_auto_land(self):
        """请求飞控进入 AUTO.LAND 自动降落模式。

        原 mission 源码里也是在回到起点附近后切 `AUTO.LAND`，
        真正的下降和落地判定交给 PX4 飞控完成。
        """
        req = SetModeRequest()
        req.custom_mode = "AUTO.LAND"
        try:
            return self.set_mode_srv(req)
        except Exception as exc:
            rospy.logwarn(f"切换 AUTO.LAND 失败: {exc}")
            return None

    def is_flight_stable(self):
        """判断飞机现在稳不稳。

        第一版只看两个东西：
        1. 速度够不够小
        2. 姿态是不是很抖
        """
        vx = self.current_velocity.linear.x
        vy = self.current_velocity.linear.y
        vz = self.current_velocity.linear.z
        speed = math.sqrt(vx * vx + vy * vy + vz * vz)

        # 姿态阈值可以后面再调，这里先保守一点
        roll, pitch, _ = self.get_rpy()
        return speed < 0.35 and abs(roll) < 0.18 and abs(pitch) < 0.18

    def get_rpy(self):
        """把当前四元数转成欧拉角。

        这个函数后面会反复用到，所以单独封装一下。
        """
        q = self.current_pose.pose.orientation
        return euler_from_quaternion([q.x, q.y, q.z, q.w])

    def flu_offset_to_enu(self, forward, left, up):
        """把任务里的 FLU 偏移转换成 MAVROS local ENU 偏移。

        你和我约定的任务表达是：
        - forward：沿机头/赛道方向向前，单位 m
        - left：沿机体左侧方向，单位 m
        - up：向上，单位 m

        MAVROS 给 ROS 代码暴露的是 local ENU 位置。
        所以所有“前飞 30m、左移 2m”都先走这个函数，
        再加到起飞点 home 上，最后发给 MAVROS。
        """
        cos_yaw = math.cos(self.mission_yaw)
        sin_yaw = math.sin(self.mission_yaw)

        enu_x = forward * cos_yaw - left * sin_yaw
        enu_y = forward * sin_yaw + left * cos_yaw
        enu_z = up
        return enu_x, enu_y, enu_z

    def flu_point_from_home(self, forward, left, up):
        """根据起飞点和 FLU 偏移，生成一个 local ENU 目标点。"""
        dx, dy, dz = self.flu_offset_to_enu(forward, left, up)
        return (
            self.home_pose.pose.position.x + dx,
            self.home_pose.pose.position.y + dy,
            self.home_pose.pose.position.z + dz,
        )

    def make_pose_stamped(self, x, y, z):
        """把 x/y/z 包成 PoseStamped，方便保存搜索中心点。"""
        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        return pose

    def select_mission_yaw(self):
        """根据参数选择任务 forward 方向。

        mission_yaw 不是实时机头方向，而是任务坐标系的 forward 轴。
        - sim：仿真场地沿 Gazebo world +X，固定 0 度
        - auto：使用任务启动瞬间飞机当前 yaw
        - fixed：使用人工给定的 fixed_mission_yaw_deg
        """
        mode = str(self.mission_yaw_mode).lower()
        if mode == "sim":
            return 0.0
        if mode == "auto":
            return self.current_yaw
        if mode == "fixed":
            return math.radians(float(self.fixed_mission_yaw_deg))

        rospy.logwarn(
            f"未知 mission_yaw_mode={self.mission_yaw_mode}，回退到 auto 当前 yaw"
        )
        return self.current_yaw

    def estimate_world_from_bbox(self, box):
        """把检测框中心做一个粗略世界坐标估计。

        这一步只用于“桶位记忆”和“飞过去的大概方向”，
        不作为末端释放的最终依据。
        """
        u = box["cx"]
        v = box["cy"]

        # 先转到图像中心偏差
        du = u - self.cx
        dv = v - self.cy

        # 低空粗定位时，深度可以直接用“相机到地面的高度”近似
        # 这里减掉相机安装高度，只做粗估计
        altitude = max(0.2, self.current_pose.pose.position.z - self.camera_offset_z)

        # 像素偏差 -> 相机坐标的平面偏差
        cam_x = (du / self.fx) * altitude
        cam_y = (dv / self.fy) * altitude

        # 按当前相机安装方向做近似轴交换
        # 这一步和源码里的思路一致：相机系和机体系不是同一个系
        body_x = -cam_y
        body_y = -cam_x

        # 机体系 FLU 偏移 -> MAVROS local ENU 偏移。
        # 粗定位阶段要求 yaw 尽量固定，所以这里用当前 yaw 或 mission_yaw 都可以。
        # 第一版用当前 yaw，后续如果要求更稳定，可改成 mission_yaw。
        cos_yaw = math.cos(self.current_yaw)
        sin_yaw = math.sin(self.current_yaw)
        world_dx = body_x * cos_yaw - body_y * sin_yaw
        world_dy = body_x * sin_yaw + body_y * cos_yaw

        return {
            "world_x": self.current_pose.pose.position.x + world_dx,
            "world_y": self.current_pose.pose.position.y + world_dy,
            "world_z": self.current_pose.pose.position.z,
            "dx": world_dx,
            "dy": world_dy,
            "pixel_x": u,
            "pixel_y": v,
        }

    def update_bucket_memory(self):
        """把当前帧的检测结果写入桶位缓存。

        第一版不做复杂聚类，只做一个很保守的“近的就合并，远的就新增”。
        """
        # 【修改 2026-09-30】只在收到新的一帧检测时才处理，
        # 避免 20Hz 主循环对同一帧重复合并，让 hits 变成真实的"检测帧数"。
        if self.latest_boxes_seq == self.last_memory_seq:
            return
        self.last_memory_seq = self.latest_boxes_seq

        merge_radius = (
            self.recon_bucket_merge_radius
            if self.step.startswith("RECON_SCAN_ANCHOR_")
            else self.bucket_merge_radius
        )

        for box in self.latest_boxes:
            estimate = self.estimate_world_from_bbox(box)
            forward, left = self.enu_point_to_flu(estimate["world_x"], estimate["world_y"])
            if abs(left) > self.track_half_width:
                rospy.loginfo_throttle(
                    2.0,
                    f"忽略疑似场外误检: left={left:.2f}m, "
                    f"track_half_width={self.track_half_width:.2f}m"
                )
                continue
            if forward < self.min_bucket_forward or forward > self.max_bucket_forward:
                rospy.loginfo_throttle(
                    2.0,
                    f"忽略疑似前后越界误检: forward={forward:.2f}m, "
                    f"valid=[{self.min_bucket_forward:.2f}, {self.max_bucket_forward:.2f}]m"
                )
                continue

            merged = False

            for item in self.bucket_memory:
                dx = item["world_x"] - estimate["world_x"]
                dy = item["world_y"] - estimate["world_y"]
                dist = math.sqrt(dx * dx + dy * dy)

                # 粗定位时误差比较大，所以合并半径先放宽一点
                if dist < merge_radius:
                    old_hits = item["hits"]
                    item["world_x"] = 0.7 * item["world_x"] + 0.3 * estimate["world_x"]
                    item["world_y"] = 0.7 * item["world_y"] + 0.3 * estimate["world_y"]
                    item["pixel_x"] = 0.7 * item["pixel_x"] + 0.3 * estimate["pixel_x"]
                    item["pixel_y"] = 0.7 * item["pixel_y"] + 0.3 * estimate["pixel_y"]
                    item["area"] = max(item["area"], box["area"])
                    item["prob"] = max(item["prob"], box["prob"])
                    item["hits"] += 1
                    item["last_seen"] = rospy.Time.now()
                    rospy.loginfo_throttle(
                        1.0,
                        "[BUCKET_MEMORY] action=merge "
                        f"state={self.step} match_distance={dist:.2f}m "
                        f"world=({item['world_x']:.2f},{item['world_y']:.2f}) "
                        f"forward={forward:.2f}m left={left:.2f}m "
                        f"prob={box['prob']:.3f} area={box['area']:.0f} "
                        f"hits={old_hits}->{item['hits']}"
                    )
                    merged = True
                    break

            if not merged:
                # 【修改 2026-09-30】给每个新桶分配持久 id，id 不随后续排序/切片改变。
                bucket_id = self.next_bucket_id
                self.next_bucket_id += 1
                self.bucket_memory.append({
                    "id": bucket_id,
                    "world_x": estimate["world_x"],
                    "world_y": estimate["world_y"],
                    "world_z": estimate["world_z"],
                    "pixel_x": estimate["pixel_x"],
                    "pixel_y": estimate["pixel_y"],
                    "area": box["area"],
                    "prob": box["prob"],
                    "hits": 1,
                    "last_seen": rospy.Time.now(),
                })
                rospy.loginfo(
                    "[BUCKET_MEMORY] action=new "
                    f"state={self.step} id={bucket_id} "
                    f"world=({estimate['world_x']:.2f},{estimate['world_y']:.2f}) "
                    f"forward={forward:.2f}m left={left:.2f}m "
                    f"pixel=({box['cx']:.1f},{box['cy']:.1f}) "
                    f"prob={box['prob']:.3f} area={box['area']:.0f}"
                )

        self.bucket_memory_dirty = True

    def get_best_bucket_list(self, limit=3):
        """从缓存里挑出当前最像目标桶的几个候选。

        先按"出现次数不低于阈值"过滤掉疑似误检的噪声桶，再排序：
        1. 先看出现次数
        2. 再看置信度
        3. 再看面积
        """
        if not self.bucket_memory:
            return []

        # 【修改 2026-09-30】过滤只被瞥到极少次(疑似误检)的桶，避免幻影目标挤进前2。
        reliable = [
            item for item in self.bucket_memory
            if item["hits"] >= self.min_reliable_hits
        ]
        if not reliable:
            return []

        bucket_list = sorted(
            reliable,
            key=lambda item: (item["hits"], item["prob"], item["area"]),
            reverse=True,
        )
        return bucket_list[:limit]

    def format_bucket(self, bucket, index):
        """把桶位候选格式化成诊断日志，不参与任务决策。"""
        forward, left = self.enu_point_to_flu(bucket["world_x"], bucket["world_y"])
        return (
            f"桶{index}: forward={forward:.2f}, left={left:.2f}, "
            f"x={bucket['world_x']:.2f}, y={bucket['world_y']:.2f}, "
            f"hits={bucket['hits']}, prob={bucket['prob']:.2f}, "
            f"pixel=({bucket['pixel_x']:.0f},{bucket['pixel_y']:.0f})"
        )

    def is_centered_enough(self, box):
        """判断目标是否足够接近图像中心。

        这一步后面末端投弹对准会用到，实际高度由 final_altitude 参数决定。
        第一版先在粗定位阶段也复用它。
        """
        dx = abs(box["cx"] - self.center_pixel_x)
        dy = abs(box["cy"] - self.center_pixel_y)
        return dx < self.scan_center_thresh and dy < self.scan_center_thresh

    def is_box_fresh(self):
        """判断 YOLO 数据是不是最近刚更新过。

        如果视觉消息太旧，就不要拿它来做末端对准。
        """
        if self.latest_boxes_stamp == rospy.Time(0):
            return False
        age = rospy.Time.now() - self.latest_boxes_stamp
        return (
            age >= rospy.Duration(0.0)
            and age < rospy.Duration(min(self.box_fresh_timeout, self.max_image_age))
        )

    def image_age_seconds(self):
        """Return the real age of the latest YOLO image."""
        if self.latest_boxes_stamp == rospy.Time(0):
            return float("inf")
        return max(0.0, (rospy.Time.now() - self.latest_boxes_stamp).to_sec())

    def is_image_after_visual_settle(self):
        """Only use images captured after the last visual command settled."""
        if self.last_visual_command_time == rospy.Time(0):
            return True
        usable_after = self.last_visual_command_time + rospy.Duration(
            self.visual_command_settle_time
        )
        return self.latest_boxes_stamp >= usable_after

    def get_center_target_box(self):
        """从当前 YOLO 框里选“当前目标桶”对应的框。

        【修改 2026-09-30】不再选离画面中心最近的框，而是把每个框转成世界坐标，
        挑“离当前目标桶世界坐标最近、且在关联半径内”的框，避免飞机误锁到旁边的桶。
        这样第一次投放只锁桶一、投完切换 index 后再锁桶二。
        """
        if not self.latest_boxes or not self.is_box_fresh():
            return None
        target = self.current_target_bucket()
        if target is None:
            return None
        best_box = None
        best_dist = None
        for box in self.latest_boxes:
            est = self.estimate_world_from_bbox(box)
            dx = est["world_x"] - target["world_x"]
            dy = est["world_y"] - target["world_y"]
            d = math.sqrt(dx * dx + dy * dy)
            if d <= self.reacquire_associate_radius and (best_dist is None or d < best_dist):
                best_dist = d
                best_box = box
        return best_box

    def is_box_centered(self, box, thresh):
        """判断检测框中心是否进入指定像素阈值。"""
        dx = abs(box["cx"] - self.center_pixel_x)
        dy = abs(box["cy"] - self.center_pixel_y)
        return dx < thresh and dy < thresh

    def pixel_box_to_body_offset(self, box, altitude):
        """把图像中心误差换成机体 FLU 平面偏移。

        返回值含义：
        - body_x：桶相对飞机正前方的距离，单位 m
        - body_y：桶相对飞机左侧的距离，单位 m

        这个结果只用于小范围视觉修正，不用于最终释放判据。
        """
        du = box["cx"] - self.cx
        dv = box["cy"] - self.cy
        ground_distance = max(0.2, altitude - self.camera_offset_z)

        cam_x = (du / self.fx) * ground_distance
        cam_y = (dv / self.fy) * ground_distance

        body_x = -cam_y
        body_y = -cam_x
        return body_x, body_y

    def body_offset_to_enu_with_current_yaw(self, body_x, body_y):
        """把机体 FLU 平面偏移转成 MAVROS local ENU 偏移。"""
        cos_yaw = math.cos(self.current_yaw)
        sin_yaw = math.sin(self.current_yaw)
        enu_x = body_x * cos_yaw - body_y * sin_yaw
        enu_y = body_x * sin_yaw + body_y * cos_yaw
        return enu_x, enu_y

    def horizontal_speed(self):
        """当前水平速度，用于避免飞机还在横移时继续叠加视觉修正。"""
        vx = self.current_velocity.linear.x
        vy = self.current_velocity.linear.y
        return math.sqrt(vx * vx + vy * vy)

    def is_release_motion_safe(self, final_z):
        """投放前的高度和速度安全门槛。

        末端投放比普通悬停更严格：不能还在明显下降，也不能横向滑动。
        """
        height_error = abs(self.current_pose.pose.position.z - final_z)
        vertical_speed = abs(self.current_velocity.linear.z)
        return (
            height_error < self.release_height_tolerance
            and self.horizontal_speed() < self.release_horizontal_speed_thresh
            and vertical_speed < self.release_vertical_speed_thresh
        )

    def clamp_xy_step(self, dx, dy, max_step=None):
        """限制每次视觉修正的水平步长，避免低空突然横移过猛。"""
        if max_step is None:
            max_step = self.max_visual_step
        length = math.sqrt(dx * dx + dy * dy)
        if length <= max_step or length < 1e-6:
            return dx, dy
        scale = max_step / length
        return dx * scale, dy * scale

    def publish_visual_centering(self, box, altitude, max_step=None, gain=1.0):
        """根据新 YOLO 帧发布一次小范围修正目标点。

        同一帧 YOLO 结果只用于更新一次目标点。之后持续发布这个目标点，
        等下一帧新图像到来、且飞机速度降下来，再做下一次小步修正。
        """
        target_z = self.mission_altitude_to_z(altitude)
        if self.visual_target_x is None:
            self.visual_target_x = self.current_pose.pose.position.x
            self.visual_target_y = self.current_pose.pose.position.y
        self.visual_target_z = target_z

        new_frame = self.latest_boxes_seq != self.last_visual_control_seq
        gate_reason = "same_frame"
        image_after_settle = False
        pixel_dx = abs(box["cx"] - self.center_pixel_x)
        pixel_dy = abs(box["cy"] - self.center_pixel_y)
        speed_xy = self.horizontal_speed()
        if new_frame:
            image_after_settle = self.is_image_after_visual_settle()
            if not image_after_settle:
                gate_reason = "waiting_after_command"
            elif pixel_dx < self.visual_deadband_px and pixel_dy < self.visual_deadband_px:
                gate_reason = "inside_deadband"
                self.visual_target_x = self.current_pose.pose.position.x
                self.visual_target_y = self.current_pose.pose.position.y
                self.last_visual_control_seq = self.latest_boxes_seq
            elif speed_xy < self.visual_update_speed_thresh:
                gate_reason = "command_sent"
                body_x, body_y = self.pixel_box_to_body_offset(box, altitude)
                body_x *= gain
                body_y *= gain
                enu_dx, enu_dy = self.body_offset_to_enu_with_current_yaw(body_x, body_y)
                enu_dx, enu_dy = self.clamp_xy_step(enu_dx, enu_dy, max_step)
                self.visual_target_x = self.current_pose.pose.position.x + enu_dx
                self.visual_target_y = self.current_pose.pose.position.y + enu_dy
                self.last_visual_control_seq = self.latest_boxes_seq
                self.last_visual_command_time = rospy.Time.now()
                self.diag_visual_corrections += 1
                rospy.loginfo_throttle(
                    1.0,
                    f"[VISUAL_COMMAND] state={self.step} "
                    f"step=({enu_dx:.3f},{enu_dy:.3f})m "
                    f"pixel_error=({pixel_dx:.1f},{pixel_dy:.1f})px "
                    f"prob={box['prob']:.3f} image_age={self.image_age_seconds():.3f}s"
                )
            else:
                gate_reason = "aircraft_moving"

        rospy.loginfo_throttle(
            1.0,
            "[VISUAL_GATE] "
            f"state={self.step} reason={gate_reason} seq={self.latest_boxes_seq} "
            f"new_frame={new_frame} after_settle={image_after_settle} "
            f"pixel_error=({pixel_dx:.1f},{pixel_dy:.1f})px "
            f"speed_xy={speed_xy:.3f}/{self.visual_update_speed_thresh:.3f}m/s "
            f"image_age={self.image_age_seconds():.3f}s"
        )

        self.publish_hold(
            self.visual_target_x,
            self.visual_target_y,
            self.visual_target_z,
            self.mission_yaw,
        )

    def mission_altitude_to_z(self, altitude):
        """把“相对起飞点高度”换成 MAVROS local ENU z。

        比如 final_altitude=1.0 表示离起飞点高度 1m，
        不一定等于 local ENU 的 z=1.0。
        """
        if self.home_pose is None:
            return altitude
        return self.home_pose.pose.position.z + altitude

    def publish_bucket_target(self, bucket, altitude):
        """飞到记忆桶位的正上方，z 使用当前阶段要求的高度。"""
        self.publish_hold(
            bucket["world_x"],
            bucket["world_y"],
            self.mission_altitude_to_z(altitude),
            self.mission_yaw,
        )

    def enu_point_to_flu(self, x, y):
        """把 MAVROS local ENU 平面点转换回任务 FLU 平面偏移。

        这个函数主要用于给侦察区 5 个桶排序：
        - forward 越小，说明越靠近起飞点一侧；
        - left 越大，说明越靠机体左侧。
        """
        dx = x - self.home_pose.pose.position.x
        dy = y - self.home_pose.pose.position.y
        cos_yaw = math.cos(self.mission_yaw)
        sin_yaw = math.sin(self.mission_yaw)
        forward = dx * cos_yaw + dy * sin_yaw
        left = -dx * sin_yaw + dy * cos_yaw
        return forward, left

    def sort_buckets_by_mission_order(self, buckets):
        """按赛道方向给桶排序，作为 1 号到 5 号的第一版编号。"""
        return sorted(
            buckets,
            key=lambda item: self.enu_point_to_flu(item["world_x"], item["world_y"]),
        )

    def distance_to_xyz(self, x, y, z):
        """计算当前飞机离目标点还有多远。"""
        dx = self.current_pose.pose.position.x - x
        dy = self.current_pose.pose.position.y - y
        dz = self.current_pose.pose.position.z - z
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    def current_target_bucket(self):
        """取当前要投放的桶位。"""
        if self.current_target_index >= len(self.target_buckets):
            return None
        return self.target_buckets[self.current_target_index]

    def release_value_for_current_target(self):
        """根据可靠目标数量和当前目标序号确定舵机开度。"""
        if len(self.target_buckets) >= 2 and self.current_target_index == 0:
            return 0.0
        return 1.0

    def enter_payload_release(self, reason):
        """在当前位置投弹，并保存释放后应该进入的任务分支。"""
        p = self.current_pose.pose.position
        self.release_hold_x = p.x
        self.release_hold_y = p.y
        self.release_hold_z = p.z
        self.release_actuator_value = self.release_value_for_current_target()
        self.release_reason = reason
        self.release_continue_to_next_target = (
            self.release_actuator_value == 0.0
            and self.current_target_index + 1 < len(self.target_buckets)
        )
        rospy.logwarn(
            "准备执行投弹: "
            f"reason={reason}, targets={len(self.target_buckets)}, "
            f"target={self.current_target_index + 1}, "
            f"actuator={self.release_actuator_value:.1f}, "
            f"hold=({self.release_hold_x:.2f}, "
            f"{self.release_hold_y:.2f}, {self.release_hold_z:.2f})"
        )
        self.enter_step("RELEASE_PAYLOAD")

    def enter_step(self, next_step):
        """统一切换状态，顺手清零连续帧计数。"""
        self.step = next_step
        self.step_enter_time = rospy.Time.now()
        self.center_stable_count = 0
        self.last_reacquire_counted_seq = -1
        self.reacquire_center_since = rospy.Time(0)
        self.scan_hold_start_time = rospy.Time(0)
        self.reset_visual_target()

    def reset_visual_target(self):
        """清空视觉伺服目标，避免跨状态沿用旧图像目标点。"""
        self.last_visual_control_seq = -1
        self.visual_target_x = None
        self.last_visual_command_time = rospy.Time(0)
        self.visual_target_y = None
        self.visual_target_z = None

    def reacquire_failed(self):
        """判断视觉目标是否丢失太久。"""
        if self.last_seen_target_time == rospy.Time(0):
            return rospy.Time.now() - self.step_enter_time > rospy.Duration(self.lost_target_timeout)
        return rospy.Time.now() - self.last_seen_target_time > rospy.Duration(self.lost_target_timeout)

    def move_to_search_anchor(self, anchor_index):
        """飞到第几个悬停扫描点。

        这个点先按 FLU 表达，再转换成 MAVROS local ENU 目标点。
        """
        self.move_to_area_scan_anchor(
            anchor_index,
            self.drop_zone_forward,
            self.search_altitude,
        )

    def move_to_area_scan_anchor(self, anchor_index, center_forward, altitude):
        """飞到某个任务区域的第几个高空扫描点。

        投放区和侦察区都用同一套三点扫描，只是中心 forward 不同。
        """
        x, y, z = self.area_scan_anchor_xyz(anchor_index, center_forward, altitude)
        self.setpoint_pub.publish(
            self.make_position_target(x, y, z, self.mission_yaw)
        )

    def area_scan_anchor_xyz(self, anchor_index, center_forward, altitude):
        """计算某个扫描点对应的 MAVROS local ENU 坐标。"""
        forward_offset, left_offset = self.scan_offsets_flu[anchor_index]
        return self.flu_point_from_home(
            center_forward + forward_offset,
            left_offset,
            altitude,
        )

    def calculate_scan_trajectory_duration(self, distance, speed_limit=None, acceleration_limit=None, jerk_limit=None):
        """按速度、加速度和 jerk 三项上限计算五次曲线所需时间。

        【修改 2026-09-30】新增可选速度/加速度/jerk 上限参数：
        扫描点不传时沿用 scan_move_* 默认值；长距离巡航传入 cruise_speed 作为速度上限。
        """
        if distance < 1e-4:
            return 0.0

        if speed_limit is None:
            speed_limit = self.scan_move_speed
        if acceleration_limit is None:
            acceleration_limit = self.scan_move_acceleration
        if jerk_limit is None:
            jerk_limit = self.scan_move_jerk

        speed_limit = max(0.1, float(speed_limit))
        acceleration_limit = max(0.1, float(acceleration_limit))
        jerk_limit = max(0.1, float(jerk_limit))

        # s(u)=10u^3-15u^4+6u^5 的三个导数峰值分别为
        # 1.875、10/sqrt(3)、60；取三项所需时长中的最大值。
        speed_time = 1.875 * distance / speed_limit
        acceleration_time = math.sqrt(
            (10.0 / math.sqrt(3.0)) * distance / acceleration_limit
        )
        jerk_time = (60.0 * distance / jerk_limit) ** (1.0 / 3.0)
        return max(speed_time, acceleration_time, jerk_time)

    def publish_smooth_position_target(self, target, trajectory_key, label, speed_limit=None, acceleration_limit=None, jerk_limit=None):
        """沿最小 jerk 五次曲线飞到任意位置，返回轨迹是否已经走完。

        【修改 2026-09-30】新增可选速度/加速度/jerk 上限，透传给时长计算；
        长距离巡航传 cruise_speed，扫描点不传则沿用 scan_move_* 默认值。
        """
        if self.scan_trajectory_key != trajectory_key:
            p = self.current_pose.pose.position
            start = (p.x, p.y, p.z)
            dx = target[0] - start[0]
            dy = target[1] - start[1]
            dz = target[2] - start[2]
            distance = math.sqrt(dx * dx + dy * dy + dz * dz)

            self.scan_trajectory_key = trajectory_key
            self.scan_trajectory_start_time = rospy.Time.now()
            self.scan_trajectory_start_xyz = start
            self.scan_trajectory_target_xyz = target
            # 【修改 2026-09-30】把巡航的速度上限透传进时长计算（扫描点不传则用 scan_move_* 默认值）。
            self.scan_trajectory_duration = self.calculate_scan_trajectory_duration(
                distance, speed_limit, acceleration_limit, jerk_limit
            )

            duration = self.scan_trajectory_duration
            if duration > 0.0:
                peak_speed = 1.875 * distance / duration
                peak_acceleration = (10.0 / math.sqrt(3.0)) * distance / (duration * duration)
                peak_jerk = 60.0 * distance / (duration * duration * duration)
            else:
                peak_speed = 0.0
                peak_acceleration = 0.0
                peak_jerk = 0.0
            rospy.loginfo(
                "[SMOOTH_TRAJECTORY_START] "
                f"target={label} distance={distance:.2f}m "
                f"duration={duration:.2f}s "
                f"peak_speed={peak_speed:.2f}m/s "
                f"peak_acceleration={peak_acceleration:.2f}m/s^2 "
                f"peak_jerk={peak_jerk:.2f}m/s^3"
            )

        start = self.scan_trajectory_start_xyz
        target = self.scan_trajectory_target_xyz
        duration = self.scan_trajectory_duration
        if duration <= 0.0:
            progress = 1.0
        else:
            elapsed = max(0.0, (rospy.Time.now() - self.scan_trajectory_start_time).to_sec())
            progress = min(1.0, elapsed / duration)

        u = progress
        u2 = u * u
        u3 = u2 * u
        u4 = u3 * u
        u5 = u4 * u
        scale = 10.0 * u3 - 15.0 * u4 + 6.0 * u5

        if duration > 0.0:
            scale_velocity = (30.0 * u2 - 60.0 * u3 + 30.0 * u4) / duration
            scale_acceleration = (60.0 * u - 180.0 * u2 + 120.0 * u3) / (duration * duration)
        else:
            scale_velocity = 0.0
            scale_acceleration = 0.0

        delta = tuple(target[i] - start[i] for i in range(3))
        position = tuple(start[i] + delta[i] * scale for i in range(3))
        velocity = tuple(delta[i] * scale_velocity for i in range(3))
        acceleration = tuple(delta[i] * scale_acceleration for i in range(3))
        self.setpoint_pub.publish(
            self.make_scan_trajectory_target(
                position,
                velocity,
                acceleration,
                self.mission_yaw,
            )
        )
        rospy.loginfo_throttle(
            1.0,
            "[SMOOTH_TRAJECTORY] "
            f"target={label} progress={progress * 100.0:.0f}% "
            f"setpoint=({position[0]:.2f},{position[1]:.2f},{position[2]:.2f}) "
            f"velocity=({velocity[0]:.2f},{velocity[1]:.2f},{velocity[2]:.2f}) "
            f"acceleration=({acceleration[0]:.2f},{acceleration[1]:.2f},{acceleration[2]:.2f})"
        )
        return progress >= 1.0

    def publish_smooth_scan_target(self, anchor_index, center_forward, altitude, label):
        """沿最小 jerk 五次曲线发布扫描点轨迹。"""
        target = self.area_scan_anchor_xyz(anchor_index, center_forward, altitude)
        trajectory_key = (self.step, self.step_enter_time.to_nsec())
        return self.publish_smooth_position_target(
            target,
            trajectory_key,
            f"{label}扫描点{anchor_index}",
        )

    def process_area_scan_anchor(self, anchor_index, center_forward, altitude, label):
        """处理一个扫描点：到点稳定后开始计时，并只在稳定悬停窗口里采集 YOLO。"""
        x, y, z = self.area_scan_anchor_xyz(anchor_index, center_forward, altitude)
        trajectory_done = self.publish_smooth_scan_target(
            anchor_index,
            center_forward,
            altitude,
            label,
        )
        if not trajectory_done:
            self.hover_stable_count = 0
            self.scan_hold_start_time = rospy.Time(0)
            return False

        self.setpoint_pub.publish(self.make_position_target(x, y, z, self.mission_yaw))

        arrived = self.distance_to_xyz(x, y, z) < self.scan_arrive_thresh
        stable = self.is_flight_stable()
        if not (arrived and stable):
            self.hover_stable_count = 0
            self.scan_hold_start_time = rospy.Time(0)
            return False

        if self.scan_hold_start_time == rospy.Time(0):
            self.scan_hold_start_time = rospy.Time.now()
            forward_offset, left_offset = self.scan_offsets_flu[anchor_index]
            rospy.loginfo(
                f"{label}扫描点{anchor_index}已到达并稳定，开始计时采集: "
                f"forward={center_forward + forward_offset:.2f}, "
                f"left={left_offset:.2f}, hold={self.scan_hold_duration:.1f}s"
            )

        self.hover_stable_count += 1
        if self.hover_stable_count >= self.hover_stable_frames_need:
            self.update_bucket_memory()

        return (
            rospy.Time.now() - self.scan_hold_start_time
            >= rospy.Duration(self.scan_hold_duration)
        )

    def log_mission_geometry_once(self):
        """打印任务坐标到 Gazebo 世界坐标的换算结果，方便排查跑道/yaw 是否对齐。"""
        if self.mission_geometry_logged:
            return

        yaw_deg = math.degrees(self.mission_yaw)
        current_yaw_deg = math.degrees(self.current_yaw)
        rospy.loginfo(
            "任务坐标诊断: "
            f"home=({self.home_pose.pose.position.x:.2f}, "
            f"{self.home_pose.pose.position.y:.2f}, "
            f"{self.home_pose.pose.position.z:.2f}), "
            f"mission_yaw_mode={self.mission_yaw_mode}, "
            f"mission_yaw={yaw_deg:.2f}deg, "
            f"current_yaw={current_yaw_deg:.2f}deg"
        )

        drop_x, drop_y, drop_z = self.flu_point_from_home(
            self.drop_zone_forward, 0.0, self.search_altitude
        )
        rospy.loginfo(
            "投放区中心: "
            f"forward={self.drop_zone_forward:.2f}, left=0.00 -> "
            f"world=({drop_x:.2f}, {drop_y:.2f}, {drop_z:.2f})"
        )

        recon_x, recon_y, recon_z = self.flu_point_from_home(
            self.recon_zone_forward, 0.0, self.recon_scan_altitude
        )
        rospy.loginfo(
            "侦察区中心: "
            f"forward={self.recon_zone_forward:.2f}, left=0.00 -> "
            f"world=({recon_x:.2f}, {recon_y:.2f}, {recon_z:.2f})"
        )

        for index, (forward_offset, left_offset) in enumerate(self.scan_offsets_flu):
            forward = self.drop_zone_forward + forward_offset
            x, y, z = self.flu_point_from_home(
                forward,
                left_offset,
                self.search_altitude,
            )
            rospy.loginfo(
                f"投放区扫描点{index}: "
                f"forward={forward:.2f}, left={left_offset:.2f} -> "
                f"world=({x:.2f}, {y:.2f}, {z:.2f})"
            )

        self.mission_geometry_logged = True

    def mission_loop(self):
        """主状态机。

        这一版先把：
        起飞 -> 搜索高度 -> 三点悬停扫描 -> 桶位缓存 -> 选目标
        这条线搭起来。
        """
        while not rospy.is_shutdown():
            if not self.connected:
                self.publish_hold()
                self.rate.sleep()
                continue

            self.diagnostic_state_tick()

            if self.step == "WAIT_CONNECT":
                if not self.have_home_lock_pose():
                    rospy.loginfo_throttle(
                        2.0,
                        f"waiting local pose samples: "
                        f"{self.valid_pose_samples}/{self.home_lock_samples}"
                    )
                    self.rate.sleep()
                    continue

                self.home_pose = PoseStamped()
                self.home_pose.pose.position.x = self.current_pose.pose.position.x
                self.home_pose.pose.position.y = self.current_pose.pose.position.y
                self.home_pose.pose.position.z = self.current_pose.pose.position.z
                self.mission_yaw = self.select_mission_yaw()
                rospy.loginfo(
                    "HOME_LOCKED: "
                    f"home=({self.home_pose.pose.position.x:.3f}, "
                    f"{self.home_pose.pose.position.y:.3f}, "
                    f"{self.home_pose.pose.position.z:.3f}), "
                    f"mission_yaw_deg={math.degrees(self.mission_yaw):.2f}, "
                    f"current_yaw_deg={math.degrees(self.current_yaw):.2f}"
                )
                center_x, center_y, center_z = self.flu_point_from_home(
                    self.drop_zone_forward, 0.0, self.search_altitude
                )
                self.search_center_pose = self.make_pose_stamped(center_x, center_y, center_z)
                self.log_mission_geometry_once()
                self.step = "PREPARE_OFFBOARD"
                self.step_enter_time = rospy.Time.now()

            elif self.step == "PREPARE_OFFBOARD":
                self.prepare_manual_offboard()
                if self.armed and self.mode == "OFFBOARD":
                    self.ensure_servo_closed_after_arm()
                    rospy.loginfo("检测到已解锁且处于 OFFBOARD，开始执行 mission5")
                    self.enter_step("TAKEOFF_TO_START_ALT")

            elif self.step == "TAKEOFF_TO_START_ALT":
                # 先在起飞点原地上升到 takeoff_altitude，再开始往投放区飞。
                # 这样比直接斜向飞到投放区搜索高度更保守，也方便上电后观察状态。
                takeoff_x, takeoff_y, takeoff_z = self.flu_point_from_home(
                    0.0, 0.0, self.takeoff_altitude
                )
                self.publish_hold(takeoff_x, takeoff_y, takeoff_z, self.mission_yaw)
                if self.distance_to_xyz(takeoff_x, takeoff_y, takeoff_z) < 0.35:
                    if self.is_flight_stable():
                        self.enter_step("GO_DROP_ZONE_SEARCH_CENTER")

            elif self.step == "GO_DROP_ZONE_SEARCH_CENTER":
                # 【修改 2026-09-30】由"限速前瞻"改为最小 jerk 五次曲线：
                # 轨迹自带位置+速度+加速度前馈，终点速度/加速度归零，解决一顿一顿问题。
                # 【修改 2026-09-30】目标由"投放区中心"改为"第一个扫描点(左)"，
                # 起飞后直接朝左飞，不再先绕中心。
                x, y, z = self.area_scan_anchor_xyz(
                    0, self.drop_zone_forward, self.search_altitude
                )
                done = self.publish_smooth_position_target(
                    (x, y, z),
                    (self.step, self.step_enter_time.to_nsec()),
                    "投放区巡航",
                    speed_limit=self.cruise_speed,
                )
                if done and self.is_flight_stable():
                    self.step = "SCAN_ANCHOR_0"
                    self.step_enter_time = rospy.Time.now()
                    self.scan_index = 0
                    self.hover_stable_count = 0
                    self.scan_hold_start_time = rospy.Time(0)
                    self.bucket_memory = []
                    # 【修改 2026-09-30】重置帧去重标记，确保新一次扫描第一帧能被处理。
                    self.last_memory_seq = -1

            elif self.step.startswith("SCAN_ANCHOR_"):
                scan_done = self.process_area_scan_anchor(
                    self.scan_index,
                    self.drop_zone_forward,
                    self.search_altitude,
                    "投放区",
                )
                if scan_done:
                    self.scan_index += 1
                    self.hover_stable_count = 0
                    self.scan_hold_start_time = rospy.Time(0)
                    self.step_enter_time = rospy.Time.now()

                    if self.scan_index >= len(self.scan_offsets_flu):
                        self.step = "MERGE_BUCKET_MEMORY"
                    else:
                        self.step = f"SCAN_ANCHOR_{self.scan_index}"

            elif self.step == "MERGE_BUCKET_MEMORY":
                best = self.get_best_bucket_list()
                if not best:
                    self.bucket_memory = []
                    self.target_buckets = []
                    self.current_target_index = 0
                    rospy.logwarn("三个扫描点都没有形成可靠桶位，在第三个扫描点保底投放全部载荷")
                    self.enter_payload_release("三点扫描未识别到可靠桶位")
                else:
                    self.bucket_memory = best
                    self.target_buckets = best[:2]
                    self.current_target_index = 0
                    self.reacquire_retry_count = 0
                    rospy.loginfo(
                        f"已记忆桶位数量: {len(self.bucket_memory)}，准备投放前 {len(self.target_buckets)} 个目标"
                    )
                    for idx, bucket in enumerate(self.bucket_memory, start=1):
                        rospy.loginfo(self.format_bucket(bucket, idx))
                    if len(self.target_buckets) < 2:
                        rospy.logwarn("只识别到 1 个可靠桶位，该目标成功或保底投弹时都将全开舵机")
                    self.enter_step("GO_TARGET_BUCKET")

            elif self.step == "GO_TARGET_BUCKET":
                # 用搜索高度扫描得到的粗坐标，飞到当前目标桶上方 reacquire_altitude。
                # 注意：这里的世界坐标只负责“带到附近”，不是最终释放依据。
                bucket = self.current_target_bucket()
                if bucket is None:
                    self.enter_step("CLIMB_TO_3M_AFTER_RELEASE")
                else:
                    rospy.loginfo_throttle(
                        2.0,
                        "飞向当前投放桶粗坐标: "
                        + self.format_bucket(bucket, self.current_target_index + 1),
                    )
                    self.publish_bucket_target(bucket, self.reacquire_altitude)
                    dist = self.distance_to_xyz(
                        bucket["world_x"],
                        bucket["world_y"],
                        self.mission_altitude_to_z(self.reacquire_altitude),
                    )
                    if dist < self.position_arrive_thresh and self.is_flight_stable():
                        self.last_seen_target_time = rospy.Time.now()
                        self.enter_step("REACQUIRE_AT_3M")

            elif self.step == "REACQUIRE_AT_3M":
                # Correct once, settle, then wait for a new image; ignore a single missed detection.
                bucket = self.current_target_bucket()
                if bucket is None:
                    self.enter_step("CLIMB_TO_3M_AFTER_RELEASE")
                else:
                    box = self.get_center_target_box()
                    if box is None:
                        hold_x = self.visual_target_x if self.visual_target_x is not None else self.current_pose.pose.position.x
                        hold_y = self.visual_target_y if self.visual_target_y is not None else self.current_pose.pose.position.y
                        self.publish_hold(hold_x, hold_y, self.mission_altitude_to_z(self.reacquire_altitude), self.mission_yaw)
                        lost_for = max(0.0, (rospy.Time.now() - self.last_seen_target_time).to_sec())
                        rospy.loginfo_throttle(1.0, f"{self.reacquire_altitude:.1f}m target missing for {lost_for:.2f}s; hold last visual target")
                        if self.reacquire_failed():
                            self.reacquire_retry_count += 1
                            self.diag_reacquire_retries += 1
                            rospy.logwarn(
                                f"{self.reacquire_altitude:.1f}m target lost continuously; "
                                f"retry {self.reacquire_retry_count}/{self.max_reacquire_retries} from coarse position"
                            )
                            self.last_seen_target_time = rospy.Time.now()
                            if self.reacquire_retry_count >= self.max_reacquire_retries:
                                rospy.logwarn("粗定位重捕获次数耗尽，在当前位置保底投弹")
                                self.last_seen_target_time = rospy.Time(0)
                                self.reacquire_retry_count = 0
                                self.enter_payload_release("粗定位重捕获次数耗尽")
                            else:
                                self.enter_step("GO_TARGET_BUCKET")
                    else:
                        self.last_seen_target_time = rospy.Time.now()
                        self.reacquire_retry_count = 0
                        centered = self.is_box_centered(box, self.reacquire_center_thresh)
                        if centered:
                            # Freeze XY inside the descent gate instead of chasing the 35 px final deadband.
                            if self.center_stable_count == 0:
                                self.visual_target_x = self.current_pose.pose.position.x
                                self.visual_target_y = self.current_pose.pose.position.y
                            self.visual_target_z = self.mission_altitude_to_z(self.reacquire_altitude)
                            self.publish_hold(self.visual_target_x, self.visual_target_y, self.visual_target_z, self.mission_yaw)
                            new_frame = self.latest_boxes_seq != self.last_reacquire_counted_seq
                            if new_frame and self.is_image_after_visual_settle():
                                self.last_reacquire_counted_seq = self.latest_boxes_seq
                                if self.is_flight_stable():
                                    if self.center_stable_count == 0:
                                        self.reacquire_center_since = rospy.Time.now()
                                    self.center_stable_count += 1
                                else:
                                    self.center_stable_count = max(0, self.center_stable_count - 1)
                                    if self.center_stable_count == 0:
                                        self.reacquire_center_since = rospy.Time(0)
                            stable_time = 0.0
                            if self.reacquire_center_since != rospy.Time(0):
                                stable_time = (rospy.Time.now() - self.reacquire_center_since).to_sec()
                            pixel_dx = abs(box["cx"] - self.center_pixel_x)
                            pixel_dy = abs(box["cy"] - self.center_pixel_y)
                            vx = self.current_velocity.linear.x
                            vy = self.current_velocity.linear.y
                            vz = self.current_velocity.linear.z
                            speed_3d = math.sqrt(vx * vx + vy * vy + vz * vz)
                            roll, pitch, _ = self.get_rpy()
                            flight_stable = (
                                speed_3d < 0.35
                                and abs(roll) < 0.18
                                and abs(pitch) < 0.18
                            )
                            rospy.loginfo_throttle(
                                1.0,
                                "[REACQUIRE_GATE] "
                                f"centered={centered} dx={pixel_dx:.1f}px dy={pixel_dy:.1f}px "
                                f"new_frame={new_frame} "
                                f"after_settle={self.is_image_after_visual_settle()} "
                                f"flight_stable={flight_stable} speed_3d={speed_3d:.3f}m/s "
                                f"roll={math.degrees(roll):.2f}deg pitch={math.degrees(pitch):.2f}deg "
                                f"frames={self.center_stable_count}/{self.reacquire_stable_frames_need} "
                                f"stable_time={stable_time:.2f}/{self.reacquire_stable_time:.2f}s "
                                f"image_age={self.image_age_seconds():.3f}s"
                            )
                            if self.center_stable_count >= self.reacquire_stable_frames_need and stable_time >= self.reacquire_stable_time:
                                self.enter_step("DESCEND_TO_1M")
                        else:
                            self.center_stable_count = 0
                            self.reacquire_center_since = rospy.Time(0)
                            self.publish_visual_centering(
                                box, self.reacquire_altitude,
                                self.reacquire_visual_step,
                                self.reacquire_correction_gain,
                            )

            elif self.step == "DESCEND_TO_1M":
                # 短暂漏检时保持当前高度；连续丢失超时后在当前位置保底投弹。
                box = self.get_center_target_box()
                if box is None:
                    hold_x = self.visual_target_x if self.visual_target_x is not None else self.current_pose.pose.position.x
                    hold_y = self.visual_target_y if self.visual_target_y is not None else self.current_pose.pose.position.y
                    self.publish_hold(hold_x, hold_y, self.current_pose.pose.position.z, self.mission_yaw)
                    rospy.loginfo_throttle(1.0, "Brief target miss during descent; hold position")
                    if self.reacquire_failed():
                        rospy.logwarn(
                            f"Target lost continuously before {self.final_altitude:.1f}m; "
                            "release payload at current position"
                        )
                        self.enter_payload_release("下降过程中连续丢失目标")
                else:
                    self.last_seen_target_time = rospy.Time.now()
                    self.publish_visual_centering(box, self.final_altitude, self.final_visual_step)
                    final_z = self.mission_altitude_to_z(self.final_altitude)
                    if abs(self.current_pose.pose.position.z - final_z) < 0.25:
                        self.enter_step("CENTER_FINE_AT_1M")

            elif self.step == "CENTER_FINE_AT_1M":
                # 末端精对准最多等待 final_force_release_timeout，超时后保底投弹。
                box = self.get_center_target_box()
                fine_elapsed = (rospy.Time.now() - self.step_enter_time).to_sec()
                if fine_elapsed >= self.final_force_release_timeout:
                    rospy.logwarn(
                        f"末端精对准已持续 {fine_elapsed:.1f}s，"
                        "超过上限，在当前位置保底投弹"
                    )
                    self.enter_payload_release("末端精对准超过时间上限")
                elif box is None:
                    hold_x = self.visual_target_x if self.visual_target_x is not None else self.current_pose.pose.position.x
                    hold_y = self.visual_target_y if self.visual_target_y is not None else self.current_pose.pose.position.y
                    self.publish_hold(hold_x, hold_y, self.mission_altitude_to_z(self.final_altitude), self.mission_yaw)
                    rospy.loginfo_throttle(1.0, "Brief target miss at 1m; hold position")
                    if self.reacquire_failed():
                        rospy.logwarn(
                            f"Target lost continuously at {self.final_altitude:.1f}m; "
                            "release payload at current position"
                        )
                        self.enter_payload_release("末端精对准连续丢失目标")
                else:
                    self.last_seen_target_time = rospy.Time.now()
                    self.publish_visual_centering(
                        box,
                        self.final_altitude,
                        self.final_visual_step,
                    )
                    final_z = self.mission_altitude_to_z(self.final_altitude)
                    center_ok = self.is_box_centered(box, self.final_center_thresh)
                    release_safe = self.is_release_motion_safe(final_z)
                    height_error = abs(self.current_pose.pose.position.z - final_z)
                    speed_xy = self.horizontal_speed()
                    speed_z = abs(self.current_velocity.linear.z)
                    pixel_dx = abs(box["cx"] - self.center_pixel_x)
                    pixel_dy = abs(box["cy"] - self.center_pixel_y)
                    rospy.loginfo_throttle(
                        1.0,
                        "[DROP_GATE] "
                        f"center_ok={center_ok} release_safe={release_safe} "
                        f"pixel_error=({pixel_dx:.1f},{pixel_dy:.1f})px "
                        f"height_error={height_error:.3f}/{self.release_height_tolerance:.3f}m "
                        f"vxy={speed_xy:.3f}/{self.release_horizontal_speed_thresh:.3f}m/s "
                        f"vz={speed_z:.3f}/{self.release_vertical_speed_thresh:.3f}m/s "
                        f"frames={self.center_stable_count}/{self.final_stable_frames_need} "
                        f"image_age={self.image_age_seconds():.3f}s"
                    )
                    if center_ok and release_safe:
                        self.center_stable_count += 1
                    else:
                        self.center_stable_count = 0

                    if self.center_stable_count >= self.final_stable_frames_need:
                        self.enter_payload_release("末端精对准成功")

            elif self.step == "RELEASE_PAYLOAD":
                # 正常精投和保底投弹都冻结进入本状态时的实际位置与高度。
                self.publish_hold(
                    self.release_hold_x,
                    self.release_hold_y,
                    self.release_hold_z,
                    self.mission_yaw,
                )
                label = "half" if self.release_actuator_value == 0.0 else "full"
                self.log_release_snapshot(label, self.release_actuator_value)
                try:
                    if self.release_actuator_value == 0.0:
                        response = self.set_servo_half_open()
                    else:
                        response = self.set_servo_full_open()
                    rospy.loginfo(
                        "投弹命令返回: "
                        f"reason={self.release_reason}, "
                        f"actuator={self.release_actuator_value:.1f}, response={response}"
                    )
                except Exception as exc:
                    rospy.logwarn(
                        "投弹命令失败: "
                        f"reason={self.release_reason}, "
                        f"actuator={self.release_actuator_value:.1f}, error={exc}"
                    )
                self.release_done_time = rospy.Time.now()
                self.enter_step("AFTER_RELEASE_PAYLOAD")

            elif self.step == "AFTER_RELEASE_PAYLOAD":
                # 舵机动作后保持释放点 1 秒，再去第二个目标或侦察区。
                self.publish_hold(
                    self.release_hold_x,
                    self.release_hold_y,
                    self.release_hold_z,
                    self.mission_yaw,
                )
                if rospy.Time.now() - self.release_done_time > rospy.Duration(self.release_hold_time):
                    if self.release_continue_to_next_target:
                        self.current_target_index += 1
                        self.reacquire_retry_count = 0
                        rospy.loginfo("第一个目标投弹完成，继续飞往第二个目标")
                        self.enter_step("GO_TARGET_BUCKET")
                    else:
                        rospy.loginfo("投弹区任务完成，转入侦察区流程")
                        self.enter_step("GO_RECON_ZONE_SEARCH_CENTER")

            elif self.step == "CLIMB_TO_3M_AFTER_RELEASE":
                # 保留这个状态作为安全兜底；正常流程第二次释放后会直接去侦察区。
                reacquire_z = self.mission_altitude_to_z(self.reacquire_altitude)
                self.publish_hold(z=reacquire_z, yaw=self.mission_yaw)
                if (
                    abs(self.current_pose.pose.position.z - reacquire_z) < 0.25
                    and self.is_flight_stable()
                ):
                    rospy.loginfo(f"两次投放流程结束，已上升到 {self.reacquire_altitude:.1f}m")
                    self.enter_step("GO_RECON_ZONE_SEARCH_CENTER")

            elif self.step == "GO_RECON_ZONE_SEARCH_CENTER":
                # 【修改 2026-09-30】同上，改用最小 jerk 五次曲线。
                # 【修改 2026-09-30】目标由"侦察区中心"改为"第一个扫描点(左)"，直接飞左点。
                x, y, z = self.area_scan_anchor_xyz(
                    0, self.recon_zone_forward, self.recon_scan_altitude
                )
                done = self.publish_smooth_position_target(
                    (x, y, z),
                    (self.step, self.step_enter_time.to_nsec()),
                    "侦察区巡航",
                    speed_limit=self.cruise_speed,
                )
                if done and self.is_flight_stable():
                    self.scan_index = 0
                    self.hover_stable_count = 0
                    self.scan_hold_start_time = rospy.Time(0)
                    self.bucket_memory = []
                    self.recon_buckets = []
                    self.recon_bucket_index = 0
                    self.recon_bucket_hold_start_time = rospy.Time(0)
                    # 【修改 2026-09-30】重置帧去重标记，确保侦察区第一帧能被处理。
                    self.last_memory_seq = -1
                    self.enter_step("RECON_SCAN_ANCHOR_0")

            elif self.step.startswith("RECON_SCAN_ANCHOR_"):
                # 侦察区扫描，逻辑和投放区扫描一致。
                scan_done = self.process_area_scan_anchor(
                    self.scan_index,
                    self.recon_zone_forward,
                    self.recon_scan_altitude,
                    "侦察区",
                )
                if scan_done:
                    self.scan_index += 1
                    self.hover_stable_count = 0
                    self.scan_hold_start_time = rospy.Time(0)
                    self.step_enter_time = rospy.Time.now()

                    if self.scan_index >= len(self.scan_offsets_flu):
                        # 侦察区扫描结束后，最多访问 5 个可靠筒位；不投放，只在
                        # 每个筒上方 2 m 悬停 1 s，完成后再返航。
                        recon_candidates = self.get_best_bucket_list(
                            limit=self.max_recon_buckets
                        )
                        self.recon_buckets = self.sort_buckets_by_mission_order(
                            recon_candidates
                        )
                        self.recon_bucket_index = 0
                        self.recon_bucket_hold_start_time = rospy.Time(0)
                        if not self.recon_buckets:
                            rospy.logwarn("侦察区没有可靠筒位，跳过筒位访问，直接返航")
                            self.enter_step("RETURN_HOME")
                        else:
                            rospy.loginfo(
                                f"侦察区扫描完成，准备访问 {len(self.recon_buckets)} 个筒位"
                            )
                            for idx, bucket in enumerate(self.recon_buckets, start=1):
                                rospy.loginfo(
                                    "侦察筒位访问目标: "
                                    + self.format_bucket(bucket, idx)
                                )
                            self.enter_step("RECON_GO_TO_BUCKET")
                    else:
                        self.step = f"RECON_SCAN_ANCHOR_{self.scan_index}"

            elif self.step == "RECON_GO_TO_BUCKET":
                # 逐个飞到侦察区已记录筒位的正上方 2 m；这里只访问，不投放。
                if self.recon_bucket_index >= len(self.recon_buckets):
                    self.enter_step("RETURN_HOME")
                else:
                    bucket = self.recon_buckets[self.recon_bucket_index]
                    target = (
                        bucket["world_x"],
                        bucket["world_y"],
                        self.mission_altitude_to_z(self.reacquire_altitude),
                    )
                    done = self.publish_smooth_position_target(
                        target,
                        (self.step, self.step_enter_time.to_nsec()),
                        f"侦察筒位{self.recon_bucket_index + 1}",
                        speed_limit=self.cruise_speed,
                    )
                    if done and self.distance_to_xyz(*target) < self.position_arrive_thresh and self.is_flight_stable():
                        self.recon_bucket_hold_start_time = rospy.Time.now()
                        rospy.loginfo(
                            f"已到达侦察筒位 {self.recon_bucket_index + 1}，"
                            f"在 {self.reacquire_altitude:.1f}m 高度悬停 "
                            f"{self.recon_bucket_hold_duration:.1f}s"
                        )
                        self.enter_step("RECON_HOLD_BUCKET")

            elif self.step == "RECON_HOLD_BUCKET":
                # 持续发送固定目标点，避免悬停阶段沿用旧轨迹目标。
                bucket = self.recon_buckets[self.recon_bucket_index]
                hold_z = self.mission_altitude_to_z(self.reacquire_altitude)
                self.publish_hold(
                    bucket["world_x"],
                    bucket["world_y"],
                    hold_z,
                    self.mission_yaw,
                )
                if (
                    rospy.Time.now() - self.recon_bucket_hold_start_time
                    >= rospy.Duration(self.recon_bucket_hold_duration)
                ):
                    self.recon_bucket_index += 1
                    self.recon_bucket_hold_start_time = rospy.Time(0)
                    if self.recon_bucket_index >= len(self.recon_buckets):
                        rospy.loginfo("侦察区筒位访问完成，开始返航")
                        self.enter_step("RETURN_HOME")
                    else:
                        self.enter_step("RECON_GO_TO_BUCKET")

            elif self.step == "RETURN_HOME":
                # 【修改 2026-09-30】返航由"先原地调高、再水平返航"两段式，改为
                # 从当前位置（侦察区最右点）直接沿最小 jerk 五次曲线飞回起飞点上方，
                # 一次到位，不再中途停留。
                x, y, z = self.flu_point_from_home(0.0, 0.0, self.return_home_altitude)
                done = self.publish_smooth_position_target(
                    (x, y, z),
                    (self.step, self.step_enter_time.to_nsec()),
                    "返航",
                    speed_limit=self.cruise_speed,
                )
                if done and self.is_flight_stable():
                    rospy.loginfo(
                        f"已回到起飞点上方 {self.return_home_altitude:.1f}m，准备慢速下降"
                    )
                    self.enter_step("OFFBOARD_SLOW_LAND")

            elif self.step == "OFFBOARD_SLOW_LAND":
                # 返航到起点上方后，使用低速最小 jerk 轨迹下降到低高度，
                # 再交给 PX4 AUTO.LAND 处理最后触地。
                x, y, z = self.flu_point_from_home(0.0, 0.0, self.offboard_land_altitude)
                descent_done = self.publish_smooth_position_target(
                    (x, y, z),
                    (self.step, self.step_enter_time.to_nsec()),
                    "返航后低速下降",
                    speed_limit=self.offboard_land_speed,
                    acceleration_limit=0.20,
                    jerk_limit=0.20,
                )
                horizontal_error = math.sqrt(
                    (self.current_pose.pose.position.x - x) ** 2
                    + (self.current_pose.pose.position.y - y) ** 2
                )
                height_error = abs(self.current_pose.pose.position.z - z)
                horizontal_speed = self.horizontal_speed()
                vertical_speed = abs(self.current_velocity.linear.z)
                rospy.loginfo_throttle(
                    1.0,
                    "[LAND_HANDOFF] "
                    f"horizontal_error={horizontal_error:.3f}/0.800m "
                    f"height_error={height_error:.3f}/0.150m "
                    f"vxy={horizontal_speed:.3f}/0.400m/s "
                    f"vz={vertical_speed:.3f}/0.150m/s",
                )
                if (
                    descent_done
                    and horizontal_error < 0.80
                    and height_error < 0.15
                    and horizontal_speed < 0.40
                    and vertical_speed < 0.15
                ):
                    rospy.loginfo(
                        f"已慢速下降到 {self.offboard_land_altitude:.1f}m，切 AUTO.LAND"
                    )
                    self.enter_step("AUTO_LAND")

            elif self.step == "AUTO_LAND":
                # 切 AUTO.LAND 后，降落过程交给 PX4。
                # 这里每 2 秒重发一次模式请求，和原 mission 代码风格一致。
                if self.mode != "AUTO.LAND":
                    x, y, z = self.flu_point_from_home(0.0, 0.0, self.offboard_land_altitude)
                    self.publish_hold(x, y, z, self.mission_yaw)

                if rospy.Time.now() - self.last_land_request_time > rospy.Duration(2.0):
                    rospy.loginfo("AUTO.LAND")
                    self.set_auto_land()
                    self.last_land_request_time = rospy.Time.now()

                if self.mode == "AUTO.LAND":
                    self.step = "MISSION5_ALL_DONE"

            elif self.step == "MISSION5_ALL_DONE":
                # 已经进入自动降落/任务结束状态，不再发送新的位置目标。
                pass

            elif self.step == "WAIT_FOR_NEXT_DEFINITION":
                # 预留状态：当前完整流程已不再使用。
                self.publish_hold(
                    self.search_center_pose.pose.position.x,
                    self.search_center_pose.pose.position.y,
                    self.search_center_pose.pose.position.z,
                    self.mission_yaw,
                )

            self.rate.sleep()


def main():
    """程序入口。"""
    node = Mission()
    node.mission_loop()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
