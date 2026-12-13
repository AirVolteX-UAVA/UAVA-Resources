#!/usr/bin/env python3

import math

import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import (
    CommandLong,
    SetMode,
    SetModeRequest,
)
from tf.transformations import euler_from_quaternion


class SimpleFlightAndServoTest:
    def __init__(self):
        rospy.init_node("MISSION4_TEST_NODE")
        self.rate = rospy.Rate(20)

        self.mavros_ns = rospy.get_param("~mavros_ns", "/mavros").rstrip("/")
        self.takeoff_altitude = rospy.get_param("~takeoff_altitude", 1.0)
        self.forward_distance = rospy.get_param("~forward_distance", 2.0)
        self.cruise_speed = rospy.get_param("~cruise_speed", 0.5)
        self.approach_speed = rospy.get_param("~approach_speed", 0.25)
        self.slow_nav_radius = rospy.get_param("~slow_nav_radius", 0.7)
        self.nav_lookahead_time = rospy.get_param("~nav_lookahead_time", 1.2)
        self.land_handoff_altitude = rospy.get_param("~land_handoff_altitude", 0.15)
        self.land_speed = rospy.get_param("~land_speed", 0.15)
        self.arrive_thresh = rospy.get_param("~arrive_thresh", 0.15)
        self.enable_servo_command = rospy.get_param("~enable_servo_command", True)
        self.servo_value = rospy.get_param("~servo_value", 0.5)
        self.servo_hold_duration = rospy.get_param("~servo_hold_duration", 1.0)
        self.offboard_warmup_frames = rospy.get_param("~offboard_warmup_frames", 100)

        self.current_state = State()
        self.current_pose = PoseStamped()
        self.current_velocity = TwistStamped()
        self.current_yaw = 0.0
        self.home_pose = None
        self.mission_yaw = 0.0
        self.step = "WAIT_CONNECT"
        self.last_land_request_time = rospy.Time(0)
        self.offboard_warmup_done = False
        self.servo_sent = False
        self.servo_start_time = None
        self.pose_received = False

        self.setpoint_pub = rospy.Publisher(
            f"{self.mavros_ns}/setpoint_raw/local", PositionTarget, queue_size=10
        )

        self.state_sub = rospy.Subscriber(
            f"{self.mavros_ns}/state", State, self.state_cb
        )
        self.pose_sub = rospy.Subscriber(
            f"{self.mavros_ns}/local_position/pose", PoseStamped, self.pose_cb
        )
        self.velocity_sub = rospy.Subscriber(
            f"{self.mavros_ns}/local_position/velocity_local",
            TwistStamped,
            self.velocity_cb,
        )

        set_mode_service = f"{self.mavros_ns}/set_mode"
        command_service = f"{self.mavros_ns}/cmd/command"
        rospy.loginfo(f"使用 MAVROS 命名空间: {self.mavros_ns}")
        rospy.wait_for_service(set_mode_service)
        rospy.wait_for_service(command_service)

        self.set_mode_srv = rospy.ServiceProxy(set_mode_service, SetMode)
        self.command_srv = rospy.ServiceProxy(command_service, CommandLong)

    def state_cb(self, msg):
        self.current_state = msg

    def pose_cb(self, msg):
        self.current_pose = msg
        q = msg.pose.orientation
        _, _, self.current_yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.pose_received = True

    def velocity_cb(self, msg):
        self.current_velocity = msg

    def make_position_target(self, x, y, z, yaw):
        msg = PositionTarget()
        msg.header.stamp = rospy.Time.now()
        msg.coordinate_frame = 1
        msg.type_mask = (
            PositionTarget.IGNORE_AFX
            | PositionTarget.IGNORE_AFY
            | PositionTarget.IGNORE_AFZ
            | PositionTarget.IGNORE_YAW_RATE
        )
        msg.position.x = x
        msg.position.y = y
        msg.position.z = z
        msg.yaw = yaw
        return msg

    def publish_hold(self, x=None, y=None, z=None, yaw=None):
        if x is None:
            x = self.current_pose.pose.position.x
        if y is None:
            y = self.current_pose.pose.position.y
        if z is None:
            z = self.current_pose.pose.position.z
        if yaw is None:
            yaw = self.current_yaw
        self.setpoint_pub.publish(self.make_position_target(x, y, z, yaw))

    def publish_limited_position(self, target_x, target_y, target_z, yaw,
                                 cruise_speed=None, approach_speed=None):
        if cruise_speed is None:
            cruise_speed = self.cruise_speed
        if approach_speed is None:
            approach_speed = self.approach_speed

        current_x = self.current_pose.pose.position.x
        current_y = self.current_pose.pose.position.y
        current_z = self.current_pose.pose.position.z
        dx = target_x - current_x
        dy = target_y - current_y
        dz = target_z - current_z
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        if dist < 1e-6:
            self.publish_hold(target_x, target_y, target_z, yaw)
            return

        speed = approach_speed if dist < self.slow_nav_radius else cruise_speed
        lookahead = max(0.10, speed * self.nav_lookahead_time)
        step = min(dist, lookahead)
        scale = step / dist
        self.publish_hold(
            current_x + dx * scale,
            current_y + dy * scale,
            current_z + dz * scale,
            yaw,
        )

    def flu_offset_to_enu(self, forward, left, up):
        cos_yaw = math.cos(self.mission_yaw)
        sin_yaw = math.sin(self.mission_yaw)
        return (
            forward * cos_yaw - left * sin_yaw,
            forward * sin_yaw + left * cos_yaw,
            up,
        )

    def flu_point_from_home(self, forward, left, up):
        dx, dy, dz = self.flu_offset_to_enu(forward, left, up)
        return (
            self.home_pose.pose.position.x + dx,
            self.home_pose.pose.position.y + dy,
            self.home_pose.pose.position.z + dz,
        )

    def record_home_and_yaw(self):
        self.home_pose = PoseStamped()
        self.home_pose.pose.position.x = self.current_pose.pose.position.x
        self.home_pose.pose.position.y = self.current_pose.pose.position.y
        self.home_pose.pose.position.z = self.current_pose.pose.position.z
        self.mission_yaw = self.current_yaw

    def distance_to_xyz(self, x, y, z):
        dx = self.current_pose.pose.position.x - x
        dy = self.current_pose.pose.position.y - y
        dz = self.current_pose.pose.position.z - z
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    def is_stable(self):
        vx = self.current_velocity.twist.linear.x
        vy = self.current_velocity.twist.linear.y
        vz = self.current_velocity.twist.linear.z
        return math.sqrt(vx * vx + vy * vy + vz * vz) < 0.18

    def prepare_manual_offboard(self):
        """预热 OFFBOARD setpoint，并等待人工解锁和人工切换 OFFBOARD。"""
        if not self.offboard_warmup_done:
            rospy.loginfo(
                f"开始发送 {self.offboard_warmup_frames} 帧 OFFBOARD 预热 setpoint"
            )
            for _ in range(self.offboard_warmup_frames):
                self.publish_hold()
                self.rate.sleep()
            self.offboard_warmup_done = True
            rospy.loginfo("OFFBOARD 预热完成，请用遥控器人工解锁并切换到 OFFBOARD")

        self.publish_hold()
        rospy.loginfo_throttle(
            2.0,
            f"等待人工启动: armed={self.current_state.armed}, "
            f"mode={self.current_state.mode}"
        )

    def set_auto_land(self):
        req = SetModeRequest()
        req.custom_mode = "AUTO.LAND"
        try:
            return self.set_mode_srv(req)
        except Exception as exc:
            rospy.logwarn(f"切换 AUTO.LAND 失败: {exc}")
            return None

    def send_servo_actuator(self, value):
        if not self.enable_servo_command:
            rospy.loginfo(f"跳过舵机命令: actuator={value:.2f}")
            return "servo_disabled"

        cmd = CommandLong()
        cmd.broadcast = False
        cmd.command = 187
        cmd.confirmation = 0
        cmd.param1 = float(value)
        cmd.param2 = 0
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

    def run(self):
        while not rospy.is_shutdown():
            if not self.current_state.connected or not self.pose_received:
                self.publish_hold()
                rospy.loginfo_throttle(
                    2.0,
                    f"等待 MAVROS/local_position: connected={self.current_state.connected}, "
                    f"pose_received={self.pose_received}"
                )
                self.rate.sleep()
                continue

            if self.step == "WAIT_CONNECT":
                self.record_home_and_yaw()
                rospy.loginfo(
                    "飞行测试开始: "
                    f"takeoff={self.takeoff_altitude:.2f}m, "
                    f"servo={self.servo_value:.2f}, "
                    f"forward={self.forward_distance:.2f}m, "
                    f"current_yaw={math.degrees(self.current_yaw):.2f}deg"
                )
                self.step = "PREPARE_OFFBOARD"

            elif self.step == "PREPARE_OFFBOARD":
                self.prepare_manual_offboard()
                if self.current_state.armed and self.current_state.mode == "OFFBOARD":
                    self.record_home_and_yaw()
                    rospy.loginfo(
                        "检测到已解锁且处于 OFFBOARD，开始飞行测试: "
                        f"home=({self.home_pose.pose.position.x:.2f}, "
                        f"{self.home_pose.pose.position.y:.2f}, "
                        f"{self.home_pose.pose.position.z:.2f}), "
                        f"mission_yaw={math.degrees(self.mission_yaw):.2f}deg"
                    )
                    self.step = "TAKEOFF"

            elif self.step == "TAKEOFF":
                x, y, z = self.flu_point_from_home(0.0, 0.0, self.takeoff_altitude)
                self.publish_limited_position(x, y, z, self.mission_yaw)
                if self.distance_to_xyz(x, y, z) < self.arrive_thresh and self.is_stable():
                    rospy.loginfo("已到达起飞高度，准备释放舵机")
                    self.step = "RELEASE_SERVO"

            elif self.step == "RELEASE_SERVO":
                x, y, z = self.flu_point_from_home(0.0, 0.0, self.takeoff_altitude)
                self.publish_hold(x, y, z, self.mission_yaw)
                if not self.servo_sent:
                    try:
                        response = self.send_servo_actuator(self.servo_value)
                        rospy.loginfo(f"起飞后舵机释放返回: {response}")
                    except Exception as exc:
                        rospy.logwarn(f"起飞后舵机释放失败: {exc}")
                    self.servo_sent = True
                    self.servo_start_time = rospy.Time.now()
                elif rospy.Time.now() - self.servo_start_time > rospy.Duration(
                    self.servo_hold_duration
                ):
                    rospy.loginfo("舵机释放等待完成，准备前飞")
                    self.step = "FORWARD_2M"

            elif self.step == "FORWARD_2M":
                x, y, z = self.flu_point_from_home(
                    self.forward_distance, 0.0, self.takeoff_altitude
                )
                self.publish_limited_position(x, y, z, self.mission_yaw)
                if self.distance_to_xyz(x, y, z) < self.arrive_thresh and self.is_stable():
                    rospy.loginfo("已前飞到目标点，准备返回起点")
                    self.step = "RETURN_HOME"

            elif self.step == "RETURN_HOME":
                x, y, z = self.flu_point_from_home(0.0, 0.0, self.takeoff_altitude)
                self.publish_limited_position(x, y, z, self.mission_yaw)
                if self.distance_to_xyz(x, y, z) < self.arrive_thresh and self.is_stable():
                    rospy.loginfo("已回到起点上方，准备慢速下降")
                    self.step = "SLOW_LAND"

            elif self.step == "SLOW_LAND":
                x, y, z = self.flu_point_from_home(0.0, 0.0, self.land_handoff_altitude)
                self.publish_limited_position(
                    x, y, z, self.mission_yaw, self.land_speed, self.land_speed
                )
                if self.distance_to_xyz(x, y, z) < 0.08 and self.is_stable():
                    rospy.loginfo("已慢速下降到交接高度，切 AUTO.LAND")
                    self.step = "AUTO_LAND"

            elif self.step == "AUTO_LAND":
                x, y, z = self.flu_point_from_home(0.0, 0.0, self.land_handoff_altitude)
                self.publish_hold(x, y, z, self.mission_yaw)
                if rospy.Time.now() - self.last_land_request_time > rospy.Duration(2.0):
                    self.set_auto_land()
                    self.last_land_request_time = rospy.Time.now()
                    rospy.loginfo("AUTO.LAND")
                if self.current_state.mode == "AUTO.LAND":
                    rospy.loginfo("飞行测试完成，已交给 AUTO.LAND")
                    return

            self.rate.sleep()


def main():
    node = SimpleFlightAndServoTest()
    node.run()


if __name__ == "__main__":
    main()
