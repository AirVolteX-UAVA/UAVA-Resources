#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""双舵机独立测试脚本。

复用 mission_1.py 的舵机控制方式：通过 MAVROS CommandLong 服务发送
MAV_CMD_DO_SET_ACTUATOR(187)，param1=通道5(舵机1)，param2=通道6(舵机2)。

用法：
    python servo_test.py                          # 交互菜单
    python servo_test.py --once close             # 单次发一个档位 close/half/full
    python servo_test.py --cycle 3 --interval 1.5 # 循环 3 轮，每步保持 1.5s

-------- 操作步骤 --------
1. 卸桨（必须）。
2. 上电 + 连飞控，QGC 确认连接、固件正常。
3. 起 ROS 环境 + MAVROS：roscore + roslaunch mavros px4.launch。
4. 解锁 arm（QGC 或遥控器），确认四电机怠速转。
5. 跑本脚本（见上面用法），盯住两个舵机。
6. 测完 disarm。

-------- 舵机流程（--cycle 1 --interval 3 的时间线）--------
  0~3s  close 全关 : 舵1关 舵2关
  3~6s  half  半开 : 舵1开 舵2关   (只放第1个载荷)
  6~9s  close 全关 : 舵1关 舵2关
  9~12s full  全开 : 舵1开 舵2开   (两个都放)
 12~15s close 全关 : 舵1关 舵2关   (结束收回)
跑完停在全关。

-------- 结果判读 --------
- half 时只有舵1动、full 时两个都动：正常。
- half 时舵2也跟着动 / full 时舵2不动：飞控固件里通道6没映射到 Actuator 2，
  去 QGC Actuator 设置改，代码这边改不了。
- 完全没反应：先确认是否 arm；仍不行就用 QGC「执行器测试」单独点通道5/6定位。

-------- 注意 --------
- 舵机命令走 /mavros/cmd/command(MAV_CMD 187)，不需要 OFFBOARD 模式。
- 未解锁时 PX4 不输出 PWM、舵机不会动，所以要先 arm。
- 安全：arm 后四电机会怠速空转，测舵机前务必先卸桨。
"""

import argparse

import rospy
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandLong, CommandLongRequest

# 三个档位 -> (通道5, 通道6) 的归一化值
STATES = {
    "close": (-1.0, -1.0),
    "half": (1.0, -1.0),
    "full": (1.0, 1.0),
}

STATE_LABEL = {
    "close": "全关",
    "half": "半开(舵1开/舵2关)",
    "full": "全开",
}

# 自动循环的演示顺序：全闭 -> 半开(舵1) -> 全闭 -> 全开(舵1+舵2) -> 全闭
DEMO_SEQUENCE = ("close", "half", "close", "full", "close")

# 常见飞行模式的中文名，找不到就用原文
MODE_CN = {
    "MANUAL": "手动",
    "STABILIZED": "自稳",
    "ALTCTL": "定高",
    "POSCTL": "定点",
    "OFFBOARD": "外部控制",
    "AUTO.LAND": "自动降落",
    "AUTO.RTL": "自动返航",
    "AUTO.MISSION": "自动任务",
    "AUTO.TAKEOFF": "自动起飞",
    "AUTO.LOITER": "悬停",
}


class ServoTester:
    def __init__(self):
        rospy.init_node("servo_test_node", anonymous=True)
        self.mavros_ns = rospy.get_param("~mavros_ns", "/mavros").rstrip("/")
        self.enable_servo_command = rospy.get_param("~enable_servo_command", True)

        service = f"{self.mavros_ns}/cmd/command"
        rospy.loginfo(f"等待 MAVROS 服务: {service}")
        rospy.wait_for_service(service)
        self.command_srv = rospy.ServiceProxy(service, CommandLong)
        rospy.loginfo(
            f"服务已就绪，命名空间 {self.mavros_ns}，"
            f"舵机命令开关={self.enable_servo_command}"
        )

        # 订阅飞控状态，用于中文打印连接/解锁/模式
        self.connected = False
        self.armed = False
        self.mode = ""
        self.state_sub = rospy.Subscriber(
            f"{self.mavros_ns}/state", State, self.state_cb
        )
        try:
            first = rospy.wait_for_message(
                f"{self.mavros_ns}/state", State, timeout=5.0
            )
            self.state_cb(first)
        except rospy.ROSException:
            rospy.logwarn("5 秒内没收到飞控状态，可能未连接")
        self.print_status()

    def state_cb(self, msg):
        self.connected = msg.connected
        self.armed = msg.armed
        self.mode = msg.mode

    def status_text(self):
        conn = "已连接" if self.connected else "未连接"
        arm = "已解锁" if self.armed else "未解锁"
        mode_cn = MODE_CN.get(self.mode, "未知")
        return f"连接={conn} 解锁={arm} 模式={mode_cn}({self.mode})"

    def print_status(self):
        rospy.loginfo(f"[状态] {self.status_text()}")

    def send_servo(self, servo1, servo2):
        """发送 MAV_CMD_DO_SET_ACTUATOR(187)。返回 (是否成功, 说明)。"""
        if not self.enable_servo_command:
            return True, f"dry-run: servo1={servo1:.1f}, servo2={servo2:.1f}"

        req = CommandLongRequest()
        req.broadcast = False
        req.command = 187
        req.confirmation = 0
        req.param1 = float(servo1)
        req.param2 = float(servo2)
        req.param3 = 0.0
        req.param4 = 0.0
        req.param5 = 0.0
        req.param6 = 0.0
        req.param7 = 0.0
        try:
            resp = self.command_srv(req)
            return resp.success, f"resp.success={resp.success}, result={resp.result}"
        except rospy.ServiceException as exc:
            return False, f"服务调用异常: {exc}"

    def apply(self, name):
        servo1, servo2 = STATES[name]
        rospy.loginfo(f"[状态] {self.status_text()}")
        ok, info = self.send_servo(servo1, servo2)
        rospy.loginfo(
            f"[{name}] {STATE_LABEL[name]}: ch5={servo1:+.1f} ch6={servo2:+.1f} -> {info}"
        )
        return ok

    def cycle_once(self, interval):
        for name in DEMO_SEQUENCE:
            if rospy.is_shutdown():
                break
            self.apply(name)
            rospy.sleep(interval)

    def run_menu(self):
        rospy.loginfo("交互模式： c=全关  h=半开  f=全开  a=自动循环一轮  s=查看状态  q=退出")
        while not rospy.is_shutdown():
            try:
                key = input("命令> ").strip().lower()
            except (EOFError, KeyboardInterrupt):
                key = "q"
            if key in ("q", "quit", "exit"):
                break
            elif key == "c":
                self.apply("close")
            elif key == "h":
                self.apply("half")
            elif key == "f":
                self.apply("full")
            elif key == "a":
                self.cycle_once(1.0)
            elif key == "s":
                rospy.sleep(0.3)
                self.print_status()
            else:
                rospy.loginfo("未知命令，可选 c/h/f/a/s/q")

        self.apply("close")
        rospy.loginfo("已退出，舵机已全关")


def main():
    parser = argparse.ArgumentParser(description="双舵机测试")
    parser.add_argument("--once", choices=["close", "half", "full"],
                        help="单次发送一个档位")
    parser.add_argument("--cycle", type=int, default=0,
                        help="循环轮数(每轮 close->half->close->full->close)")
    parser.add_argument("--interval", type=float, default=1.5,
                        help="每步保持的秒数")
    args = parser.parse_args(rospy.myargv()[1:])

    tester = ServoTester()
    if args.once:
        tester.apply(args.once)
    elif args.cycle > 0:
        for i in range(args.cycle):
            rospy.loginfo(f"第 {i + 1}/{args.cycle} 轮")
            tester.cycle_once(args.interval)
    else:
        tester.run_menu()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
