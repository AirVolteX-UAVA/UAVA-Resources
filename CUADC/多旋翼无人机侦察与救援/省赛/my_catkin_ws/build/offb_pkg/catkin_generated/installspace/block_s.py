#!/usr/bin/env python3
import rospy
import math
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode, CommandBoolRequest, SetModeRequest,CommandLong
from mavros_msgs.msg import Waypoint,WaypointList,WaypointReached
import numpy as np
from mavros_msgs.srv import ParamSet, ParamSetRequest
class FixedWingLoiter:
    def __init__(self):
        rospy.init_node('drone')

        self.current_state = State()
        self.armed = False
        self.offboard = False

        self.current_waypoint = 0
        self.loiter_direction = 1  
        self.waypoint_reach   = WaypointReached()

        self.current_yaw = 0.0

        
     
        self.offboard_triggered = False

        self.plane_local_position=PoseStamped()
        
        self.actuator_controll = CommandLong()
        self.local_pos_pub = rospy.Publisher("/iris_0/mavros/setpoint_position/local", PoseStamped, queue_size=10)
        self.vel_pub = rospy.Publisher('/iris_0/mavros/setpoint_velocity/cmd_vel', TwistStamped, queue_size=10)
        self.state_sub = rospy.Subscriber("/iris_0/mavros/state", State, self.state_cb)
        self.local_position_get = rospy.Subscriber("/iris_0/mavros/global_position/local",PoseStamped, self.local_position_callback)
        self.waypoints_cb_sub=rospy.Subscriber('/iris_0/mavros/mission/waypoints', WaypointList, self.waypoints_cb) 
        rospy.wait_for_service("/iris_0/mavros/cmd/command")
        self.arming_client = rospy.ServiceProxy("/iris_0/mavros/cmd/arming", CommandBool)
        rospy.wait_for_service("/iris_0/mavros/set_mode")
        self.set_mode_client = rospy.ServiceProxy("/iris_0/mavros/set_mode", SetMode)

        self.set_param_proxy = rospy.ServiceProxy('/iris_0/mavros/param/set', ParamSet)
        self._disable_safety_checks()
    def local_position_callback(self,msg):
        
        self.plane_local_position = msg 
        orientation = msg.pose.pose.orientation 
        self.current_yaw = self.quaternion_to_yaw(orientation)
    
    def quaternion_to_yaw(self, q):
        # 四元数转偏航角（yaw）
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return yaw

    def state_cb(self, msg):
        self.current_state = msg
        self.armed = msg.armed
        self.offboard =msg.mode
    def waypoints_cb(self, msg):
        if msg.waypoints:
            self.current_waypoint = msg.current_seq
    def wait_for_waypoint(self, wp_number, timeout=60):
        rospy.loginfo(f"Waiting to reach waypoint {wp_number}")
        start_time = rospy.Time.now()
        while not rospy.is_shutdown():
            if self.current_waypoint >= wp_number:
                rospy.loginfo(f"Reached waypoint {wp_number}")
                return True
            
            if (rospy.Time.now() - start_time).to_sec() > timeout:
                rospy.logwarn(f"Timeout waiting for waypoint {wp_number}")
                return False
            
            rospy.sleep(0.5)
    def _disable_safety_checks(self):
        """禁用安全保护检查"""
        params_to_set = {
            "COM_RC_IN_MODE": 0,      # 整数参数
            "NAV_RCL_ACT": 0,         # 整数参数 
            "COM_OBL_ACT": 1,         # 整数参数
            "COM_DL_LOSS_T": 60.0     # 浮点参数
        }
        
        for param, value in params_to_set.items():
            try:
                req = ParamSetRequest()
                req.param_id = param
                
                # 根据参数类型正确设置值
                if param in ["COM_DL_LOSS_T"]:  # 浮点参数
                    req.value.real = float(value)
                else:  # 整数参数
                    req.value.integer = int(value)
                    
                if self.set_param_proxy(req):
                    rospy.loginfo(f"Successfully set {param} = {value}")
                else:
                    rospy.logwarn(f"Failed to set {param}")
                    
            except Exception as e:
                rospy.logerr(f"Error setting {param}: {str(e)}")
    def run(self):
        rate = rospy.Rate(1)
     
        rate2= rospy.Rate(20)
        while not rospy.is_shutdown() and not self.current_state.connected:
            rate.sleep()
        
        # 发送初始位置
            for _ in range(100):
                if rospy.is_shutdown():
                    return

                self.local_pos_pub.publish(self.plane_local_position)
                rate.sleep()

        # 设置请求
        offb_set_mode = SetModeRequest()
        offb_set_mode.custom_mode = "AUTO.MISSION"
        arm_cmd = CommandBoolRequest()
        arm_cmd.value = True
        
        flag=0
        
        
        while not rospy.is_shutdown():

            
            
            if flag ==  0:
          
                if self.current_state.connected:
              
                    flag = 1
        
                rospy.loginfo("PLANE HAVED CONNECTED!\tflag{}".format(flag))
            elif flag == 1 :
                if not self.armed:
                    if self.arming_client.call(arm_cmd).success:
                        rospy.loginfo("Vehicle armed")     
                    rate.sleep()
                if  self.offboard !="AUTO.MISSION":    
                    if self.set_mode_client.call(offb_set_mode).mode_sent:
                        rospy.loginfo("MISSION enabled") 
                        flag = 2    
            elif flag == 2 and self.wait_for_waypoint(3, timeout=60): 
                for _ in range(100):
                    if rospy.is_shutdown():
                        return

                    self.local_pos_pub.publish(self.plane_local_position)
                    rate2.sleep()
                
                if self.offboard !="OFFBOARD":
                    offb_set_mode.custom_mode = "OFFBOARD"
                    if self.set_mode_client.call(offb_set_mode).mode_sent:
                        rospy.loginfo("OFFBOARD enabled") 
                        flag=3
            elif flag==3:
                while not rospy.is_shutdown():
                    pose = PoseStamped()
                    if flag == 3 and (rospy.Time.now() - self.last_request > rospy.Duration(5.0)):
                        rospy.loginfo("Position_1")
                        pose.pose.position.x = 0
                        pose.pose.position.y = 0
                        pose.pose.position.z = 0.5
                        self.last_request = rospy.Time.now()
                        flag = 4

                    elif flag == 4 and (rospy.Time.now() - self.last_request > rospy.Duration(8.0)):
                        rospy.loginfo("Position_2")
                        pose.pose.position.x = 1
                        pose.pose.position.y = 0
                        pose.pose.position.z = 2
                        self.last_request = rospy.Time.now()
                        flag = 5

                    elif flag == 5 and (rospy.Time.now() - self.last_request > rospy.Duration(8.0)):
                        rospy.loginfo("Position_3")
                        pose.pose.position.x = 1
                        pose.pose.position.y = 1
                        pose.pose.position.z = 2
                        self.last_request = rospy.Time.now()
                        flag = 6

                    elif flag == 6 and (rospy.Time.now() - self.last_request > rospy.Duration(8.0)):
                        rospy.loginfo("Position_4")
                        pose.pose.position.x = 0
                        pose.pose.position.y = 1
                        pose.pose.position.z = 2
                        self.last_request = rospy.Time.now()
                        self.flag = 7

                    elif flag == 7 and (rospy.Time.now() - self.last_request > rospy.Duration(8.0)):
                        rospy.loginfo("Position_1")
                        pose.pose.position.x = 0
                        pose.pose.position.y = 0
                        pose.pose.position.z = 2
                        self.last_request = rospy.Time.now()
                        flag = 8

                    elif flag == 8 and (rospy.Time.now() - self.last_request > rospy.Duration(8.0)):
                        break

                    self.local_pos_pub.publish(pose)
                    rate2.sleep()

                    # 自动降落
                rospy.loginfo("AUTO.LAND")
                land_set_mode = SetMode()
                land_set_mode.request.custom_mode = "AUTO.LAND"
                self.set_mode_client.call(land_set_mode)

                
                        
                            
                           
      
                
            
                
            
if __name__ == '__main__':
    try:
        controller = FixedWingLoiter()
        controller.run()
    except rospy.ROSInterruptException:
        pass
        
        
        
        
        
        
        
   
        
        
        
        
        
        
        
        
     