import cv2 as  cv
import numpy as np
import rospy
import time
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
import math
from math import fabs
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped,TwistStamped,Pose,Quaternion,Twist
from mavros_msgs.msg import State, PositionTarget,ActuatorControl
from mavros_msgs.srv import CommandBool,SetMode,CommandBoolRequest,SetModeRequest,CommandLong,CommandLong,CommandLongRequest
import locale
from tf.transformations import euler_from_quaternion
import time
from yolov8_ros_msgs.msg import BoundingBox,BoundingBoxes


locale.setlocale(locale.LC_ALL, '')

altitude=2.5
pi=3.1415926


class mission:
    def __init__(self):
        rospy.init_node('MISSION_NODE')
        self.rate=rospy.Rate(20)
        
        #我的状态
        self.current_state=State()
        self.current_position=PoseStamped()
        self.current_velocity=TwistStamped()
        self.armd=False
        self.drone_mode=None
        self.connect=False
        self.flag_init_position=False
        self.start_time=rospy.Time.now()

        #我的任务
        self.MODE=SetModeRequest()
        self.set_point=PositionTarget()
        self.ARM=  CommandBoolRequest()
        self.mission_num=0
        self.ctrl_servo=ActuatorControl()
        

        
        #我的位置
        self.local_pose=Odometry()
        self.local_pos_x=0
        self.local_pos_y=0
        self.local_pos_z=0      
        
        #室内外飞行
        self.mission_pos_cruise_last_position_x = 0
        self.mission_pos_cruise_last_position_y = 0
        self.mission_pos_cruise_last_position_z = 0
        self.mission_pos_cruise_yaw=0
        self.mission_pos_cruise_flag = False


        self.x_min,self.x_max,self.y_min,self.y_max=0,0,0,0
        self.object=None
        self.probability=0
        self.bounding_boxes=[]

        #我的发布和订阅/iris_0/mavros/setpoint_raw/local
        self.local_pos_pub=rospy.Publisher("/mavros/setpoint_position/local",PoseStamped,queue_size=100)
        self.set_position=rospy.Publisher("/mavros/setpoint_raw/local",PositionTarget,queue_size=100)
        self.ctrl_servo_pub=rospy.Publisher("/mavros/actuator_control",ActuatorControl,queue_size=1)
        #self.set_velocity=rospy.Publisher("/mavros/setpoint_velocity/cmd_vel",TwistStamped,queue_size=10)

        self.state=rospy.Subscriber("/mavros/state",State,self.state_cb)
        self.local_pos_sub=rospy.Subscriber("/mavros/local_position/odom",Odometry,self.local_pos_cb)
        self.object_position_sub=rospy.Subscriber("/yolov8/BoundingBoxes",BoundingBoxes,self.object_position_cb)
        #我的服务
        rospy.wait_for_service("/mavros/set_mode")
        self.set_Mode_client=rospy.ServiceProxy("/mavros/set_mode",SetMode)
        rospy.wait_for_service("/mavros/cmd/arming")
        self.set_arm=rospy.ServiceProxy("/mavros/cmd/arming",CommandBool)
        rospy.wait_for_service("/mavros/cmd/command")
        self.ctrl_pwm_client=rospy.ServiceProxy("/mavros/cmd/command",CommandLong)

    def act_servo(self):
        actuator_controll = CommandLong()
        actuator_controll.command = 187
        actuator_controll.broadcast = False
        actuator_controll.confirmation = 0
        actuator_controll.param1 = 1
        actuator_controll.param2 = 0
        actuator_controll.param3 = 0
        actuator_controll.param4 = 0
        actuator_controll.param5 = 0
        actuator_controll.param6 = 0
        actuator_controll.param7 = 0   
        
        response=self.ctrl_pwm_client(actuator_controll.broadcast,actuator_controll.command,actuator_controll.confirmation,actuator_controll.param1,actuator_controll.param2,actuator_controll.param3,actuator_controll.param4,actuator_controll.param5,actuator_controll.param6,actuator_controll.param7)
        rospy.loginfo(response.success)
        if response.success == True:
            rospy.loginfo("ATTACKED!")
            return True
        else:
            return False
    def clo_servo(self):
        close=CommandLong()
        close.broadcast = False
        close.command = 187
        close.confirmation = 0
        close.param1 = -1
        close.param2 = 0
        close.param3 = 0
        close.param4 = 0
        close.param5 = 0
        close.param6 = 0
        close.param7 = 0
        response =self.ctrl_pwm_client(close.broadcast,close.command,close.confirmation,close.param1,close.param2,close.param3,close.param4,close.param5,close.param6,close.param7)
        rospy.loginfo(response.success)
        if response.success == True:
            rospy.loginfo("HAVE CLOSE ACTUATOR!")
            return True
        else:
            return False
    def object_position_cb(self,msg):
        self.bounding_boxes=msg.bounding_boxes
        
        
    def local_pos_cb(self,msg):
        #rate2=rospy.Rate(20)
        self.local_pose=msg
        self.current_position=msg.pose.pose
        self.current_velocity=msg.twist.twist
        if self.flag_init_position==False and self.current_position.position.z!=0:
            self.local_pos_x=msg.pose.pose.position.x
            self.local_pos_y=msg.pose.pose.position.y
            self.local_pos_z=msg.pose.pose.position.z
            
            self.flag_init_position=True

        self.local_vel_pitch=msg.twist.twist.angular.x
        self.local_vel_roll=msg.twist.twist.angular.y
        self.local_vel_yaw=msg.twist.twist.angular.z

        self.local_vel_x=msg.twist.twist.linear.x
        self.local_vel_y=msg.twist.twist.linear.y
        self.local_vel_z=msg.twist.twist.linear.z


        (self.roll,self.pitch,self.yaw)=euler_from_quaternion([self.current_position.orientation.x,self.current_position.orientation.y,self.current_position.orientation.z,self.current_position.orientation.w])
        #rospy.loginfo("当前位置为x:%f,y:%f,z:%f"%(msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z))
        rospy.loginfo("当前速度为x:%f,y:%f,z:%f"%(self.local_vel_x,self.local_vel_y,self.local_vel_z))
        #rospy.loginfo("当前姿态速度为pitch:%f,roll:%f,yaw:%f"%(self.local_vel_pitch,self.local_vel_roll,self.local_vel_yaw))
        #rospy.loginfo("当前姿态为pitch:%f,roll:%f,yaw:%f"%(self.pitch,self.roll,self.yaw))
        #rate2.sleep()

    def state_cb(self,msg):
        #rate1=rospy.Rate(1)
        self.current_state=msg
        self.connect=msg.connected
        self.drone_mode=self.current_state.mode
        self.armd=self.current_state.armed
        
        rospy.loginfo("连接好了吗:%s 当前状态为:%s 是已经解锁了吗:%s"%(self.connect,self.drone_mode,self.armd))
        #rate1.sleep()

    def mission_pos_cruise(self,x,y,z,yaw,err_max):
        if err_max<=0:
            err_max=0.5
            rospy.loginfo("室外巡航，误差允许值不被允许，GPS允许误差需要大于0")
            rospy.loginfo("已经重置为默认参数, error_max = 0.5")
        if self.mission_pos_cruise_flag==False:
            self.mission_pos_cruise_last_position_x=self.current_position.position.x
            self.mission_pos_cruise_last_position_y=self.current_position.position.y
            
            self.mission_pos_cruise_flag=True
            rospy.loginfo("开始室外巡航 x=%f y=%f z=%f yaw=%f"%(x,y,z,yaw))
        self.set_point.type_mask=(PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ | PositionTarget.IGNORE_YAW_RATE)
        
        
        
        #(#1 + 2 + 4 + 8 + 16 + 32
        #+ 64 + 128 + 256 + 512 
        #+ 1024 + 2048
        #)
        #(
        #    8 + 16 + 32 +     # 忽略 velocity (vx, vy, vz)
        #    64 + 128 + 256 +  # 忽略 acceleration (ax, ay, az)
         #   2048              # 忽略 yaw_rate
        #)
        self.set_point.coordinate_frame=1
        self.set_point.position.x=x+self.local_pos_x
        self.set_point.position.y=y+self.local_pos_y
        self.set_point.position.z=z+self.local_pos_z
        #self.set_point.velocity.x=0.2*x
        #self.set_point.velocity.y=0.2*y
        #self.set_point.velocity.z=0
        self.set_point.yaw=yaw

        #rospy.loginfo("%f %f"%(fabs(self.local_pose.pose.pose.position.x-x-self.local_pos_x),fabs(self.local_pose.pose.pose.position.y-y-self.local_pos_y)))
        if fabs(self.local_pose.pose.pose.position.x-x-self.local_pos_x)<err_max and fabs(self.local_pose.pose.pose.position.y-y-self.local_pos_y)<err_max :
            rospy.loginfo(f"{self.local_pose.pose.pose.position.x} {self.local_pos_x}\t {self.local_pose.pose.pose.position.y} {self.local_pos_y}")
            rospy.loginfo("室外巡航到达目标点 x=%f y=%f z=%f yaw=%f   %f   %f"%(x,y,z,yaw,fabs(self.local_pose.pose.pose.position.x-x-self.local_pos_x),fabs(self.local_pose.pose.pose.position.y-y-self.local_pos_y)))
            self.mission_pos_cruise_flag=False
            
            return True


        return False
               
    def mission_begin(self):
        #初始化舵机
        self.ctrl_servo.group_mix=2
        for i in range(8):
            self.ctrl_servo.controls[i]=-1
        self.ctrl_servo_pub.publish(self.ctrl_servo)

        init_yaw_take_off=0
        rate4=rospy.Rate(20)
        angle=((90-init_yaw_take_off)*pi)/180
        while not rospy.is_shutdown() and self.connect==False:
            
            self.rate.sleep()
        self.set_point.type_mask=(#1 + 2 + 4 + 8 + 16 + 32
            + 64 + 128 + 256 + 512 
            #+ 1024 + 2048
        )
        self.set_point.coordinate_frame=1
        self.set_point.yaw=angle
        self.set_point.position.x=self.local_pos_x
        self.set_point.position.y=self.local_pos_y
        self.set_point.position.z=self.local_pos_z+altitude

        rate3=rospy.Rate(20)

        
        for i in range(100):
            self.set_position.publish(self.set_point)
            rate3.sleep()

        self.MODE.custom_mode="OFFBOARD"
        self.ARM.value=True
        last_time=rospy.Time.now()
        while not rospy.is_shutdown():
            
            if  not self.armd and (rospy.Time.now()-last_time)>rospy.Duration(5.0):
                    arm_trig=self.set_arm(self.ARM)
                    if arm_trig.success:
                        rospy.loginfo("无人机解锁")
                    else:
                        rospy.loginfo(f"解锁失败: {arm_trig}")
                    last_time=rospy.Time.now()
                    self.flag_init_position = False
                    self.rate.sleep()
            if  self.drone_mode !="OFFBOARD"  and (rospy.Time.now()-last_time)>rospy.Duration(5.0):
                off_trg=self.set_Mode_client(self.MODE)
                if off_trg.mode_sent:
                    
                    rospy.loginfo("OFFBOARD模式启动")
                   
                last_time=rospy.Time.now()
                self.flag_init_position = False 
                self.rate.sleep()
            else:
                 
                if  not self.armd and (rospy.Time.now()-last_time)>rospy.Duration(5.0):
                    arm_trig=self.set_arm(self.ARM)
                    if arm_trig.success:
                        rospy.loginfo("无人机解锁")
                    else:
                        rospy.loginfo(f"解锁失败: {arm_trig}")
                    last_time=rospy.Time.now()
                    self.flag_init_position = False
                    self.rate.sleep()
        
            if fabs(self.current_position.position.z-self.local_pos_z-altitude)<0.1:
                if (rospy.Time.now()-last_time)>rospy.Duration(3.0):
                    self.mission_num=1
                    break
            if (rospy.Time.now()-last_time)>rospy.Duration(10.0):
                self.mission_num=1
                break
            self.mission_pos_cruise(0, 0, altitude, angle, 0.5)
            self.set_position.publish(self.set_point)
            self.rate.sleep()
        self.start_time=rospy.Time.now()
        while not rospy.is_shutdown():
            print(f"mission_num:{self.mission_num}")
            if self.mission_num==1:
                #self.mission_pos_cruise(0, 0, altitude,angle, 0.5)
                if self.mission_pos_cruise(0, 0, altitude,angle, 0.5):
                    self.act_servo()
                    rospy.loginfo("舵机打开")
                    if (rospy.Time.now()-self.start_time)>rospy.Duration(30.0):
                        self.mission_num=15
                        self.start_time=rospy.Time.now()
                        self.clo_servo()
                        rospy.loginfo("舵机关闭")
            elif self.mission_num==15 and (rospy.Time.now()-self.start_time)>rospy.Duration(5.0):
                rospy.loginfo("AUTO.LAND")           
                self.MODE.custom_mode="AUTO.LAND"
                self.set_Mode_client(self.MODE)
                self.mission_num=15

            self.set_position.publish(self.set_point)
            
            rate4.sleep()
if __name__=="__main__":
    try:
        my_mission=mission()
        my_mission.mission_begin()
    except rospy.ROSInterruptException:
        pass
        rospy.loginfo("程序结束")


        

            
                 

        


                
        
        

        



