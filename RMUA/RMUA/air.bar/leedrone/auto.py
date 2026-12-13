import rospy
import os,time
from quadrotor_msgs.msg import PositionCommand
from geometry_msgs.msg import Point32
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from math import radians

tasks=['o','s6',
       'f','g','h-0.5',
       'f','g','cb','u1.8','r3','r3','r1.325','h-0.4',
       'f','s1.5','g','r3','s1','t','s1','r1.4',
       'f','s1.5','g','r3','s1','t','s1','r2',
       'f','s1.5','g','cr',
       'r3','h-1','r3','r1','t','d0.9','d0.9','f','s1','g','r3','t','f','s1.5','g',
       'm']
task_id=0
drone_yaw=0
odom=[0,0,0]
goal=None
goal_time=0
px4_cmd=PositionCommand()
px4_cmd.position.z=1
px4_keeping=False

def px4_keeper(event):
    global px4_cmd,px4_keeping
    if px4_keeping:
        pu.publish(px4_cmd)

def go_px4(x,y,z,yaw):
    global px4_cmd

    print(x,y,z,yaw)
    # inp=input('?')
    # if inp!='':
    #     return

    px4_cmd.position.x=x
    px4_cmd.position.y=y
    px4_cmd.position.z=z
    px4_cmd.yaw=radians(yaw)
    
    # time.sleep(1)

    print('go')

def task_runner(event):
    global task_id,drone_yaw,odom,goal,goal_time,px4_keeping
    # tasks[task_id]=input('inp = ')
    task=tasks[task_id][0]
    print(tasks[task_id])
    if task=='l':# land
        px4_keeping=False
        os.system('~/Fast-Drone-250_230708/shfiles/land.sh')
        rospy.signal_shutdown('hahaha')
    elif task=='o':
        os.system('~/Fast-Drone-250_230708/shfiles/takeoff.sh')
        px4_keeping=True
    elif task=='m':
        px4_keeping=False
        rospy.signal_shutdown('hahaha')
    elif task=='s':# sleep
        time.sleep(float(tasks[task_id][1:]))
    elif task=='f':# find
        if goal==None:
            time.sleep(0.2)
            return
        tag=goal
        if drone_yaw%180==0:
            tag[0]=px4_cmd.position.x
        else:
            tag[1]=px4_cmd.position.y
        go_px4(tag[0],tag[1],tag[2],drone_yaw)
        time.sleep(1)
    elif task=='g':# goal
        if goal==None:
            return
        tag=goal
        dis=0.8
        if drone_yaw==0:
            go_px4(tag[0]+dis,tag[1],tag[2],drone_yaw)
        elif drone_yaw==90:
            go_px4(tag[0],tag[1]+dis,tag[2],drone_yaw)
        elif drone_yaw==180:
            go_px4(tag[0]-dis,tag[1],tag[2],drone_yaw)
        elif drone_yaw==270:
            go_px4(tag[0],tag[1]-dis,tag[2],drone_yaw)
        else:
            print('fuck')
        time.sleep(4)
        goal=None
        
    elif task=='w':# waypoint
        tag=[float(i) for i in tasks[task_id][1:].split(',')]
        go_px4(tag[0],tag[1],tag[2],drone_yaw)
    elif task=='u':# up
        dis=float(tasks[task_id][1:])
        go_px4(px4_cmd.position.x,px4_cmd.position.y,px4_cmd.position.z+dis,drone_yaw)
        time.sleep(2)
    elif task=='d':# down
        dis=float(tasks[task_id][1:])
        go_px4(px4_cmd.position.x,px4_cmd.position.y,px4_cmd.position.z-dis,drone_yaw)
        time.sleep(2)
    elif task=='r':# rush
        dis=float(tasks[task_id][1:])
        if drone_yaw==0:
            go_px4(px4_cmd.position.x+dis,px4_cmd.position.y,px4_cmd.position.z,drone_yaw)
        elif drone_yaw==90:
            go_px4(px4_cmd.position.x,px4_cmd.position.y+dis,px4_cmd.position.z,drone_yaw)
        elif drone_yaw==180:
            go_px4(px4_cmd.position.x-dis,px4_cmd.position.y,px4_cmd.position.z,drone_yaw)
        elif drone_yaw==270:
            go_px4(px4_cmd.position.x,px4_cmd.position.y-dis,px4_cmd.position.z,drone_yaw)
        else:
            print('fuck')
        time.sleep(1.5)
        goal=None
    elif task=='h':# horzion right+ left-
        dis=float(tasks[task_id][1:])
        if drone_yaw==0:
            go_px4(px4_cmd.position.x,px4_cmd.position.y-dis,px4_cmd.position.z,drone_yaw)
        elif drone_yaw==90:
            go_px4(px4_cmd.position.x+dis,px4_cmd.position.y,px4_cmd.position.z,drone_yaw)
        elif drone_yaw==180:
            go_px4(px4_cmd.position.x,px4_cmd.position.y+dis,px4_cmd.position.z,drone_yaw)
        elif drone_yaw==270:
            go_px4(px4_cmd.position.x-dis,px4_cmd.position.y,px4_cmd.position.z,drone_yaw)
        else:
            print('fuck')
        time.sleep(2)
    elif task=='t':# turn left
        drone_yaw+=90
        if drone_yaw==360:
            drone_yaw=0
        go_px4(px4_cmd.position.x,px4_cmd.position.y,px4_cmd.position.z,drone_yaw)
        time.sleep(0.5)
    elif task=='c':# color
        if tasks[task_id][1]=='b':
            ck_pu.publish(True)
        elif tasks[task_id][1]=='r':
            ck_pu.publish(False)
        else:
            print('fuck color')
    task_id+=1

def od(od:Odometry):
    global odom
    odom=[od.pose.pose.position.x,od.pose.pose.position.y,od.pose.pose.position.z]

def ck(point:Point32):
    global goal,goal_time
    if drone_yaw==0:
        goal=[point.x+odom[0],point.y+odom[1],point.z+odom[2]]
    elif drone_yaw==90:
        goal=[odom[0]-point.y,odom[1]+point.x,point.z+odom[2]]
    elif drone_yaw==180:
        goal=[odom[0]-point.x,odom[1]-point.y,point.z+odom[2]]
    elif drone_yaw==270:
        goal=[odom[0]+point.y,odom[1]-point.x,point.z+odom[2]]
    else:
        print('fuck')
    goal_time=time.time()

rospy.init_node('lee_shit1')
# time.sleep(2)
sub_ck=rospy.Subscriber('/ck_points',Point32,ck)
sub_od=rospy.Subscriber('/vins_fusion/odometry',Odometry,od)
pu=rospy.Publisher('/position_cmd',PositionCommand,queue_size=3)
ck_pu=rospy.Publisher('/ck_needblue',Bool,queue_size=3)
rospy.Timer(rospy.Duration(0,200),task_runner)
rospy.Timer(rospy.Duration(0,100),px4_keeper)
rospy.spin()