import rospy
import os,time
from quadrotor_msgs.msg import PositionCommand
from geometry_msgs.msg import Point32
from nav_msgs.msg import Odometry

last_od=None
def od(od:Odometry):
    global last_od
    last_od=od.pose.pose

count=0
last_x=0
def ck(point:Point32):
    global last_x,count
    if count==2:
        os.system('~/Fast-Drone-250_230708/shfiles/land.sh')
        rospy.signal_shutdown('hahaha')
        return
    if abs(last_x-point.x)<1:
        return
    print(point)
    # inp=input()
    # if inp=='land':
    #     os.system('~/Fast-Drone-250_230708/shfiles/land.sh')
    #     return
    # if inp=='':
    #     return
    po=PositionCommand()
    po.position.x=point.x+0.8
    po.position.y=point.y
    po.position.z=point.z+0.1
    for _ in range(40):
        pu.publish(po)
        time.sleep(0.1)
    print('go')
    count+=1
    last_x=point.x

rospy.init_node('shit1')
time.sleep(2)
os.system('~/Fast-Drone-250_230708/shfiles/takeoff.sh')
sub_ck=rospy.Subscriber('/ck_points',Point32,ck)
# sub_od=rospy.Subscriber('/ck_points',Point32,ck)
pu=rospy.Publisher('/position_cmd',PositionCommand,queue_size=10)
rospy.spin()