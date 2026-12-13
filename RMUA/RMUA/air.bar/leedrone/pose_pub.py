import rospy
from quadrotor_msgs.msg import PositionCommand

rospy.init_node('shit1')
po=PositionCommand()
po.position.x=0
# po.position.y=0
po.position.z=0.8
# po.velocity.x=1
# po.velocity.y=0
# po.velocity.z=1
# po.acceleration.x=0
# po.acceleration.y=0
# po.acceleration.z=0
# po.yaw=0
import time 
# time.sleep(3)
pu=rospy.Publisher('/position_cmd',PositionCommand,queue_size=10)
while not rospy.is_shutdown():
    pu.publish(po)
    time.sleep(0.1)

rospy.spin()