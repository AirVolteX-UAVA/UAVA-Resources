import rospy
from quadrotor_msgs.msg import PositionCommand

def cb(po:PositionCommand):
    print(po)

rospy.init_node('shit')
po=PositionCommand()
po.position.x=4
# po.position.y=0
po.position.z=0.8
po.velocity.x=1
# po.velocity.y=0
po.velocity.z=1
# po.acceleration.x=0
# po.acceleration.y=0
# po.acceleration.z=0
# po.yaw=0
rospy.Subscriber('/position_cmd',PositionCommand,cb)
# pu=rospy.Publisher('/position_cmd',PositionCommand,queue_size=10)
# pu.publish(po)
rospy.spin()