#!/usr/bin/env python
# license removed for brevity
import rospy
from std_msgs.msg import String
from std_msgs.msg import Int32

def talker():
    pub = rospy.Publisher('testChatter', Int32, queue_size=10)
    rospy.init_node('testTalker', anonymous=True)
    rate = rospy.Rate(10) # 10hz
    temp=0
    while not rospy.is_shutdown():
        rospy.loginfo(temp)
        temp+=1
        pub.publish(temp)
        rate.sleep()

if __name__ == '__main__':
    try:
        talker()
    except rospy.ROSInterruptException:
        pass

