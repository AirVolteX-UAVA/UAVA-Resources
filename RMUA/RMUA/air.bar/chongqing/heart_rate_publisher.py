from time import sleep
import rospy
from std_msgs.msg import String


if __name__ == '__main__':
    
    heart_rate_pub = rospy.Publisher('heart_rate', String, queue_size=10)
    rospy.init_node('talker', anonymous=True)
    rate = rospy.Rate(10) # 10hz

    heart_rate_file = './BPM_value.txt'

    while True:
        heart_rate_file_read = open(heart_rate_file, 'r')
        heart_rate = heart_rate_file_read.readline()
        heart_rate = heart_rate
        if heart_rate != '':
            # print(heart_rate)
            heart_rate_pub.publish(heart_rate)
            rate.sleep()
        heart_rate_file_read.close()
        sleep(0.5)