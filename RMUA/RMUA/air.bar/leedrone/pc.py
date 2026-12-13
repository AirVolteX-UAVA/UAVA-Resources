import rospy
import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from sensor_msgs.msg import PointCloud
import numpy as np
import ctypes
import struct

bridge = CvBridge()
# 定义一个回调函数来处理接收到的Pointcloud2数据
def callback(pointcloud:PointCloud):
    p=pointcloud.channels[0]
    pic_mat=[]
    for i in p.values:
        color_string = struct.pack('!f', i).hex()
        b = int(color_string[6:8], 16)
        r = int(color_string[2:4], 16)
        g = int(color_string[4:6], 16)
        pic_mat.append([b,g,r])
    color_array = np.array(pic_mat,np.uint8).reshape((480, 640, -1))
    print(color_array.shape)
    cv2.imshow('win',color_array)
    cv2.waitKey(1)

def icallback(data):
    cv_image = bridge.imgmsg_to_cv2(data, 'bgr8')
    print([hex(i) for i in cv_image[0][0]])

# 初始化ROS节点
rospy.init_node('pointcloud2_to_numpy')

# 订阅Pointcloud2话题
# rospy.Subscriber('/camera/color/image_raw', Image, icallback)
rospy.Subscriber('/lee_shit', PointCloud, callback,queue_size=1)

# 运行ROS节点
rospy.spin()
