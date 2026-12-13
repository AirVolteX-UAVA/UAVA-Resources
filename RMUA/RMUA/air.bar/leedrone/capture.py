import rospy
import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
import json
import math
import tf

class CameraSubscriber:
    def __init__(self):
        # 初始化ROS节点
        rospy.init_node('camera_subscriber')
        # 创建CvBridge对象
        self.bridge = CvBridge()
        self.bridge1 = CvBridge()
        # 订阅realsense相机的图像话题
        self.image_sub = rospy.Subscriber('/camera/color/image_raw', Image, self.callback)
        # self.imaged_sub = rospy.Subscriber('/camera/aligned_depth_to_color/image_raw', Image, self.callbackd)
        # 初始化保存图片的变量
        self.image_train_count = 0
        self.image_local_count = 0
        # 初始化vins-fusion定位信息
        self.location = {}
        self.locations = []
        # 订阅vins-fusion的定位话题
        self.location_sub = rospy.Subscriber('/vins_fusion/odometry', Odometry, self.location_callback)

    def callback(self, data):
        cv_image = self.bridge.imgmsg_to_cv2(data, 'bgr8')
        cv2.imshow('RealSense', cv_image)
        key = cv2.waitKey(1)
        # 如果按下'a'键，则保存当前图像
        if key == ord('a'):
            cv2.imwrite('/home/uava/leedrone/pic/train_{}.jpg'.format(self.image_train_count), cv_image)
            self.image_train_count += 1
        # 如果按下's'键，则将当前定位信息写入json文件
        elif key == ord('s'):
            self.locations.append({'index':self.image_local_count,'location':self.location})
            cv2.imwrite('/home/uava/leedrone/pic/location_{}.jpg'.format(self.image_local_count), cv_image)
            with open('/home/uava/leedrone/pic/location.json', 'w') as f:
                json.dump(self.locations, f)
            self.image_local_count += 1

    def callbackd(self, data):
        cv_image = self.bridge1.imgmsg_to_cv2(data,'16UC1')
        cv2.imshow('RealSense_depth', cv_image)
        cv2.waitKey(1)

    def location_callback(self, data):
        self.location={}
        self.location['position'] = {'x': data.pose.pose.position.x, 'y': data.pose.pose.position.y, 'z': data.pose.pose.position.z}
        self.location['orientation'] = {'x': data.pose.pose.orientation.x, 'y': data.pose.pose.orientation.y, 'z': data.pose.pose.orientation.z, 'w': data.pose.pose.orientation.w}
        print(self.location)
        q = data.pose.pose.orientation
        rpy = tf.transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.location['orientation_euler'] = {'roll': math.degrees(rpy[0]), 'pitch': math.degrees(rpy[1]), 'yaw': math.degrees(rpy[2])}


if __name__ == '__main__':
    camera_sub = CameraSubscriber()
    rospy.spin()
    cv2.destroyAllWindows()
