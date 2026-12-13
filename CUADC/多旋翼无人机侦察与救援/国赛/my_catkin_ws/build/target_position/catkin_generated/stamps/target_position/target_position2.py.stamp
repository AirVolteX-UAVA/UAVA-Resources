#!/usr/bin/env python3
import rospy
import cv2
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped, PointStamped
from yolov8_ros_msgs.msg import BoundingBoxes
from tf.transformations import quaternion_from_euler

class ObjectDetector:
    def __init__(self):
        self.bridge = CvBridge()
        
        # 订阅YOLOv8检测结果
        self.bbox_sub = rospy.Subscriber("/yolov8/BoundingBoxes", BoundingBoxes, self.bbox_callback)
        
        # 订阅USB摄像头图像
        self.image_sub = rospy.Subscriber("/if750a_0/usb_cam/image_raw", Image, self.image_callback)
        
        # 订阅MAVROS位姿
        self.pose_sub = rospy.Subscriber("/if750a_0/mavros/local_position/pose", PoseStamped, self.pose_callback)
        
        # 发布目标位置
        self.target_pub = rospy.Publisher("/object_position", PointStamped, queue_size=10)
        
        # 初始化变量
        self.current_pose = None
        self.detect_object = False
        self.target_pixel = None
        self.camera_matrix = None
        self.dist_coeffs = np.zeros(5)
        
        # 假设相机参数（需要根据实际校准）
        self.load_camera_params()
        
    def load_camera_params(self):
        """加载相机内参和畸变系数（需要替换为实际值）"""
        self.camera_matrix = np.array([[277.191356, 0.0, 320.5],[ 0.0, 277.191356, 240.5], [0.0, 0.0, 1.0]])
        self.dist_coeffs = np.array([0.0, 0.0, 0.0, 0.0, 0.0])

    def bbox_callback(self, msg):
        """处理YOLOv8检测结果"""
        if len(msg.bounding_boxes) > 0:
            print("收到检测结果!")
            target = msg.bounding_boxes[0]
            if target.Class == "cylinder" and target.probability > 0.8:  # 替换为您的目标类别
                self.detect_object = True
                # 计算目标中心像素坐标
                self.target_pixel = (
                    (target.xmin + target.xmax) / 2,
                    (target.ymin + target.ymax) / 2
                )

    def pose_callback(self, msg):
        """更新无人机当前位姿"""
        self.current_pose = msg.pose

    def image_callback(self, msg):
        """处理图像并计算目标位置"""
        if not self.detect_object or self.target_pixel is None or self.current_pose is None:
            return

        try:
            # 转换图像为OpenCV格式
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            
            # 估计目标距离（基于高度和俯仰角）
            altitude = self.current_pose.position.z
            pitch = self.get_pitch_from_quaternion(self.current_pose.orientation)
            
            # 简单估计：假设目标在地面，且相机朝下
            estimated_distance = altitude / np.cos(pitch)
            
            # 像素坐标转相机坐标系
            u, v = self.target_pixel
            x = (u - self.camera_matrix[0,2]) / self.camera_matrix[0,0] * estimated_distance
            y = (v - self.camera_matrix[1,2]) / self.camera_matrix[1,1] * estimated_distance
            z = estimated_distance
            
            # 转换到无人机坐标系（需要根据相机安装方式调整）
            drone_x = z  # 前向
            drone_y = -x  # 右向
            drone_z = -y  # 下向
            
            # 发布目标位置
            target_msg = PointStamped()
            target_msg.header.stamp = rospy.Time.now()
            target_msg.header.frame_id = "drone_body"
            target_msg.point.x = drone_x
            target_msg.point.y = drone_y
            target_msg.point.z = drone_z
            self.target_pub.publish(target_msg)
            
            self.detect_object = False  # 重置检测标志
            
        except Exception as e:
            rospy.logerr(f"处理图像时出错: {str(e)}")

    def get_pitch_from_quaternion(self, quat):
        """从四元数获取俯仰角"""
        x, y, z, w = quat.x, quat.y, quat.z, quat.w
        sin_pitch = 2 * (w * y - z * x)
        return np.arcsin(sin_pitch)
    def run(self):
        while not rospy.is_shutdown():
            print()
if __name__ == '__main__':
    rospy.init_node('object_detector')
    detector = ObjectDetector()
    detector.run()
        