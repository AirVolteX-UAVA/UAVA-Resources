#!/usr/bin/env python3
import rospy
import cv2
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image, CameraInfo
from yolov8_ros_msgs.msg import BoundingBoxes, BoundingBox
from geometry_msgs.msg import PoseStamped,PointStamped,Point,Quaternion, Pose
import tf.transformations as tf_trans
import tf2_ros
import tf
import numpy as np
import roslib
import math
roslib.load_manifest('geometry_msgs')
from geometry_msgs.msg import PointStamped
intrinsic_matrix=np.array([[277.191356, 0.0, 320.5],[ 0.0, 277.191356, 240.5], [0.0, 0.0, 1.0]])
distortion_coeffs=np.array([0.0, 0.0, 0.0, 0.0, 0.0])
class TargetPosition:
    def __init__(self):
        self.bridge = CvBridge()
        self.color_image=None
      
        self.image_sub = rospy.Subscriber("/if750a_0/usb_cam/image_raw", Image, self.image_callback)
     
        self.target_pub = rospy.Publisher("/target_position",PoseStamped, queue_size=10)
        self.drone_pose_sub = rospy.Subscriber("/if750a_0/mavros/local_position/pose", PoseStamped, self.drone_pose_callback)
        self.bounding_boxes_sub = rospy.Subscriber("/yolov8/BoundingBoxes", BoundingBoxes, self.bounding_boxes_callback)
        self.target_position = PoseStamped()
        self.target_position_tmp= PoseStamped()
       
        self.frame_id=None
        self.detect_target=False
        self.get_target_position=None
        self.temp_detect_target=False
        self.detect_target=False 
        self.real_x=0
        self.real_y=0
        self.real_z=2.5
        self.bounding_box=BoundingBox()
        self.mousepose=Point(0,0,0)
        self.count_no_object = 0
        self.get_image_pose=PoseStamped()
        self.target_real_position=PoseStamped()
        self.detect_target=False
        self.current_pose=PoseStamped()
        
        self.tf_buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf_buffer)
        self.point_in_camera =PointStamped()
        self.point_in_base = PointStamped()
        self.camera_to_offset=np.array([0,0,-0.32],dtype=np.float32)
        self.target_position_ls=[]
    def drone_pose_callback(self,msg):
        self.current_pose= msg
    def targeting_locals_position(self,T,camera_matrix,pixel_coords):
        R = np.array([[0,-1,0],[-1,0,0],[0,0,-1]],dtype=np.float32)
        camera_coords = np.linalg.inv(camera_matrix)@pixel_coords*pixel_coords[2]
        targeting_local_position = R@camera_coords+self.camera_to_offset + T
        return targeting_local_position
    def undistort_pixel(self,u,v, intrinsic_matrix, distortion_coeffs):
        fx, fy = intrinsic_matrix[0, 0], intrinsic_matrix[1, 1]
        cx, cy = intrinsic_matrix[0, 2], intrinsic_matrix[1, 2]
    
     
        k1, k2, p1, p2, k3 = distortion_coeffs
        x_distorted = (u - cx) / fx

        y_distorted = (v - cy) / fy
        x=x_distorted
        y=y_distorted
      
        r2 = x**2 + y**2
        for _ in range(5):  
            r2 = x**2 + y**2
            radial_distortion = 1 + k1*r2 + k2*r2**2 + k3*r2**3
            x_tangential = 2*p1*x*y + p2*(r2 + 2*x**2)
            y_tangential = p1*(r2 + 2*y**2) + 2*p2*x*y
            
            x = (x_distorted - x_tangential) / radial_distortion
            y = (y_distorted - y_tangential) / radial_distortion
        
        
        return x,y
    def pixel_to_camera_coord(self,u,v, depth, intrinsic_matrix, distortion_coeffs):
      
        x_normalized, y_normalized = self.undistort_pixel(u,v, intrinsic_matrix, distortion_coeffs)
    
     
        fx, fy = intrinsic_matrix[0, 0], intrinsic_matrix[1, 1]
        cx, cy = intrinsic_matrix[0, 2], intrinsic_matrix[1, 2]

       
        X = depth * x_normalized
        Y = depth * y_normalized
        Z = depth
    
        return X, Y, Z

    def camera_to_world(self,camera_coord_x, camera_coord_y, camera_coord_z,t):
        dronr_coord_x = -camera_coord_y
        dronr_coord_y = camera_coord_x
        dronr_coord_z = -camera_coord_z
        drone_coord = np.array([
                dronr_coord_x,
                dronr_coord_y, 
                dronr_coord_z
            ])+self.camera_to_offset+t
        return drone_coord
        #try:
            
            
            #self.point_in_camera.header.frame_id = "camera_link"
            #self.point_in_camera.header.stamp = rospy.Time.now()
            #self.point_in_camera.point.x = camera_coord_x
            #self.point_in_camera.point.y = camera_coord_y
            #self.point_in_camera.point.z = camera_coord_z
            #try:
             #   self.point_in_base = self.tf_buffer.transform(self.point_in_camera, "base_link_frd", rospy.Duration(1.0))
             #   return self.point_in_base.point.x, self.point_in_base.point.y, self.point_in_base.point.z
            #except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            #    rospy.logerr("TF转换失败: %s", str(e))
            #    return None, None, None  # 返回None表示失败
        #except Exception as e:
         #   rospy.logerr("发生错误: %s", str(e))
          #  return None, None, None  # 返回None表示失败
        #point_in_base = self.tf_buffer.transform(point_in_camera, "base_link", rospy.Duration(1.0))
        #x,y,z= point_in_base.point.x, point_in_base.point.y, point_in_base.point.z
        #return x,y,z
    #def cam_world(self,pose_camera_frame):
        #pose_world=PoseStamped()
        #pose_world.header.frame_id="map"
        #pose_world.header.stamp=rospy.Time.now()
        #pose_world.pose.position.x=self.cam_pose.pose.position.x+pose_camera_frame.pose.position.y
        #pose_world.pose.position.y=self.cam_pose.pose.position.y-pose_camera_frame.pose.position.x
        #pose_world.pose.position.z=0       
        #return pose_world
  
    def bounding_boxes_callback(self, msg):
        target_class=None
        target_name=None
        target_cls=None
        self.get_image_pose=msg.pose
        
        if len(msg.bounding_boxes)>0:
                target_class=msg.bounding_boxes[0].Class
                target_cls=msg.bounding_boxes[0].probability
                if target_class=="cylinder" and target_cls>0.7:
                    self.detect_target=True
                    self.temp_detect_target=self.detect_target
                    self.frame_id=msg.bounding_boxes[0].Class
                    self.mousepose.x=(msg.bounding_boxes[0].xmin+msg.bounding_boxes[0].xmax)/2
                    self.mousepose.y=(msg.bounding_boxes[0].ymin+msg.bounding_boxes[0].ymax)/2
        
            
                    #if self.mousepose.x !=0:
                        
                        #self.temp_detect_target=self.detect_target
                        #self.frame_id=msg.bounding_boxes[0].Class
    def image_callback(self,msg):
        #if not hasattr(self, 'detect_target'):
            #self.detect_target = False
            #rospy.logwarn("detect_target was not initialized, setting to False")
        
        if self.detect_target==True:
            
            self.count_no_object=0
            self.detect_target=False
            try:
            # 使用cv_bridge将ROS图像消息转换为OpenCV格式
                cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
                self.color_image = cv_image  # 存储转换后的图像
                
            except CvBridgeError as e:
                rospy.logerr("cv_bridge异常: %s", str(e))
                return
            #roll, pitch, yaw = tf.transformations.euler_from_quaternion([self.get_image_pose.pose.orientation.x, self.get_image_pose.pose.orientation.y, self.get_image_pose.pose.orientation.z, self.get_image_pose.pose.orientation.w])
            #R=self.create_rotation_matrix(roll,pitch,yaw)
            altitude = self.current_pose.pose.position.z
            
            pitch = self.get_pitch_from_quaternion(self.current_pose.pose.orientation)
            estimated_distance = altitude / np.cos(pitch)
            #t=np.array([self.get_image_pose.pose.position.x,self.get_image_pose.pose.position.y,self.get_image_pose.pose.position.z])
            u,v=self.mousepose.x,self.mousepose.y
            x = (u - intrinsic_matrix[0,2]) / intrinsic_matrix[0,0] * estimated_distance
            y = (v - intrinsic_matrix[1,2]) / intrinsic_matrix[1,1] * estimated_distance
            z = estimated_distance
            
            # 转换到无人机坐标系（需要根据相机安装方式调整）
            drone_x = z  # 前向
            drone_y = -x  # 右向
            drone_z = -y  # 下向
            

            #X,Y,Z=self.pixel_to_camera_coord(self.mousepose.x, self.mousepose.y,2.5, intrinsic_matrix, distortion_coeffs)
            #X1,Y1,Z1=self.camera_to_drone(X,Y,Z)
            #point_camera=np.array([X,Y,Z])
            
            #pixel_coords=np.array([self.mousepose.x,self.mousepose.y,self.get_image_pose.pose.position.y-0.32])
           
            #self.real_x=(self.mousepose.x-308.1437)/737.1936*self.real_z
            #self.real_y=(self.mousepose.y-247.51)/740.0301*self.real_z
           
            self.get_target_position=True
            self.target_position_tmp.header.stamp=rospy.Time.now()
            self.target_position_tmp.header.frame_id=self.frame_id
            self.target_position_tmp.pose.position.x=u
            self.target_position_tmp.pose.position.y=v
            self.target_position_tmp.pose.position.z=1
            quaternion1 = tf_trans.quaternion_from_euler(0, 0, 0)  # (roll, pitch, yaw)

                # 转换为geometry_msgs/Quaternion
            orientation = Quaternion(*quaternion1)
            self.target_position_tmp.pose.orientation=orientation
            self.target_pub.publish(self.target_position_tmp)
                #self.target_real_position=self.cam_world(self.target_position_tmp.pose)
                #self.target_real_pub.publish(self.target_real_position)
                #self.target_real_position=self.cam_
            rospy.loginfo("have target")
        elif self.detect_target==False:
            self.count_no_object+=1
            if self.count_no_object>10:
                self.get_target_position=False
                self.target_position_tmp.header.frame_id="camera_color_optical_frame"
                self.target_position_tmp.header.stamp=rospy.Time.now()
                self.target_position_tmp.pose.position.x=0
                self.target_position_tmp.pose.position.y=0
                self.target_position_tmp.pose.position.z=0
                quaternion1 = tf_trans.quaternion_from_euler(0, 0, 0)  # (roll, pitch, yaw)

                # 转换为geometry_msgs/Quaternion
                orientation = Quaternion(*quaternion1)
                self.target_position_tmp.pose.orientation=orientation
                self.target_pub.publish(self.target_position_tmp)
                rospy.loginfo("no object")
                
               

    def target_publisher(self):
        while not rospy.is_shutdown():
            rospy.sleep(1)
    def get_pitch_from_quaternion(self, quat):
        x, y, z, w = quat.x, quat.y, quat.z, quat.w
        sin_pitch = 2 * (w * y - z * x)
        return np.arcsin(sin_pitch)

if __name__=='__main__':
    rospy.init_node('target_position')
    target_position = TargetPosition()
    target_position.target_publisher()


