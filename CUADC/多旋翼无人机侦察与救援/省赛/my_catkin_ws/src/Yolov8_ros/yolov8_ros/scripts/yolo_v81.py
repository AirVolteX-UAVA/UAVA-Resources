#!/usr/bin/env python
# -*- coding: utf-8 -*-

import cv2
import os
import torch
import rospy
import numpy as np
from ultralytics import YOLO
from time import time
import rospkg
from std_msgs.msg import Header
from sensor_msgs.msg import Image
from yolov8_ros_msgs.msg import BoundingBox, BoundingBoxes
from cv_bridge import CvBridge, CvBridgeError

class Yolo_Dect:
    def __init__(self):
        self.video=None
        self.frame_count=0
        self.fps=20
        # Example: record video to package scripts directory (uncomment and adjust to enable)
        # rospack = rospkg.RosPack()
        # pkg_path = rospack.get_path('yolov8_ros')
        # self.my_video = os.path.join(pkg_path, 'scripts', 'my_video2.mp4')
        self.frame_size=None
        #self.video_writer=None
         
        rospy.on_shutdown(self.cleanup)
        
        # load parameters
        weight_path = rospy.get_param('~weight_path', '')
        image_topic = rospy.get_param(
            '~image_topic', '')
        pub_topic = rospy.get_param('~pub_topic', '/yolov8/BoundingBoxes')
        self.camera_frame = rospy.get_param('~camera_frame', '')
        self.conf = float(rospy.get_param('~conf', 0.3))
        self.publish_conf = float(rospy.get_param('~publish_conf', 0.75))
        self.imgsz = int(rospy.get_param('~imgsz', 640))
        self.visualize = rospy.get_param('~visualize', 'True')
        if isinstance(self.visualize, str):
            self.visualize = self.visualize.lower() in ('true', '1', 'yes')

        # which device will be used
        use_cpu = rospy.get_param('/use_cpu', True)
        if isinstance(use_cpu, str):
            use_cpu = use_cpu.lower() in ('true', '1', 'yes')
        if use_cpu or not torch.cuda.is_available():
            self.device = 'cpu'
        else:
            self.device = 'cuda'

        self.model = YOLO(weight_path)
        self.model.fuse()

        self.model.conf = self.conf
        self.color_image = Image()
        self.getImageStatus = False

        # Load class color
        self.classes_colors = {}

        # image subscribe
        self.color_sub = rospy.Subscriber(image_topic, Image, self.image_callback,
                                          queue_size=1, buff_size=52428800)

        # output publishers
        self.position_pub = rospy.Publisher(
            pub_topic,  BoundingBoxes, queue_size=1)

        self.image_pub = rospy.Publisher(
            '/yolov8/detection_image',  Image, queue_size=1)

        # if no image messages
        while (not self.getImageStatus):
            rospy.loginfo("waiting for image.")
            rospy.sleep(2)
    def cleanup(self):
        #if self.video_writer is not None:
           # self.video_writer.release()
            #rospy.loginfo(f"视频保存完成: {self.my_video} (总帧数: {self.frame_count})")
        cv2.destroyAllWindows()
    def image_callback(self, image):

        self.boundingBoxes = BoundingBoxes()
        self.boundingBoxes.header = image.header
        self.boundingBoxes.image_header = image.header
        self.getImageStatus = True
        self.color_image = np.frombuffer(image.data, dtype=np.uint8).reshape(
            image.height, image.width, -1)

        self.color_image = cv2.cvtColor(self.color_image, cv2.COLOR_BGR2RGB)

        results = self.model(
            self.color_image,
            show=False,
            conf=self.conf,
            imgsz=self.imgsz,
            device=self.device,
            verbose=False,
        )

        self.dectshow(results, image.height, image.width)

        if self.visualize:
            cv2.waitKey(3)

    def dectshow(self, results, height, width):

        self.frame = results[0].plot()
        rospy.loginfo_throttle(
            2.0,
            f"YOLO inference {results[0].speed['inference']:.1f} ms, device={self.device}, imgsz={self.imgsz}",
        )
        fps = 1000.0/ results[0].speed['inference']
        cv2.putText(self.frame, f'FPS: {int(fps)}', (20,50), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2, cv2.LINE_AA)

        for result in results[0].boxes:
            if result.conf.item() > self.publish_conf:
                boundingBox = BoundingBox()
                boundingBox.xmin = np.int64(result.xyxy[0][0].item())
                boundingBox.ymin = np.int64(result.xyxy[0][1].item())
                boundingBox.xmax = np.int64(result.xyxy[0][2].item())
                boundingBox.ymax = np.int64(result.xyxy[0][3].item())
                boundingBox.Class = results[0].names[result.cls.item()]
                boundingBox.probability = result.conf.item()
                self.boundingBoxes.bounding_boxes.append(boundingBox)
        self.position_pub.publish(self.boundingBoxes)
        self.publish_image(self.frame, height, width)

        #if self.visualize :
            #try:
                
              #  if self.video_writer is None:
              #      if self.frame is not None:
               # 3        self.frame_size=(self.frame.shape[1], self.frame.shape[0])
                 #       fourcc= cv2.VideoWriter_fourcc(*'mp4v')
                #        self.video_writer=cv2.VideoWriter(self.my_video,fourcc,self.fps,self.frame_size)
                #        rospy.loginfo(f"开始录制视频: {self.my_video}")
               # video_frame = cv2.cvtColor(self.frame, cv2.COLOR_RGB2BGR)
               # self.video_writer.write(video_frame)
                #self.frame_count+=1
        if self.visualize:
            cv2.imshow('YOLOv8', self.frame)
            cv2.waitKey(1)
                
            #except Exception as e:
                #rospy.logerr(f"Error: {e}")
               # rospy.logerr("无法录制视频")
               

    def publish_image(self, imgdata, height, width):
        image_temp = Image()
        header = Header(stamp=rospy.Time.now())
        header.frame_id = self.camera_frame
        image_temp.height = height
        image_temp.width = width
        image_temp.encoding = 'bgr8'
        image_temp.data = np.array(imgdata).tobytes()
        image_temp.header = header
        image_temp.step = width * 3
        self.image_pub.publish(image_temp)
    def __del__(self):
        self.cleanup()

def main():
    rospy.init_node('yolov8_ros', anonymous=True)
    yolo_dect = Yolo_Dect()
    rospy.spin()


if __name__ == "__main__":

    main()
