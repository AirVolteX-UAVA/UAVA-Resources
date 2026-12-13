#!/usr/bin/env python
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

def usb_camera_publisher():
    # 初始化ROS节点
        rospy.init_node('usb_camera_publisher', anonymous=True)

        # 创建Publisher，发布到 "/usb_cam/image_raw" 话题
        image_pub = rospy.Publisher('/usb_cam/image_raw', Image, queue_size=10)

        # 初始化CvBridge
        bridge = CvBridge()

        # 打开USB摄像头（设备号通常是0或2）
        cap = cv2.VideoCapture(0)

        # 设置摄像头分辨率（可选）
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        # 检查摄像头是否成功打开
        if not cap.isOpened():
            rospy.logerr("无法打开USB摄像头！")
            return

        rospy.loginfo("USB摄像头发布节点已启动...")

    # 设置ROS循环频率（例如30Hz）
        rate = rospy.Rate(30)

        while not rospy.is_shutdown():
        # 读取摄像头帧
            ret, frame = cap.read()

            if not ret:
                rospy.logerr("读取摄像头帧失败！")
                break

            try:
            # 将OpenCV图像转为ROS Image消息
                ros_image = bridge.cv2_to_imgmsg(frame, "bgr8")

                # 发布图像
                image_pub.publish(ros_image)

            # 可选：显示图像（调试用）
                cv2.imshow("USB Camera Publisher", frame)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break

            except Exception as e:
                rospy.logerr(f"转换或发布失败: {e}")

    # 控制发布频率
            rate.sleep()

    # 释放摄像头并关闭窗口
        cap.release()
        cv2.destroyAllWindows()

if __name__ == '__main__':
    try:
        usb_camera_publisher()
    except rospy.ROSInterruptException:
        pass

