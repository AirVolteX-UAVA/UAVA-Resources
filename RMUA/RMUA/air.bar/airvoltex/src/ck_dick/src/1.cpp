// depth_subscriber_node.cpp

#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

void depthImageCallback(const sensor_msgs::Image::ConstPtr& msg) {
    try {
        // 将ROS图像消息转换为OpenCV图像
        cv_bridge::CvImageConstPtr cv_ptr = cv_bridge::toCvShare(msg,sensor_msgs::image_encodings::TYPE_16UC1);

        // 获取深度图像
        cv::Mat depth_image = cv_ptr->image;

        // 检查图像是否为空
        if (!depth_image.empty()) {
            // 获取指定像素点的深度值
            int depth_value = depth_image.at<ushort>(240,320);

            // 打印深度值
            ROS_INFO("Depth value at pixel (300, 300): %d", depth_value);
        } else {
            ROS_WARN("Depth image is empty");
        }
    } catch (cv_bridge::Exception& e) {
        ROS_ERROR("cv_bridge exception: %s", e.what());
    }
}

int main(int argc, char** argv) {
    // 初始化ROS节点
    ros::init(argc, argv, "depth_subscriber_node");
    std::cout<<"shit"<<std::endl;

    // 创建节点句柄
    ros::NodeHandle nh;

    // 订阅深度图像主题
    ros::Subscriber depth_sub = nh.subscribe("/camera/aligned_depth_to_color/image_raw", 1, depthImageCallback);

    // 循环等待回调
    ros::spin();

    return 0;
}
