// depth_subscriber_node.cpp

#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <geometry_msgs/Point32.h>
#include "Circle.hpp"
#include <stack>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Bool.h>

using namespace cv;
using namespace std;

cameraInWorld ck;
RGBcircle step1;
Scale rectScale;

ros::Publisher position_pub;

const int k = 3;
stack<Vec3f> res;

const float fx = 606.3558;
const float fy = 606.3688;
const float cx = 324.6638;
const float cy = 253.1649;

cameraXYZ step2;

ansPosition ans;

Mat lee_cache;

bool ck_needblue=false;


void colorImageCallback(const sensor_msgs::Image::ConstPtr &msg)
{
    try
    {
        // 将ROS图像消息转换为OpenCV图像
        cv_bridge::CvImageConstPtr cv_ptr = cv_bridge::toCvShare(msg);
        // 获取深度图像
        cv::Mat color_image = cv_ptr->image;
        Mat ori_image;
        cvtColor(color_image, ori_image, COLOR_BGR2RGB);
        // 检查图像是否为空
        if (!ori_image.empty())
        {
            // 将图像分辨率降低5倍
            resize(ori_image, color_image, cv::Size(color_image.cols / k, color_image.rows / k));

            // 将图像转换为灰度
            Mat grayImage;
            cvtColor(color_image, grayImage, COLOR_BGR2GRAY);

            // 对图像进行平滑处理，以降低噪声
            GaussianBlur(grayImage, grayImage, cv::Size(9, 9), 2, 2);

            // 进行霍夫圆环检测
            std::vector<Vec3f> circles;
            HoughCircles(grayImage, circles, HOUGH_GRADIENT, 1, grayImage.rows / 8, 95, 47, 16, 0);

            // 绘制检测到的圆环
            for (size_t i = 0; i < circles.size(); i++)
            {
                res.push(circles[i]);
                if (res.size() > 15)
                {
                    int size = res.size();
                    vector<float> xarray;
                    vector<float> yarray;
                    vector<float> rarray;
                    bool flag = false;
                    while (!res.empty())
                    {
                        Vec3f circle = res.top();
                        xarray.push_back(circle[0]);
                        yarray.push_back(circle[1]);
                        rarray.push_back(circle[2]);
                        res.pop();
                    }
                    int xmin = 0x3f3f3f3f;
                    int xmax = 0;
                    int ymin = 0x3f3f3f3f;
                    int ymax = 0;
                    for(int i = 0;i<size;i++){
                        if(xarray[i]<xmin){
                            xmin = xarray[i];
                        }
                        if(xarray[i]>xmax){
                            xmax = xarray[i];
                        }
                        if(yarray[i]<ymin){
                            ymin = yarray[i];
                        }
                        if(yarray[i]>ymax){
                            ymax = yarray[i];
                        }
                    }
                    if(xmax-xmin>30||ymax-ymin>30){
                        flag = true;
                        step1.x = 0;
                        step1.y = 0;
                        step1.r = 0;
                        break;
                    }
                    float sum = 0;
                    float sum2 = 0;
                    float sum3 = 0;
                    for (int i = 0; i < xarray.size(); i++)
                    {
                        sum += xarray[i];
                        sum2 += yarray[i];
                        sum3 = max(sum3, rarray[i]);
                    }
                    sum /= (xarray.size());
                    sum2 /= (yarray.size());
                    if (!flag)
                    {
                        step1.x = sum * k;
                        step1.y = sum2 * k;
                        step1.r = sum3 * k;

                        Mat img;
                        cv::medianBlur(ori_image, img, 5);

                        cv::Mat hsv_frame;
                        cv::cvtColor(img, hsv_frame, cv::COLOR_BGR2HSV);

                        if (!ck_needblue){
                            cv::Scalar lower_bound1 = cv::Scalar(0, 150, 80); // red1
                            cv::Scalar upper_bound1 = cv::Scalar(5, 255, 255);
                            cv::Scalar lower_bound2 = cv::Scalar(156, 100, 30); // red2
                            cv::Scalar upper_bound2 = cv::Scalar(180, 255, 255);

                            cv::Mat mask1, mask2, red_mask;
                            cv::inRange(hsv_frame, lower_bound1, upper_bound1, mask1);
                            cv::inRange(hsv_frame, lower_bound2, upper_bound2, mask2);
                            cv::bitwise_or(mask1, mask2, red_mask);

                            cv::Mat element = cv::getStructuringElement(cv::MORPH_OPEN, cv::Size(5, 5));
                            cv::morphologyEx(red_mask, lee_cache, cv::MORPH_OPEN, element);
                        }
                        else{
                            cv::Scalar lower_bound3 = cv::Scalar(100, 100, 90); // blue
                            cv::Scalar upper_bound3 = cv::Scalar(130, 150, 200);

                            cv::Mat blue_mask;
                            cv::inRange(hsv_frame, lower_bound3, upper_bound3, blue_mask);

                            cv::Mat element = cv::getStructuringElement(cv::MORPH_OPEN, cv::Size(5, 5));
                            cv::morphologyEx(blue_mask, lee_cache, cv::MORPH_OPEN, element);
                        }
                        // cv::namedWindow("detected circles");
                        // cv::imshow("detected circles", lee_cache);
                        // cv::waitKey(1);
                        // cv::destroyAllWindows();

                        return;
                    }
                    else
                    {
                        cout << "can't get the ans" << endl;
                    }
                }
                Point center(cvRound(circles[i][0]), cvRound(circles[i][1])); // 乘以5还原到原始图像尺寸
                int radius = cvRound(circles[i][2]);                          // 乘以5还原到原始图像尺寸

                // cout<<"x = "<<circles[i][0]*k<<endl;
                // cout<<"y = "<<circles[i][1]*k<<endl;
                // cout<<"r = "<<circles[i][2]*k<<endl;
                // 绘制圆心
                circle(color_image, center, 3, Scalar(0, 0, 0), -1, 8, 0);

                // 绘制圆环
                circle(color_image, center, radius, Scalar(0, 0, 0), 3, 8, 0);
            }

            // // 显示原始图像和检测结果
            // namedWindow("Original Image", WINDOW_AUTOSIZE);
            // imshow("Original Image", color_image);
            // waitKey(1);

            // // 提取圆心和半径
            // pixelX = cvRound(circles[i][0] * 5);
            // pixelY = cvRound(circles[i][1] * 5);
            // pixelR = cvRound(circles[i][2] * 5);
        }
        else
        {
            ROS_WARN("Color image is empty");
        }
    }
    catch (cv_bridge::Exception &e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
    }
}

void CameraposeCallback(const nav_msgs::Odometry::ConstPtr &odom_msg)
{
    ck.x = odom_msg->pose.pose.position.x;
    ck.y = odom_msg->pose.pose.position.y;
    ck.z = odom_msg->pose.pose.position.z;

    ck.x1 = odom_msg->pose.pose.orientation.x;
    ck.y1 = odom_msg->pose.pose.orientation.y;
    ck.z1 = odom_msg->pose.pose.orientation.z;
    ck.w1 = odom_msg->pose.pose.orientation.w;
    // ROS_INFO("x = %.2f,y = %.2f,z = %.2f", ck.x, ck.y, ck.z);
}

void ColorCallback(const std_msgs::Bool::ConstPtr &status_msg)
{
    ck_needblue=status_msg->data;
}

void depthImageCallback(const sensor_msgs::Image::ConstPtr &msg)
{
    try
    {
        // 将ROS图像消息转换为OpenCV图像
        cv_bridge::CvImageConstPtr cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::TYPE_16UC1);
        // 获取深度图像
        cv::Mat depth_image = cv_ptr->image;
        if (!depth_image.empty())
        {
            Mat tmp;
            bitwise_and(depth_image,depth_image,tmp,lee_cache);
            if (step1.x != 0)
            {
                rectScale = getScale(step1);
                int x1 = rectScale.x1;
                int y1 = rectScale.y1;
                int x2 = rectScale.x2;
                int y2 = rectScale.y2;

                int depthsum = 0;
                int count = 0;
                for(int i = y1;i<=y2;i++){
                    for(int j = x1;j<=x2;j++){
                        int pddepth = tmp.at<ushort>(i,j);
                        if(pddepth>=100&&pddepth<=4000){
                            depthsum+=pddepth;
                            count++;
                        }
                    }
                }
                if(count){
                    int avgdepth = depthsum/count;
                    // cout<<"avgdepth"<<avgdepth<<endl;
                    // step2.y = -(step1.x-cx)*avgdepth/fx*0.001+ck.y;
                    // step2.x = avgdepth*0.001+ck.x;
                    // step2.z = -(step1.y-cy)*avgdepth/fy*0.001+ck.z;
                    step2.y = -(step1.x-cx)*avgdepth/fx*0.001;
                    step2.x = avgdepth*0.001;
                    step2.z = -(step1.y-cy)*avgdepth/fy*0.001;
                    geometry_msgs::Point32 pub_points;
                    pub_points.x=step2.x;
                    pub_points.y=step2.y;
                    pub_points.z=step2.z;
                    position_pub.publish(pub_points);
                    step1.x=0;
                    // namedWindow("depth circles");
                    // cv::imshow("depth circles", tmp);
                    
                    // Mat tmp;
                    // bitwise_and(depth_image,depth_image,tmp,lee_cache);
                    // namedWindow("depth1 circles");
                    // cv::imshow("depth1 circles", tmp);
                }


            }
        }
    }
    catch (cv_bridge::Exception &e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
    }
}


int main(int argc, char **argv)
{
    // 初始化ROS节点
    ros::init(argc, argv, "depth_subscriber_node");

    // 创建节点句柄
    ros::NodeHandle nh;

    // 订阅深度图像主题
    ros::Subscriber depth_sub = nh.subscribe("/camera/aligned_depth_to_color/image_raw", 1, depthImageCallback);
    ros::Subscriber color_sub = nh.subscribe("/camera/color/image_raw", 1, colorImageCallback);
    ros::Subscriber cam_sub = nh.subscribe("/vins_fusion/odometry", 1, CameraposeCallback);
    ros::Subscriber ck_sub = nh.subscribe("/ck_needblue", 1, ColorCallback);
    position_pub = nh.advertise<geometry_msgs::Point32>("/ck_points", 1);


    // 循环等待回调
    ros::spin();

    return 0;
}
