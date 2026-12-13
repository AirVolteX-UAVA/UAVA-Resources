#include <opencv2/opencv.hpp>
#include <iostream>

cv::Mat image = cv::imread("/home/uava/图片/1.png");

int main()
{
    if(image.empty())
    {
        return -1;
    }

    cv::Mat hsv_frame;
    cv::Mat blue_mask;
    cv::cvtColor(image, hsv_frame, cv::COLOR_BGR2HSV);

    cv::Scalar lower_bound3 = cv::Scalar(100, 100, 70); // blue
    cv::Scalar upper_bound3 = cv::Scalar(130, 200, 150);

    cv::inRange(hsv_frame, lower_bound3, upper_bound3, blue_mask);

    cv::Mat element = cv::getStructuringElement(cv::MORPH_OPEN, cv::Size(5, 5));
    cv::morphologyEx(blue_mask, blue_mask, cv::MORPH_OPEN, element);

    cv::imshow("detected circles", blue_mask);
}
