#include "aim_detect.h"

std_msgs::Int32 test_int;
ros::Publisher pic_pose_pub;

cv::Mat src;
// std_msgs::Float32MultiArray msg;
ros::Subscriber color_sub;
ros::Subscriber run_sub;

ros::Publisher id_pub;
std_msgs::Int32 aim_id;
geometry_msgs::PointStamped pic_pose;

float last_dist;
Point2f last_pose;
void callback(Mat src)
{
#ifdef slip_debug

    namedWindow("red_mines_Trackbars", WINDOW_FREERATIO);

    // createTrackbar("red_c0_threshold", "red_mines_Trackbars", &red_c0_threshold, 255);
    createTrackbar("red_c1_threshold", "red_mines_Trackbars", &red_c1_threshold, 255);
    // createTrackbar("red_c2_threshold", "red_mines_Trackbars", &red_c2_threshold, 255);

#endif


    waitKey(1);
    Mat _src;
    // resize(src, src, cv::Size(), 0.6, 0.6);
    src.copyTo(_src);

    GaussianBlur(_src, _src, Size(3, 3), 0, 0);

    std::vector<cv::Mat> split_channels;
    Point2f aim_pose = {-1, -1};

    ball_detect(src, _src, split_channels, aim_pose);
    // ROS_INFO("pic_dist: %f", norm(last_pose - aim_pose));
    if (norm(last_pose - aim_pose) < max_dist && aim_pose.x != -1)
    {
        detect_cnt++;
    }
    else if(detect_cnt > 0){
        detect_cnt--;
    }
        if (aim_pose.x != -1 && detect_cnt > 5)
    {
        // ROS_INFO("pub pic!!!");
        pic_pose.point.x = aim_pose.x;
        pic_pose.point.y = aim_pose.y;
        pic_pose_pub.publish(pic_pose);
    }

    last_pose = aim_pose;
    if(detect_cnt > max_detect_cnt)
    {
        detect_cnt = max_detect_cnt;
    }

#ifdef slip_debug

    imshow("red_mines_Trackbars", _src);
#endif

#ifdef show_final
    imshow("src", src);
#endif

#ifdef cut_img
    imshow("mask_roi", warp_mask);
    //
    imshow("src_roi", cut_src);

#endif

    //------------------------------------------------------------------------------
}

void color_callback(const std_msgs::Int32 color)
{
    our_color = color.data;
}

void run_callback(const std_msgs::Int32 run_key)
{
}

int main(int argc, char *argv[])
{

    // 如需压缩话题，则直接解除注释
    ros::init(argc, argv, "aim_detection");
    ros::NodeHandle nh;

    image_transport::ImageTransport it(nh);

    // image_transport::Subscriber camera_src_sub = it.subscribe("image_raw",2,callback);
    // id_pub = nh.advertise<std_msgs::Int32>("aim_id", 1);
    // color_sub = nh.subscribe("our_color", 1, color_callback);

    pic_pose_pub = nh.advertise<geometry_msgs::PointStamped>("pic_pose", 1);
    // run_sub = nh.subscribe("detect_over", 1, run_callback);

    ROS_INFO("aim detection init!!!\n");
    VideoCapture capture;
    Mat frame;
    capture.open("/dev/video0", CAP_V4L2);
    capture.set(CAP_PROP_FOURCC, VideoWriter::fourcc('M', 'J', 'P', 'G'));
    capture.set(CAP_PROP_FRAME_WIDTH, 1920);
    capture.set(CAP_PROP_FRAME_HEIGHT, 1080);
    capture.set(CAP_PROP_FPS, 60);
    ROS_INFO("aim detect start");

    while (ros::ok())
    {
        capture >> frame;
        callback(frame);
    }

    ros::spin();
    return 0;
}