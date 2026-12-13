#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <move_base_msgs/MoveBaseActionResult.h>
#include <std_msgs/Int32.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include "tf/transform_datatypes.h"

// 全局变量定义注释：

// 7个目标点
geometry_msgs::PoseStamped goalArray[7];
// 记录当前正在飞向的是第几个点
int pointNum = -1;
// 发布目标点的publisher
ros::Publisher pubPoint;

// 函数内容注释：

// 该函数作用是检测目标点状态，到达后（即目标点状态为3）发送下一个点，否则等待就无人机到达
void pubPointFunc(move_base_msgs::MoveBaseActionResult msg);

// 该函数订阅我们的自定义话题，检测到一键启动的变量后，将无人机启动
void subArmingSignalFunc(std_msgs::Int32 signal);

// 无人机每秒向小车发送位置坐标信息
void pubCurPoseFunc();

// 显示无人机累积巡逻里程
void pubAccMileFunc();

int main(int argc, char **argv)
{
    ros::init(argc, argv, "pubSevenPointNode");
    ros::NodeHandle hn;
    for (int i = 0; i < 7; i++)
    {
        goalArray[i].header.frame_id = "map";
        goalArray[i].pose.orientation = tf::createQuaternionMsgFromYaw(1.570796);
        goalArray[i].pose.position.z = 1.8;
    }

    // 这里手写七个目标点
    {
        goalArray[0].pose.position.x = ;
        goalArray[0].pose.position.y = ;
    }

    // pub目标点
    ros::Publisher pubPoint = hn.advertise<geometry_msgs::PoseStamped>("/drone_0_ego_planner_node/goal_point", 1);
    // sub小车当前位置坐标信息
    ros::Subscriber subCurPose = hn.subscribe("/amcl_pose", 1,getCurPoseCallback);
    // sub

    return 0;
}