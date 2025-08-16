#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf2/LinearMath/Quaternion.h> // 使用tf2的Quaternion
#include <tf2_geometry_msgs/tf2_geometry_msgs.h> // 用于坐标系转换

// 定义一个函数来发送目标点
void sendGoalPoint(double x, double y, double yaw)
{
    // 创建一个actionlib客户端
    actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> ac("move_base", true);

    // 等待action服务器启动
    ROS_INFO("Waiting for move_base action server to start...");
    ac.waitForServer(); // 等待服务器启动
    ROS_INFO("Action server started, sending goal...");

    // 创建一个目标点消息
    move_base_msgs::MoveBaseGoal goal;

    // 设置目标点的坐标
    goal.target_pose.header.frame_id = "map"; // 坐标系
    goal.target_pose.header.stamp = ros::Time::now(); // 时间戳
    goal.target_pose.pose.position.x = x; // 目标点的x坐标
    goal.target_pose.pose.position.y = y; // 目标点的y坐标

    // 设置目标点的方向（四元数表示）
    tf2::Quaternion q;
    q.setRPY(0, 0, yaw); // 欧拉角转四元数
    q.normalize(); // 归一化四元数
    goal.target_pose.pose.orientation.x = q.x();
    goal.target_pose.pose.orientation.y = q.y();
    goal.target_pose.pose.orientation.z = q.z();
    goal.target_pose.pose.orientation.w = q.w();

    // 发送目标点
    ac.sendGoal(goal);

    // 等待机器人到达目标点
    ac.waitForResult();

    // 检查结果
    if(ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
    {
        ROS_INFO("Goal reached successfully!");
    }
    else
    {
        ROS_INFO("Failed to reach goal.");
    }
}

int main(int argc, char** argv)
{
    // 初始化ROS节点
    ros::init(argc, argv, "send_goal_node");

    // 检查是否提供了目标点参数
    if(argc != 4)
    {
        ROS_INFO("Usage: rosrun your_package send_goal_node x y yaw");
        return 1;
    }

    // 获取目标点参数
    double x = atof(argv[1]);
    double y = atof(argv[2]);
    double yaw = atof(argv[3]);

    // 发送目标点
    sendGoalPoint(x, y, yaw);

    return 0;
}