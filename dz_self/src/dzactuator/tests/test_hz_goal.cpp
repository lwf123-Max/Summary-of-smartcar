#include <actionlib/client/simple_action_client.h>
#include <cmath>
#include <geometry_msgs/PoseStamped.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <random>
#include <ros/ros.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

class GoalSender
{
public:
    GoalSender(double center_x, double center_y, double center_yaw, double std_dev, double frequency)
        : center_x_(center_x), center_y_(center_y), center_yaw_(center_yaw), std_dev_(std_dev), frequency_(frequency), ac_("move_base", true),
          gen_(rd_()), dist_x_(center_x, std_dev), dist_y_(center_y, std_dev)
    {
        // 等待action服务器启动
        ROS_INFO("Waiting for move_base action server...");
        ac_.waitForServer();
        ROS_INFO("Action server connected");
    }

    void sendRandomGoal()
    {
        // 生成正态分布的随机目标点
        double x = dist_x_(gen_);
        double y = dist_y_(gen_);

        // 创建目标点消息
        move_base_msgs::MoveBaseGoal goal;
        goal.target_pose.header.frame_id = "map";
        goal.target_pose.header.stamp = ros::Time::now();
        goal.target_pose.pose.position.x = x;
        goal.target_pose.pose.position.y = y;

        // 设置方向（使用中心点的偏航角）
        tf2::Quaternion q;
        q.setRPY(0, 0, center_yaw_);
        q.normalize();
        goal.target_pose.pose.orientation = tf2::toMsg(q);

        // 发送目标点（不等待结果）
        ac_.sendGoal(goal);

        ROS_INFO("Sent goal: x=%.2f, y=%.2f (Center: %.2f, %.2f)", x, y, center_x_, center_y_);
    }

    void run()
    {
        ros::Rate rate(frequency_);
        while (ros::ok())
        {
            sendRandomGoal();
            rate.sleep();
        }
    }

private:
    // 中心点坐标和标准差
    double center_x_, center_y_, center_yaw_;
    double std_dev_;
    double frequency_;

    // Action客户端
    actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> ac_;

    // 随机数生成器
    std::random_device rd_;
    std::mt19937 gen_;
    std::normal_distribution<> dist_x_;
    std::normal_distribution<> dist_y_;
};

int main(int argc, char** argv)
{
    // 初始化ROS节点
    ros::init(argc, argv, "random_goal_sender");
    ros::NodeHandle nh;

    // 检查参数
    if (argc < 5)
    {
        ROS_ERROR("Usage: rosrun dzactuator test_goal center_x center_y center_yaw std_dev [frequency=20]");
        ROS_ERROR("Example: rosrun dzactuator test_goal 1.5 0.0 0.0 0.5");
        return 1;
    }

    // 解析参数
    double center_x = atof(argv[1]);
    double center_y = atof(argv[2]);
    double center_yaw = atof(argv[3]);
    double std_dev = atof(argv[4]);
    double frequency = 20.0; // 默认20Hz

    // 如果有频率参数
    if (argc >= 6)
    {
        frequency = atof(argv[5]);
    }

    // 创建发送器并运行
    GoalSender sender(center_x, center_y, center_yaw, std_dev, frequency);
    sender.run();

    return 0;
}