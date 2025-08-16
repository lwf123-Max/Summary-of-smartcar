#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <tf/tf.h>

void odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
{
    // 获取机器人的位置信息
    double x = msg->pose.pose.position.x;
    double y = msg->pose.pose.position.y;
    double theta = tf::getYaw(msg->pose.pose.orientation);

    // 打印机器人的坐标信息
    std::cout << "odom的小车坐标: [" << x << "," << y << "," << theta << "], yaw="<<((theta) * (180.0 / M_PI))<< std::endl;
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "robot_odom_printer");
    ros::NodeHandle nh;

    ros::Subscriber odom_sub = nh.subscribe("odom", 10, odomCallback);

    ros::spin();

    return 0;
}