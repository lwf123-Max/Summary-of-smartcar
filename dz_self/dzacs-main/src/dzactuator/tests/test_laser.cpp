#include <ros/ros.h>
#include <std_msgs/UInt8.h>

int main(int argc, char **argv)
{
    // 初始化ROS节点
    ros::init(argc, argv, "laser_shot_publisher");

    // 创建节点句柄
    ros::NodeHandle nh;

    // 创建publisher，发布到"LaserShot_Command"话题
    ros::Publisher pub = nh.advertise<std_msgs::UInt8>("LaserShot_Command", 10);

    // 设置循环频率
    ros::Rate rate(1); // 1Hz，每秒循环一次

    // 初始化消息
    std_msgs::UInt8 msg;

    // int count = 0;

    // 循环发布消息
    while (ros::ok())
    {
        // 先发送1
        msg.data = 1;
        pub.publish(msg);
        ROS_INFO("Published: 1");

        // 等待1秒
        rate.sleep();

        // 再发送0
        msg.data = 0;
        pub.publish(msg);
        ROS_INFO("Published: 0");

        // count++;
        // 等待1秒
        rate.sleep();
    }

    return 0;
}