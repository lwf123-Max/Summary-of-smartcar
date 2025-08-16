#include <ros/ros.h>
#include <std_msgs/UInt8.h>

int main(int argc, char **argv)
{
    // 初始化ROS节点
    ros::init(argc, argv, "voice_switch_publisher");

    // 创建节点句柄
    ros::NodeHandle nh;

    // 创建publisher，发布到/voice_switch话题
    ros::Publisher pub = nh.advertise<std_msgs::UInt8>("/voice_switch", 10);

    // 检查命令行参数
    if (argc < 2)
    {
        ROS_ERROR("Usage: %s <value>", argv[0]);
        return -1;
    }

    // 将命令行参数转换为整数
    int value = std::atoi(argv[1]);

    // 检查值是否在UInt8的范围内（0-255）
    if (value < 0 || value > 255)
    {
        ROS_ERROR("Value must be in the range 0-255");
        return -1;
    }

    // 创建消息
    std_msgs::UInt8 msg;
    msg.data = value;
    ros::Rate r(1);
    // 发布消息
    while (ros::ok())
    {
        pub.publish(msg);
        ROS_INFO("Published value: %d to /voice_switch", value);
        ros::spinOnce();
        r.sleep();
    }

    return 0;
}