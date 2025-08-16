#include <ros/ros.h>
#include <geometry_msgs/Twist.h>

int main(int argc, char **argv)
{
    // 初始化ROS节点
    ros::init(argc, argv, "twist_publisher_node");

    if (argc != 3)
    {
        std::cerr << "参数数量错误，正确： x y" << std::endl;
    }
    int x = atoi(argv[1]);
    int y = atoi(argv[2]);
    int x_speed = 1000;
    int y_speed = 1000;
    if(argc == 5) //手动指定了云台速度
    {
        x_speed = atoi(argv[3]);
        y_speed = atoi(argv[4]);
    }
    // 创建节点句柄
    ros::NodeHandle nh;

    // 创建一个publisher，发布到/camera_monter_node/monter_control话题，队列大小为10
    ros::Publisher twist_pub = nh.advertise<geometry_msgs::Twist>("/ptz_control", 10);

    // 设置循环频率为1Hz
    ros::Rate rate(1);

    // 创建Twist消息
    geometry_msgs::Twist twist;

    // 设置Twist消息的线速度和角速度
    twist.linear.x = x; // 线速度x方向
    twist.linear.y = y; // 线速度y方向
    twist.angular.x = x_speed;
    twist.angular.y = y_speed;

    // 主循环
    while (ros::ok())
    {
        // 发布Twist消息
        twist_pub.publish(twist);

        // 输出日志信息
        ROS_INFO("Publishing Twist message: linear.x = %.2f, linear.y = %.2f", twist.linear.x, twist.linear.y);

        // 等待下一个循环
        rate.sleep();
    }

    return 0;
}