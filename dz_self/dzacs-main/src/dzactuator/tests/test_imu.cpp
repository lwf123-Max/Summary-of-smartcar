#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h> // 用于四元数到欧拉角的转换
#include <std_msgs/Float64.h>

double yaw_output = 0;

// 回调函数，处理IMU数据
void imuCallback(const sensor_msgs::Imu::ConstPtr &msg)
{
    // 将四元数转换为欧拉角
    tf2::Quaternion q(msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);

    // 输出欧拉角到屏幕
    ROS_INFO_STREAM("IMU Orientation (Euler Angles): "
                    << "Roll: " << roll * 180.0 / M_PI
                    << ", Pitch: " << pitch * 180.0 / M_PI
                    << ", Yaw: " << yaw * 180.0 / M_PI);
    yaw_output = yaw * 180.0 / M_PI;
}

int main(int argc, char **argv)
{
    // 初始化ROS节点
    ros::init(argc, argv, "imu_tf_broadcaster");
    ros::NodeHandle nh;

    // 创建一个IMU数据的订阅者
    ros::Subscriber sub = nh.subscribe("raw", 1000, imuCallback);
    ros::Publisher pub = nh.advertise<std_msgs::Float64>("raw_view", 1000);

    ros::Rate loop_rate(10);
    while (ros::ok())
    {
        ros::spinOnce();
        std_msgs::Float64 msg;
        msg.data = yaw_output;
        pub.publish(msg);
        loop_rate.sleep();
    }

    return 0;
}