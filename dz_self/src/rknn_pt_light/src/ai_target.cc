#include <stdio.h>
#include <memory>
#include <sys/time.h>
#include <ros/ros.h>
#include <std_msgs/Int32MultiArray.h>

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>

#include "rkpt.hpp"
#include "rknnPool.hpp"

#include "ai_msgs/target.hpp"
#include "ai_msgs/roi.hpp"
#include <iostream>

class PID 
{
public:
    float PidControl(float target_pose, float current_pose, float kp,float ki, float kd) ;
    
    PID();
    ~PID();
private:
    float deviation = 0;		// 偏差量
    float last_deviation = 0;		// 上一次的偏差量
    const float target_amount = 0;	// 目标量
    float P = 40;
    float I = 0;
    float D = 0;
};
    
float PID::PidControl(float target_pose, float current_pose, float kp,float ki, float kd) 
{
    float end_output = 0;
    deviation = target_pose - current_pose;
    P = deviation * kp;
    I = (I + deviation) * ki;
    D = (deviation - last_deviation) * kd;
    end_output = P + I + D;
    end_output = std::abs(end_output);
    last_deviation = deviation;
    return end_output;				
}

void targetCallback(const ai_msgs::msg::Roi::ConstSharedPtr &msg)
{
    float target_x = 0.0;
    float target_y = 0.0;
    float object_width = 0.0;
    float object_height = 0.0;
    
    object_width = msg->rect.width;
    object_height = msg->rect.height;
    target_x = msg->rect.x_offset + object_width / 2;
    target_y = msg->rect.y_offset + object_height / 2;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto pub_node = rclcpp::Node::make_shared("target_carema_node");
    // 发布到/carema_monter_node/monter_control
    auto target_pub = pub_node->create_publisher<geometry_msgs::msg::Twist>("/carema_monter_node/monter_control", 10);

    auto sub_node = rclcpp::Node::make_shared("offset_target_node");
    // 从offset_center订阅
    auto target_sub = sub_node->create_subscription<ai_msgs::msg::Roi>("offset_center", 10, targetCallback);

    while (rclcpp::ok())
    {
        geometry_msgs::msg::Twist twist;
        twist.linear.x = 0.0;
        twist.linear.y = 0.0;
    }
}