#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/Twist.h>
#include <tf/tf.h>
#include <cmath>
#include <dz_bt/goal.hpp>
#include <dz_bt/MsgCenter.hpp>
#include <dz_bt/utils.hpp>

#define PI 3.1415926

class YawPtz 
{
public:
    ros::NodeHandle nh_;
    ros::Subscriber sub_;
    ros::Publisher ptz_pub_;
    double x_, y_, theta_;
    MsgCenter *msgCenter_ptr;

    YawPtz() : nh_("~"), x_(0), y_(0), theta_(0), msgCenter_ptr(nullptr) 
    {
        sub_ = nh_.subscribe("/amcl_pose", 10, &YawPtz::poseCallback, this);
        ptz_pub_ = nh_.advertise<geometry_msgs::Twist>("/camera_monter_node/monter_control", 10);
    }

    //订阅小车世界坐标，yaw
    void poseCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg) 
    {
        x_ = msg->pose.pose.position.x;
        y_ = msg->pose.pose.position.y;
        theta_ = tf::getYaw(msg->pose.pose.orientation);
    }

    double calculateYaw1BasedOnMaterialNumber(int materialNumber) 
    {
        //在1，9, 13, 17
        if (materialNumber == 1 || materialNumber == 9 || materialNumber == 13 || materialNumber == 17) 
        {
            return atan((y_ - msgCenter_ptr->material_positions[0].pos_y) / (msgCenter_ptr->material_positions[0].pos_x - x_));
        } 
        //在2，6, 10, 18
        else if (materialNumber == 2 || materialNumber == 6 || materialNumber == 10 || materialNumber == 18) 
        {
            return atan((x_ - msgCenter_ptr->material_positions[0].pos_x) / (y_ - msgCenter_ptr->material_positions[0].pos_y));
        } 
        //在4，8, 16, 20
        else if (materialNumber == 4 || materialNumber == 8 || materialNumber == 16 || materialNumber == 20) 
        {
            return atan((msgCenter_ptr->material_positions[0].pos_x - x_) / (msgCenter_ptr->material_positions[0].pos_y - y_));
        } 
        //在7，11, 15, 19
        else if (materialNumber == 7 || materialNumber == 11 || materialNumber == 15 || materialNumber == 19) 
        {
            return atan((msgCenter_ptr->material_positions[0].pos_y - y_) / (x_ - msgCenter_ptr->material_positions[0].pos_x));
        } 
        //在3，5, 12, 14
        else if (materialNumber == 3 || materialNumber == 5 || materialNumber == 12 || materialNumber == 14) 
        {
            double cosValue = calculateCosValueForSpecialCase(materialNumber);
            return acos(cosValue);
        }
        return 0.0;
    }

    //在3，5, 12, 14特殊情况下求yaw
    double calculateCosValueForSpecialCase(int materialNumber) 
    {
        int goalIndex = materialNumber == 3 ? 3 : (materialNumber == 5 ? 5 : (materialNumber == 12 ? 12 : 14));
        double pic_goal_x = msgCenter_ptr->material_positions[0].pos_x - msgCenter_ptr->goals[goalIndex].pos_x;
        double pic_goal_y = msgCenter_ptr->material_positions[0].pos_y - msgCenter_ptr->goals[goalIndex].pos_y;
        double pic_real_x = msgCenter_ptr->material_positions[0].pos_x - x_;
        double pic_real_y = msgCenter_ptr->material_positions[0].pos_y - y_;
        double real_goal_x = x_ - msgCenter_ptr->goals[goalIndex].pos_x;
        double real_goal_y = y_ - msgCenter_ptr->goals[goalIndex].pos_y;

        double numerator = (pow(pic_goal_x, 2) + pow(pic_goal_y, 2)) + (pow(pic_real_x, 2) + pow(pic_real_y, 2)) - (pow(real_goal_x, 2) + pow(real_goal_y, 2));
        double denominator = 2 * sqrt(pow(pic_goal_x, 2) + pow(pic_goal_y, 2)) * sqrt(pow(pic_real_x, 2) + pow(pic_real_y, 2));

        if (msgCenter_ptr->goals[goalIndex].pos_x > x_) 
        {
            return numerator / denominator;
        } 
        else 
        {
            return -numerator / denominator;
        }
    }

    //通过求得的yaw转化成theta，并发布
    void publishTwist() 
    {
        ros::Rate rate(10); // 调整频率
        while (ros::ok()) 
        {
            geometry_msgs::Twist twist;
            msgCenter_ptr->material_positions = getMaterialPositions();
            int materialNumber = msgCenter_ptr->material_positions[0].number;
            double yaw_1 = calculateYaw1BasedOnMaterialNumber(materialNumber);

            theta_ += yaw_1;
            double delta_x = 512 * (theta_ / (-PI / 4));
            twist.linear.x = twist.linear.x - delta_x + (-theta_);

            if (twist.linear.x > 2048) twist.linear.x -= 4096;
            if (twist.linear.x < -2048) twist.linear.x += 4096;

            ptz_pub_.publish(twist);
            ROS_INFO("Publishing Twist message: linear.x = %.2f", twist.linear.x);
            rate.sleep();
        }
    }

    void run() 
    {
        publishTwist();
        ros::spin();
    }
};