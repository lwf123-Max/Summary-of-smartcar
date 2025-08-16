#include<ros/ros.h>
#include<geometry_msgs/PoseStamped.h>
#include<geometry_msgs/PoseWithCovarianceStamped.h>
#include <tf2_ros/transform_listener.h>
#include <tf/tf.h>
#include <cmath>

#define RADIANS_TO_DEGREES(radians) ((radians) * (180.0 / M_PI))
void poseCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg)
{
    double x = msg->pose.pose.position.x;
    double y = msg->pose.pose.position.y;
    double theta = tf::getYaw(msg->pose.pose.orientation);
    ROS_INFO("amcl_pose: [%.2f, %.2f, %.2f] yaw = %.2f", x,y,theta,((theta) * (180.0 / M_PI)));
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "robot_pose_sub");
    // 创建一个自定义的回调队列
    ros::CallbackQueue custom_queue;
    
    // 创建一个默认的节点句柄
    ros::NodeHandle nh;
    
    // 设置节点句柄使用自定义的回调队列
    nh.setCallbackQueue(&custom_queue);

    ros::Subscriber sub = nh.subscribe("/amcl_pose", 10, poseCallback);

    ros::spin();
    return 0;
}