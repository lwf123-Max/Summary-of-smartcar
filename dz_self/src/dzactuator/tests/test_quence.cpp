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
    
    // 使用节点句柄订阅话题，消息将被放入自定义队列中
    ros::Subscriber sub = nh.subscribe("/amcl_pose", 10, poseCallback);
    
    while (ros::ok())
    {
        // 处理自定义队列中的回调函数
        custom_queue.callAvailable(ros::WallDuration(0.1));
        
        // 这里可以添加其他逻辑，比如处理其他队列中的回调
    }
    
    return 0;
}