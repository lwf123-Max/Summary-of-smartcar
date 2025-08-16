#include<ros/ros.h>
#include<geometry_msgs/PoseStamped.h>
#include<geometry_msgs/PoseWithCovarianceStamped.h>
#include <tf2_ros/transform_listener.h>
#include <tf/tf.h>
#include <cmath>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
tf2_ros::Buffer tf_buffer;
tf2_ros::TransformListener* tf_listener;

#define RADIANS_TO_DEGREES(radians) ((radians) * (180.0 / M_PI))
void poseCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg)
{
    try {
        // 1. 检查 map 到 camera_joint 的变换是否存在
        tf_buffer.lookupTransform("map", "camera_joint", ros::Time::now(), ros::Duration(1.0));

        geometry_msgs::PoseStamped camera_joint_origin;
        geometry_msgs::PoseStamped camera_joint_in_map;
        double x;
        double y;
        double theta = tf::getYaw(msg->pose.pose.orientation);
        camera_joint_origin.header.frame_id = "camera_joint";
        camera_joint_origin.header.stamp = msg->header.stamp;
        camera_joint_origin.pose.position.x = 0;
        camera_joint_origin.pose.position.y = 0;
        camera_joint_origin.pose.position.z = 0;
        camera_joint_origin.pose.orientation.w = 1.0; // 无旋转
        tf_buffer.transform(camera_joint_origin, camera_joint_in_map, "map");
        x = camera_joint_in_map.pose.position.x;
        y = camera_joint_in_map.pose.position.y;
        ROS_INFO("amcl_pose: [%.2f, %.2f, %.2f] yaw = %.2f", x,y,theta,((theta) * (180.0 / M_PI)));
    } catch (tf2::TransformException &ex) {
        ROS_WARN("TF2 exception: %s", ex.what());
    }
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "camera_pose_sub");
    ros::NodeHandle nh;
    tf_listener = new tf2_ros::TransformListener(tf_buffer);
    ros::Subscriber sub = nh.subscribe("/amcl_pose", 10, poseCallback);
    ros::Rate rate(10);
    while(ros::ok()){
        ros::spinOnce();
        rate.sleep();
    }
    delete tf_listener;
    return 0;
}
