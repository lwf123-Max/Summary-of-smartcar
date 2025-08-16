#include<ros/ros.h>
#include<geometry_msgs/PoseStamped.h>
#include<move_base_msgs/MoveBaseActionGoal.h>
#include<tf2_ros/transform_listener.h>
#include<tf/tf.h>
void poseCallback(const move_base_msgs::MoveBaseActionGoal::ConstPtr& goal)
{
    double x = goal->goal.target_pose.pose.position.x;
    double y = goal->goal.target_pose.pose.position.y;
    double theta = tf::getYaw(goal->goal.target_pose.pose.orientation);
    ROS_INFO("I heard: [%.2f, %.2f, %.2f]", x,y,theta);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "robot_pose_sub");
    ros::NodeHandle nh;

    ros::Subscriber sub = nh.subscribe("/move_base/goal", 10, poseCallback);

    ros::spin();
    return 0;
}