#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>

void pathCB(const nav_msgs::Path::ConstPtr& msg)
{
  if (msg->poses.empty())
  {
    ROS_WARN("Global plan is empty!");
    return;
  }

  const auto& p = msg->poses[10].pose.position;
  ROS_INFO("Global path 1st point: x=%.3f  y=%.3f  z=%.3f",
           p.x, p.y, p.z);
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "print_global_goal");
  ros::NodeHandle nh;
  ros::Subscriber sub = nh.subscribe("/move_base/NavfnROS/plan",
                                     1, pathCB);
  ros::spin();
  return 0;
}