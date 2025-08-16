#include <ros/ros.h>
#include <iostream>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/UInt8MultiArray.h>
bool received_once = false;
void callback(const std_msgs::UInt8MultiArray::ConstPtr& msg)
{
    for(int i = 0; i < msg->data.size(); i++)
    {
        ROS_INFO("receive material[%d]: [%d]", i,msg->data[i]);
    }
    received_once=true;
}
int main(int argc, char **argv)
{
    ros::init(argc, argv, "receive_material_judge"); 
    ros::NodeHandle nh;
    ros::Subscriber sub = nh.subscribe("/all_Material_Number", 10, callback);
    while (ros::ok() && !received_once)  // 只处理一次
    {
        ros::spinOnce();  // 非阻塞式处理
        ros::Duration(0.1).sleep();  // 避免 CPU 占用过高
    }
    return 0;
}