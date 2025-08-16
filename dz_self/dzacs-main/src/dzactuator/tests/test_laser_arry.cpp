#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>

void scanCallback(const sensor_msgs::LaserScan::ConstPtr &scan)
{
    std::cout << "scan: " << scan->ranges[int(scan->ranges.size()/4)] << std::endl;
    std::cout<<"angle: "<< scan->angle_min + scan->angle_increment * int(scan->ranges.size()/4) << std::endl;
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "lidar_listener");
    ros::NodeHandle nh;

    ros::Subscriber sub = nh.subscribe<sensor_msgs::LaserScan>("/scan", 1000, scanCallback);

    ros::spin();
    return 0;
}