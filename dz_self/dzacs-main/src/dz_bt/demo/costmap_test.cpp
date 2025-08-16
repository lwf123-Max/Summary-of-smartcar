#include <costmap_2d/costmap_2d_ros.h>
#include <iomanip> // 用于 std::setprecision
#include <iostream>
#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

int main(int argc, char** argv)
{
    // 初始化 ROS 节点
    ros::init(argc, argv, "costmap_query_test");
    ros::NodeHandle nh;

    // 创建 TF 缓冲区和监听器
    tf2_ros::Buffer tf_buffer;
    tf2_ros::TransformListener tf_listener(tf_buffer);

    // 创建 Costmap2DROS 实例（传入 TF 缓冲区）
    costmap_2d::Costmap2DROS* global_costmap = new costmap_2d::Costmap2DROS("global_costmap", tf_buffer);

    // 等待代价地图和 TF 缓冲区初始化（防止查询时数据未加载）
    ros::Duration(1.0).sleep();
    ros::spinOnce();

    // 设置要查询的世界坐标
    double wx = 0.0; // 世界坐标 x
    double wy = 0.0; // 世界坐标 y

    // 将世界坐标转换为栅格坐标
    unsigned int mx, my;
    if (global_costmap->getCostmap()->worldToMap(wx, wy, mx, my))
    {
        // 获取代价值
        unsigned int cost = global_costmap->getCostmap()->getCost(mx, my);
        std::cout << std::fixed << std::setprecision(2);
        std::cout << "Cost at (" << wx << ", " << wy << "): " << static_cast<int>(cost) << std::endl;
    }
    else
    {
        std::cerr << "Coordinate (" << std::fixed << std::setprecision(2) << wx << ", " << wy << ") is out of the costmap bounds." << std::endl;
    }

    // 释放资源
    delete global_costmap;

    return 0;
}