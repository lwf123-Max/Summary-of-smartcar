#ifndef DZNODE_HPP
#define DZNODE_HPP
#include <actionlib/client/simple_action_client.h>
#include <ai_msgs/PerceptionTargets.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <behaviortree_cpp/bt_factory.h>
#include <cstdlib>
#include <dz_bt/MsgCenter.hpp>
#include <dz_bt/goal.hpp>
#include <dz_bt/utils.hpp>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <iostream>
#include <move_base_msgs/MoveBaseAction.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/UInt8.h>
#include <std_srvs/Empty.h>
#include <tf/tf.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

class StartTiming : public BT::SyncActionNode
{
public:
    StartTiming(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus tick() override
    {
        static bool is_first_time = true;

        if (is_first_time)
        {
            static std::thread ptzRotationThread(std::bind(&StartTiming::startTime, this));
            // 将线程分离，使其在后台独立运行
            ptzRotationThread.detach();
            is_first_time = false;
            std::cout << "线程已创建" << std::endl;
        }
        return BT::NodeStatus::SUCCESS;
    }

    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
    {
        odom_data = *msg;
    }

    void startTime()
    {
        ros::NodeHandle nh_timer = ros::NodeHandle();
        ros::CallbackQueue timer_queue = ros::CallbackQueue();
        nh_timer.setCallbackQueue(&timer_queue);
        auto odom_sub = nh_timer.subscribe<nav_msgs::Odometry>("/odom", 3, std::bind(&StartTiming::odomCallback, this, std::placeholders::_1));

        ros::Rate loop_rate(10);

        while (ros::ok())
        {
            timer_queue.callAvailable();
            {
                std::lock_guard<std::mutex> lck(msgCenter_ptr->isStartTimer_mtx);
                if (this->odom_data.twist.twist.linear.x != 0)
                {
                    msgCenter_ptr->global_start_time = ros::Time::now();
                    std::cout << "开始计时！" << std::endl;
                    break;
                }
            }

            /*对odom数据进行处理后break */
            loop_rate.sleep();
        }
    }

private:
    MsgCenter* msgCenter_ptr;
    nav_msgs::Odometry odom_data;
};

#endif