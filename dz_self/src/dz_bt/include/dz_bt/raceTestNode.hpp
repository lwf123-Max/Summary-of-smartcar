#ifndef RACECARTESTNODE_HPP
#define RACECARTESTNODE_HPP
#include <actionlib/client/simple_action_client.h>
#include <ai_msgs/PerceptionTargets.h>
#include <cmath>
#include <costmap_2d/costmap_2d_ros.h>
#include <dz_bt/MsgCenter.hpp>
#include <dz_bt/ParamsServer.hpp>
#include <dz_bt/goal.hpp>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <iostream>
#include <memory>
#include <move_base_msgs/MoveBaseAction.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <shared_mutex>
#include <std_msgs/Bool.h>
#include <std_msgs/Int32MultiArray.h>
#include <std_msgs/UInt8.h>
#include <std_msgs/UInt8MultiArray.h>
#include <std_srvs/Empty.h>
#include <tf/tf.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <unistd.h>
#include <unordered_set>
#include <visualization_msgs/Marker.h>

// 自定义打印节点
class PrintStringNode : public BT::SyncActionNode
{
public:
    PrintStringNode(const std::string& name, const BT::NodeConfig& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<std::string>("msg")};
    }

    BT::NodeStatus tick() override
    {
        auto msg = getInput<std::string>("msg");
        if (!msg)
        {
            throw BT::RuntimeError("missing required input [message]: " + msg.error());
        }
        std::cout << msg.value() << std::endl;
        return BT::NodeStatus::SUCCESS;
    }

private:
    MsgCenter* msgCenter_ptr;
};

class TestMaterialAndNumber : public BT::SyncActionNode
{
public:
    TestMaterialAndNumber(const std::string& name, const BT::NodeConfig& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus tick() override
    {
        ros::Rate loop_rate(5);
        while (ros::ok())
        {
            std::cout << "输入回车订阅10次,输入q退出: " << std::endl;
            // 判断用户输入，即输入回车发车
            if (std::cin.peek() != std::char_traits<char>::eof())
            {
                std::string input;
                std::getline(std::cin, input); // 读取输入到字符串

                if (input.empty())
                {
                    for (int i = 0; i < 5; i++)
                    {
                        ros::spinOnce();
                        std::cout << "=======================" << std::endl;
                        for (auto&& target : msgCenter_ptr->materials_number_det.targets)
                        {
                            std::cout << "**************************" << std::endl;
                            std::cout << "target.type: " << target.type << std::endl;
                            std::cout << "target.rois[0].confidence: " << target.rois[0].confidence << std::endl;
                            std::cout << "target.rois[0].rect.x_offset: " << target.rois[0].rect.x_offset << std::endl;
                            std::cout << "target.rois[0].rect.y_offset: " << target.rois[0].rect.y_offset << std::endl;
                            std::cout << "target.rois[0].rect.width: " << target.rois[0].rect.width << std::endl;
                            std::cout << "target.rois[0].rect.height: " << target.rois[0].rect.height << std::endl;
                        }
                        loop_rate.sleep();
                    }
                }
                else if (input == "q")
                {
                    std::cout << "退出成功" << std::endl;
                    return BT::NodeStatus::SUCCESS;
                }
            }
        }

        return BT::NodeStatus::SUCCESS;
    }

private:
    MsgCenter* msgCenter_ptr;
};

class TestLightAndCar : public BT::SyncActionNode
{
public:
    TestLightAndCar(const std::string& name, const BT::NodeConfig& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus tick() override
    {
        ros::Rate loop_rate(5);
        while (ros::ok())
        {
            std::cout << "输入回车订阅10次,输入q退出: " << std::endl;
            // 判断用户输入，即输入回车发车
            if (std::cin.peek() != std::char_traits<char>::eof())
            {
                std::string input;
                std::getline(std::cin, input); // 读取输入到字符串

                if (input.empty())
                {
                    for (int i = 0; i < 5; i++)
                    {
                        ros::spinOnce();
                        std::cout << "=======================" << std::endl;
                        for (auto&& target : msgCenter_ptr->light_and_car_det.targets)
                        {
                            std::cout << "**************************" << std::endl;
                            std::cout << "target.type: " << target.type << std::endl;
                            std::cout << "target.rois[0].confidence: " << target.rois[0].confidence << std::endl;
                            std::cout << "target.rois[0].rect.x_offset: " << target.rois[0].rect.x_offset << std::endl;
                            std::cout << "target.rois[0].rect.y_offset: " << target.rois[0].rect.y_offset << std::endl;
                            std::cout << "target.rois[0].rect.width: " << target.rois[0].rect.width << std::endl;
                            std::cout << "target.rois[0].rect.height: " << target.rois[0].rect.height << std::endl;
                        }
                        loop_rate.sleep();
                    }
                }
                else if (input == "q")
                {
                    std::cout << "退出成功" << std::endl;
                    return BT::NodeStatus::SUCCESS;
                }
            }
        }

        return BT::NodeStatus::SUCCESS;
    }

private:
    MsgCenter* msgCenter_ptr;
};
#endif