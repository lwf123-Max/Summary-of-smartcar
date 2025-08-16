/**
 * @file navNode.hpp
 * @brief 导航相关节点
 */
#ifndef NAVNODE_HPP
#define NAVNODE_HPP
#include <actionlib/client/simple_action_client.h>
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
#include <ros/ros.h>
#include <shared_mutex>
#include <std_msgs/UInt8.h>
#include <std_srvs/Empty.h>
#include <tf/tf.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
// 根据距离停车
class Park : public BT::SyncActionNode
{
public:
    Park(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}
    BT::NodeStatus tick() override
    {
        if (isStop())
        {
            std::cout << "停车成功！" << std::endl;
            std::cout << FRED("已到达点") << msgCenter_ptr->currentGoal.number << std::endl;
            geometry_msgs::Twist msg;
            msg.linear.x = 0;
            for (int i = 0; i < 3; i++)
            {
                msgCenter_ptr->cmd_vel_pub.publish(msg);
            }
            return BT::NodeStatus::SUCCESS;
        }
        else
        {
            return BT::NodeStatus::FAILURE;
        }
    }

    bool isStop()
    {
        BT::Expected<double> park_distance = getInput<double>("message");
        if (!park_distance)
        {
            throw BT::RuntimeError("missing required input [park2collect]: ", park_distance.error());
        }
        ros::spinOnce();
        double x = msgCenter_ptr->car_pose.pose.pose.position.x;
        double y = msgCenter_ptr->car_pose.pose.pose.position.y;

        double distance = sqrt(pow(x - msgCenter_ptr->currentGoal.pos_x, 2) + pow(y - msgCenter_ptr->currentGoal.pos_y, 2));
        if (distance < park_distance.value())
        {
            return true;
        }
        else
        {
            return false;
        }
    }

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<double>("message")};
    }

    MsgCenter* msgCenter_ptr;
    double stop_ditance;
};

// 回到基地(将目标点设为基地)
class SelfSetGoal2Base : public BT::SyncActionNode
{
public:
    SelfSetGoal2Base(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        msgCenter_ptr->currentGoal = msgCenter_ptr->base_pos;
        std::cout << "返回基地" << std::endl;
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

class EnemySetGoal2Base : public BT::SyncActionNode
{
public:
    EnemySetGoal2Base(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        msgCenter_ptr->currentGoal = msgCenter_ptr->from_enemy2base_pos;
        std::cout << "返回基地" << std::endl;
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 导航(在没停车的情况下使用local_planner的速度)
class Navigate : public BT::SyncActionNode
{
public:
    Navigate(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr), rate(ros::Rate(4))
    {
        zero_twist.linear.x = 0;
        zero_twist.angular.z = 0;
    }

    BT::NodeStatus tick() override
    {
        while (ros::ok())
        {
            if (msgCenter_ptr->isParkFire)
            {
                // 停车打击时的操作
                std::cout << "Navigate: 打击中" << std::endl;
                msgCenter_ptr->cmd_vel_pub.publish(zero_twist);
                rate.sleep();
            }
            else
            {
                // 增加延迟计算
                ros::spinOnce();
                msgCenter_ptr->cmd_vel_pub.publish(msgCenter_ptr->teb_vel);
                // 这里返回成功状态
                return BT::NodeStatus::SUCCESS;
            }
        }

        return BT::NodeStatus::FAILURE;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
    ros::Rate rate;
    geometry_msgs::Twist zero_twist;
};

// 发送目标点
class SendGoalPoint : public BT::SyncActionNode
{
public:
    SendGoalPoint(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        sendGoalPoint(msgCenter_ptr->currentGoal.pos_x, msgCenter_ptr->currentGoal.pos_y, msgCenter_ptr->currentGoal.yaw);
        std::cout << "发送目标点成功" << std::endl;
        std::cout << "当前目标点为：" << msgCenter_ptr->currentGoal.pos_x << " " << msgCenter_ptr->currentGoal.pos_y << " "
                  << msgCenter_ptr->currentGoal.yaw << std::endl;
        ros::spinOnce();
        // 总是返回失败
        return BT::NodeStatus::FAILURE;
    }

    void sendGoalPoint(double x, double y, double yaw)
    {
        // 等待action服务器启动
        static int count = 1;
        std::cout << FGRN("=========================") << std::endl;
        std::cout << FRED("正在发点") << std::endl;
        std::cout << FRED("发点次数:") << count++ << std::endl;
        std::cout << FRED("发点编号:") << msgCenter_ptr->currentGoal.number << std::endl;
        std::cout << FGRN("=========================") << std::endl;
        ROS_INFO("Waiting for move_base action server to start...");
        msgCenter_ptr->ac_send_goal_ptr->waitForServer(); // 等待服务器启动
        ROS_INFO("Action server started, sending goal...");
        // 创建一个目标点消息
        move_base_msgs::MoveBaseGoal goal;
        // 设置目标点的坐标
        goal.target_pose.header.frame_id = "map";         // 坐标系
        goal.target_pose.header.stamp = ros::Time::now(); // 时间戳
        goal.target_pose.pose.position.x = x;             // 目标点的x坐标
        goal.target_pose.pose.position.y = y;             // 目标点的y坐标
        // 设置目标点的方向（四元数表示）
        tf2::Quaternion q;
        q.setRPY(0, 0, yaw); // 欧拉角转四元数
        q.normalize();       // 归一化四元数
        goal.target_pose.pose.orientation.x = q.x();
        goal.target_pose.pose.orientation.y = q.y();
        goal.target_pose.pose.orientation.z = q.z();
        goal.target_pose.pose.orientation.w = q.w();
        // 发送目标点
        msgCenter_ptr->ac_send_goal_ptr->sendGoal(goal);
    }
    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 清理代价地图
class ClearCostmap : public BT::SyncActionNode
{
public:
    ClearCostmap(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        static int count = 1;
        std::cout << "正在清理代价地图" << std::endl;
        std::cout << FRED("清理次数:") << count++ << std::endl;
        auto srv = std_srvs::Empty();
        msgCenter_ptr->clearCostmapsClient_.call(srv);
        // 等待0.3秒
        ros::Duration(0.3).sleep();
        // 继续执行下去
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 检测导航时是否出现异常
class CheckForException : public BT::SyncActionNode
{
public:
    CheckForException(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        // 检查是否出现异常，等待返回结果(只等待0.1s)
        if (msgCenter_ptr->ac_send_goal_ptr->waitForResult(ros::Duration(0.03)))
        {
            // 如果在超时时间内完成
            if (msgCenter_ptr->ac_send_goal_ptr->getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
            {
                std::cout << "导航到达目标点" << std::endl;
                std::cout << FRED("已到达点：") << msgCenter_ptr->currentGoal.number << std::endl;
                return BT::NodeStatus::SUCCESS;
                // 改成Failure会出现停车节点不认为可以停车，但teb认为可以停车
                /*
                导航到达目标点
                已到达点：15
                导航到达目标点
                已到达点：15
                导航到达目标点
                已到达点：15
                导航到达目标点
                已到达点：15
                导航到达目标点
                已到达点：15
                */
            }
            else
            {
                std::cout << "导航出现异常" << std::endl;
                std::cout << FRED("现在正在导航的点：") << msgCenter_ptr->currentGoal.number << std::endl;
                return BT::NodeStatus::SUCCESS;
            }
        }
        else
        {
            // 如果超时,正常
            // std::cout << "正在导航中" << std::endl;
            return BT::NodeStatus::FAILURE;
        }
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 前面4个己方物资目标点切换
class ChangeGoal : public BT::SyncActionNode
{
public:
    ChangeGoal(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        BT::Expected<int> totalSelfNum = getInput<int>("message");
        if (!totalSelfNum)
        {
            throw BT::RuntimeError("missing required input [message]: ", totalSelfNum.error());
        }
        if (msgCenter_ptr->goal_index < totalSelfNum.value())
        {
            msgCenter_ptr->goal_index++;
        }
        std::cout << "目标点切换：" << msgCenter_ptr->goal_index << std::endl;
        msgCenter_ptr->currentGoal = msgCenter_ptr->self_goals[msgCenter_ptr->goal_index];
        ros::Duration(0.3).sleep(); // TODO:睡眠可以调
        return BT::NodeStatus::SUCCESS;
    }
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("message")};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 敌方物资点切换:
class ChangeEnemyGoal : public BT::SyncActionNode
{
public:
    ChangeEnemyGoal(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        if (msgCenter_ptr->goal_index < 8)
        {
            msgCenter_ptr->goal_index++;
        }
        std::cout << "正在前往危险区域：" << msgCenter_ptr->goal_index << std::endl;
        msgCenter_ptr->currentGoal = msgCenter_ptr->enemy_goals[msgCenter_ptr->goal_index - 4];
        ros::Duration(1).sleep();
        return BT::NodeStatus::SUCCESS;
    }
    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 中断导航
class InterruptGoalNavigate : public BT::SyncActionNode
{
public:
    InterruptGoalNavigate(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        // 向导航的动作服务器发送空目标就能中断导航
        sendEmptyPoint();
        return BT::NodeStatus::SUCCESS;
    }

    void sendEmptyPoint()
    {
        std::cout << "InterruptTargetPointNavigate: 中断导航中..." << std::endl;
        if (msgCenter_ptr->ac_send_goal_ptr->isServerConnected())
        {
            // 取消目标点
            msgCenter_ptr->ac_send_goal_ptr->cancelAllGoals();
            ROS_INFO("move_base navigation canceled.");
            // 停车
            geometry_msgs::Twist zero_twist;
            zero_twist.linear.x = 0;
            zero_twist.angular.y = 0;
            msgCenter_ptr->cmd_vel_pub.publish(zero_twist);
        }
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 撞车恢复节点
class RecoveryNode : public BT::SyncActionNode
{
public:
    RecoveryNode(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}
    BT::NodeStatus tick() override
    {
        while (ros::ok() && !msgCenter_ptr->car_pose.header.frame_id.empty())
        {
            ros::spinOnce();
            double front_distance = 0.21;
            double back_distance = 0.065;
            tf2::Quaternion q(msgCenter_ptr->car_pose.pose.pose.orientation.x, msgCenter_ptr->car_pose.pose.pose.orientation.y,
                msgCenter_ptr->car_pose.pose.pose.orientation.z, msgCenter_ptr->car_pose.pose.pose.orientation.w);
            double yaw = tf2::getYaw(q);
            double front_x = msgCenter_ptr->car_pose.pose.pose.position.x + front_distance * cos(yaw);
            double front_y = msgCenter_ptr->car_pose.pose.pose.position.y + front_distance * sin(yaw);
            double back_x = msgCenter_ptr->car_pose.pose.pose.position.x - back_distance * cos(yaw);
            double back_y = msgCenter_ptr->car_pose.pose.pose.position.y - back_distance * sin(yaw);
            int front_cost = getCostAtWorldCoords(front_x, front_y);
            int back_cost = getCostAtWorldCoords(back_x, back_y);
            int baselink_cost = getCostAtWorldCoords(msgCenter_ptr->car_pose.pose.pose.position.x, msgCenter_ptr->car_pose.pose.pose.position.y);

            if (front_cost >= 50 && back_cost <= 50)
            {
                moving_forward = true;
                moving_backward = false;
            }
            else if (back_cost >= 50 && front_cost <= 50)
            {
                moving_forward = false;
                moving_backward = true;
            }
            std::cout << "前方代价值: " << front_cost << ", 后方代价值: " << back_cost << ", 基座代价值: " << baselink_cost << std::endl;

            if (front_cost >= 50 || back_cost >= 50 || baselink_cost >= 50)
            {
                pubSafeInitialPose();
                // 特殊区域,仅考虑baselink一个点
                if (msgCenter_ptr->car_pose.pose.pose.orientation.x <= 2.58 && msgCenter_ptr->car_pose.pose.pose.position.y <= 2.13
                    && msgCenter_ptr->car_pose.pose.pose.position.x >= -0.258 && msgCenter_ptr->car_pose.pose.pose.position.y >= 1.79
                    && baselink_cost >= 50)
                {
                    break;
                }
                return BT::NodeStatus::SUCCESS;
            }
            else
            {
                return BT::NodeStatus::SUCCESS;
            }
        }
    }
    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    bool moving_forward = false;
    bool moving_backward = false;
    // 取到新自身点
    void pubSafeInitialPose()
    {
        // ros::spinOnce();
        double safeRadius = 0.3; // 安全半径
        int N = 36;              // 搜索点数

        geometry_msgs::PoseWithCovarianceStamped initial_pose;
        initial_pose.header.frame_id = "map";
        initial_pose.header.stamp = ros::Time::now();

        // 使用当前位姿作为基础
        initial_pose.pose.pose = msgCenter_ptr->car_pose.pose.pose;

        bool found_safe_pose = false;
        double current_x = msgCenter_ptr->car_pose.pose.pose.position.x;
        double current_y = msgCenter_ptr->car_pose.pose.pose.position.y;

        tf2::Quaternion q(msgCenter_ptr->car_pose.pose.pose.orientation.x, msgCenter_ptr->car_pose.pose.pose.orientation.y,
            msgCenter_ptr->car_pose.pose.pose.orientation.z, msgCenter_ptr->car_pose.pose.pose.orientation.w);
        double yaw = tf2::getYaw(q);
        std::cout << "当前位姿: (" << current_x << ", " << current_y << "), 朝向: " << yaw << std::endl;

        // 尝试在安全半径内找到无障碍位置
        for (int i = 0; i < N; ++i)
        {
            double theta;
            if (moving_forward == true && moving_backward == false)
            {
                // 前进时,从后往前找
                theta = (yaw + M_PI) + 2 * M_PI * i / N;
            }
            else if (moving_forward == false && moving_backward == true)
            {
                // 后退时,从前往后找
                theta = yaw + 2 * M_PI * i / N;
            }
            else
            {
                // 没有前进或后退时
                theta = 2 * M_PI * i / N;
            }
            double px = current_x + safeRadius * cos(theta);
            double py = current_y + safeRadius * sin(theta);

            double front_distance = 0.21;
            double back_distance = 0.065;

            double front_x = px + front_distance * cos(yaw);
            double front_y = py + front_distance * sin(yaw);
            std::cout << "新前方坐标: (" << front_x << ", " << front_y << ")" << std::endl;
            double back_x = px - back_distance * cos(yaw);
            double back_y = py - back_distance * sin(yaw);
            std::cout << "新后方坐标: (" << back_x << ", " << back_y << ")" << std::endl;
            int front_cost = getCostAtWorldCoords(front_x, front_y);
            int back_cost = getCostAtWorldCoords(back_x, back_y);
            int baselink_cost = getCostAtWorldCoords(px, py);
            std::cout << "新前方代价值: " << front_cost << ", 新后方代价值: " << back_cost << ", 新基座代价值: " << baselink_cost << std::endl;

            // 特殊区域,仅考虑baselink一个点
            if (current_x <= 2.58 && current_y <= 2.13 && current_x >= -0.258 && current_y >= 1.79)
            {
                if (baselink_cost < 50)
                {
                    initial_pose.pose.pose.position.x = px;
                    initial_pose.pose.pose.position.y = py;
                    found_safe_pose = true;
                    break;
                }
            }
            else if (front_cost < 50 || back_cost < 50 || baselink_cost < 50)
            {
                initial_pose.pose.pose.position.x = px;
                initial_pose.pose.pose.position.y = py;
                found_safe_pose = true;
                break;
            }
        }

        if (!found_safe_pose)
        {
            // 如果圆上全被占，尝试当前位置
            int current_cost = getCostAtWorldCoords(current_x, current_y);
            if (current_cost < 50)
            {
                std::cout << "当前位置安全，使用当前位置作为初始位姿" << std::endl;
            }
            else
            {
                // 如果当前位置也不安全，尝试随机偏移
                std::cout << "未找到安全位姿！尝试随机偏移" << std::endl;
                initial_pose.pose.pose.position.x += (rand() % 100 - 50) * 0.01; // ±0.5m 随机偏移
                initial_pose.pose.pose.position.y += (rand() % 100 - 50) * 0.01;
            }
        }

        // 设置合理的协方差
        boost::array<double, 36> covariance = {0};
        covariance[0] = 0.25;   // x 方差
        covariance[7] = 0.25;   // y 方差
        covariance[35] = 0.068; // 朝向方差
        initial_pose.pose.covariance = covariance;

        // 发布消息
        msgCenter_ptr->pose_pub.publish(initial_pose);
        std::cout << "发布安全初始位姿: (" << initial_pose.pose.pose.position.x << ", " << initial_pose.pose.pose.position.y << ")" << std::endl;
    }

    // 抢救方式2: 前后检查代价地图，决定前进或后退(暂时不用这个方式)
    void triggerRecovery()
    {
        // 获取小车当前位置和朝向
        double x = msgCenter_ptr->car_pose.pose.pose.position.x;
        double y = msgCenter_ptr->car_pose.pose.pose.position.y;

        tf2::Quaternion q(msgCenter_ptr->car_pose.pose.pose.orientation.x, msgCenter_ptr->car_pose.pose.pose.orientation.y,
            msgCenter_ptr->car_pose.pose.pose.orientation.z, msgCenter_ptr->car_pose.pose.pose.orientation.w);
        double yaw = tf2::getYaw(q);

        // 检查前方0~30cm，步长1cm，共31个点
        bool front_clear = true;
        for (double d = 0.0; d <= 0.3; d += 0.01)
        {
            double check_x = x + d * cos(yaw);
            double check_y = y + d * sin(yaw);
            int cost = getCostAtWorldCoords(check_x, check_y);
            if (cost >= 50)
            {
                front_clear = false;
                break;
            }
        }

        // 检查后方0~30cm，步长1cm，共31个点
        bool back_clear = true;
        for (double d = 0.0; d <= 0.3; d += 0.01)
        {
            double check_x = x - d * cos(yaw);
            double check_y = y - d * sin(yaw);
            int cost = getCostAtWorldCoords(check_x, check_y);
            if (cost >= 50)
            {
                back_clear = false;
                break;
            }
        }
        if (front_clear)
        {
            // 前方无障碍物，执行前进动作
            geometry_msgs::Twist forward_twist;
            forward_twist.linear.x = 0.1;
            forward_twist.angular.z = 0;
            msgCenter_ptr->cmd_vel_pub.publish(forward_twist);
        }
        else if (back_clear)
        {
            // 后方无障碍物，执行后退动作
            geometry_msgs::Twist backward_twist;
            backward_twist.linear.x = -0.1;
            backward_twist.angular.z = 0;
            msgCenter_ptr->cmd_vel_pub.publish(backward_twist);
        }
        else
        {
            // 前后都有障碍物
            std::cout << "前后都有障碍物，卡死了" << std::endl;
        }
    }

    int getCostAtWorldCoords(double wx, double wy)
    {
        // 世界坐标转栅格坐标
        double dx = wx - msgCenter_ptr->cost_origin_x;
        double dy = wy - msgCenter_ptr->cost_origin_y;
        int mx = static_cast<int>(std::round(dx / msgCenter_ptr->cost_resolution));
        int my = static_cast<int>(std::round(dy / msgCenter_ptr->cost_resolution));

        // 检查坐标是否在地图范围内
        if (mx < 0 || mx >= msgCenter_ptr->cost_width || my < 0 || my >= msgCenter_ptr->cost_height)
        {
            std::cout << "坐标超出代价地图范围，视为障碍物" << std::endl;
            return 255; // 障碍物
        }

        // 计算代价值数组索引
        int index = my * msgCenter_ptr->cost_width + mx;
        int cost = (*msgCenter_ptr->cost_data_ptr)[index];
        std::cout << "Cost at (" << wx << ", " << wy << "): " << cost << std::endl;
        return cost;
    }

    MsgCenter* msgCenter_ptr;
};

// 巡逻初始化节点（后续可以根据决策来初始化巡逻的地点）
class PatrolInit : public BT::SyncActionNode
{
public:
    PatrolInit(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        msgCenter_ptr->PatrolPoses.clear();
        msgCenter_ptr->PatrolPoses.emplace_back(2.89, -0.48, 1.56, 51, 1);
        msgCenter_ptr->PatrolPoses.emplace_back(2.85, 0.62, 1.56, 51, 1);
        msgCenter_ptr->PatrolPoses.emplace_back(2.93, 3.16, 1.57, 51, 1);
        msgCenter_ptr->PatrolPoses.emplace_back(2.87, 4.37, 3.13, 51, 1);
        msgCenter_ptr->PatrolPoses.emplace_back(1.34, 4.41, 3.13, 51, 1);
        msgCenter_ptr->PatrolPoses.emplace_back(-0.49, 4.43, -1.57, 51, 1);
        msgCenter_ptr->PatrolPoses.emplace_back(-0.49, 3.25, -1.57, 51, 1);
        msgCenter_ptr->PatrolPoses.emplace_back(-0.49, 0.77, -1.57, 51, 1);
        msgCenter_ptr->PatrolPoses.emplace_back(-0.49, -0.52, 0.04, 51, 1);
        msgCenter_ptr->PatrolPoses.emplace_back(1.20, -0.47, 0.01, 51, 1);
        msgCenter_ptr->currentGoal = msgCenter_ptr->PatrolPoses[0];
        msgCenter_ptr->patrol_pose_count = msgCenter_ptr->PatrolPoses.size();
        std::cout << "巡逻初始化完成" << std::endl;
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 是否切换下一个目标点
class SwitchToNext : public BT::SyncActionNode
{
public:
    SwitchToNext(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        ros::spinOnce();
        double distance = std::sqrt(std::pow((msgCenter_ptr->currentGoal.pos_x - msgCenter_ptr->car_pose.pose.pose.position.x), 2)
                                    + std::pow((msgCenter_ptr->currentGoal.pos_y - msgCenter_ptr->car_pose.pose.pose.position.y), 2));
        if (distance <= msgCenter_ptr->params_server->getParameter<double>("distance2switch", 0.5))
        {
            // 更换目标，停止导航
            if (msgCenter_ptr->patrol_index < msgCenter_ptr->patrol_pose_count)
            {
                msgCenter_ptr->currentGoal = msgCenter_ptr->PatrolPoses[msgCenter_ptr->patrol_index];
                msgCenter_ptr->patrol_index++;
                return BT::NodeStatus::SUCCESS;
            }
            else
            {
                std::cout << "导航结束,下次循环开始" << std::endl;
                msgCenter_ptr->patrol_index = 0;
                msgCenter_ptr->currentGoal = msgCenter_ptr->PatrolPoses[0];
                return BT::NodeStatus::SUCCESS;
            }
        }
        else
        {
            return BT::NodeStatus::FAILURE;
        }
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 收集物资的时候导航
class NavigateCollect : public BT::SyncActionNode
{
public:
    NavigateCollect(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {
    }

    BT::NodeStatus tick() override
    {
        // 直接转发速度，不停车
        ros::spinOnce();
        msgCenter_ptr->cmd_vel_pub.publish(msgCenter_ptr->teb_vel);
        // 这里返回成功状态
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};
#endif