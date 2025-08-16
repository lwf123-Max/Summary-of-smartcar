#ifndef STRATEGY_HPP_
#define STRATEGY_HPP_
#include <actionlib/client/simple_action_client.h>
#include <ai_msgs/PerceptionTargets.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <costmap_2d/costmap_2d_ros.h>
#include <dz_bt/MsgCenter.hpp>
#include <dz_bt/ParamsServer.hpp>
#include <dz_bt/goal.hpp>
#include <dz_bt/utils.hpp>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <iostream>
#include <memory>
#include <move_base_msgs/MoveBaseAction.h>
#include <nav_msgs/Path.h>
#include <queue>
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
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
#include <thread>
#include <unistd.h>
#include <visualization_msgs/Marker.h>
#define PI 3.1415926

class setTurtlePose : public BT::SyncActionNode
{
public:
    setTurtlePose(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}
    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus tick() override
    {
        msgCenter_ptr->currentGoal = msgCenter_ptr->turtle_pose;
        std::cout << "导航到乌龟点" << std::endl;
        return BT::NodeStatus::SUCCESS;
    }

private:
    MsgCenter* msgCenter_ptr;
};

class PtzRotate : public BT::SyncActionNode
{
public:
    PtzRotate(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {
        prev_p = msgCenter_ptr->params_server->getParameter<double>("eKp", 1.0);                          // 稳定的比例增益
        prev_i = msgCenter_ptr->params_server->getParameter<double>("eKi", 0);                            // 更低的积分增益
        prev_d = msgCenter_ptr->params_server->getParameter<double>("eKd", 0);                            // 减小的微分增益
        prev_max_speed = msgCenter_ptr->params_server->getParameter<double>("e_max_speed", 3000);         // 最大速度限制
        prev_sampling_time = msgCenter_ptr->params_server->getParameter<double>("e_sampling_time", 0.01); // 采样时间 (10Hz)
    }
    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus tick() override
    {
        ros::spinOnce();
        double theta_ = tf::getYaw(msgCenter_ptr->car_pose.pose.pose.orientation);
        static double step = 100; // 扫描步长
        static double range_right = 512 * ((theta_ + 0.4) / (PI / 4));
        static double range_left = 512 * ((PI / 2 - theta_ + 0.4) / (PI / 4));
        std::cout << "右半边转动限幅" << range_right << std::endl;
        std::cout << "左半边转动限幅" << range_left << std::endl;
        while (ros::ok())
        {
            for (int i = 0; i < 6; i++)
            {
                msg.linear.x = 2047 - step * i;
                std::cout << "count < 6 " << msg.linear.x << std::endl;
                msg.linear.y = 2047;
                if (msg.linear.x > (2047 - range_left) && msg.linear.x > 0)
                {
                    // std::cout << "publish count < 5 " << msg.linear.x << std::endl;
                    ros::Duration(0.5).sleep();
                    msgCenter_ptr->degree_pub.publish(msg);
                    ros::spinOnce();
                    if (msgCenter_ptr->classifyTargetsAndVehicles())
                    {
                        shot_by_light();
                    }
                }
                else
                {
                    // 优化，如果已经达到了扫描范围，则停止这个方向的扫描，直接到下一个方向
                    std::cout << "count < 5 已经到了扫描范围，直接到下一个方向" << std::endl;
                    break;
                }
            }
            for (int j = 0; j < 6; j++)
            {
                msg.linear.x = 2047 + step * j; // 分步递增坐标
                // std::cout << "count > 5 " << msg.linear.x << std::endl;
                msg.linear.y = 2047;
                if (msg.linear.x < (2047 + range_right) && msg.linear.x < 4096)
                {
                    ros::Duration(0.5).sleep();
                    msgCenter_ptr->degree_pub.publish(msg);
                    ros::spinOnce();
                    if (msgCenter_ptr->classifyTargetsAndVehicles())
                    {
                        shot_by_light();
                    }
                }
                else
                {
                    break;
                }
            }
        }
        return BT::NodeStatus::SUCCESS;
    }
    void shot_by_light()
    {
        ros::Rate rate(15);
        const ros::Duration shot_interval(1.0); // 激光发射间隔1秒
        ros::Time start_time = ros::Time::now();
        while (ros::ok())
        {
            // 不断更新目标点
            ros::spinOnce();
            if (msgCenter_ptr->classifyTargetsAndVehicles())
            {
                int width = 640;
                int height = 480;
                // 拷贝
                this->light_det_copy = msgCenter_ptr->light_det.targets;

                // 对识别结果根据置信度来排序,从大到小
                std::sort(light_det_copy.begin(), light_det_copy.end(),
                    [](const ai_msgs::Target& a, const ai_msgs::Target& b)
                    {
                        if (a.rois[0].confidence == b.rois[0].confidence)
                        {
                            // 如果置信度相等就比较面积大小,面积大的优先级高
                            return a.rois[0].rect.height * a.rois[0].rect.width >= b.rois[0].rect.height * b.rois[0].rect.width;
                        }
                        return a.rois[0].confidence > b.rois[0].confidence;
                    });
                // 移除
                light_det_copy.erase(std::remove_if(light_det_copy.begin(), light_det_copy.end(),
                                         [this](const ai_msgs::Target& target)
                                         {
                                             // 删除条件：置信度小于阈值 || 面积小于阈值
                                             return (target.rois[0].confidence
                                                        < msgCenter_ptr->params_server->getParameter<double>("ecar_confidence_threthold", 0.9))
                                                    || (target.rois[0].rect.width * target.rois[0].rect.height
                                                        < msgCenter_ptr->params_server->getParameter<int>("ecar_area_threthold", 1000));
                                         }),
                    light_det_copy.end());

                if (!this->light_det_copy.empty())
                {
                    // 更新等待时间
                    start_time = ros::Time::now();
                    // 计算偏差
                    double box_center_x = light_det_copy.begin()->rois[0].rect.x_offset + light_det_copy.begin()->rois[0].rect.width / 2;
                    double box_center_y = light_det_copy.begin()->rois[0].rect.y_offset + light_det_copy.begin()->rois[0].rect.height / 2;
                    msgCenter_ptr->offset_center_x = box_center_x - width / 2;
                    msgCenter_ptr->offset_center_y = box_center_y - height / 2;
                    target_ptz_pos.linear.x = msgCenter_ptr->ptz_pos.linear.x + msgCenter_ptr->offset_center_x;
                    target_ptz_pos.linear.y = msgCenter_ptr->ptz_pos.linear.y + msgCenter_ptr->offset_center_y;
                    // target_ptz_pos.linear.y = 2200;
                    target_ptz_pos.angular.x = ptzPidControl(target_ptz_pos.linear.x, msgCenter_ptr->ptz_pos.linear.x);
                    // target_ptz_pos.angular.y = 1000;
                    target_ptz_pos.angular.y = ptzPidControl(target_ptz_pos.linear.y, msgCenter_ptr->ptz_pos.linear.y);

                    msgCenter_ptr->degree_pub.publish(target_ptz_pos); // 发布云台位姿与舵机速度
                    double offset_center_x_limit = msgCenter_ptr->params_server->getParameter<double>("offset_center_x_limit", 10);
                    double offset_center_y_limit = msgCenter_ptr->params_server->getParameter<double>("offset_center_y_limit", 10);
                    if (abs(msgCenter_ptr->offset_center_x) < offset_center_x_limit && abs(msgCenter_ptr->offset_center_y) < offset_center_y_limit
                        && (ros::Time::now() - last_shot_time_ >= shot_interval))
                    {
                        std_msgs::UInt8 shotdata;
                        shotdata.data = 1;
                        msgCenter_ptr->laser_pub.publish(shotdata);
                        last_shot_time_ = ros::Time::now(); // 更新上次发射时间
                        std::cout << "第" << static_cast<int>(msgCenter_ptr->hit_and_hp.data[3]) << "次发射激光!" << std::endl;

                        current_shot_count = static_cast<int>(msgCenter_ptr->hit_and_hp.data[3]);
                        if (current_shot_count > last_shot_count)
                        {
                            int diff_shot = current_shot_count - last_shot_count;
                            last_shot_count = current_shot_count;
                            msgCenter_ptr->target_shot_times += diff_shot;
                            std::cout << "移动靶射击次数" << msgCenter_ptr->target_shot_times << std::endl;
                        }
                        int max_enemy_shot_times = msgCenter_ptr->params_server->getParameter<int>("max_enemy_shot_times", 5);
                        if (msgCenter_ptr->target_shot_times >= max_enemy_shot_times)
                        {
                            std::cout << "msgCenter_ptr->target_shot_times: " << msgCenter_ptr->target_shot_times << std::endl;
                            msgCenter_ptr->target_shot_times = 0;
                            rate.sleep();
                            return;
                        }
                        else
                        {
                            rate.sleep();
                            continue;
                        }
                    }
                    else
                    {
                        rate.sleep();
                    }
                }
                else
                {
                    // 未检测到目标,判断是否超时
                    if ((ros::Time::now() - start_time).toSec() > timeout)
                    {
                        std::cout << "超时,置信度或面积太低了" << std::endl;
                        return;
                    }
                    std::cout << "置信度或面积太低了,等待中..." << std::endl;
                    rate.sleep();
                    continue;
                }
            }
            else
            {
                // 未检测到目标,判断是否超时
                if ((ros::Time::now() - start_time).toSec() > timeout)
                {
                    std::cout << "超时,没检测到敌人" << std::endl;
                    return;
                }
                std::cout << "没检测到敌人,等待中..." << std::endl;
                rate.sleep();
                continue;
            }
        }
    }
    double ptzPidControl(int target_pose, int current_pose)
    {
        // 静态变量用于存储 PID 状态
        static double prev_error = 0.0;
        static double integral = 0.0;
        static double filtered_derivative = 0.0;

        double kp = msgCenter_ptr->params_server->getParameter<double>("eKp", 1.0);                         // 稳定的比例增益
        double ki = msgCenter_ptr->params_server->getParameter<double>("eKi", 0.01);                        // 更低的积分增益
        double kd = msgCenter_ptr->params_server->getParameter<double>("eKd", 0.03);                        // 减小的微分增益
        double max_speed = msgCenter_ptr->params_server->getParameter<double>("e_max_speed", 3700);         // 最大速度限制
        double sampling_time = msgCenter_ptr->params_server->getParameter<double>("e_sampling_time", 0.01); // 采样时间 (10Hz)

        // 检测是否参数发生变化
        if (kp != prev_p || ki != prev_i || kd != prev_d || max_speed != prev_max_speed || sampling_time != prev_sampling_time)
        {
            // 参数有变化,清空积分项和微分项
            integral = 0.0;
            filtered_derivative = 0.0;
            prev_error = 0.0;
            // 重新记录参数
            prev_p = kp;
            prev_i = ki;
            prev_d = kd;
            prev_max_speed = max_speed;
            prev_sampling_time = sampling_time;
            std::cout << "PID参数已更新" << std::endl;
        }
        // 计算误差
        double error = static_cast<double>(target_pose - current_pose);
        // 更新积分项（带限幅）
        integral += error * sampling_time;
        integral = std::clamp(integral, -max_speed / (2.0 * ki), max_speed / (2.0 * ki));
        // 微分项更新并滤波
        double derivative = (error - prev_error) / sampling_time;
        filtered_derivative = 0.8 * filtered_derivative + 0.2 * derivative;
        // PID 控制计算
        double speed = kp * error + ki * integral + kd * filtered_derivative;
        // double speed = kp * error;
        // 对速度取绝对值
        speed = std::abs(speed);
        // 使用 std::clamp 限幅
        speed = std::clamp(speed, 0.0, max_speed);
        // 更新前一次误差
        prev_error = error;
        return speed;
    }

private:
    MsgCenter* msgCenter_ptr;
    geometry_msgs::Twist msg;
    std::vector<ai_msgs::Target> car_copy;
    std::vector<ai_msgs::Target> light_det_copy;
    geometry_msgs::Twist target_ptz_pos;

    int last_shot_count;
    int current_shot_count;
    // 超时时间
    double timeout = 0.5;
    // 记录之前的PID参数
    double prev_p;
    double prev_i;
    double prev_d;
    double prev_error;
    double prev_max_speed;
    double prev_sampling_time;
    // 上次发射时间
    ros::Time last_shot_time_ = ros::Time(0);
};

class classifyMaterialType : public BT::SyncActionNode
{
public:
    classifyMaterialType(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr), isNearEnemy(false), NumNearEnemy(0), isFirstEnter(false)
    {}

    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus tick() override
    {
        ros::spinOnce();
        msgCenter_ptr->MaterialSelfEnemy();
        for (size_t j = 0; j < msgCenter_ptr->enemy_goals.size(); j++)
        {
            // int selfMatNum = msgCenter_ptr->self_goals[i].number;
            int enemyMatNum = msgCenter_ptr->enemy_goals[j].number;
            if (enemyMatNum == 10 || enemyMatNum == 11 || enemyMatNum == 12 || enemyMatNum == 14)
            {
                isNearEnemy = true;
                NumNearEnemy = j;
                // std::cout << "循环内接收到优先敌方点" << NumNearEnemy << std::endl;
                break;
            }
        }
        if (isNearEnemy && !isFirstEnter)
        {
            msgCenter_ptr->currentGoal = msgCenter_ptr->enemy_goals[NumNearEnemy];
            std::cout << "接收到10 11 12 14敌方点:" << msgCenter_ptr->enemy_goals[NumNearEnemy].number << std::endl;
            isFirstEnter = true;
            msgCenter_ptr->max_shot_target_times = 14;
            return BT::NodeStatus::FAILURE;
        }
        else
        {
            msgCenter_ptr->currentGoal = msgCenter_ptr->target_area[0];
            return BT::NodeStatus::SUCCESS;
        }
    }

private:
    bool isNearEnemy;
    bool isFirstEnter;
    int NumNearEnemy = 0;
    MsgCenter* msgCenter_ptr;
};

class TargetGoal : public BT::SyncActionNode
{
public:
    TargetGoal(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus tick() override
    {
        ros::spinOnce();
        msgCenter_ptr->currentGoal = msgCenter_ptr->target_area[0];
        return BT::NodeStatus::SUCCESS;
    }

private:
    MsgCenter* msgCenter_ptr;
};

class CollectSelfMaterial : public BT::SyncActionNode
{
public:
    CollectSelfMaterial(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}
    static BT::PortsList providedPorts()
    {
        return {};
    }
    BT::NodeStatus tick() override
    {
        const ros::Time start_time = ros::Time::now(); // 记录开始时间
        const double timeout = msgCenter_ptr->params_server->getParameter<double>("CollectSelfMaterialTimeOut", 1.0);
        // 等待两秒,等待裁判系统发来信息
        while (ros::ok() && (ros::Time::now() - start_time).toSec() < timeout)
        {
            ros::spinOnce();             // 处理新消息
            ros::Duration(0.05).sleep(); // 避免CPU占用过高（50ms）
        }

        msgCenter_ptr->self_goals.clear();
        msgCenter_ptr->enemy_goals.clear();

        if (msgCenter_ptr->judge_number.data.size() == 0)
        {
            std::cout << "debug:接受到的judge_number为空" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        msgCenter_ptr->MaterialSelfEnemy();
        if (!msgCenter_ptr->self_goals.empty())
        {
            if (msgCenter_ptr->self_goals.size() > 0 && !msgCenter_ptr->visited_self_goals.empty())
            {
                for (size_t i = 0; i < msgCenter_ptr->self_goals.size(); i++)
                {
                    for (size_t j = 0; j < msgCenter_ptr->visited_self_goals.size(); j++)
                    {
                        if (msgCenter_ptr->self_goals[i].number == msgCenter_ptr->visited_self_goals[j].number)
                        {
                            // 如果有相等说明这个地方物资点是去过的
                            msgCenter_ptr->self_goals[i].is_visited = true;
                        }
                    }

                    if (!msgCenter_ptr->self_goals[i].is_visited) // 没去过点i
                    {
                        std::cout << "我只去没去过的点" << std::endl;
                        msgCenter_ptr->currentGoal = msgCenter_ptr->self_goals[i];
                        msgCenter_ptr->visited_self_goals.push_back(msgCenter_ptr->self_goals[i]);
                        return BT::NodeStatus::FAILURE;
                    }
                }
            }
            else if (msgCenter_ptr->visited_self_goals.empty())
            {
                std::cout << "没有收集过己方物资" << std::endl;
                msgCenter_ptr->currentGoal = msgCenter_ptr->self_goals[0];
                msgCenter_ptr->visited_self_goals.push_back(msgCenter_ptr->self_goals[0]);
                return BT::NodeStatus::FAILURE;
            }
        }
        else
        {
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::SUCCESS;
    }

private:
    MsgCenter* msgCenter_ptr;
};

class CollectEnemyMaterial : public BT::SyncActionNode
{
public:
    CollectEnemyMaterial(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}
    static BT::PortsList providedPorts()
    {
        return {};
    }
    BT::NodeStatus tick() override
    {
        const ros::Time start_time = ros::Time::now(); // 记录开始时间
        const double timeout = msgCenter_ptr->params_server->getParameter<double>("CollectSelfMaterialTimeOut", 1.0);
        // 等待两秒,等待裁判系统发来信息
        while (ros::ok() && (ros::Time::now() - start_time).toSec() < timeout)
        {
            ros::spinOnce();             // 处理新消息
            ros::Duration(0.05).sleep(); // 避免CPU占用过高（50ms）
        }

        msgCenter_ptr->self_goals.clear();
        msgCenter_ptr->enemy_goals.clear();

        if (msgCenter_ptr->judge_number.data.size() == 0)
        {
            std::cout << "debug:接受到的judge_number为空" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        msgCenter_ptr->MaterialSelfEnemy();
        if (!msgCenter_ptr->enemy_goals.empty())
        {
            if (msgCenter_ptr->enemy_goals.size() > 0 && !msgCenter_ptr->visited_enemy_goals.empty())
            {
                for (size_t i = 0; i < msgCenter_ptr->enemy_goals.size(); i++)
                {
                    for (size_t j = 0; j < msgCenter_ptr->visited_enemy_goals.size(); j++)
                    {
                        if (msgCenter_ptr->enemy_goals[i].number == msgCenter_ptr->enemy_goals[j].number)
                        {
                            // 如果有相等说明这个地方物资点是去过的
                            msgCenter_ptr->enemy_goals[i].is_visited = true;
                        }
                    }

                    if (!msgCenter_ptr->enemy_goals[i].is_visited) // 没去过点i
                    {
                        std::cout << "我只去没去过的点" << std::endl;
                        msgCenter_ptr->currentGoal = msgCenter_ptr->enemy_goals[i];
                        msgCenter_ptr->visited_enemy_goals.push_back(msgCenter_ptr->enemy_goals[i]);
                        return BT::NodeStatus::FAILURE;
                    }
                }
            }
            else if (msgCenter_ptr->visited_enemy_goals.empty())
            {
                std::cout << "没有收集过己方物资" << std::endl;
                msgCenter_ptr->currentGoal = msgCenter_ptr->enemy_goals[0];
                msgCenter_ptr->visited_enemy_goals.push_back(msgCenter_ptr->enemy_goals[0]);
                return BT::NodeStatus::FAILURE;
            }
        }
        else
        {
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::SUCCESS;
    }

private:
    MsgCenter* msgCenter_ptr;
};

class calculateDiffScore : public BT::SyncActionNode
{
public:
    calculateDiffScore(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}
    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus tick() override
    {
        int selfScore = 0;
        int enemyScore = 0;
        int selfHp = 0;
        int enemyHp = 0;
        const ros::Time start_time = ros::Time::now(); // 记录开始时间
        const double timeout = 2.0;
        // 等待两秒,等待裁判系统发来信息
        while (ros::ok() && (ros::Time::now() - start_time).toSec() < timeout)
        {
            ros::spinOnce();             // 处理新消息
            ros::Duration(0.05).sleep(); // 避免CPU占用过高（50ms）
        }

        std::string team_color = msgCenter_ptr->params_server->getParameter<std::string>("team_color", "red");
        if (!msgCenter_ptr->hit_and_hp.data.empty())
        {
            selfHp = msgCenter_ptr->hit_and_hp.data[0];
            enemyHp = msgCenter_ptr->hit_and_hp.data[1];
        }
        selfScore += ((10 - enemyHp) * 3);
        enemyScore += ((10 - selfHp) * 3);
        if (team_color == "red")
        {
            for (size_t i = 0; i < msgCenter_ptr->enemy_number.data.size(); i++)
            {
                if (msgCenter_ptr->enemy_number.data[i] < 100)
                {
                    enemyScore += 1;
                }
                else if (msgCenter_ptr->enemy_number.data[i] > 100)
                {
                    enemyScore += 2;
                }
            }
            for (size_t i = 0; i < msgCenter_ptr->self_number.data.size(); i++)
            {
                if (msgCenter_ptr->self_number.data[i] < 100)
                {
                    selfScore += 2;
                }
                else if (msgCenter_ptr->self_number.data[i] > 100)
                {
                    selfScore += 1;
                }
            }
            std::cout << "我是红方,我的分数是:" << selfScore << ",敌方的分数是:" << enemyScore << std::endl;
        }
        else if (team_color == "blue")
        {
            for (size_t i = 0; i < msgCenter_ptr->self_number.data.size(); i++)
            {
                if (msgCenter_ptr->self_number.data[i] < 100)
                {
                    selfScore += 1;
                }
                else if (msgCenter_ptr->self_number.data[i] > 100)
                {
                    selfScore += 2;
                }
            }
            for (size_t i = 0; i < msgCenter_ptr->enemy_number.data.size(); i++)
            {
                if (msgCenter_ptr->enemy_number.data[i] < 100)
                {
                    enemyScore += 2;
                }
                else if (msgCenter_ptr->enemy_number.data[i] > 100)
                {
                    enemyScore += 1;
                }
            }
            std::cout << "我是蓝方,我的分数是:" << selfScore << ",敌方的分数是:" << enemyScore << std::endl;
        }

        if (selfScore > enemyScore)
        {
            return BT::NodeStatus::FAILURE;
        }
        else
        {
            return BT::NodeStatus::SUCCESS;
        }
    }

private:
    MsgCenter* msgCenter_ptr;
};

class Gimbal2OtherSide : public BT::SyncActionNode
{
public:
    Gimbal2OtherSide(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr), count1(0), count2(0), count3(0), count4(0), last_shot_count(0),
          diff_shot(0), lastAttackedTime(ros::Time::now()), is_beated(false), kalmanTracker(msgCenter_ptr), offset_center_x_limit(10)
    {
        // 记录之前的PID参数(初始化)
        prev_p = msgCenter_ptr->params_server->getParameter<double>("eKp", 10.0);                         // 稳定的比例增益
        prev_i = msgCenter_ptr->params_server->getParameter<double>("eKi", 0.01);                         // 更低的积分增益
        prev_d = msgCenter_ptr->params_server->getParameter<double>("eKd", 0.03);                         // 减小的微分增益
        prev_max_speed = msgCenter_ptr->params_server->getParameter<double>("e_max_speed", 3700);         // 最大速度限制
        prev_sampling_time = msgCenter_ptr->params_server->getParameter<double>("e_sampling_time", 0.01); // 采样时间 (10Hz)

        // 初始化卡尔曼滤波器
        pidController_x = PIDController_(prev_p, prev_i, prev_d);
        pidController_y = PIDController_(prev_p * 0.6, prev_i * 0.6, prev_d * 0.6);
        number_map = {{"1", {3071, 2047}}, {"2", {1024, 2047}}, {"3", {2047, 2047}}, {"4", {0, 2047}}}; // 0x01右方,0x02左方，0x03前方，0x04后方
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus tick() override
    {
        static bool is_first_time = true;
        if (is_first_time)
        {
            // debug 测试的时候打开，不测试就注释掉,切记切记切记!!!
            // msgCenter_ptr->completedCollect2Inspect = true;
            static std::thread ptzRotationThread(std::bind(&Gimbal2OtherSide::ptzRotation, this));
            // 将线程分离，使其在后台独立运行
            ptzRotationThread.detach();
            is_first_time = false;
            std::cout << "线程已创建" << std::endl;
        }
        return BT::NodeStatus::SUCCESS;
    }

    void ptzRotation()
    {
        msgCenter_ptr->ptz_queue.callAvailable();
        ros::Rate rate(20); // 提高控制频率至20Hz实现平滑移动
        // 全局常量定义
        const double PAN_RANGE = 4096.0;           // 云台角度范围
        const double HALF_RANGE = PAN_RANGE / 2.0; // 半圈大小

        const double RAD_TO_PAN_FACTOR = 2048.0 / M_PI; // 改进的转换系数，每弧度对应2048个编码单位
        int direction = -1;
        const double MAX_SPEED = 2000;
        // 全局变量
        double last_yaw = 2047.0;               // 初始位置设为车头方向
        ros::Time last_time = ros::Time::now(); // 时间跟踪

        while (ros::ok())
        {
            msgCenter_ptr->ptz_queue.callAvailable();
            ros::Time current_time = ros::Time::now();
            double dt = (current_time - last_time).toSec(); // 计算时间差
            last_time = current_time;
            rate.sleep();
            if (msgCenter_ptr->isAutoInspectSiteEnabled.load(std::memory_order_acquire))
            {
                msgCenter_ptr->ptz_queue.callAvailable();
                // 收集完物资再巡视
                if (msgCenter_ptr->completedCollect2Inspect) // msgCenter_ptr->completedCollect2Inspect
                {
                    if (target_state == LEFT)
                    {
                        // 向左巡视
                        int temp = msgCenter_ptr->ptz_pos_ptz.linear.x;
                        geometry_msgs::Twist twist;
                        twist.linear.x = temp - 200;
                        twist.linear.y = 2200;
                        target_ptz_pos.angular.x = MAX_SPEED;
                        msgCenter_ptr->degree_pub_ptz.publish(twist);
                        last_frame_x = 320;
                        // 向特定方向巡视之后默认target_state为中间，当彻底找不到敌人的时候也可以正常运行
                        std::cout << "向左巡视" << std::endl;
                        target_state = MIDDLE;
                    }
                    else if (target_state == RIGHT)
                    {
                        // 向右巡视
                        int temp = msgCenter_ptr->ptz_pos_ptz.linear.x;
                        geometry_msgs::Twist twist;
                        twist.linear.x = temp + 200;
                        twist.linear.y = 2200;
                        target_ptz_pos.angular.x = MAX_SPEED;
                        msgCenter_ptr->degree_pub_ptz.publish(twist);
                        last_frame_x = 320;
                        // 向特定方向巡视之后默认target_state为中间，当彻底找不到敌人的时候也可以正常运行
                        std::cout << "向右巡视" << std::endl;
                        target_state = MIDDLE;
                    }
                    else
                    {
                        // 寻常的巡视
                        double current_x = msgCenter_ptr->car_pose_ptz.pose.pose.position.x;
                        double current_y = msgCenter_ptr->car_pose_ptz.pose.pose.position.y;
                        double robot_yaw = tf::getYaw(msgCenter_ptr->car_pose_ptz.pose.pose.orientation);
                        if (((robot_yaw < 2.0 && robot_yaw > 1.0) && (current_x < -0.2))
                            || ((robot_yaw < -1.0 && robot_yaw > -2.0) && (current_x > 2.5))
                            || ((robot_yaw < -2.0 && robot_yaw > 2.0) && (current_y < 0.2))
                            || ((robot_yaw < 1.0 && robot_yaw > -1.0) && (current_y > 4.1)))
                        {
                            double step = MAX_SPEED * dt * direction;
                            last_yaw += step;

                            // 检查边界并反转方向
                            if (last_yaw <= 2047)
                            {
                                last_yaw = 2047;
                                direction = 1; // 到达2047后向右旋转
                            }
                            else if (last_yaw >= 4000)
                            {
                                last_yaw = 4000;
                                direction = -1; // 到达4000后向左旋转
                            }
                            target_ptz_pos.linear.x = last_yaw;
                            target_ptz_pos.linear.y = 2200;       // 保持水平视角
                            target_ptz_pos.angular.x = MAX_SPEED; // 固定速度1500
                            msgCenter_ptr->degree_pub_ptz.publish(target_ptz_pos);
                        }
                        else if (current_x < 2.5 && current_x > -0.2 && current_y < 4.1 && current_y > 2.1)
                        {
                            double step = MAX_SPEED * dt * direction;
                            last_yaw += step;

                            // 检查边界并反转方向
                            if (last_yaw <= 0)
                            {
                                last_yaw = 0;
                                direction = 1; // 到达0后向右旋转
                            }
                            else if (last_yaw >= 4096)
                            {
                                last_yaw = 4096;
                                direction = -1; // 到达4096后向左旋转
                            }
                            target_ptz_pos.linear.x = last_yaw;
                            target_ptz_pos.linear.y = 2200;
                            target_ptz_pos.angular.x = MAX_SPEED;
                            msgCenter_ptr->degree_pub_ptz.publish(target_ptz_pos);
                        }
                        else if (current_x < 2.5 && current_x > -0.2 && current_y < 1.8 && current_y > -0.2)
                        {
                            double step = MAX_SPEED * dt * direction;
                            last_yaw += step;

                            // 检查边界并反转方向
                            if (last_yaw <= 0)
                            {
                                last_yaw = 0;
                                direction = 1; // 到达0后向右旋转
                            }
                            else if (last_yaw >= 4096)
                            {
                                last_yaw = 4096;
                                direction = -1; // 到达4096后向左旋转
                            }
                            target_ptz_pos.linear.x = last_yaw;
                            target_ptz_pos.linear.y = 2200;
                            target_ptz_pos.angular.x = MAX_SPEED;
                            msgCenter_ptr->degree_pub_ptz.publish(target_ptz_pos);
                        }
                        else
                        {
                            double step = MAX_SPEED * dt * direction;
                            last_yaw += step;

                            // 检查边界并反转方向
                            if (last_yaw <= 0)
                            {
                                last_yaw = 0;
                                direction = 1; // 到达0后向右旋转
                            }
                            else if (last_yaw >= 2047)
                            {
                                last_yaw = 2047;
                                direction = -1; // 到达2047后向左旋转
                            }
                            target_ptz_pos.linear.x = last_yaw;
                            target_ptz_pos.linear.y = 2200;       // 保持下仰视角
                            target_ptz_pos.angular.x = MAX_SPEED; // 固定速度1000
                            msgCenter_ptr->degree_pub_ptz.publish(target_ptz_pos);
                        }
                    }
                }
                // 检查并更新子弹数量，如果子弹数为0，则不反击、不瞄准、不停车
                msgCenter_ptr->bullets_number = msgCenter_ptr->hit_and_hp_ptz.data[4];
                if (msgCenter_ptr->bullets_number != 0)
                {
                    findAndFireAtEnemy();
                    msgCenter_ptr->isParkFire = false;
                }
                else
                {
                    static int count = 0;
                    count++;
                    if (count == 10)
                    {
                        std::cout << "射不出了_(:3 ⌒ﾞ)_" << std::endl;
                        count = 0;
                    }
                }
            }
        }
    }

    void detectBeingAttacked()
    {
        int data = msgCenter_ptr->hit_and_hp_ptz.data[2];
        switch (data)
        {
        case 1:
            count1++;
            break;
        case 2:
            count2++;
            break;
        case 3:
            count3++;
            break;
        case 4:
            count4++;
            break;
        default:
            break;
        }
        // 添加新元素到队列
        hitQueue.push(data);
        if (hitQueue.size() == this->msgCenter_ptr->params_server->getParameter<int>("size", 50))
        {
            if (count1 || count2 || count3 || count4)
            {
                geometry_msgs::Twist twist;
                twist.angular.x = 3000;
                twist.angular.y = 3000;
                int maxCount = std::max({count1, count2, count3, count4});
                if (maxCount == count1)
                {
                    std::cout << "前方被攻击" << count1 << std::endl;
                    auto it = this->number_map.find(std::to_string(3));
                    twist.linear.x = it->second[0];
                    twist.linear.y = it->second[1];
                    twist.angular.x = 3700;
                    msgCenter_ptr->degree_pub_ptz.publish(twist);
                    this->is_beated = true;
                    lastAttackedTime_beated = ros::Time::now();
                    ros::Duration(0.2).sleep();
                }
                else if (maxCount == count2)
                {
                    std::cout << "左方被攻击" << count2 << std::endl;
                    auto it = this->number_map.find(std::to_string(2));
                    twist.linear.x = it->second[0];
                    twist.linear.y = it->second[1];
                    twist.angular.x = 3700;
                    msgCenter_ptr->degree_pub_ptz.publish(twist);
                    this->is_beated = true;
                    lastAttackedTime_beated = ros::Time::now();
                    ros::Duration(0.2).sleep();
                }
                else if (maxCount == count3)
                {
                    std::cout << "右方被攻击" << count3 << std::endl;
                    auto it = this->number_map.find(std::to_string(1));
                    twist.linear.x = it->second[0];
                    twist.linear.y = it->second[1];
                    twist.angular.x = 3700;
                    msgCenter_ptr->degree_pub_ptz.publish(twist);
                    this->is_beated = true;
                    lastAttackedTime_beated = ros::Time::now();
                    ros::Duration(0.2).sleep();
                }
                else if (maxCount == count4)
                {
                    std::cout << "后方被攻击" << count4 << std::endl;
                    auto it = this->number_map.find(std::to_string(4));
                    twist.linear.x = it->second[0];
                    twist.linear.y = it->second[1];
                    twist.angular.x = 3700;
                    msgCenter_ptr->degree_pub_ptz.publish(twist);
                    this->is_beated = true;
                    lastAttackedTime_beated = ros::Time::now();
                    ros::Duration(0.2).sleep();
                }
                // 保存当前位置作为摆动中心点
                swingCenterYaw = twist.linear.x;
                swingCenterPitch = twist.linear.y;
                swingState = PREPARE_SWING;
                swingCount = 0;
            }

            // 清空队列，重置统计值
            while (!hitQueue.empty())
            {
                hitQueue.pop();
            }
            count1 = 0;
            count2 = 0;
            count3 = 0;
            count4 = 0;
        }
    }

    void findAndFireAtEnemy()
    {
        ros::Rate rate(25);
        double shootIntervalT = msgCenter_ptr->params_server->getParameter<double>("shootIntervalT", 0.7);
        ros::Duration shot_interval(shootIntervalT); // 激光发射间隔1秒
        ros::Time start_time = ros::Time::now();
        while (ros::ok())
        {
            msgCenter_ptr->ptz_queue.callAvailable();
            if (!isFocusing)
            {
                // 检测被打
                detectBeingAttacked();
            }

            // 摆动状态处理
            if (swingState != NO_SWING)
            {
                std::cout << "正在摆动" << std::endl;
                // 摆动前准备
                if (swingState == PREPARE_SWING)
                {
                    ros::Duration(0.3).sleep();
                    swingState = LEFT_SWING;
                    swingCount = 0;
                    lastSwingPosX = swingCenterYaw;
                    lastSwingPosY = swingCenterPitch;
                }

                // 摆动搜索模式（椭圆轨迹）
                if (swingState == LEFT_SWING || swingState == RIGHT_SWING)
                {
                    // 计算当前角度（0.0 - 1.0 表示一个摆动周期）
                    double phase = (double)swingCount / SWING_STEPS;

                    // 计算当前帧的椭圆参数
                    double theta = 0.0;
                    if (swingState == LEFT_SWING)
                    {
                        theta = M_PI * phase; // 左半周 0→π
                    }
                    else
                    {
                        theta = M_PI + M_PI * phase; // 右半周 π→2π
                    }

                    // 计算X轴位置（椭圆轨迹）
                    double targetPosX = swingCenterYaw + 800 * cos(theta);

                    // 计算Y轴位置（椭圆轨迹）
                    double targetPosY = CENTER_Y + Y_RANGE * sin(theta);

                    // 边界保护
                    if (targetPosX < MIN_YAW)
                        targetPosX = MIN_YAW;
                    if (targetPosX > MAX_YAW)
                        targetPosX = MAX_YAW;
                    if (targetPosY < 2047)
                        targetPosY = 2047;
                    if (targetPosY > 2400)
                        targetPosY = 2400;

                    // 应用指数平滑
                    lastSwingPosX = SMOOTHING_FACTOR * lastSwingPosX + (1 - SMOOTHING_FACTOR) * targetPosX;
                    lastSwingPosY = SMOOTHING_FACTOR * lastSwingPosY + (1 - SMOOTHING_FACTOR) * targetPosY;

                    // 设置云台位置
                    target_ptz_pos.linear.x = lastSwingPosX;
                    target_ptz_pos.linear.y = lastSwingPosY;

                    // 根据相位调整速度（边缘位置减速）
                    double speedScale = 1.0 - 0.5 * fabs(sin(theta)); // 0.5-1.0范围
                    target_ptz_pos.angular.x = 1500 * speedScale;     // 保持平均速度一致

                    // 发布控制命令
                    msgCenter_ptr->degree_pub_ptz.publish(target_ptz_pos);

                    ros::Duration(0.03).sleep();
                    swingCount++;

                    // 切换方向或结束摆动
                    if (swingCount >= SWING_STEPS)
                    {
                        if (swingState == LEFT_SWING)
                        {
                            // 左半周结束，切换到右半周
                            swingState = RIGHT_SWING;
                            swingCount = 0;
                        }
                        else
                        {
                            // 摆动结束，平滑返回中心点
                            swingState = RETURNING;
                            returnCount = 0;
                            returnStartPosX = lastSwingPosX;
                            returnStartPosY = lastSwingPosY;
                        }
                    }
                }

                // 返回中心点状态
                if (swingState == RETURNING)
                {
                    // 计算返回进度
                    double progress = (double)returnCount / RETURN_STEPS;
                    double smoothProgress = progress * progress * (3 - 2 * progress); // 缓动函数

                    // 插值返回中心点
                    target_ptz_pos.linear.x = returnStartPosX + (swingCenterYaw - returnStartPosX) * smoothProgress;
                    target_ptz_pos.linear.y = returnStartPosY + (swingCenterPitch - returnStartPosY) * smoothProgress;

                    // 发布控制命令
                    msgCenter_ptr->degree_pub_ptz.publish(target_ptz_pos);

                    returnCount++;
                    if (returnCount >= RETURN_STEPS)
                    {
                        swingState = NO_SWING;
                        ROS_INFO("Sweep completed. Returned to center.");
                    }

                    ros::Duration(0.03).sleep();
                    rate.sleep();
                    continue;
                }
            }

            // 转头之后更新数据
            // std::cout << "this->is_beated: " << this->is_beated << std::endl;
            // std::cout << "isFocusing: " << isFocusing << std::endl;
            msgCenter_ptr->ptz_queue.callAvailable();
            if (msgCenter_ptr->completedCollect2Inspect || this->is_beated) // msgCenter_ptr->completedCollect2Inspect
            {
                if (msgCenter_ptr->classifyTargetsAndVehiclesPTZ())
                {
                    this->light_det_copy = msgCenter_ptr->light_det_ptz.targets;
                    calculate_offset_center();
                    if (!light_det_copy.empty())
                    {
                        // 记录这一帧的目标的中点
                        last_frame_x = light_det_copy.begin()->rois[0].rect.x_offset + light_det_copy.begin()->rois[0].rect.width / 2;
                        // 计算偏差
                        // 当box_length为45时，buchan可为0；大于45时，buchan增大，即低头多一些，小于45时，buchan减小，即抬头多一些
                        // y = 0.45x - 19.6,(box_length为x，buchan为y)
                        box_length = std::max(light_det_copy.begin()->rois[0].rect.height, light_det_copy.begin()->rois[0].rect.width);
                        // std::cout << "识别框的高为:" << light_det_copy.begin()->rois[0].rect.height
                        //           << " 识别框的宽为:" << light_det_copy.begin()->rois[0].rect.width << std::endl;
                        buchan = int(double(box_length) * 0.45 - 19.6);
                        if (buchan > 105)
                        {
                            buchan = 105;
                        }
                        if(light_det_copy.begin()->rois[0].rect.width <= 50)
                        {
                            offset_center_x_limit = 10;
                        }else if(light_det_copy.begin()->rois[0].rect.width <= 100 && light_det_copy.begin()->rois[0].rect.width > 50)
                        {
                            offset_center_x_limit = 20;
                        }else if(light_det_copy.begin()->rois[0].rect.width > 100 && light_det_copy.begin()->rois[0].rect.width <= 200)
                        {
                            offset_center_x_limit = 30;
                        }else if(light_det_copy.begin()->rois[0].rect.width > 200)
                        {
                            offset_center_x_limit = 50;
                        }
                        // std::cout << "补偿：" << buchan << std::endl;
                    }
                    isFocusing = true;
                    msgCenter_ptr->isParkFire = true;
                    // 更新等待时间
                    start_time = ros::Time::now();
                    lastAttackedTime_beated = ros::Time::now();

                    double offset_x = pidController_x.calculate(msgCenter_ptr->offset_center_x);
                    double offset_y = pidController_y.calculate(msgCenter_ptr->offset_center_y + buchan);
                    double pitch_x = msgCenter_ptr->ptz_pos_ptz.linear.x + offset_x;
                    if (pitch_x < 0 || pitch_x > 4096)
                    {
                        msgCenter_ptr->isParkFire = false;
                        rate.sleep();
                        break;
                    }
                    double pitch_y = msgCenter_ptr->ptz_pos_ptz.linear.y + offset_y;

                    target_ptz_pos.linear.x = pitch_x;
                    target_ptz_pos.linear.y = pitch_y < 1900.0 ? 1900.0 : pitch_y;

                    int angular_speed;
                    if (box_length < 10)
                    {
                        angular_speed = 300;
                    }
                    else if (box_length > 100)
                    {
                        angular_speed = 3700;
                    }
                    else
                    {
                        angular_speed = int(300 + box_length * 2000 / 100);
                    }
                    target_ptz_pos.angular.x = angular_speed;
                    target_ptz_pos.angular.y = angular_speed * 0.8;

                    msgCenter_ptr->degree_pub_ptz.publish(target_ptz_pos); // 发布云台位姿与舵机速度
                    double offset_center_y_limit = msgCenter_ptr->params_server->getParameter<double>("offset_center_y_limit", 10);
                    swingState = NO_SWING;
                    if (abs(msgCenter_ptr->offset_center_x) < offset_center_x_limit
                        && abs(msgCenter_ptr->offset_center_y) < (offset_center_y_limit + abs(buchan))
                        && (ros::Time::now() - last_shot_time_ >= shot_interval))
                    {
                        std_msgs::UInt8 shotdata;
                        shotdata.data = 1;
                        msgCenter_ptr->laser_pub_ptz.publish(shotdata);
                        last_shot_time_ = ros::Time::now(); // 更新上次发射时间
                        current_shot_count = static_cast<int>(msgCenter_ptr->hit_and_hp_ptz.data[3]);
                        if (current_shot_count > last_shot_count)
                        {
                            diff_shot = current_shot_count - last_shot_count;
                            last_shot_count = current_shot_count;
                            acc_shot_times++;
                        }
                        if (msgCenter_ptr->hit_and_hp_ptz.data[4] == 0)
                        {
                            std::cout << "燃尽了" << std::endl;
                            msgCenter_ptr->isParkFire = false;
                            rate.sleep();
                            break;
                        }
                        if (acc_shot_times >= 5)
                        {
                            std::cout << "进入此函数的射击次数: " << diff_shot << std::endl;
                            std::cout << "射击次数够了,正在退出..." << std::endl;
                            msgCenter_ptr->isParkFire = false;
                            // 实现射几次就跑一跑
                            // 射击达到次数，但是大概率能接着看到目标,
                            // bool is_still_can_shoot = true;
                            // 累计射击次数清空
                            acc_shot_times = 0;
                            rate.sleep();
                            break;
                        }
                        rate.sleep();
                        continue;
                    }
                    else
                    {
                        rate.sleep();
                        continue;
                    }
                }
                // 每次都记录上一帧的目标的中点，在没有识别到目标的时候，如果中点在左半边，则目标是在左边消失的，需要向左巡视，右边同理
                else
                {
                    // 未检测到目标,判断是否超时
                    if ((ros::Time::now() - start_time).toSec() > timeout)
                    {
                        msgCenter_ptr->isParkFire = false;
                        // 根据上一帧的的x坐标判断敌人是在哪个方向消失的
                        if (last_frame_x < 320 - 20)
                        {
                            // 在左边
                            std::cout << "目标丢失！敌人在左边 " << std::to_string(last_frame_x) << std::endl;
                            target_state = LEFT;
                        }
                        else if (last_frame_x > 320 + 20)
                        {
                            // 在右边
                            std::cout << "目标丢失！敌人在右边 " << std::to_string(last_frame_x) << std::endl;
                            target_state = RIGHT;
                        }
                        else
                        {
                            // 其余情况在中间
                            target_state = MIDDLE;
                        }
                        break;
                    }
                    // 大于时间间隔，重置is_beated
                    if ((ros::Time::now() - lastAttackedTime_beated).toSec()
                        > msgCenter_ptr->params_server->getParameter<double>("beated_last_time", 2.0))
                    {
                        std::cout << "is_beated被重置" << std::endl;
                        is_beated = false;
                        lastAttackedTime_beated = ros::Time::now();
                    }
                    rate.sleep();
                    continue;
                }
            }
        }
        // 大于时间间隔，状态改为可以检测被攻击
        if ((ros::Time::now() - lastAttackedTime).toSec() > attackedTimeInterval)
        {
            std::cout << "状态重置，现在可以检测被打击" << std::endl;
            isFocusing = false;
            lastAttackedTime = ros::Time::now();
        }
    }

    bool calculate_offset_center()
    {
        int width = 640;
        int height = 480;
        // 说明：这个地方虽然在函数的外面提前判了空,但是卡尔曼滤波器丢失目标之后的预测其实是有的
        // 虽然大多数时候车和车上靶子会一起出现，但是总是会有例外，有时会只识别到了车但是没有识别到靶子，
        // 常常出现在敌人转角正好被障碍物挡住的时候
        if (!light_det_copy.empty())
        {
            std::sort(light_det_copy.begin(), light_det_copy.end(),
                [](const ai_msgs::Target& a, const ai_msgs::Target& b)
                {
                    // 不比较置信度和面积，只打最左边的那个以及最下面的那个(最下面的优先级最高)
                    if ((a.rois[0].rect.y_offset + a.rois[0].rect.height / 2) == (b.rois[0].rect.y_offset + b.rois[0].rect.height / 2))
                    {
                        // 比较x
                        return (a.rois[0].rect.x_offset + a.rois[0].rect.width / 2) <= (b.rois[0].rect.x_offset + b.rois[0].rect.width / 2);
                    }
                    return (a.rois[0].rect.y_offset + a.rois[0].rect.height / 2) > (b.rois[0].rect.y_offset + b.rois[0].rect.height / 2);
                });
            // 移除
            light_det_copy.erase(std::remove_if(light_det_copy.begin(), light_det_copy.end(),
                                     [this](const ai_msgs::Target& target)
                                     {
                                         // 删除条件：置信度小于阈值 || 面积小于阈值
                                         return (target.rois[0].confidence
                                                    < msgCenter_ptr->params_server->getParameter<double>("ecar_confidence_threthold", 0.9))
                                                || (target.rois[0].rect.width * target.rois[0].rect.height
                                                    < msgCenter_ptr->params_server->getParameter<int>("ecar_area_threthold", 1000));
                                     }),
                light_det_copy.end());
            // 从车上的靶子中选择一个最有价值的（比如置信度最高的）来计算偏移量
            double box_center_x = light_det_copy.begin()->rois[0].rect.x_offset + light_det_copy.begin()->rois[0].rect.width / 2;
            double box_center_y = light_det_copy.begin()->rois[0].rect.y_offset + light_det_copy.begin()->rois[0].rect.height / 2;

            //========计算敌人偏移量==========//
            // new:使用卡尔曼滤波计算
            if (kalmanTracker.is_find)
            {
                kalmanTracker.update(
                    cv::Rect(box_center_x, box_center_y, light_det_copy.begin()->rois[0].rect.width, light_det_copy.begin()->rois[0].rect.height));
                cv::Rect predict_box = kalmanTracker.predict();
                msgCenter_ptr->offset_center_x = predict_box.x - width / 2;
                msgCenter_ptr->offset_center_y = predict_box.y - height / 2;
            }
            else
            {
                kalmanTracker.init_Kalman(
                    cv::Rect(box_center_x, box_center_y, light_det_copy.begin()->rois[0].rect.width, light_det_copy.begin()->rois[0].rect.height));
                // cv::Rect predict_box = kalmanTracker.predict();
                msgCenter_ptr->offset_center_x = box_center_x - width / 2;
                msgCenter_ptr->offset_center_y = box_center_y - height / 2;
            }
            return true;
        }
        else
        {
            if (kalmanTracker.is_find)
            {
                kalmanTracker.update_nobbox();
                cv::Rect box_state = kalmanTracker.predict();
                msgCenter_ptr->offset_center_x = box_state.x - width / 2;
                msgCenter_ptr->offset_center_y = box_state.y - height / 2;
            }
            return false;
        }
    }

private:
    MsgCenter* msgCenter_ptr;
    KalmanBoxTracker kalmanTracker;
    PIDController_ pidController_x;
    PIDController_ pidController_y;
    std::vector<ai_msgs::Target> car_copy;
    std::vector<ai_msgs::Target> light_det_copy;
    geometry_msgs::Twist msg;
    geometry_msgs::Twist target_ptz_pos;
    std::map<std::string, std::array<int, 2>> number_map;
    int last_shot_count;
    int diff_shot;
    int current_shot_count;
    int buchan = 0;
    int box_length = 45;
    // 超时时间
    double timeout = 1;
    double prev_p;
    double prev_i;
    double prev_d;
    double prev_error;
    double prev_max_speed;
    double prev_sampling_time;
    ros::Time last_shot_time_ = ros::Time(0);
    std::queue<int> hitQueue;

    // 正在瞄准
    bool isFocusing = false;
    bool is_beated;
    ros::Time lastAttackedTime;
    ros::Time lastAttackedTime_beated = ros::Time::now();

    double attackedTimeInterval = 3.0;

    // 累计射击次数
    int acc_shot_times = 0;

    int count1;
    int count2;
    int count3;
    int count4;
    enum SwingState
    {
        NO_SWING,      // 正常模式
        PREPARE_SWING, // 准备摆动
        LEFT_SWING,    // 向左摆动
        RIGHT_SWING,   // 向右摆动
        RETURNING      // 返回中心点
    };

    // 摆动状态变量
    SwingState swingState = NO_SWING;
    int swingCount = 0;          // 当前摆动计数
    const int RETURN_STEPS = 15; // 返回中心点的步数
    int returnCount = 0;         // 返回中心点计数

    // 摆动参数
    double swingCenterYaw = 0.0;   // 摆动中心点yaw
    double swingCenterPitch = 0.0; // 摆动中心点pitch

    // 平滑处理变量
    const double SMOOTHING_FACTOR = 0.85; // 平滑因子
    double lastSwingPosX = 0.0;
    double lastSwingPosY = 0.0; // 上次Y位置（平滑用）

    // 返回中心点变量
    double returnStartPosX = 0.0; // 返回起点X坐标
    double returnStartPosY = 0.0; // 返回起点Y坐标

    // 边界保护常量
    const double MIN_YAW = 0.0;    // 最小yaw值
    const double MAX_YAW = 4095.0; // 最大yaw值

    // 椭圆轨迹相关
    const int SWING_STEPS = 20;
    double CENTER_Y = 2173.5; // Y轴中心点
    double Y_RANGE = 126.5;   // Y轴运动幅度

    // 用于保存被打的状态
    ros::Time last_beated_time = ros::Time::now();

    // 上一帧目标的中心点的x坐标，
    double last_frame_x = 320;

    enum targetDiretion
    {
        LEFT,   // 左
        MIDDLE, // 中
        RIGHT   // 右
    };
    double offset_center_x_limit;
    targetDiretion target_state = MIDDLE;
};
#endif