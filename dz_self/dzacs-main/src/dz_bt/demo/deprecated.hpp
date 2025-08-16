#ifndef FUZZYCONTROL_HPP
#define FUZZYCONTROL_HPP
// 弃用
#include "dz_bt/ParamsServer.hpp"
#include "dz_bt/utils.hpp"
#include <actionlib/client/simple_action_client.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <behaviortree_cpp/bt_factory.h>
#include <cmath> // 包含 M_PI
#include <dz_bt/MsgCenter.hpp>
#include <dz_bt/utils.hpp>
#include <fl/Headers.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Vector3.h>
#include <iostream>
#include <memory>
#include <move_base_msgs/MoveBaseAction.h>
#include <ros/ros.h>
#include <std_srvs/Empty.h>
#include <tf/tf.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <unistd.h>
#include <vector>

using namespace fl;

class FuzzyControl : public BT::SyncActionNode
{
public:
    FuzzyControl(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        // std::cout << "模糊控制计算" << std::endl;
        ros::spinOnce();
        calculateDecision();
        return BT::NodeStatus::SUCCESS;
    }

    double calculateDecision()
    {
        Engine* engine = new Engine;
        engine->setName("DecisionMaking");
        engine->setDescription("");

        double enemy_near_center = msgCenter_ptr->params_server->getParameter<double>("enemy_near_center", 0.5);
        // double enemy_medium_center = msgCenter_ptr->params_server->getParameter<double>("enemy_medium_center",3.0);
        double enemy_far_center = msgCenter_ptr->params_server->getParameter<double>("enemy_far_center", 6.0);
        double enemy_near_sigma = msgCenter_ptr->params_server->getParameter<double>("enemy_near_sigma", 1.0);
        // double enemy_medium_sigma = msgCenter_ptr->params_server->getParameter<double>("enemy_medium_sigma",1.0);
        double enemy_far_sigma = msgCenter_ptr->params_server->getParameter<double>("enemy_far_sigma", 1.0);
        double target_near_center = msgCenter_ptr->params_server->getParameter<double>("target_near_center", 0.5);
        // double target_medium_center = msgCenter_ptr->params_server->getParameter<double>("target_medium_center",3.0);
        double target_far_center = msgCenter_ptr->params_server->getParameter<double>("target_far_center", 6.0);
        double target_near_sigma = msgCenter_ptr->params_server->getParameter<double>("target_near_sigma", 1.0);
        // double target_medium_sigma = msgCenter_ptr->params_server->getParameter<double>("target_medium_sigma",1.0);
        double target_far_sigma = msgCenter_ptr->params_server->getParameter<double>("target_far_sigma", 1.0);
        double material_near_center = msgCenter_ptr->params_server->getParameter<double>("material_near_center", 0.5);
        // double material_medium_center = msgCenter_ptr->params_server->getParameter<double>("material_medium_center",3.0);
        double material_far_center = msgCenter_ptr->params_server->getParameter<double>("material_far_center", 6.0);
        double material_near_sigma = msgCenter_ptr->params_server->getParameter<double>("material_near_sigma", 1.0);
        // double material_medium_sigma = msgCenter_ptr->params_server->getParameter<double>("material_medium_sigma",1.0);
        double material_far_sigma = msgCenter_ptr->params_server->getParameter<double>("material_far_sigma", 1.0);

        // 输入变量 1: 与靶子的距离
        InputVariable* distance2Target = new InputVariable;
        distance2Target->setName("distance2Target");
        distance2Target->setEnabled(true);
        distance2Target->setRange(0.0, 10.0); // 假设最大距离为 10 单位
        distance2Target->setLockValueInRange(false);
        // 使用高斯隶属函数定义语言变量
        distance2Target->addTerm(new Gaussian("near", target_near_center, target_near_sigma));
        // distance2Target->addTerm(new Gaussian("medium", target_medium_center, target_medium_sigma));
        distance2Target->addTerm(new Gaussian("far", target_far_center, target_far_sigma));
        engine->addInputVariable(distance2Target);

        // 输入变量 2: 与物资的距离
        InputVariable* distance2Material = new InputVariable;
        distance2Material->setName("distance2Material");
        distance2Material->setEnabled(true);
        distance2Material->setRange(0.0, 10.0);
        distance2Material->setLockValueInRange(false);
        // 使用高斯隶属函数定义语言变量
        distance2Material->addTerm(new Gaussian("near", material_near_center, material_near_sigma));
        // distance2Material->addTerm(new Gaussian("medium", material_medium_center, material_medium_sigma));
        distance2Material->addTerm(new Gaussian("far", material_far_center, material_far_sigma));
        engine->addInputVariable(distance2Material);

        // 输入变量 3: 与敌人的距离
        // InputVariable *distance2Enemy = new InputVariable;
        // distance2Enemy->setName("distance2Enemy");
        // distance2Enemy->setEnabled(true);
        // distance2Enemy->setRange(0.0, 10.0);
        // distance2Enemy->setLockValueInRange(false);
        // // 使用高斯隶属函数定义语言变量
        // distance2Enemy->addTerm(new Gaussian("near", enemy_near_center, enemy_near_sigma));
        // distance2Enemy->addTerm(new Gaussian("medium", enemy_medium_center, enemy_medium_sigma));
        // distance2Enemy->addTerm(new Gaussian("far", enemy_far_center, enemy_far_sigma));
        // engine->addInputVariable(distance2Enemy);

        // 输出变量: 三种决策
        // OutputVariable *attackEnemy = new OutputVariable;
        // attackEnemy->setName("attackEnemy");
        // attackEnemy->setRange(0.0, 1.0);
        // attackEnemy->setDefuzzifier(new Centroid(100));
        // attackEnemy->setDefaultValue(0.0);
        // attackEnemy->setLockPreviousValue(false);
        // attackEnemy->setAggregation(new AlgebraicSum);
        // attackEnemy->addTerm(new Triangle("no", 0.0, 0.3));
        // attackEnemy->addTerm(new Triangle("yes", 0.7, 1.0));
        // engine->addOutputVariable(attackEnemy);

        OutputVariable* attackTarget = new OutputVariable;
        attackTarget->setName("attackTarget");
        attackTarget->setRange(0.0, 1.0);
        attackTarget->setDefuzzifier(new Centroid(100));
        attackTarget->setDefaultValue(0.0);
        attackTarget->setLockPreviousValue(false);
        attackTarget->setAggregation(new AlgebraicSum);
        attackTarget->addTerm(new Triangle("no", 0.0, 0.3));
        attackTarget->addTerm(new Triangle("yes", 0.7, 1.0));
        engine->addOutputVariable(attackTarget);

        OutputVariable* collectMaterial = new OutputVariable;
        collectMaterial->setName("collectMaterial");
        collectMaterial->setRange(0.0, 1.0);
        collectMaterial->setDefuzzifier(new Centroid(100));
        collectMaterial->setDefaultValue(0.0);
        collectMaterial->setLockPreviousValue(false);
        collectMaterial->setAggregation(new AlgebraicSum);
        collectMaterial->addTerm(new Triangle("no", 0.0, 0.3));
        collectMaterial->addTerm(new Triangle("yes", 0.7, 1.0));
        engine->addOutputVariable(collectMaterial);

        // 规则块
        RuleBlock* ruleBlock = new RuleBlock;
        // 合取
        ruleBlock->setConjunction(new AlgebraicProduct());
        // 析取
        ruleBlock->setDisjunction(new AlgebraicSum());
        // 蕴含
        ruleBlock->setImplication(new AlgebraicProduct());
        // 激活方式
        ruleBlock->setActivation(new General());

        ruleBlock->addRule(Rule::parse("if distance2Material is near then collectMaterial is yes with 0.9", engine));
        ruleBlock->addRule(Rule::parse("if distance2Target is near then attackTarget is yes with 0.9", engine));
        ruleBlock->addRule(Rule::parse("if distance2Material is far and distance2Target is near then collectMaterial is no", engine));
        ruleBlock->addRule(Rule::parse("if distance2Material is near and distance2Target is far then attackTarget is no", engine));
        // ruleBlock->addRule(Rule::parse("if (distance2Material is near and distance2Target is far) then collectMaterial is yes", engine));
        // ruleBlock->addRule(Rule::parse("if (distance2Material is near and distance2Target is near) then attackTarget is yes", engine));
        // ruleBlock->addRule(Rule::parse("if (distance2Material is far and distance2Target is near) then attackTarget is yes", engine));

        // === 攻击敌人规则 ===
        // 基础防御规则：敌人很近时必须应对威胁
        // ruleBlock->addRule(Rule::parse("if distance2Enemy is near then attackEnemy is yes", engine));
        // // 主动攻击规则：敌人中等距离且其他目标都较远时主动攻击
        // ruleBlock->addRule(Rule::parse("if (distance2Enemy is medium and distance2Target is far and distance2Material is far) then attackEnemy is
        // yes", engine));
        // // 不攻击规则：敌人很远时不攻击
        // ruleBlock->addRule(Rule::parse("if distance2Enemy is far then attackEnemy is no", engine));
        // // 策略性规则：当有更好的选择时不攻击敌人
        // ruleBlock->addRule(Rule::parse("if (distance2Enemy is medium and distance2Target is near) then attackEnemy is no", engine));
        // ruleBlock->addRule(Rule::parse("if (distance2Enemy is medium and distance2Material is near) then attackEnemy is no", engine));

        // // === 攻击靶子规则 ===
        // // 最佳时机：靶子很近且敌人很远
        // ruleBlock->addRule(Rule::parse("if (distance2Target is near and distance2Enemy is far) then attackTarget is yes", engine));
        // // 较好时机：靶子很近且敌人中等距离
        // ruleBlock->addRule(Rule::parse("if (distance2Target is near and distance2Enemy is medium) then attackTarget is yes", engine));
        // // 一般时机：靶子中等距离且敌人很远
        // ruleBlock->addRule(Rule::parse("if (distance2Target is medium and distance2Enemy is far) then attackTarget is yes with 0.8", engine));
        // // 不攻击靶子：敌人很近时优先防御
        // ruleBlock->addRule(Rule::parse("if distance2Enemy is near then attackTarget is no", engine));
        // // 不攻击靶子：靶子很远时
        // ruleBlock->addRule(Rule::parse("if distance2Target is far then attackTarget is no", engine));

        // // === 收集物资规则 ===
        // // 最佳时机：物资很近且敌人很远
        // ruleBlock->addRule(Rule::parse("if (distance2Material is near and distance2Enemy is far) then collectMaterial is yes", engine));
        // // 较好时机：物资很近且敌人中等距离
        // ruleBlock->addRule(Rule::parse("if (distance2Material is near and distance2Enemy is medium) then collectMaterial is yes", engine));
        // // 一般时机：物资中等距离且敌人很远
        // ruleBlock->addRule(Rule::parse("if (distance2Material is medium and distance2Enemy is far) then collectMaterial is yes", engine));
        // // 不收集物资：敌人很近时优先防御
        // ruleBlock->addRule(Rule::parse("if distance2Enemy is near then collectMaterial is no", engine));
        // // 不收集物资：物资很远时
        // ruleBlock->addRule(Rule::parse("if distance2Material is far then collectMaterial is no", engine));
        // // 竞争规则：当靶子和物资都在中等距离时，优先物资
        // ruleBlock->addRule(Rule::parse("if (distance2Target is medium and distance2Material is medium and distance2Enemy is far) then
        // collectMaterial is yes", engine));
        // // 靶子中等和物资很近,收集物资
        // ruleBlock->addRule(Rule::parse("if (distance2Target is medium and distance2Material is near) then collectMaterial is yes
        // with 1.5",engine));

        //=== 复杂场景规则 ===
        // // 全近场景
        // ruleBlock->addRule(Rule::parse("if (distance2Target is near and distance2Material is near and distance2Enemy is near) then attackEnemy is
        // yes", engine)); ruleBlock->addRule(Rule::parse("if (distance2Target is near and distance2Material is near and distance2Enemy is near) then
        // attackTarget is no", engine)); ruleBlock->addRule(Rule::parse("if (distance2Target is near and distance2Material is near and distance2Enemy
        // is near) then collectMaterial is no", engine));

        // // 全中场景
        // ruleBlock->addRule(Rule::parse("if (distance2Target is medium and distance2Material is medium and distance2Enemy is medium) then
        // attackEnemy is no", engine)); ruleBlock->addRule(Rule::parse("if (distance2Target is medium and distance2Material is medium and
        // distance2Enemy is medium) then attackTarget is no", engine)); ruleBlock->addRule(Rule::parse("if (distance2Target is medium and
        // distance2Material is medium and distance2Enemy is medium) then collectMaterial is yes", engine));

        // // 全远场景
        // ruleBlock->addRule(Rule::parse("if (distance2Target is far and distance2Material is far and distance2Enemy is far) then attackEnemy is no",
        // engine)); ruleBlock->addRule(Rule::parse("if (distance2Target is far and distance2Material is far and distance2Enemy is far) then
        // attackTarget is no", engine)); ruleBlock->addRule(Rule::parse("if (distance2Target is far and distance2Material is far and distance2Enemy
        // is far) then collectMaterial is yes", engine));

        engine->addRuleBlock(ruleBlock);

        //==================================================================================================================================
        // 下面用于测试
        // distance2Enemy->setValue(msgCenter_ptr->distance2EnemyValue);       // 假设距离为6
        distance2Target->setValue(msgCenter_ptr->distance2TargetValue);
        distance2Material->setValue(msgCenter_ptr->distance2MaterialValue);

        // 推理
        engine->process();

        // 获取输出
        // double attackEnemyVal = attackEnemy->getValue();
        double attackTargetVal = attackTarget->getValue();
        double collectMaterialVal = collectMaterial->getValue();
        msgCenter_ptr->attackTargetVal = attackTargetVal;
        msgCenter_ptr->collectMaterialVal = collectMaterialVal;

        std::cout << "===============================================" << std::endl;
        // std::cout << FBLU("attackEnemy: ") << attackEnemyVal << std::endl;
        std::cout << FBLU("attackTarget: ") << attackTargetVal << std::endl;
        std::cout << FBLU("collectMaterial: ") << collectMaterialVal << std::endl;
        std::cout << "输入变量的隶属度" << std::endl;
        std::string distance2Target_near = distance2Target->fuzzify(msgCenter_ptr->distance2TargetValue);
        std::string distance2Material_near = distance2Material->fuzzify(msgCenter_ptr->distance2MaterialValue);
        // std::string distance2Enemy_near = distance2Enemy->fuzzify(msgCenter_ptr->distance2EnemyValue);
        std::cout << FYEL("distance2Target_near: ") << distance2Target_near << std::endl;
        std::cout << FYEL("distance2Material_near: ") << distance2Material_near << std::endl;
        // std::cout << FYEL("distance2Enemy_near: ") << distance2Enemy_near << std::endl;

        // if (attackEnemyVal >= attackTargetVal && attackEnemyVal >= collectMaterialVal)
        // {
        //     std::cout << FRED("最大值是 attackEnemyVal: ") << attackEnemyVal<< std::endl;
        // }
        // else if (attackTargetVal >= attackEnemyVal && attackTargetVal >= collectMaterialVal)
        // {
        //     std::cout << FRED("最大值是 attackTargetVal: ") << attackTargetVal << std::endl;
        // }
        // else
        // {
        //     std::cout << FRED("最大值是 collectMaterialVal: ") << collectMaterialVal << std::endl;
        // }
        if (attackTargetVal >= collectMaterialVal)
        {
            std::cout << FRED("最大值是 attackTargetVal: ") << attackTargetVal << std::endl;
        }
        else
        {
            std::cout << FRED("最大值是 collectMaterialVal: ") << collectMaterialVal << std::endl;
        }

        // 清理内存
        delete engine;

        return 0;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

class GetDistance2Target : public BT::SyncActionNode
{
public:
    GetDistance2Target(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}
    BT::NodeStatus tick() override
    {
        ros::spinOnce();
        getDistance2TargetValue();
        return BT::NodeStatus::SUCCESS;
    }

    double getDistance2TargetValue() const
    {
        double x_ = msgCenter_ptr->car_pose.pose.position.x;
        double y_ = msgCenter_ptr->car_pose.pose.position.y;
        double dx = x_ - 1.09;
        double dy = y_ - 2;

        msgCenter_ptr->distance2TargetValue = std::sqrt(dx * dx + dy * dy);
        std::cout << "与靶子的距离: " << msgCenter_ptr->distance2TargetValue << std::endl;
        return msgCenter_ptr->distance2TargetValue;
    }
    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

class GetDistance2Material : public BT::SyncActionNode
{
public:
    GetDistance2Material(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}
    BT::NodeStatus tick() override
    {
        ros::spinOnce();
        getDistance2MaterialValue();
        return BT::NodeStatus::SUCCESS;
    }
    double getDistance2MaterialValue() const
    {
        double x_ = msgCenter_ptr->car_pose.pose.position.x;
        double y_ = msgCenter_ptr->car_pose.pose.position.y;

        int goalIndex = msgCenter_ptr->params_server->getParameter<double>("goalIndex", 8);
        ; // 假设目标点索引为8
        double dx = x_ - msgCenter_ptr->goals[goalIndex].pos_x;
        double dy = y_ - msgCenter_ptr->goals[goalIndex].pos_y;

        msgCenter_ptr->distance2MaterialValue = std::sqrt(dx * dx + dy * dy);
        std::cout << "到物资的距离: " << msgCenter_ptr->distance2MaterialValue << std::endl;
        return msgCenter_ptr->distance2MaterialValue;
    }
    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

#include <actionlib/client/simple_action_client.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <behaviortree_cpp/bt_factory.h>
#include <cmath> // 包含 M_PI
#include <cstdlib>
#include <dz_bt/MsgCenter.hpp>
#include <dz_bt/goal.hpp>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <iostream>
#include <move_base_msgs/MoveBaseAction.h>
#include <ros/ros.h>
#include <std_msgs/UInt8.h>
#include <std_srvs/Empty.h>
#include <string>
#include <sys/types.h>
#include <tf/tf.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <unistd.h>

#define PI 3.1415926

// 停车并且提前开启识别数字和物资节点
class StartDetectionStop : public BT::SyncActionNode
{
public:
    StartDetectionStop(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}
    BT::NodeStatus tick() override
    {
        if (!msgCenter_ptr->is_detection_started)
        {
            // 创建并分离线程（后台运行）
            std::thread detectionThread(&StartDetectionStop::startDetectionThread, this);
            detectionThread.detach();
            msgCenter_ptr->is_detection_started = true;
        }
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
            // std::cout << "停车失败" << std::endl;
            return BT::NodeStatus::FAILURE;
        }
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

    // 启动识别数字和识别物资推理节点
    void startDetectionThread()
    {
        // 检查节点是否已经在运行
        if (system("rosnode list | grep -q rknn_pt_fifteen") == 0)
        {
            std::cout << "识别节点已经在运行，跳过启动" << std::endl;
            return;
        }

        std::string launch_cmd = "bash -c 'source /opt/ros/noetic/setup.bash; "
                                 "source /home/duzhong/dzacs/devel/setup.bash; "
                                 "roslaunch dzactuator dzrknnpt_material.launch &'";
        ros::Rate r(10);
        while (ros::ok())
        {
            if (isNear())
            {
                // 启动识别 launch 文件（后台运行）
                int ret = system(launch_cmd.c_str());
                if (ret != 0)
                {
                    std::cout << "物资识别节点启动失败" << std::endl;
                }
                else
                {
                    std::cout << "物资识别节点启动成功" << std::endl;
                    break;
                }
            }
            r.sleep();
        }
    }

    bool isNear()
    {
        ros::spinOnce();
        double x = msgCenter_ptr->car_pose.pose.pose.position.x;
        double y = msgCenter_ptr->car_pose.pose.pose.position.y;
        double distance = sqrt(pow(x - msgCenter_ptr->currentGoal.pos_x, 2) + pow(y - msgCenter_ptr->currentGoal.pos_y, 2));
        std::cout << "distance:" << distance << std::endl;
        double start_dist = msgCenter_ptr->params_server->getParameter<double>("start_dist", 1.0);
        if (distance < start_dist)
        {
            return true;
        }
        else
        {
            return false;
        }
    }

    bool isStop()
    {
        ros::spinOnce();
        double x = msgCenter_ptr->car_pose.pose.pose.position.x;
        double y = msgCenter_ptr->car_pose.pose.pose.position.y;
        double distance = sqrt(pow(x - msgCenter_ptr->currentGoal.pos_x, 2) + pow(y - msgCenter_ptr->currentGoal.pos_y, 2));
        // std::cout << "distance:" << distance << std::endl;
        if (distance < 0.15)
        {
            return true;
        }
        else
        {
            return false;
        }
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 启动识别数字和识别物资推理节点(弃用)
class StartDetectionNodes : public BT::SyncActionNode
{
public:
    StartDetectionNodes(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr), is_detection_started(false)
    {}

    BT::NodeStatus tick() override
    {
        // 仅在第一次调用时启动线程
        if (!is_detection_started)
        {
            // 创建并分离线程（后台运行）
            std::thread detectionThread(&StartDetectionNodes::startDetectionThread, this);
            detectionThread.detach();
            is_detection_started = true;
            std::cout << "识别节点启动线程已创建" << std::endl;
        }

        // 主流程无需等待线程完成，直接返回 SUCCESS
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
    std::atomic<bool> is_detection_started;

    // 线程执行的函数
    void startDetectionThread()
    {
        std::cout << "启动识别数字和识别物资推理节点（后台线程）..." << std::endl;

        // 检查节点是否已经在运行
        if (system("rosnode list | grep -q rknn_pt_fifteen") == 0)
        {
            std::cout << "识别节点已经在运行，跳过启动" << std::endl;
            return;
        }

        // 启动识别 launch 文件（后台运行）
        std::string launch_cmd = "bash -c 'source /opt/ros/noetic/setup.bash; "
                                 "source /home/duzhong/dzacs/devel/setup.bash; "
                                 "roslaunch dzactuator dzrknnpt_material.launch &'";
        if (isNear())
        {
            std::cout << "启动物资识别节点..." << std::endl;
            int ret = system(launch_cmd.c_str());
            if (ret != 0)
            {
                std::cout << "物资识别节点启动失败" << std::endl;
                return;
            }
        }
        std::cout << "识别节点启动成功" << std::endl;
        ros::Duration(1.0).sleep();
    }

    bool isNear()
    {
        ros::spinOnce();
        double x = msgCenter_ptr->car_pose.pose.pose.position.x;
        double y = msgCenter_ptr->car_pose.pose.pose.position.y;
        double distance = sqrt(pow(x - msgCenter_ptr->currentGoal.pos_x, 2) + pow(y - msgCenter_ptr->currentGoal.pos_y, 2));
        // std::cout << "distance:" << distance << std::endl;
        if (distance < 0.3)
        {
            return true;
        }
        else
        {
            return false;
        }
    }
};

// 停止识别数字和识别物资推理节点(弃用)
class StopDetectionNodes : public BT::SyncActionNode
{
public:
    StopDetectionNodes(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        // 创建并分离线程（后台运行）
        std::thread detectionThread(&StopDetectionNodes::StopDetectionThread, this);
        detectionThread.detach();
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

    void StopDetectionThread()
    {
        if (system("rosnode list | grep -q rknn_pt_fifteen") == 0)
        {
            int ret = system("rosnode kill /rknn_pt_fifteen");
            if (ret != 0)
            {
                std::cerr << "物资和数字节点无法关闭: " << ret << std::endl;
            }
            else
            {
                std::cout << "已停止物资和数字识别节点" << std::endl;
                msgCenter_ptr->is_detection_started = false;
                msgCenter_ptr->is_first_material = true;
                msgCenter_ptr->is_first_number = true;
            }
        }
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 启动识别灯光节点(弃用)
class StartLightNodes : public BT::SyncActionNode
{
public:
    StartLightNodes(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        if (!msgCenter_ptr->is_light_started)
        {
            // 创建并分离线程（后台运行）
            std::thread lightThread(&StartLightNodes::startLightThread, this);
            lightThread.detach();
            msgCenter_ptr->is_light_started = true;
            std::cout << "识别节点启动线程已创建" << std::endl;
        }

        // 主流程无需等待线程完成，直接返回 SUCCESS
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;

    // 线程执行的函数
    void startLightThread()
    {
        std::cout << "启动识别灯光节点（后台线程）..." << std::endl;

        // 检查节点是否已经在运行
        if (system("rosnode list | grep -q rknn_pt_fifteen") == 0)
        {
            std::cout << "识别节点已经在运行，跳过启动" << std::endl;
            return;
        }

        // 启动识别 launch 文件
        std::string launch_cmd = "bash -c 'source /opt/ros/noetic/setup.bash; "
                                 "source /home/duzhong/dzacs/devel/setup.bash; "
                                 "roslaunch dzactuator dzrknnpt_lightstart.launch &'";
        std::cout << "启动灯光识别节点..." << std::endl;
        int ret = system(launch_cmd.c_str());
        if (ret != 0)
        {
            std::cout << "灯光识别节点启动失败" << std::endl;
            return;
        }

        std::cout << "识别节点启动成功" << std::endl;
        ros::Duration(1.0).sleep();
    }
};

// 停止识别灯光推理节点(弃用)
class StopLightNodes : public BT::SyncActionNode
{
public:
    StopLightNodes(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        // 创建并分离线程（后台运行）
        std::thread lightThread(&StopLightNodes::StopLightThread, this);
        lightThread.detach();
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

    void StopLightThread()
    {
        if (system("rosnode list | grep -q rknn_pt_red") == 0 && msgCenter_ptr->is_detection_started == true)
        {
            int ret = system("rosnode kill /rknn_pt_red");
            if (ret != 0)
            {
                std::cerr << "灯光识别节点无法关闭: " << ret << std::endl;
            }
            else
            {
                std::cout << "已停止灯光识别节点" << std::endl;
                msgCenter_ptr->is_light_started = false;
            }
        }
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 检测是否看到敌人(根据车识别框置信度和面积)
class DetectEnemyVisibilitySTOP : public BT::SyncActionNode
{
public:
    DetectEnemyVisibilitySTOP(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    static BT::PortsList providedPorts()
    {
        return {};
    }

    void filter_car_best_results(std::vector<ai_msgs::Target>& targets)
    {
        std::sort(targets.begin(), targets.end(),
            [](const ai_msgs::Target& a, const ai_msgs::Target& b)
            {
                if (a.rois[0].confidence == b.rois[0].confidence)
                {
                    // 如果置信度相等就比较面积大小,面积大的优先级高
                    return a.rois[0].rect.height * a.rois[0].rect.width >= b.rois[0].rect.height * b.rois[0].rect.width;
                }
                return a.rois[0].confidence > b.rois[0].confidence;
            });

        targets.erase(std::remove_if(targets.begin(), targets.end(),
                          [this](const ai_msgs::Target& target)
                          {
                              return !(
                                  target.rois[0].confidence >= msgCenter_ptr->params_server->getParameter<double>("car_det_confidence_threthold", 0.9)
                                  && (target.rois[0].rect.width * target.rois[0].rect.height)
                                         >= msgCenter_ptr->params_server->getParameter<double>("car_det_area_threthold", 3000));
                          }),
            targets.end());
    }

    BT::NodeStatus tick() override
    {
        // 识别到敌人的标准是:1.车本体的识别结果达到要求 2.能识别到车上的靶子
        ros::spinOnce();
        msgCenter_ptr->classifyTargetsAndVehicles();
        if (!msgCenter_ptr->light_on_car.targets.empty())
        {
            // 拷贝一份(车的识别结果)
            this->car_copy = msgCenter_ptr->car_det.targets;
            filter_car_best_results(car_copy);
            if (!car_copy.empty())
            {
                std::cout << "DetectEnemyVisibilitySTOP***: 识别到敌人" << std::endl;
                return BT::NodeStatus::SUCCESS;
            }
            else
            {
                std::cout << "DetectEnemyVisibilitySTOP***: 置信度太低了" << std::endl;
                return BT::NodeStatus::FAILURE;
            }
        }
        else
        {
            std::cout << "DetectEnemyVisibilitySTOP***: 没有识别到灯光和靶子和车" << std::endl;
            return BT::NodeStatus::FAILURE;
        }
    }

private:
    MsgCenter* msgCenter_ptr;
    std::vector<ai_msgs::Target> car_copy;
};

// 检测是否看到敌人(根据车识别框置信度和面积)
class DetectEnemyVisibilityNew : public BT::SyncActionNode
{
public:
    DetectEnemyVisibility(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    static BT::PortsList providedPorts()
    {
        return {};
    }

    void filter_car_best_results(std::vector<ai_msgs::Target>& targets)
    {
        std::sort(targets.begin(), targets.end(),
            [](const ai_msgs::Target& a, const ai_msgs::Target& b)
            {
                if (a.rois[0].confidence == b.rois[0].confidence)
                {
                    // 如果置信度相等就比较面积大小,面积大的优先级高
                    return a.rois[0].rect.height * a.rois[0].rect.width >= b.rois[0].rect.height * b.rois[0].rect.width;
                }
                return a.rois[0].confidence > b.rois[0].confidence;
            });

        targets.erase(std::remove_if(targets.begin(), targets.end(),
                          [this](const ai_msgs::Target& target)
                          {
                              return !(
                                  target.rois[0].confidence >= msgCenter_ptr->params_server->getParameter<double>("car_det_confidence_threthold", 0.9)
                                  && (target.rois[0].rect.width * target.rois[0].rect.height)
                                         >= msgCenter_ptr->params_server->getParameter<double>("car_det_area_threthold", 3000));
                          }),
            targets.end());
    }

    BT::NodeStatus tick() override
    {
        // 识别到敌人的标准是:1.车本体的识别结果达到要求 2.能识别到车上的靶子
        ros::spinOnce();
        msgCenter_ptr->classifyTargetsAndVehicles();
        if (!msgCenter_ptr->light_on_car.targets.empty())
        {
            // 拷贝一份(车的识别结果)
            this->car_copy = msgCenter_ptr->car_det.targets;
            filter_car_best_results(car_copy);
            if (!car_copy.empty())
            {
                std::cout << "DetectEnemyVisibility: 识别到敌人" << std::endl;
                return BT::NodeStatus::SUCCESS;
            }
            else
            {
                std::cout << "DetectEnemyVisibility: 置信度太低了" << std::endl;
                return BT::NodeStatus::FAILURE;
            }
        }
        else
        {
            std::cout << "DetectEnemyVisibility: 没有识别到灯光和靶子和车" << std::endl;
            return BT::NodeStatus::FAILURE;
        }
    }

private:
    MsgCenter* msgCenter_ptr;
    std::vector<ai_msgs::Target> car_copy;
};

// 检测是否看到敌人(根据车识别框置信度和面积)
class DetectEnemyVisibility : public BT::SyncActionNode
{
public:
    DetectEnemyVisibility(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    static BT::PortsList providedPorts()
    {
        return {};
    }

    void filter_car_best_results(std::vector<ai_msgs::Target>& targets)
    {
        std::sort(targets.begin(), targets.end(),
            [](const ai_msgs::Target& a, const ai_msgs::Target& b)
            {
                if (a.rois[0].confidence == b.rois[0].confidence)
                {
                    // 如果置信度相等就比较面积大小,面积大的优先级高
                    return a.rois[0].rect.height * a.rois[0].rect.width >= b.rois[0].rect.height * b.rois[0].rect.width;
                }
                return a.rois[0].confidence > b.rois[0].confidence;
            });

        targets.erase(std::remove_if(targets.begin(), targets.end(),
                          [this](const ai_msgs::Target& target)
                          {
                              return !(
                                  target.rois[0].confidence >= msgCenter_ptr->params_server->getParameter<double>("car_det_confidence_threthold", 0.9)
                                  && (target.rois[0].rect.width * target.rois[0].rect.height)
                                         >= msgCenter_ptr->params_server->getParameter<double>("car_det_area_threthold", 3000));
                          }),
            targets.end());
    }

    BT::NodeStatus tick() override
    {
        // 识别到敌人的标准是:1.车本体的识别结果达到要求 2.能识别到车上的靶子
        ros::spinOnce();
        msgCenter_ptr->classifyTargetsAndVehicles();
        if (!msgCenter_ptr->light_on_car.targets.empty())
        {
            // 拷贝一份(车的识别结果)
            this->car_copy = msgCenter_ptr->car_det.targets;
            filter_car_best_results(car_copy);
            if (!car_copy.empty())
            {
                std::cout << "DetectEnemyVisibility: 识别到敌人" << std::endl;
                return BT::NodeStatus::SUCCESS;
            }
            else
            {
                std::cout << "DetectEnemyVisibility: 置信度太低了" << std::endl;
                return BT::NodeStatus::FAILURE;
            }
        }
        else
        {
            std::cout << "DetectEnemyVisibility: 没有识别到灯光和靶子和车" << std::endl;
            return BT::NodeStatus::FAILURE;
        }
    }

private:
    MsgCenter* msgCenter_ptr;
    std::vector<ai_msgs::Target> car_copy;
};

class EnemyStop : public BT::SyncActionNode
{
public:
    EnemyStop(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus tick() override
    {
        ros::spinOnce();
        // 计算小车当前位置和目标点的距离
        double distance = std::sqrt(std::pow(msgCenter_ptr->currentGoal.pos_x - msgCenter_ptr->car_pose.pose.pose.position.x, 2)
                                    + std::pow(msgCenter_ptr->currentGoal.pos_y - msgCenter_ptr->car_pose.pose.pose.position.y, 2));
        if (distance < msgCenter_ptr->params_server->getParameter<double>("enemy_distance_threshold", 0.4))
        {
            std::cout << "EnemyStop: 距离可以停车" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        else
        {
            std::cout << "EnemyStop: 距离不能停车" << std::endl;
            return BT::NodeStatus::FAILURE;
        }
    }

private:
    MsgCenter* msgCenter_ptr;
};

class EnemyStop1 : public BT::SyncActionNode
{
public:
    EnemyStop1(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus tick() override
    {
        ros::spinOnce();
        // 计算小车当前位置和目标点的距离
        double distance = msgCenter_ptr->distance2Enemy;
        if (distance < msgCenter_ptr->params_server->getParameter<double>("enemy_distance_threshold", 0.4))
        {
            std::cout << "EnemyStop1: " << distance << std::endl;
            std::cout << "EnemyStop1: 距离可以停车" << std::endl;
            geometry_msgs::Twist zero_twist;
            zero_twist.linear.x = 0;
            zero_twist.angular.z = 0;
            msgCenter_ptr->cmd_vel_pub.publish(zero_twist);
            return BT::NodeStatus::SUCCESS;
        }
        else
        {
            std::cout << "EnemyStop1: " << distance << std::endl;
            std::cout << "EnemyStop1: 距离不能停车" << std::endl;
            return BT::NodeStatus::FAILURE;
        }
    }

private:
    MsgCenter* msgCenter_ptr;
};

class EnemyStop2 : public BT::SyncActionNode
{
public:
    EnemyStop2(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus tick() override
    {
        ros::spinOnce();
        msgCenter_ptr->classifyTargetsAndVehicles();
        if (msgCenter_ptr->car_det.targets.empty())
        {
            std::cout << "EnemyStop2: 未发现敌人,直接停车" << std::endl;
            geometry_msgs::Twist zero_twist;
            zero_twist.linear.x = 0;
            zero_twist.angular.z = 0;
            msgCenter_ptr->cmd_vel_pub.publish(zero_twist);
            return BT::NodeStatus::SUCCESS;
        }
        else
        {
            std::cout << "EnemyStop2: 有敌人,不要停车" << std::endl;
            return BT::NodeStatus::FAILURE;
        }
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 将当前目标点设置为敌人位置
class SendGoalPointEnemy : public BT::SyncActionNode
{
public:
    SendGoalPointEnemy(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus tick() override
    {
        ros::spinOnce();
        // 将当前目标点设置为敌人位置
        std::cout << "敌人位置: x = " << msgCenter_ptr->enemy_pose_map.pose.position.x << " y = " << msgCenter_ptr->enemy_pose_map.pose.position.y
                  << std::endl;
        geometry_msgs::PoseStamped goal_pose = pickSafeGoal();
        msgCenter_ptr->currentGoal = Position(goal_pose);
        move_base_msgs::MoveBaseGoal move_base_goal;
        move_base_goal.target_pose = goal_pose; // 将 PoseStamped 赋值给 MoveBaseGoal 的字段
        // 发送目标
        msgCenter_ptr->ac_send_goal_ptr->sendGoal(move_base_goal);
        return BT::NodeStatus::FAILURE;
    }

    // 获取代价值确定该点是不是障碍物
    int getCostAtWorldCoords(double wx, double wy)
    {
        if (!msgCenter_ptr->global_costmap)
        {
            std::cerr << "代价地图未初始化" << std::endl;
            return -1;
        }
        costmap_2d::Costmap2D* costmap = msgCenter_ptr->global_costmap->getCostmap();
        if (!costmap)
        {
            std::cerr << "无法获取代价地图指针" << std::endl;
            return -1;
        }

        unsigned int mx, my;
        if (costmap->worldToMap(wx, wy, mx, my))
        {
            // 获取代价值
            unsigned int cost = costmap->getCost(mx, my);
            std::cout << "Cost at (" << wx << ", " << wy << "): " << static_cast<int>(cost) << std::endl;
            return static_cast<int>(cost);
        }
        else
        {
            // 坐标超出代价地图范围
            std::cout << "超出代价地图范围" << std::endl;
            return -1;
        }
    }
    // 取到目标点
    geometry_msgs::PoseStamped pickSafeGoal()
    {
        // 等待action服务器启动
        msgCenter_ptr->ac_send_goal_ptr->waitForServer(); // 等待服务器启动
        double safeRadius = msgCenter_ptr->params_server->getParameter<double>("enemy_safe_radius", 0.5);
        int N = msgCenter_ptr->params_server->getParameter<double>("enemy_safe_N", 40);
        geometry_msgs::PoseStamped goal;
        goal.header.frame_id = "map";
        goal.header.stamp = ros::Time::now();
        bool found_goal = false;
        for (int i = 0; i < N; ++i)
        {
            double theta = 2 * M_PI * i / N;
            double gx = msgCenter_ptr->enemy_pose_map.pose.position.x + safeRadius * cos(theta);
            double gy = msgCenter_ptr->enemy_pose_map.pose.position.y + safeRadius * sin(theta);
            int cost = getCostAtWorldCoords(gx, gy);
            if (cost < 100)
            {
                goal.pose.position.x = gx;
                goal.pose.position.y = gy;
                goal.pose.orientation.w = 1.0;
                found_goal = true;
                break;
                // // 计算与敌方车辆的距离
                // double dist_enemy_x = msgCenter_ptr->car_pose.pose.pose.position.x - msgCenter_ptr->enemy_pose_map.pose.position.x;
                // double dist_enemy_y = msgCenter_ptr->car_pose.pose.pose.position.y - msgCenter_ptr->enemy_pose_map.pose.position.y;
                // double dist2enemy = std::sqrt(dist_enemy_x * dist_enemy_x + dist_enemy_y * dist_enemy_y);
                // // 计算与目标点（goal）的距离
                // double dist_goal_x = msgCenter_ptr->car_pose.pose.pose.position.x - gx;
                // double dist_goal_y = msgCenter_ptr->car_pose.pose.pose.position.y - gy;
                // double dist2goal = std::sqrt(dist_goal_x * dist_goal_x + dist_goal_y * dist_goal_y);
                // if(dist2enemy >= dist2goal)
                // {
                //     goal.pose.position.x = gx;
                //     goal.pose.position.y = gy;
                //     goal.pose.orientation.w = 1.0;
                //     found_goal = true;
                //     break;
                // }
            }
        }
        if (!found_goal)
        {
            // 如果圆上全被占，退而求其次：直接返回自身坐标
            std::cerr << "没有可用的追击点" << std::endl;
            goal.pose.position.x = msgCenter_ptr->car_pose.pose.pose.position.x;
            goal.pose.position.y = msgCenter_ptr->car_pose.pose.pose.position.y;
            goal.pose.orientation.w = 1.0;
        }
        return goal;
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 保存现在的目标点
class SaveCurrentGoalPoint : public BT::SyncActionNode
{
public:
    SaveCurrentGoalPoint(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        msgCenter_ptr->lastGoal = msgCenter_ptr->currentGoal;
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 恢复上一个目标点
class RecoverGoalPoint : public BT::SyncActionNode
{
public:
    RecoverGoalPoint(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        msgCenter_ptr->currentGoal = msgCenter_ptr->lastGoal;
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 检测敌人(弃用但不删)
class EnemyDetection : public BT::SyncActionNode
{
public:
    EnemyDetection(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    // 检测是否识别到敌方靶子,如果识别到了,并且面积达到阈值,就返回true
    bool identify(double area_threshold)
    {
        ros::spinOnce();
        msgCenter_ptr->classifyTargetsAndVehicles();
        // 复制一份拷贝，防止被修改
        std::vector<ai_msgs::Target> targets = msgCenter_ptr->light_on_car.targets;
        // 对识别结果根据置信度来排序,从大到小
        std::sort(targets.begin(), targets.end(),
            [](const ai_msgs::Target& a, const ai_msgs::Target& b)
            {
                if (a.rois[0].confidence == b.rois[0].confidence)
                {
                    // 如果置信度相等就比较面积大小,面积大的优先级高
                    return a.rois[0].rect.height * a.rois[0].rect.width >= b.rois[0].rect.height * b.rois[0].rect.width;
                }
                return a.rois[0].confidence > b.rois[0].confidence;
            });
        // debug
        std::cout << FGRN("调试信息") << std::endl;
        std::cout << "识别结果:" << std::endl;
        for (auto& item : targets)
        {
            std::cout << "类别:" << item.rois[0].type << " 置信度:" << item.rois[0].confidence << " 宽:" << item.rois[0].rect.width
                      << " 高:" << item.rois[0].rect.height << std::endl;
        }
        std::cout << FCYN("=============================") << std::endl;
        std::cout << " 最终结果为" << targets.begin()->rois[0].type << std::endl;

        if (targets.begin()->rois[0].rect.height * targets.begin()->rois[0].rect.width >= area_threshold
            && targets.begin()->rois[0].confidence >= 0.6)
        {
            std::cout << "识别到敌人" << std::endl;
            return true;
        }
        else
        {
            std::cout << "未识别到敌人" << std::endl;
            return false;
        }
    }

    BT::NodeStatus tick() override
    {
        ros::Duration(0.1).sleep();
        ros::spinOnce();
        static double area_threshold = 300;
        if (!msgCenter_ptr->light_and_car_det.targets.empty())
        {
            if (identify(area_threshold))
            {
                std::cout << FRED("识别到敌人") << std::endl;
                return BT::NodeStatus::FAILURE;
            }
            else
            {
                std::cout << "未识别到敌人" << std::endl;
                return BT::NodeStatus::FAILURE;
            }
        }
        else
        {
            std::cout << "未识别" << std::endl;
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

class Shot_PtzControl : public BT::SyncActionNode
{
public:
    Shot_PtzControl(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        geometry_msgs::Twist twist;
        for (int i = 0; i < 10; i++)
        {
            // ros::spinOnce();
            // 设置Twist消息的线速度和角速度
            twist.linear.x = 2047; // 线速度x方向
            twist.linear.y = 1900; // 线速度y方向
            msgCenter_ptr->degree_pub.publish(twist);
            std::cout << "控制摄像头朝上" << std::endl;
            ros::Duration(0.1).sleep();
        }
        return BT::NodeStatus::SUCCESS;
    }
    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 该节点是为了解决amcl动态层漂移
class SendSafeGoal : public BT::SyncActionNode
{
public:
    SendSafeGoal(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        ros::spinOnce();
        int cost = getCostAtWorldCoords(msgCenter_ptr->currentGoal.pos_x, msgCenter_ptr->currentGoal.pos_y);
        if (cost >= 50)
        {
            changeSafeGoal(); // 发布安全目标
            std::cout << "正在恢复中..." << std::endl;
            return BT::NodeStatus::FAILURE;
        }
        else
        {
            sendGoalPoint(msgCenter_ptr->currentGoal.pos_x, msgCenter_ptr->currentGoal.pos_y, msgCenter_ptr->currentGoal.yaw);
            return BT::NodeStatus::FAILURE;
        }

        // 总是返回失败
        return BT::NodeStatus::FAILURE;
    }
    void changeSafeGoal()
    {
        // ros::spinOnce();
        double safeRadius = 0.15; // 安全半径
        int N = 36;               // 搜索点数

        geometry_msgs::PoseWithCovarianceStamped initial_pose;
        initial_pose.header.frame_id = "map";
        initial_pose.header.stamp = ros::Time::now();

        // 使用当前目标点作为基础
        initial_pose.pose.pose.position.x = msgCenter_ptr->currentGoal.pos_x;
        initial_pose.pose.pose.position.y = msgCenter_ptr->currentGoal.pos_y;

        bool found_safe_pose = false;
        double current_x = msgCenter_ptr->currentGoal.pos_x;
        double current_y = msgCenter_ptr->currentGoal.pos_y;

        // 尝试在安全半径内找到无障碍位置
        for (int i = 0; i < N; ++i)
        {
            double theta = 2 * M_PI * i / N;
            double px = current_x + safeRadius * cos(theta);
            double py = current_y + safeRadius * sin(theta);

            int cost = getCostAtWorldCoords(px, py);
            if (cost < 50)
            { // 假设50一定不是障碍物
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
                std::cout << "当前位置安全，使用当前位置作为目标点" << std::endl;
            }
            else
            {
                // 如果当前位置也不安全，尝试随机偏移
                std::cout << "未找到安全目标！尝试随机偏移" << std::endl;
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
        msgCenter_ptr->currentGoal.pos_x = initial_pose.pose.pose.position.x;
        msgCenter_ptr->currentGoal.pos_y = initial_pose.pose.pose.position.y;
        // 发布消息
        sendGoalPoint(msgCenter_ptr->currentGoal.pos_x, msgCenter_ptr->currentGoal.pos_y, msgCenter_ptr->currentGoal.yaw);
        std::cout << "发送目标点成功" << std::endl;
        std::cout << "当前目标点为：" << msgCenter_ptr->currentGoal.pos_x << " " << msgCenter_ptr->currentGoal.pos_y << " "
                  << msgCenter_ptr->currentGoal.yaw << std::endl;
        std::cout << "发布安全初始位姿: (" << initial_pose.pose.pose.position.x << ", " << initial_pose.pose.pose.position.y << ")" << std::endl;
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
        int cost = msgCenter_ptr->cost_data_ptr->at(index);

        std::cout << "Cost at (" << wx << ", " << wy << "): " << cost << std::endl;
        return cost;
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
                    msgCenter_ptr->degree_pub.publish(msg);
                    ros::Duration(0.5).sleep();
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
                    msgCenter_ptr->degree_pub.publish(msg);
                    ros::Duration(0.5).sleep();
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
                // std::cout << "没检测到敌人,等待中..." << std::endl;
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
    double timeout = 1;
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

class TestMovingTargetShot : public BT::SyncActionNode
{
public:
    TestMovingTargetShot(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr), targets(std::vector<ai_msgs::Target>{}), last_shot_count(0), timeout(1.5)
    {
        // 记录之前的PID参数(初始化)
        prev_p = msgCenter_ptr->params_server->getParameter<double>("kp", 1.0);                         // 稳定的比例增益
        prev_i = msgCenter_ptr->params_server->getParameter<double>("ki", 0);                           // 更低的积分增益
        prev_d = msgCenter_ptr->params_server->getParameter<double>("kd", 0);                           // 减小的微分增益
        prev_max_speed = msgCenter_ptr->params_server->getParameter<double>("max_speed", 3000);         // 最大速度限制
        prev_sampling_time = msgCenter_ptr->params_server->getParameter<double>("sampling_time", 0.01); // 采样时间 (10Hz)
    }

    double ptzPidControl(int target_pose, int current_pose)
    {
        // 静态变量用于存储 PID 状态
        static double prev_error = 0.0;
        static double integral = 0.0;
        static double filtered_derivative = 0.0;

        double kp = msgCenter_ptr->params_server->getParameter<double>("kp", 1.0);                        // 稳定的比例增益
        double ki = msgCenter_ptr->params_server->getParameter<double>("ki", 0.01);                       // 更低的积分增益
        double kd = msgCenter_ptr->params_server->getParameter<double>("kd", 0.03);                       // 减小的微分增益
        double max_speed = msgCenter_ptr->params_server->getParameter<double>("max_speed", 3700);         // 最大速度限制
        double sampling_time = msgCenter_ptr->params_server->getParameter<double>("sampling_time", 0.01); // 采样时间 (10Hz)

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

    BT::NodeStatus tick() override
    {
        std::cout << "最大射击次数:" << msgCenter_ptr->max_shot_target_times << std::endl;
        ros::Duration(1.0).sleep();
        ros::Time start_time = ros::Time::now();
        ros::Rate rate(30);
        const ros::Duration shot_interval(0.5); // 激光发射间隔1秒
        while (ros::ok())
        {
            ros::spinOnce();
            if (msgCenter_ptr->classifyTargetsAndVehicles())
            {
                int width = 640;
                int height = 480;
                // 拷贝
                this->targets = msgCenter_ptr->light_on_move.targets;
                // 对识别结果根据置信度来排序,从大到小
                std::sort(targets.begin(), targets.end(),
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
                targets.erase(std::remove_if(targets.begin(), targets.end(),
                                  [this](const ai_msgs::Target& target)
                                  {
                                      return !(
                                          target.rois[0].confidence >= msgCenter_ptr->params_server->getParameter<double>("confidence_threthold", 0.9)
                                          && (target.rois[0].rect.width * target.rois[0].rect.height)
                                                 >= msgCenter_ptr->params_server->getParameter<double>("area_threthold", 1000));
                                  }),
                    targets.end());

                if (!this->targets.empty())
                {
                    // 更新等待时间
                    start_time = ros::Time::now();
                    // 计算偏差
                    double box_center_x = targets.begin()->rois[0].rect.x_offset + targets.begin()->rois[0].rect.width / 2;
                    double box_center_y = targets.begin()->rois[0].rect.y_offset + targets.begin()->rois[0].rect.height / 2;
                    double displace_coefficientdouble = msgCenter_ptr->params_server->getParameter<double>("displace_coefficientdouble", 1.1);
                    int error_laser_camera = msgCenter_ptr->params_server->getParameter<int>("error_laser_camera", 10);
                    msgCenter_ptr->offset_center_x = box_center_x - width / 2;
                    msgCenter_ptr->offset_center_y = box_center_y - height / 2 + error_laser_camera;
                    target_ptz_pos.linear.x = msgCenter_ptr->ptz_pos.linear.x + displace_coefficientdouble * msgCenter_ptr->offset_center_x;
                    double pitch_y = msgCenter_ptr->ptz_pos.linear.y + msgCenter_ptr->offset_center_y;
                    target_ptz_pos.linear.y = pitch_y < 2047.0 ? 2047.0 : pitch_y;
                    target_ptz_pos.angular.x = ptzPidControl(target_ptz_pos.linear.x, msgCenter_ptr->ptz_pos.linear.x);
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

                        if (msgCenter_ptr->hit_and_hp.data[4] == 0)
                        {
                            std::cout << "燃尽了" << std::endl;
                            rate.sleep();
                            return BT::NodeStatus::SUCCESS;
                        }
                        // int max_target_shot_times = msgCenter_ptr->params_server->getParameter<int>("max_target_shot_times", 5);
                        if (msgCenter_ptr->target_shot_times >= msgCenter_ptr->max_shot_target_times)
                        {
                            std::cout << "msgCenter_ptr->target_shot_times: " << msgCenter_ptr->target_shot_times << std::endl;
                            std::cout << "射击次数够了,正在退出..." << std::endl;
                            msgCenter_ptr->target_shot_times = 0;
                            rate.sleep();
                            return BT::NodeStatus::SUCCESS;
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
                        std::cout << "超时,没检测到移动靶" << std::endl;
                        return BT::NodeStatus::SUCCESS;
                    }
                    std::cout << "没检测到移动靶,只检测到了no_loight,等待中..." << std::endl;
                    rate.sleep();
                    continue;
                }
            }
            else
            {
                // 未检测到目标,判断是否超时
                if ((ros::Time::now() - start_time).toSec() > timeout)
                {
                    std::cout << "超时,没检测到移动靶" << std::endl;
                    return BT::NodeStatus::SUCCESS;
                }
                // std::cout << "没检测到移动靶,等待中..." << std::endl;
                rate.sleep();
                continue;
            }
        }
    }
    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
    geometry_msgs::Twist target_ptz_pos;

    // 已经被排序的目标
    std::vector<ai_msgs::Target> targets;

    int last_shot_count;
    int current_shot_count;

    // 超时时间
    double timeout;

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
#endif
