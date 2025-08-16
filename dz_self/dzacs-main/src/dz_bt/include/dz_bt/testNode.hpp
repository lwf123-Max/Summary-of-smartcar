#ifndef TESTNODE_HPP
#define TESTNODE_HPP
#include <ai_msgs/PerceptionTargets.h>
#include <algorithm>
#include <behaviortree_cpp/behavior_tree.h>
#include <behaviortree_cpp/bt_factory.h>
#include <dz_bt/MsgCenter.hpp>
#include <dz_bt/goal.hpp>
#include <dz_bt/utils.hpp>
#include <geometry_msgs/Twist.h>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <ros/ros.h>
#include <sensor_msgs/RegionOfInterest.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <shared_mutex>

class TestLightDet : public BT::SyncActionNode
{
public:
    TestLightDet(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        ros::Duration(0.5).sleep();
        ros::spinOnce();
        msgCenter_ptr->classifyTargetsAndVehicles();
        std::cout << "============================" << std::endl;
        std::cout << "车上的灯光:" << std::endl;
        for (auto&& it : msgCenter_ptr->light_on_car.targets)
        {
            std::cout << "confidence: " << it.rois[0].confidence << " x: " << it.rois[0].rect.x_offset << " y: " << it.rois[0].rect.y_offset
                      << " width: " << it.rois[0].rect.width << " height: " << it.rois[0].rect.height << std::endl;
        }
        std::cout << std::endl;
        std::cout << "靶子的灯光:" << std::endl;
        for (auto&& it : msgCenter_ptr->light_on_move.targets)
        {
            std::cout << "confidence: " << it.rois[0].confidence << " x: " << it.rois[0].rect.x_offset << " y: " << it.rois[0].rect.y_offset
                      << " width: " << it.rois[0].rect.width << " height: " << it.rois[0].rect.height << std::endl;
        }
        std::cout << std::endl;
        std::cout << "小车:" << std::endl;
        for (auto&& it : msgCenter_ptr->car_det.targets)
        {
            std::cout << "confidence: " << it.rois[0].confidence << " x: " << it.rois[0].rect.x_offset << " y: " << it.rois[0].rect.y_offset
                      << " width: " << it.rois[0].rect.width << " height: " << it.rois[0].rect.height << std::endl;
        }
        std::cout << std::endl;
        std::cout << "所有的灯光:" << std::endl;
        for (auto&& it : msgCenter_ptr->light_det.targets)
        {
            std::cout << "confidence: " << it.rois[0].confidence << " x: " << it.rois[0].rect.x_offset << " y: " << it.rois[0].rect.y_offset
                      << " width: " << it.rois[0].rect.width << " height: " << it.rois[0].rect.height << std::endl;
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

class MaterialNumber : public BT::SyncActionNode
{
public:
    MaterialNumber(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        ros::Duration(0.5).sleep();
        ros::spinOnce();
        msgCenter_ptr->classifyFifteenAndNumbers();
        std::cout << "============================" << std::endl;
        std::cout << "物资:" << std::endl;
        for (auto&& it : msgCenter_ptr->materials_det.targets)
        {
            std::cout << "type: " << it.rois[0].type << " confidence: " << it.rois[0].confidence << " x: " << it.rois[0].rect.x_offset
                      << " y: " << it.rois[0].rect.y_offset << " width: " << it.rois[0].rect.width << " height: " << it.rois[0].rect.height
                      << std::endl;
        }
        std::cout << std::endl;
        std::cout << "数字:" << std::endl;
        for (auto&& it : msgCenter_ptr->numbers_det.targets)
        {
            std::cout << "type: " << it.rois[0].type << "confidence: " << it.rois[0].confidence << " x: " << it.rois[0].rect.x_offset
                      << " y: " << it.rois[0].rect.y_offset << " width: " << it.rois[0].rect.width << " height: " << it.rois[0].rect.height
                      << std::endl;
        }
        std::cout << std::endl;
        std::cout << "============================" << std::endl;

        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

class WhileTrue : public BT::SyncActionNode
{
public:
    WhileTrue(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        while(ros::ok())
        {
            ros::Duration(0.5).sleep();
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

// class testStrategy : public BT::SyncActionNode
// {
// public:
//     testStrategy(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
//         : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr), count1(0), count2(0), count3(0), count4(0), last_shot_count(0),
//           diff_shot(0), lastAttackedTime(ros::Time::now())
//     {
//         // 记录之前的PID参数(初始化)
//         prev_p = msgCenter_ptr->params_server->getParameter<double>("eKp", 10.0);                         // 稳定的比例增益
//         prev_i = msgCenter_ptr->params_server->getParameter<double>("eKi", 0.01);                         // 更低的积分增益
//         prev_d = msgCenter_ptr->params_server->getParameter<double>("eKd", 0.03);                         // 减小的微分增益
//         prev_max_speed = msgCenter_ptr->params_server->getParameter<double>("e_max_speed", 3700);         // 最大速度限制
//         prev_sampling_time = msgCenter_ptr->params_server->getParameter<double>("e_sampling_time", 0.01); // 采样时间 (10Hz)

//         // 初始化卡尔曼滤波器
//         kalmanTracker = KalmanBoxTracker(msgCenter_ptr);
//         pidController_x = PIDController_(prev_p, prev_i, prev_d);
//         pidController_y = PIDController_(prev_p * 0.6, prev_i * 0.6, prev_d * 0.6);
//         number_map = {{"1", {3071, 2047}}, {"2", {1024, 2047}}, {"3", {2047, 2047}}, {"4", {0, 2047}}}; // 0x01右方,0x02左方，0x03前方，0x04后方
//     }

//     static BT::PortsList providedPorts()
//     {
//         return {};
//     }

//     BT::NodeStatus tick() override
//     {
//         static bool is_first_time = true;
//         if (is_first_time)
//         {
//             static std::thread ptzRotationThread(std::bind(&testStrategy::ptzRotation, this));
//             // 将线程分离，使其在后台独立运行
//             ptzRotationThread.detach();
//             is_first_time = false;
//             std::cout << "线程已创建" << std::endl;
//         }
//         return BT::NodeStatus::SUCCESS;
//     }

//     void ptzRotation()
//     {
//         // // 若为纯写入：不要shared_lock ，用lock_guard<mutex>;若为纯读取无需加锁
//         // {
//         //     std::shared_lock<std::shared_mutex> lck(msgCenter_ptr->isStartTimer_mtx); // 读锁
//         //     if(msgCenter_ptr->isStartTimer) {
//         //         msgCenter_ptr->global_start_time = ros::Time::now();
//         //         std::cout << "开始计时！" << std::endl;
//         //         msgCenter_ptr->isStartTimer = false;
//         //     }
//         // }
//         // 改为当odom数据x不为0时，开始计时
//         ros::Rate rate(20); // 提高控制频率至20Hz实现平滑移动
//         // 全局常量定义
//         const double PAN_RANGE = 4096.0;           // 云台角度范围
//         const double HALF_RANGE = PAN_RANGE / 2.0; // 半圈大小

//         const double RAD_TO_PAN_FACTOR = 2048.0 / M_PI; // 改进的转换系数，每弧度对应2048个编码单位
//         int direction = -1;
//         const double MAX_SPEED = 800;
//         // 全局变量
//         double last_yaw = 2047.0;               // 初始位置设为车头方向
//         ros::Time last_time = ros::Time::now(); // 时间跟踪

//         while (ros::ok())
//         {
//             msgCenter_ptr->ptz_queue.callAvailable();
//             ros::Time current_time = ros::Time::now();
//             double dt = (current_time - last_time).toSec(); // 计算时间差
//             last_time = current_time;
//             rate.sleep();
//             if (msgCenter_ptr->isAutoInspectSiteEnabled)
//             {
//                 if(msgCenter_ptr->completedCollect2Inspect)
//                 {
//                     double current_x = msgCenter_ptr->car_pose_ptz.pose.pose.position.x;
//                     double current_y = msgCenter_ptr->car_pose_ptz.pose.pose.position.y;
//                     double robot_yaw = tf::getYaw(msgCenter_ptr->car_pose_ptz.pose.pose.orientation);
//                     if (((robot_yaw < 2.0 && robot_yaw > 1.0) && (current_x < -0.2)) || ((robot_yaw < -1.0 && robot_yaw > -2.0) && (current_x > 2.5))
//                         || ((robot_yaw < -2.0 && robot_yaw > 2.0) && (current_y < 0.2))
//                         || ((robot_yaw < 1.0 && robot_yaw > -1.0) && (current_y > 4.1)))
//                     {
//                         double step = MAX_SPEED * dt * direction;
//                         last_yaw += step;

//                         // 检查边界并反转方向
//                         if (last_yaw <= 2047)
//                         {
//                             last_yaw = 2047;
//                             direction = 1; // 到达2047后向右旋转
//                         }
//                         else if (last_yaw >= 4000)
//                         {
//                             last_yaw = 4000;
//                             direction = -1; // 到达4000后向左旋转
//                         }
//                         target_ptz_pos.linear.x = last_yaw;
//                         target_ptz_pos.linear.y = 2047;       // 保持水平视角
//                         target_ptz_pos.angular.x = MAX_SPEED; // 固定速度1500
//                         msgCenter_ptr->degree_pub_ptz.publish(target_ptz_pos);
//                     }
//                     else if (current_x < 2.5 && current_x > -0.2 && current_y < 4.1 && current_y > 2.1)
//                     {
//                         double step = 1100 * dt * direction;
//                         last_yaw += step;

//                         // 检查边界并反转方向
//                         if (last_yaw <= 0)
//                         {
//                             last_yaw = 0;
//                             direction = 1; // 到达0后向右旋转
//                         }
//                         else if (last_yaw >= 4096)
//                         {
//                             last_yaw = 4096;
//                             direction = -1; // 到达4096后向左旋转
//                         }
//                         target_ptz_pos.linear.x = last_yaw;
//                         target_ptz_pos.linear.y = 2150;
//                         target_ptz_pos.angular.x = 1000;
//                         msgCenter_ptr->degree_pub_ptz.publish(target_ptz_pos);
//                     }
//                     else if (current_x < 2.5 && current_x > -0.2 && current_y < 1.8 && current_y > 0.2)
//                     {
//                         double step = 1100 * dt * direction;
//                         last_yaw += step;

//                         // 检查边界并反转方向
//                         if (last_yaw <= 0)
//                         {
//                             last_yaw = 0;
//                             direction = 1; // 到达0后向右旋转
//                         }
//                         else if (last_yaw >= 4096)
//                         {
//                             last_yaw = 4096;
//                             direction = -1; // 到达4096后向左旋转
//                         }
//                         target_ptz_pos.linear.x = last_yaw;
//                         target_ptz_pos.linear.y = 2100;
//                         target_ptz_pos.angular.x = 1100;
//                         msgCenter_ptr->degree_pub_ptz.publish(target_ptz_pos);
//                     }
//                     else
//                     {
//                         double step = MAX_SPEED * dt * direction;
//                         last_yaw += step;

//                         // 检查边界并反转方向
//                         if (last_yaw <= 0)
//                         {
//                             last_yaw = 0;
//                             direction = 1; // 到达0后向右旋转
//                         }
//                         else if (last_yaw >= 2047)
//                         {
//                             last_yaw = 2047;
//                             direction = -1; // 到达2047后向左旋转
//                         }
//                         target_ptz_pos.linear.x = last_yaw;
//                         target_ptz_pos.linear.y = 2100;       // 保持水平视角
//                         target_ptz_pos.angular.x = MAX_SPEED; // 固定速度1000
//                         msgCenter_ptr->degree_pub_ptz.publish(target_ptz_pos);
//                     }
//                 }
//                 findAndFireAtEnemy();
//             }
//         }
//     }

//     void detectBeingAttacked()
//     {
//         int data = msgCenter_ptr->hit_and_hp_ptz.data[2];
//         switch (data)
//         {
//         case 1:
//             count1++;
//             break;
//         case 2:
//             count2++;
//             break;
//         case 3:
//             count3++;
//             break;
//         case 4:
//             count4++;
//             break;
//         default:
//             break;
//         }
//         // 添加新元素到队列
//         hitQueue.push(data);
//         if (hitQueue.size() == this->msgCenter_ptr->params_server->getParameter<int>("size", 50))
//         {
//             if (count1 || count2 || count3 || count4)
//             {
//                 geometry_msgs::Twist twist;
//                 twist.angular.x = 3000;
//                 twist.angular.y = 3000;
//                 int maxCount = std::max({count1, count2, count3, count4});
//                 if (maxCount == count1)
//                 {
//                     std::cout << "右方被攻击" << count1 << std::endl;
//                     auto it = this->number_map.find(std::to_string(1));
//                     twist.linear.x = it->second[0];
//                     twist.linear.y = it->second[1];
//                     msgCenter_ptr->degree_pub_ptz.publish(twist);
//                     ros::Duration(0.2).sleep();
//                 }
//                 else if (maxCount == count2)
//                 {
//                     std::cout << "左方被攻击" << count2 << std::endl;
//                     auto it = this->number_map.find(std::to_string(2));
//                     twist.linear.x = it->second[0];
//                     twist.linear.y = it->second[1];
//                     msgCenter_ptr->degree_pub_ptz.publish(twist);
//                     ros::Duration(0.2).sleep();
//                 }
//                 else if (maxCount == count3)
//                 {
//                     std::cout << "前方被攻击" << count3 << std::endl;
//                     auto it = this->number_map.find(std::to_string(3));
//                     twist.linear.x = it->second[0];
//                     twist.linear.y = it->second[1];
//                     msgCenter_ptr->degree_pub_ptz.publish(twist);
//                     ros::Duration(0.2).sleep();
//                 }
//                 else if (maxCount == count4)
//                 {
//                     std::cout << "后方被攻击" << count4 << std::endl;
//                     auto it = this->number_map.find(std::to_string(4));
//                     twist.linear.x = it->second[0];
//                     twist.linear.y = it->second[1];
//                     msgCenter_ptr->degree_pub_ptz.publish(twist);
//                     ros::Duration(0.2).sleep();
//                 }
//                 // 保存当前位置作为摆动中心点
//                 swingCenterYaw = twist.linear.x;
//                 swingCenterPitch = twist.linear.y;
//                 swingState = PREPARE_SWING;
//                 swingCount = 0;
//             }

//             // 清空队列，重置统计值
//             while (!hitQueue.empty())
//             {
//                 hitQueue.pop();
//             }
//             count1 = 0;
//             count2 = 0;
//             count3 = 0;
//             count4 = 0;
//         }
//     }

//     void findAndFireAtEnemy()
//     {
//         ros::Rate rate(25);
//         double shootIntervalT = msgCenter_ptr->params_server->getParameter<double>("shootIntervalT", 0.7);
//         ros::Duration shot_interval(shootIntervalT); // 激光发射间隔1秒
//         ros::Time start_time = ros::Time::now();
//         while (ros::ok())
//         {
//             msgCenter_ptr->ptz_queue.callAvailable();
//             if (!isFocusing)
//             {
//                 // 检测被打
//                 detectBeingAttacked();
//             }

//             // 摆动状态处理
//             if (swingState != NO_SWING)
//             {
//                 // 摆动前准备
//                 if (swingState == PREPARE_SWING)
//                 {
//                     ros::Duration(0.3).sleep();
//                     swingState = LEFT_SWING;
//                     swingCount = 0;
//                     lastSwingPosX = swingCenterYaw;
//                     lastSwingPosY = swingCenterPitch;
//                 }

//                 // 摆动搜索模式（椭圆轨迹）
//                 if (swingState == LEFT_SWING || swingState == RIGHT_SWING)
//                 {
//                     // 计算当前角度（0.0 - 1.0 表示一个摆动周期）
//                     double phase = (double)swingCount / SWING_STEPS;

//                     // 计算当前帧的椭圆参数
//                     double theta = 0.0;
//                     if (swingState == LEFT_SWING)
//                     {
//                         theta = M_PI * phase; // 左半周 0→π
//                     }
//                     else
//                     {
//                         theta = M_PI + M_PI * phase; // 右半周 π→2π
//                     }

//                     // 计算X轴位置（椭圆轨迹）
//                     double targetPosX = swingCenterYaw + 800 * cos(theta);

//                     // 计算Y轴位置（椭圆轨迹）
//                     double targetPosY = CENTER_Y + Y_RANGE * sin(theta);

//                     // 边界保护
//                     if (targetPosX < MIN_YAW)
//                         targetPosX = MIN_YAW;
//                     if (targetPosX > MAX_YAW)
//                         targetPosX = MAX_YAW;
//                     if (targetPosY < 2047)
//                         targetPosY = 2047;
//                     if (targetPosY > 2300)
//                         targetPosY = 2300;

//                     // 应用指数平滑
//                     lastSwingPosX = SMOOTHING_FACTOR * lastSwingPosX + (1 - SMOOTHING_FACTOR) * targetPosX;
//                     lastSwingPosY = SMOOTHING_FACTOR * lastSwingPosY + (1 - SMOOTHING_FACTOR) * targetPosY;

//                     // 设置云台位置
//                     target_ptz_pos.linear.x = lastSwingPosX;
//                     target_ptz_pos.linear.y = lastSwingPosY;

//                     // 根据相位调整速度（边缘位置减速）
//                     double speedScale = 1.0 - 0.5 * fabs(sin(theta)); // 0.5-1.0范围
//                     target_ptz_pos.angular.x = 1500 * speedScale;     // 保持平均速度一致

//                     // 发布控制命令
//                     msgCenter_ptr->degree_pub_ptz.publish(target_ptz_pos);

//                     ros::Duration(0.03).sleep();
//                     swingCount++;

//                     // 切换方向或结束摆动
//                     if (swingCount >= SWING_STEPS)
//                     {
//                         if (swingState == LEFT_SWING)
//                         {
//                             // 左半周结束，切换到右半周
//                             swingState = RIGHT_SWING;
//                             swingCount = 0;
//                         }
//                         else
//                         {
//                             // 摆动结束，平滑返回中心点
//                             swingState = RETURNING;
//                             returnCount = 0;
//                             returnStartPosX = lastSwingPosX;
//                             returnStartPosY = lastSwingPosY;
//                         }
//                     }
//                 }

//                 // 返回中心点状态
//                 if (swingState == RETURNING)
//                 {
//                     // 计算返回进度
//                     double progress = (double)returnCount / RETURN_STEPS;
//                     double smoothProgress = progress * progress * (3 - 2 * progress); // 缓动函数

//                     // 插值返回中心点
//                     target_ptz_pos.linear.x = returnStartPosX + (swingCenterYaw - returnStartPosX) * smoothProgress;
//                     target_ptz_pos.linear.y = returnStartPosY + (swingCenterPitch - returnStartPosY) * smoothProgress;

//                     // 发布控制命令
//                     msgCenter_ptr->degree_pub_ptz.publish(target_ptz_pos);

//                     returnCount++;
//                     if (returnCount >= RETURN_STEPS)
//                     {
//                         swingState = NO_SWING;
//                         ROS_INFO("Sweep completed. Returned to center.");
//                     }

//                     ros::Duration(0.03).sleep();
//                     rate.sleep();
//                     continue;
//                 }
//             }
//             // 转头之后更新数据
//             msgCenter_ptr->ptz_queue.callAvailable();
//             if (msgCenter_ptr->classifyTargetsAndVehiclesPTZ())
//             {
//                 this->light_det_copy = msgCenter_ptr->light_det_ptz.targets;
//                 if (!this->light_det_copy.empty())
//                 {
//                     calculate_offset_center();
//                     isFocusing = true;
//                     msgCenter_ptr->isParkFire = true;
//                     // 更新等待时间
//                     start_time = ros::Time::now();
//                     // 计算偏差
//                     double Compensation = msgCenter_ptr->params_server->getParameter<double>("Compensation", 5);

//                     double offset_x = pidController_x.calculate(msgCenter_ptr->offset_center_x);
//                     double offset_y = pidController_y.calculate(msgCenter_ptr->offset_center_y);
//                     double pitch_y = msgCenter_ptr->ptz_pos_ptz.linear.y + offset_y + Compensation;
                    
//                     target_ptz_pos.linear.x = msgCenter_ptr->ptz_pos_ptz.linear.x + offset_x;
//                     target_ptz_pos.linear.y = pitch_y < 2000.0 ? 2000.0 : pitch_y;

//                     if (abs(msgCenter_ptr->offset_center_x) < 30 && abs(msgCenter_ptr->offset_center_y) < 30)
//                     {
//                         target_ptz_pos.angular.x = 1000;
//                         target_ptz_pos.angular.y = 1000;
//                     }
//                     else if(abs(msgCenter_ptr->offset_center_x) < 120 && abs(msgCenter_ptr->offset_center_y) < 120)
//                     {
//                         target_ptz_pos.angular.x = 2000;
//                         target_ptz_pos.angular.y = 2000;
//                     }else{
//                         target_ptz_pos.angular.x = 3000;
//                         target_ptz_pos.angular.y = 3000;
//                     }
                    
//                     msgCenter_ptr->degree_pub_ptz.publish(target_ptz_pos); // 发布云台位姿与舵机速度
//                     double limit_x = light_det_copy.begin()->rois[0].rect.width;
//                     double limit_y = light_det_copy.begin()->rois[0].rect.height;
//                     double centerDeviationCoefficient = msgCenter_ptr->params_server->getParameter<double>("centerDeviationCoefficient",0.6);
//                     double offset_center_x_limit = centerDeviationCoefficient*limit_x;
//                     double offset_center_y_limit = centerDeviationCoefficient*limit_y;
//                     std::cout << "识别框的宽:" << limit_x<< "x轴上的限制:" <<offset_center_x_limit << std::endl;
//                     std::cout << "识别框的高:" << limit_y<< "y轴上的限制:" <<offset_center_y_limit << std::endl;
//                     swingState = NO_SWING;
//                     if (abs(msgCenter_ptr->offset_center_x) < offset_center_x_limit && abs(msgCenter_ptr->offset_center_y) < offset_center_y_limit
//                         && (ros::Time::now() - last_shot_time_ >= shot_interval))
//                     {
//                         std_msgs::UInt8 shotdata;
//                         shotdata.data = 1;
//                         msgCenter_ptr->laser_pub_ptz.publish(shotdata);
//                         last_shot_time_ = ros::Time::now(); // 更新上次发射时间
//                         current_shot_count = static_cast<int>(msgCenter_ptr->hit_and_hp_ptz.data[3]);
//                         if (current_shot_count > last_shot_count)
//                         {
//                             diff_shot = current_shot_count - last_shot_count;
//                             last_shot_count = current_shot_count;
//                             acc_shot_times++;
//                         }
//                         if (msgCenter_ptr->hit_and_hp_ptz.data[4] == 0)
//                         {
//                             std::cout << "燃尽了" << std::endl;
//                             msgCenter_ptr->isParkFire = false;
//                             msgCenter_ptr->completedCollect2Inspect = false;
//                             rate.sleep();
//                             break;
//                         }
//                         if (acc_shot_times >= 5)
//                         {
//                             std::cout << "进入此函数的射击次数: " << diff_shot << std::endl;
//                             std::cout << "射击次数够了,正在退出..." << std::endl;
//                             msgCenter_ptr->isParkFire = false;
//                             // 累计射击次数清空
//                             acc_shot_times = 0;
//                             rate.sleep();
//                             break;
//                         }
//                         rate.sleep();
//                         continue;
//                     }
//                     else
//                     {
//                         rate.sleep();
//                         continue;
//                     }
//                     std::cout << "打击" << std::endl;
//                 }
//                 else
//                 {
//                     // 未检测到目标,判断是否超时
//                     if ((ros::Time::now() - start_time).toSec() > timeout)
//                     {
//                         std::cout << "超时,置信度或面积太低了" << std::endl;
//                         msgCenter_ptr->isParkFire = false;
//                         break;
//                     }

//                     rate.sleep();
//                     continue;
//                 }
//             }
//             else
//             {
//                 // 未检测到目标,判断是否超时
//                 if ((ros::Time::now() - start_time).toSec() > timeout)
//                 {
//                     std::cout << "超时,没检测到敌人" << std::endl;
//                     msgCenter_ptr->isParkFire = false;
//                     break;
//                 }
//                 rate.sleep();
//                 continue;
//             }
//         }
//         // 大于时间间隔，状态改为可以检测被攻击
//         if ((ros::Time::now() - lastAttackedTime).toSec() > attackedTimeInterval)
//         {
//             isFocusing = false;
//             lastAttackedTime = ros::Time::now();
//         }
//     }

//     void calculate_offset_center()
//     {
//         int width = 640;
//         int height = 480;
//         if (!light_det_copy.empty())
//         {
//             std::sort(light_det_copy.begin(), light_det_copy.end(),
//                     [](const ai_msgs::Target& a, const ai_msgs::Target& b)
//                     {
//                         if (a.rois[0].rect.y_offset == b.rois[0].rect.y_offset)
//                         {
//                             // 如果高度相等就比较面积大小,面积大的优先级高
//                             return a.rois[0].rect.height * a.rois[0].rect.width >= b.rois[0].rect.height * b.rois[0].rect.width;
//                         }
//                         return a.rois[0].rect.y_offset > b.rois[0].rect.y_offset;
//                     });
//             // std::sort(light_det_copy.begin(), light_det_copy.end(),
//             //     [](const ai_msgs::Target& a, const ai_msgs::Target& b)
//             //     {
//             //         if (a.rois[0].confidence == b.rois[0].confidence)
//             //         {
//             //             // 如果置信度相等就比较面积大小,面积大的优先级高
//             //             return a.rois[0].rect.height * a.rois[0].rect.width >= b.rois[0].rect.height * b.rois[0].rect.width;
//             //         }
//             //         return a.rois[0].confidence > b.rois[0].confidence;
//             //     });
//             // // 移除
//             light_det_copy.erase(std::remove_if(light_det_copy.begin(), light_det_copy.end(),
//                                      [this](const ai_msgs::Target& target)
//                                      {
//                                          // 删除条件：置信度小于阈值 || 面积小于阈值
//                                          return (target.rois[0].confidence
//                                                     < msgCenter_ptr->params_server->getParameter<double>("ecar_confidence_threthold", 0.9))
//                                                 || (target.rois[0].rect.width * target.rois[0].rect.height
//                                                     < msgCenter_ptr->params_server->getParameter<int>("ecar_area_threthold", 1000));
//                                      }),
//                 light_det_copy.end());
//             // 从车上的靶子中选择一个最有价值的（比如置信度最高的）来计算偏移量
//             double box_center_x = light_det_copy.begin()->rois[0].rect.x_offset + light_det_copy.begin()->rois[0].rect.width / 2;
//             double box_center_y = light_det_copy.begin()->rois[0].rect.y_offset + light_det_copy.begin()->rois[0].rect.height / 2;

//             //========计算敌人偏移量==========//
//             // new:使用卡尔曼滤波计算
//             if (kalmanTracker.is_find)
//             {
//                 kalmanTracker.update(
//                     cv::Rect(box_center_x, box_center_y, light_det_copy.begin()->rois[0].rect.width, light_det_copy.begin()->rois[0].rect.height));
//                 cv::Rect predict_box = kalmanTracker.predict();
//                 msgCenter_ptr->offset_center_x = predict_box.x - width / 2;
//                 msgCenter_ptr->offset_center_y = predict_box.y - height / 2;
//             }
//             else
//             {
//                 kalmanTracker.init_Kalman(
//                     cv::Rect(box_center_x, box_center_y, light_det_copy.begin()->rois[0].rect.width, light_det_copy.begin()->rois[0].rect.height));
//                 // cv::Rect predict_box = kalmanTracker.predict();
//                 msgCenter_ptr->offset_center_x = box_center_x - width / 2;
//                 msgCenter_ptr->offset_center_y = box_center_y - height / 2;
//             }
//         }
//         else
//         {
//             if (kalmanTracker.is_find)
//             {
//                 kalmanTracker.update_nobbox();
//                 cv::Rect box_state = kalmanTracker.get_state();
//                 msgCenter_ptr->offset_center_x = box_state.x - width / 2;
//                 msgCenter_ptr->offset_center_y = box_state.y - height / 2;
//             }
//         }
//     }

// private:
//     MsgCenter* msgCenter_ptr;
//     KalmanBoxTracker kalmanTracker;
//     PIDController_ pidController_x;
//     PIDController_ pidController_y;
//     std::vector<ai_msgs::Target> car_copy;
//     std::vector<ai_msgs::Target> light_det_copy;
//     geometry_msgs::Twist msg;
//     geometry_msgs::Twist target_ptz_pos;
//     std::map<std::string, std::array<int, 2>> number_map;
//     int last_shot_count;
//     int diff_shot;
//     int current_shot_count;
//     // 超时时间
//     double timeout = 1;
//     double prev_p;
//     double prev_i;
//     double prev_d;
//     double prev_error;
//     double prev_max_speed;
//     double prev_sampling_time;
//     ros::Time last_shot_time_ = ros::Time(0);
//     std::queue<int> hitQueue;

//     // 是否收到攻击
//     // bool isBeated = false;
//     // 正在瞄准
//     bool isFocusing = false;
//     ros::Time lastAttackedTime;
//     double attackedTimeInterval = 2.0;

//     // 累计射击次数
//     int acc_shot_times = 0;

//     int count1;
//     int count2;
//     int count3;
//     int count4;
//     enum SwingState
//     {
//         NO_SWING,      // 正常模式
//         PREPARE_SWING, // 准备摆动
//         LEFT_SWING,    // 向左摆动
//         RIGHT_SWING,   // 向右摆动
//         RETURNING      // 返回中心点
//     };

//     // 摆动状态变量
//     SwingState swingState = NO_SWING;
//     int swingCount = 0;          // 当前摆动计数
//     const int RETURN_STEPS = 15; // 返回中心点的步数
//     int returnCount = 0;         // 返回中心点计数

//     // 摆动参数
//     double swingCenterYaw = 0.0;   // 摆动中心点yaw
//     double swingCenterPitch = 0.0; // 摆动中心点pitch

//     // 平滑处理变量
//     const double SMOOTHING_FACTOR = 0.85; // 平滑因子
//     double lastSwingPosX = 0.0;
//     double lastSwingPosY = 0.0; // 上次Y位置（平滑用）

//     // 返回中心点变量
//     double returnStartPosX = 0.0; // 返回起点X坐标
//     double returnStartPosY = 0.0; // 返回起点Y坐标

//     // 边界保护常量
//     const double MIN_YAW = 0.0;    // 最小yaw值
//     const double MAX_YAW = 4095.0; // 最大yaw值

//     // 椭圆轨迹相关
//     const int SWING_STEPS = 20;
//     double CENTER_Y = 2173.5; // Y轴中心点
//     double Y_RANGE = 126.5;   // Y轴运动幅度
// };
#endif