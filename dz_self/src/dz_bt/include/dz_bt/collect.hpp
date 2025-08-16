#ifndef COLLECT_HPP
#define COLLECT_HPP
#include <actionlib/client/simple_action_client.h>
#include <atomic>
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

// 粗略调整
class PTZRotationRough : public BT::SyncActionNode
{
public:
    PTZRotationRough(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    double calculateYawBasedOnMaterialNumber(int materialNumber)
    {
        if (!msgCenter_ptr)
        {
            ROS_ERROR("msgCenter_ptr is not initialized");
            return 0.0;
        }
        // 检查material_positions是否有效
        if (msgCenter_ptr->material_positions.empty())
        {
            ROS_ERROR("material_positions is empty");
            return 0.0;
        }
        // 目标在1，9, 13，17
        if (materialNumber == 1 || materialNumber == 9 || materialNumber == 13 || materialNumber == 17)
        {
            double dx = msgCenter_ptr->material_positions[materialNumber].pos_x - x_;
            double dy = y_ - msgCenter_ptr->material_positions[materialNumber].pos_y;
            return (dy == 0) ? 0 : atan(dy / dx);
        }
        // 目标在7，11, 15，19
        else if (materialNumber == 7 || materialNumber == 11 || materialNumber == 15 || materialNumber == 19)
        {
            double dx = x_ - msgCenter_ptr->material_positions[materialNumber].pos_x;
            double dy = msgCenter_ptr->material_positions[materialNumber].pos_y - y_;
            return (dy == 0) ? 0 : atan(dy / dx);
        }
        // 目标在2，6, 10，18
        else if (materialNumber == 2 || materialNumber == 6 || materialNumber == 10 || materialNumber == 18)
        {
            double dx = x_ - msgCenter_ptr->material_positions[materialNumber].pos_x;
            double dy = y_ - msgCenter_ptr->material_positions[materialNumber].pos_y;
            return (dx == 0) ? 0 : atan(dx / dy);
        }
        // 目标在4，8, 16，20
        else if (materialNumber == 4 || materialNumber == 8 || materialNumber == 16 || materialNumber == 20)
        {
            double dx = msgCenter_ptr->material_positions[materialNumber].pos_x - x_;
            double dy = msgCenter_ptr->material_positions[materialNumber].pos_y - y_;
            return (dx == 0) ? 0 : atan(dx / dy);
        }
        // 目标在3，5, 12，14
        else if (materialNumber == 3 || materialNumber == 5 || materialNumber == 12 || materialNumber == 14)
        {
            return calculateSpecialYaw(materialNumber);
        }
        return 0.0;
    }

    double calculateSpecialYaw(int materialNumber)
    {
        if (!msgCenter_ptr)
        {
            ROS_ERROR("msgCenter_ptr is not initialized");
            return 0.0;
        }

        int goalIndex = -1;
        if (materialNumber == 3)
            goalIndex = 3;
        else if (materialNumber == 5)
            goalIndex = 5;
        else if (materialNumber == 12)
            goalIndex = 12;
        else if (materialNumber == 14)
            goalIndex = 14;

        if (goalIndex == -1 || static_cast<size_t>(goalIndex) >= msgCenter_ptr->allSelfGoals.size())
        {
            ROS_ERROR("Invalid goal index");
            return 0.0;
        }

        double pic_goal_x = msgCenter_ptr->material_positions[materialNumber].pos_x - msgCenter_ptr->allSelfGoals[goalIndex].pos_x;
        double pic_goal_y = msgCenter_ptr->material_positions[materialNumber].pos_y - msgCenter_ptr->allSelfGoals[goalIndex].pos_y;
        double pic_real_x = msgCenter_ptr->material_positions[materialNumber].pos_x - x_;
        double pic_real_y = msgCenter_ptr->material_positions[materialNumber].pos_y - y_;
        double real_goal_x = x_ - msgCenter_ptr->allSelfGoals[goalIndex].pos_x;
        double real_goal_y = y_ - msgCenter_ptr->allSelfGoals[goalIndex].pos_y;
        if ((pow(pic_goal_x, 2) + pow(pic_goal_y, 2)) == (pow(pic_real_x, 2) + pow(pic_real_y, 2)))
        {
            return 0.0;
        }

        // 2*a*b*cosC = a^2 + b^2 - c^2
        double numerator =
            (pow(pic_goal_x, 2) + pow(pic_goal_y, 2)) + (pow(pic_real_x, 2) + pow(pic_real_y, 2)) - (pow(real_goal_x, 2) + pow(real_goal_y, 2));

        double denominator = 2 * sqrt(pow(pic_goal_x, 2) + pow(pic_goal_y, 2)) * sqrt(pow(pic_real_x, 2) + pow(pic_real_y, 2));

        if (denominator == 0)
        {
            return 0.0; // 避免除零
        }
        double cosValue = numerator / denominator;

        // 巧妙使用正切值进行角度对比,实现相机角度的微调
        double pic_goal_k = abs(pic_goal_y) / abs(pic_goal_x);
        double pic_real_k = abs(pic_real_y) / abs(pic_real_x);
        if (materialNumber == 3)
        {
            return pic_goal_k < pic_real_k ? acos(cosValue) : -acos(cosValue);
        }
        else if (materialNumber == 5)
        {
            return pic_goal_k < pic_real_k ? -acos(cosValue) : acos(cosValue);
        }
        else if (materialNumber == 12)
        {
            return pic_goal_k < pic_real_k ? -acos(cosValue) : acos(cosValue);
        }
        else if (materialNumber == 14)
        {
            return pic_goal_k < pic_real_k ? acos(cosValue) : -acos(cosValue);
        }
        // 消除警告
        std::cout << "消除警告" << std::endl;
        return 0.0;
    }

    void publishTwist()
    {
        geometry_msgs::Twist twist;

        if (!msgCenter_ptr || msgCenter_ptr->material_positions.empty())
        {
            ROS_WARN("Material positions not available");
            msgCenter_ptr->degree_pub.publish(twist);
            return;
        }

        // std::cout << "x_:" << x_ << std::endl;
        // std::cout << "y_:" << y_ << std::endl;
        // std::cout << BOLD(FBLU("小车的角度")) << theta_ / PI * 180 << std::endl;

        int materialNumber = msgCenter_ptr->currentGoal.number;

        // 当前小车的yaw回到世界坐标x轴转换关系（用云台的旋转来表现，实际小车并没有旋转，云台摄像头与x轴平行）
        double yaw_1_theta = 512 * (theta_ / (PI / 4));

        // 从世界坐标x轴转到理想位置所需的yaw !!!
        // 目标在1，9, 13，17
        if (materialNumber == 1 || materialNumber == 9 || materialNumber == 13 || materialNumber == 17)
        {
            yaw_1_theta -= 0;
        }
        // 目标在2，6, 10，18
        else if (materialNumber == 2 || materialNumber == 6 || materialNumber == 10 || materialNumber == 18)
        {
            yaw_1_theta += 1023;
        }
        // 目标在4，8, 16，20
        else if (materialNumber == 4 || materialNumber == 8 || materialNumber == 16 || materialNumber == 20)
        {
            yaw_1_theta -= 1023;
        }
        // 目标在7，11, 15，19
        else if (materialNumber == 7 || materialNumber == 11 || materialNumber == 15 || materialNumber == 19)
        {
            yaw_1_theta -= 2047;
        }
        else if (materialNumber == 3)
        {
            yaw_1_theta -= 1450;
            // yaw_1_theta -= 1517;
        }
        else if (materialNumber == 5)
        {
            // yaw_1_theta -= 812;
            // yaw_1_theta -= 451;
            yaw_1_theta -= 550;
        }
        else if (materialNumber == 12)
        {
            yaw_1_theta -= 350;
            // yaw_1_theta -= 300;
            // yaw_1_theta -= 256;
            // yaw_1_theta -= 1271;
        }
        else if (materialNumber == 14)
        {
            yaw_1_theta += 450;
            // yaw_1_theta += 500;
            // yaw_1_theta += 1237;
        }

        // 计算图片与小车的夹角;
        double yaw_2 = calculateYawBasedOnMaterialNumber(materialNumber);
        // 转换为云台角度
        double yaw_2_theta = 512 * (yaw_2 / (PI / 4));

        // std::cout << BOLD(FYEL("摄像头要先回到与x轴平行的方向,即2047+(小车偏航角*512/(π/4))")) << std::endl;
        // std::cout << BOLD(FYEL("然后根据物资点,去进行转动(转多少已经写死,比如点3在与map坐标系x轴平行的基础上减去451)")) << std::endl;
        // std::cout << BOLD(FRED("这个时候会有问题,小车的云台转动是有限幅的")) << std::endl;
        // std::cout << BOLD(FYEL("云台位置第一次变化:")) << yaw_1_theta << std::endl;
        // std::cout << BOLD(FYEL("云台第二次要转的角:")) << yaw_2 << std::endl;
        // std::cout << BOLD(FCYN("云台位置第二次变化:")) << yaw_2_theta << std::endl;

        twist.linear.x = 2047 + yaw_1_theta + yaw_2_theta;
        // twist.linear.x = 2047 + yaw_1_theta;

        if (twist.linear.x < 0)
        {
            twist.linear.x += 4096;
        }
        if (twist.linear.x > 4096)
        {
            twist.linear.x -= 4096;
        }

        // std::cout << "==调试twist.linear.x: " << twist.linear.x << std::endl;
        double img2camera_x = msgCenter_ptr->material_positions[materialNumber].pos_x - x_;
        double img2camera_y = msgCenter_ptr->material_positions[materialNumber].pos_y - y_;
        double distance_img = sqrt(pow(img2camera_x, 2) + pow(img2camera_y, 2));
        double yaw_linear_y = 512 * (atan2(0.1, distance_img) / (PI / 4));
        twist.linear.y = 2047 - yaw_linear_y;
        // std::cout << "==调试twist.linear.y: " << twist.linear.y << std::endl;

        // 云台转动速度直接调到最大值3000
        twist.angular.x = 3000;
        twist.angular.y = 3000;

        msgCenter_ptr->degree_pub.publish(twist);
        // 记录云台粗略转动要转到的位置
        msgCenter_ptr->ptz_x_rough_plan = twist.linear.x;
        msgCenter_ptr->ptz_y_rough_plan = twist.linear.y;
    }

    BT::NodeStatus tick() override
    {
        // TODO:修改
        ros::Duration(0.3).sleep();
        if (msgCenter_ptr)
        {
            ros::spinOnce();

            geometry_msgs::PoseStamped camera_joint_origin;
            geometry_msgs::PoseStamped camera_joint_in_map;
            camera_joint_origin.header.frame_id = "camera_joint";
            camera_joint_origin.header.stamp = msgCenter_ptr->car_pose.header.stamp;
            camera_joint_origin.pose.position.x = 0;
            camera_joint_origin.pose.position.y = 0;
            camera_joint_origin.pose.position.z = 0;
            camera_joint_origin.pose.orientation.w = 1.0; // 无旋转
            msgCenter_ptr->tf_buffer.transform(camera_joint_origin, camera_joint_in_map, "map");
            x_ = camera_joint_in_map.pose.position.x;
            y_ = camera_joint_in_map.pose.position.y;
            theta_ = tf::getYaw(msgCenter_ptr->car_pose.pose.pose.orientation);
        }
        else
        {
            x_ = 0.0;
            y_ = 0.0;
            theta_ = 0.0;
            ROS_WARN("msgCenter_ptr is null during initialization");
        }

        publishTwist();
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
    ai_msgs::PerceptionTargets materials_det;
    double x_;
    double y_;
    double theta_;
};

// 拿敌人物资的粗略调整
class PTZRotationRoughEnemy : public BT::SyncActionNode
{
public:
    PTZRotationRoughEnemy(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    double calculateYawBasedOnMaterialNumber(int materialNumber)
    {
        if (!msgCenter_ptr)
        {
            ROS_ERROR("msgCenter_ptr is not initialized");
            return 0.0;
        }
        // 检查material_positions是否有效
        if (msgCenter_ptr->enemy_material_positions.empty())
        {
            ROS_ERROR("enemy_material_positions is empty");
            return 0.0;
        }
        // 目标在7，11, 15，19
        if (materialNumber == 7 || materialNumber == 11 || materialNumber == 15 || materialNumber == 19)
        {
            double dx = msgCenter_ptr->enemy_material_positions[materialNumber].pos_x - x_;
            double dy = y_ - msgCenter_ptr->enemy_material_positions[materialNumber].pos_y;
            return (dy == 0) ? 0 : atan(dy / dx);
        }
        // 目标在1，9, 13，17
        else if (materialNumber == 1 || materialNumber == 9 || materialNumber == 13 || materialNumber == 17)
        {
            double dx = x_ - msgCenter_ptr->enemy_material_positions[materialNumber].pos_x;
            double dy = msgCenter_ptr->enemy_material_positions[materialNumber].pos_y - y_;
            return (dy == 0) ? 0 : atan(dy / dx);
        }
        // 目标在4，8, 16，20
        else if (materialNumber == 4 || materialNumber == 8 || materialNumber == 16 || materialNumber == 20)
        {
            double dx = x_ - msgCenter_ptr->enemy_material_positions[materialNumber].pos_x;
            double dy = y_ - msgCenter_ptr->enemy_material_positions[materialNumber].pos_y;
            return (dx == 0) ? 0 : atan(dx / dy);
        }
        // 目标在2，6, 10，18
        else if (materialNumber == 2 || materialNumber == 6 || materialNumber == 10 || materialNumber == 18)
        {
            double dx = msgCenter_ptr->enemy_material_positions[materialNumber].pos_x - x_;
            double dy = msgCenter_ptr->enemy_material_positions[materialNumber].pos_y - y_;
            return (dx == 0) ? 0 : atan(dx / dy);
        }
        // 目标在3，5, 12，14
        else if (materialNumber == 3 || materialNumber == 5 || materialNumber == 12 || materialNumber == 14)
        {
            return calculateSpecialYaw(materialNumber);
        }
        return 0.0;
    }

    double calculateSpecialYaw(int materialNumber)
    {
        if (!msgCenter_ptr)
        {
            ROS_ERROR("msgCenter_ptr is not initialized");
            return 0.0;
        }

        int goalIndex = -1;
        if (materialNumber == 3)
            goalIndex = 3;
        else if (materialNumber == 5)
            goalIndex = 5;
        else if (materialNumber == 12)
            goalIndex = 12;
        else if (materialNumber == 14)
            goalIndex = 14;

        if (goalIndex == -1 || static_cast<size_t>(goalIndex) >= msgCenter_ptr->allEnemyGoals.size())
        {
            ROS_ERROR("Invalid goal index");
            return 0.0;
        }

        double pic_goal_x = msgCenter_ptr->enemy_material_positions[materialNumber].pos_x - msgCenter_ptr->allEnemyGoals[goalIndex].pos_x;
        double pic_goal_y = msgCenter_ptr->enemy_material_positions[materialNumber].pos_y - msgCenter_ptr->allEnemyGoals[goalIndex].pos_y;
        double pic_real_x = msgCenter_ptr->enemy_material_positions[materialNumber].pos_x - x_;
        double pic_real_y = msgCenter_ptr->enemy_material_positions[materialNumber].pos_y - y_;
        double real_goal_x = x_ - msgCenter_ptr->allEnemyGoals[goalIndex].pos_x;
        double real_goal_y = y_ - msgCenter_ptr->allEnemyGoals[goalIndex].pos_y;
        if ((pow(pic_goal_x, 2) + pow(pic_goal_y, 2)) == (pow(pic_real_x, 2) + pow(pic_real_y, 2)))
        {
            return 0.0;
        }

        // 2*a*b*cosC = a^2 + b^2 - c^2
        double numerator =
            (pow(pic_goal_x, 2) + pow(pic_goal_y, 2)) + (pow(pic_real_x, 2) + pow(pic_real_y, 2)) - (pow(real_goal_x, 2) + pow(real_goal_y, 2));
        double denominator = 2 * sqrt(pow(pic_goal_x, 2) + pow(pic_goal_y, 2)) * sqrt(pow(pic_real_x, 2) + pow(pic_real_y, 2));
        if (denominator == 0)
        {
            return 0.0; // 避免除零
        }
        double cosValue = numerator / denominator;
        // 巧妙使用正切值进行角度对比,实现相机角度的微调
        double pic_goal_k = abs(pic_goal_y) / abs(pic_goal_x);
        double pic_real_k = abs(pic_real_y) / abs(pic_real_x);
        if (materialNumber == 5)
        {
            return pic_goal_k < pic_real_k ? acos(cosValue) : -acos(cosValue);
        }
        else if (materialNumber == 3)
        {
            return pic_goal_k < pic_real_k ? -acos(cosValue) : acos(cosValue);
        }
        else if (materialNumber == 14)
        {
            return pic_goal_k < pic_real_k ? -acos(cosValue) : acos(cosValue);
        }
        else if (materialNumber == 12)
        {
            return pic_goal_k < pic_real_k ? acos(cosValue) : -acos(cosValue);
        }
        // 消除警告
        std::cout << "消除警告" << std::endl;
        return 0.0;
    }

    void publishTwist()
    {
        geometry_msgs::Twist twist;

        if (!msgCenter_ptr || msgCenter_ptr->enemy_material_positions.empty())
        {
            ROS_WARN("Material positions not available");
            msgCenter_ptr->degree_pub.publish(twist);
            return;
        }

        // std::cout << "x_:" << x_ << std::endl;
        // std::cout << "y_:" << y_ << std::endl;
        // std::cout << BOLD(FBLU("小车的角度")) << theta_ / PI * 180 << std::endl;

        int materialNumber = msgCenter_ptr->currentGoal.number;

        // 当前小车的yaw回到世界坐标x轴转换关系（用云台的旋转来表现，实际小车并没有旋转，云台摄像头与x轴平行）
        double yaw_1_theta = 512 * (theta_ / (PI / 4));

        // 从世界坐标x轴转到理想位置所需的yaw !!!
        // 目标在1，9, 13，17
        if (materialNumber == 1 || materialNumber == 9 || materialNumber == 13 || materialNumber == 17)
        {
            yaw_1_theta -= 2047;
        }
        // 目标在2，6, 10，18
        else if (materialNumber == 2 || materialNumber == 6 || materialNumber == 10 || materialNumber == 18)
        {
            yaw_1_theta -= 1023;
        }
        // 目标在4，8, 16，20
        else if (materialNumber == 4 || materialNumber == 8 || materialNumber == 16 || materialNumber == 20)
        {
            yaw_1_theta += 1023;
        }
        // 目标在7，11, 15，19
        else if (materialNumber == 7 || materialNumber == 11 || materialNumber == 15 || materialNumber == 19)
        {
            yaw_1_theta -= 0;
        }
        else if (materialNumber == 5)
        {
            yaw_1_theta -= 1336;
            // yaw_1_theta -= 1517;
        }
        else if (materialNumber == 3)
        {
            // yaw_1_theta -= 812;
            // yaw_1_theta -= 451;
            yaw_1_theta -= 550;
        }
        else if (materialNumber == 14)
        {
            yaw_1_theta -= 300;
            // yaw_1_theta -= 256;
            // yaw_1_theta -= 1271;
        }
        else if (materialNumber == 12)
        {
            yaw_1_theta += 500;
            // yaw_1_theta += 1237;
        }

        // 计算图片与小车的夹角;
        double yaw_2 = calculateYawBasedOnMaterialNumber(materialNumber);
        // 转换为云台角度
        double yaw_2_theta = 512 * (yaw_2 / (PI / 4));

        // std::cout << BOLD(FYEL("摄像头要先回到与x轴平行的方向,即2047+(小车偏航角*512/(π/4))")) << std::endl;
        // std::cout << BOLD(FYEL("然后根据物资点,去进行转动(转多少已经写死,比如点3在与map坐标系x轴平行的基础上减去451)")) << std::endl;
        // std::cout << BOLD(FRED("这个时候会有问题,小车的云台转动是有限幅的")) << std::endl;
        // std::cout << BOLD(FYEL("云台位置第一次变化:")) << yaw_1_theta << std::endl;
        // std::cout << BOLD(FYEL("云台第二次要转的角:")) << yaw_2 << std::endl;
        // std::cout << BOLD(FCYN("云台位置第二次变化:")) << yaw_2_theta << std::endl;

        twist.linear.x = 2047 + yaw_1_theta + yaw_2_theta;
        // twist.linear.x = 2047 + yaw_1_theta;

        if (twist.linear.x < 0)
        {
            twist.linear.x += 4096;
        }
        if (twist.linear.x > 4096)
        {
            twist.linear.x -= 4096;
        }

        // std::cout << "==调试twist.linear.x: " << twist.linear.x << std::endl;
        double img2camera_x = msgCenter_ptr->enemy_material_positions[materialNumber].pos_x - x_;
        double img2camera_y = msgCenter_ptr->enemy_material_positions[materialNumber].pos_y - y_;
        double distance_img = sqrt(pow(img2camera_x, 2) + pow(img2camera_y, 2));
        double yaw_linear_y = 512 * (atan2(0.1, distance_img) / (PI / 4));
        twist.linear.y = 2047 - yaw_linear_y;
        // std::cout << "==调试twist.linear.y: " << twist.linear.y << std::endl;

        // 云台转动速度直接调到最大值3000
        twist.angular.x = 3000;
        twist.angular.y = 3000;

        msgCenter_ptr->degree_pub.publish(twist);
        // 记录云台粗略转动要转到的位置
        msgCenter_ptr->ptz_x_rough_plan = twist.linear.x;
        msgCenter_ptr->ptz_y_rough_plan = twist.linear.y;
    }

    BT::NodeStatus tick() override
    {
        // TODO:修改
        ros::Duration(0.3).sleep();
        if (msgCenter_ptr)
        {
            ros::spinOnce();

            geometry_msgs::PoseStamped camera_joint_origin;
            geometry_msgs::PoseStamped camera_joint_in_map;
            camera_joint_origin.header.frame_id = "camera_joint";
            camera_joint_origin.header.stamp = msgCenter_ptr->car_pose.header.stamp;
            camera_joint_origin.pose.position.x = 0;
            camera_joint_origin.pose.position.y = 0;
            camera_joint_origin.pose.position.z = 0;
            camera_joint_origin.pose.orientation.w = 1.0; // 无旋转
            msgCenter_ptr->tf_buffer.transform(camera_joint_origin, camera_joint_in_map, "map");
            x_ = camera_joint_in_map.pose.position.x;
            y_ = camera_joint_in_map.pose.position.y;
            theta_ = tf::getYaw(msgCenter_ptr->car_pose.pose.pose.orientation);
        }
        else
        {
            x_ = 0.0;
            y_ = 0.0;
            theta_ = 0.0;
            ROS_WARN("msgCenter_ptr is null during initialization");
        }

        publishTwist();
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
    ai_msgs::PerceptionTargets materials_det;
    double x_;
    double y_;
    double theta_;
};

// 识别物资
class IdentifyMaterial : public BT::SyncActionNode
{
public:
    IdentifyMaterial(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    void identify()
    {
        // 复制一份拷贝，防止被修改
        std::vector<ai_msgs::Target> targets = msgCenter_ptr->materials_det.targets;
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
        // 移除小于置信度阈值的,或者是过于偏的物资
        targets.erase(
            std::remove_if(targets.begin(), targets.end(),
                [this](const ai_msgs::Target& target)
                {
                    double center_x = target.rois[0].rect.x_offset + target.rois[0].rect.width / 2;
                    int pos_number = this->msgCenter_ptr->currentGoal.number;
                    bool flag;
                    if (std::find(this->msgCenter_ptr->enlarge_points_list.begin(), this->msgCenter_ptr->enlarge_points_list.end(), pos_number)
                        != this->msgCenter_ptr->enlarge_points_list.end())
                    {
                        // 放大就正常算
                        flag = (center_x > 640 - this->msgCenter_ptr->params_server->getParameter<double>("exclude_threshold_enlarge", 90))
                               || (center_x < this->msgCenter_ptr->params_server->getParameter<double>("exclude_threshold_enlarge", 90));
                    }
                    else
                    {
                        // 不放大需要特殊换算
                        // 大于640 - 阈值 - 白边
                        // 小于 阈值 + 白边
                        double white_width = (640 - this->msgCenter_ptr->params_server->getParameter<int>("target_width", 640)) / 2;
                        flag = (center_x > 640 - white_width - this->msgCenter_ptr->params_server->getParameter<double>("exclude_threshold", 90))
                               || (center_x < this->msgCenter_ptr->params_server->getParameter<double>("exclude_threshold", 90) + white_width);
                    }
                    return (target.rois[0].confidence < msgCenter_ptr->params_server->getParameter<double>("material_confidence_threshold", 0.9))
                           || flag;
                }),
            targets.end());
        // 直接将容器中最可信的目标放入容器
        if (!targets.empty())
        {
            frames_targets.push_back(targets[0]);
        }
    }

    std::string frameVoting()
    {
        std::vector<std::string> all_class_vec;
        for (auto&& it : frames_targets)
        {
            all_class_vec.push_back(it.rois[0].type);
        }
        // 统计每个类别的出现次数
        std::map<std::string, int> categoryCount;
        for (const std::string& category : all_class_vec)
        {
            categoryCount[category]++;
        }
        // 找出出现次数最多的类别
        std::string mostFrequentCategory;
        int maxCount = 0;
        for (const auto& pair : categoryCount)
        {
            if (pair.second > maxCount)
            {
                maxCount = pair.second;
                mostFrequentCategory = pair.first;
            }
        }
        return mostFrequentCategory;
    }

    void voiceBroadcast(int res_number, int position_number)
    {
        std_msgs::UInt8 msg;
        if (res_number < 16 && res_number > 0)
        {
            static double voice_speed = 0.4;
            // 物资的点号播报
            msg.data = 20 + position_number;
            for (int i = 0; i < 3; i++)
            {
                msgCenter_ptr->voice_pub.publish(msg);
            }
            ros::Duration(0.1).sleep();

            // 物资名称播报
            msg.data = res_number;
            for (int i = 0; i < 5; i++)
            {
                msgCenter_ptr->voice_pub.publish(msg);
            }
        }
    }

    BT::NodeStatus tick() override
    {
        // 先清空容器
        frames_targets.clear();
        // 取10帧
        for (int i = 0; i < 10; i++)
        {
            ros::spinOnce();
            ros::Duration(0.02).sleep();
            msgCenter_ptr->classifyFifteenAndNumbers();
            if (!msgCenter_ptr->materials_det.targets.empty())
            {
                // 识别结果非空
                identify();
            }
            else
            {
                // 未能识别物品
                continue;
            }
        }

        // 处理这10帧,使用多帧投票法
        if (!frames_targets.empty())
        {
            std::cout << "物资多帧投票法成功" << std::endl;
            std::string res_type = frameVoting();
            // 返回迭代器
            auto it = msgCenter_ptr->category_map.find(res_type);
            int res_number = it->second;
            std::cout << "it->second: " << it->second << std::endl;
            std::cout << " 最终结果为" << res_type << " " << res_number << std::endl;

            if (msgCenter_ptr->is_first_material)
            {
                std::thread voiceThread(std::bind(&IdentifyMaterial::voiceBroadcast, this, res_number, msgCenter_ptr->currentGoal.number));
                // 将线程分离，使其在后台独立运行
                voiceThread.detach();
                std::cout << "物资语音线程已创建" << std::endl;
                msgCenter_ptr->is_first_material = false;
            }
            return BT::NodeStatus::SUCCESS;
        }
        else
        {
            std::cout << "物资多帧投票法失败" << std::endl;
            return BT::NodeStatus::FAILURE;
        }
    }
    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
    std::vector<ai_msgs::Target> frames_targets;
    std::vector<std::string> materials_classes = {"wrench", "soldering_iron", "electrodrill", "tape_measure", "screwdriver", "pliers", "oscillograph",
        "multimeter", "printer", "keyboard", "mobile_phone", "mouse", "headphones", "monitor", "speaker"};
};

// 识别数字
class IdentifyNumber : public BT::SyncActionNode
{
public:
    IdentifyNumber(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    // 识别数字策略：
    // 1.按照置信度排序
    // 2.筛选数字
    // 3.如果剩余数字多余2个，则选择置信度大的数字
    // 4.再根据左右顺序排序
    bool identify()
    {
        // 复制一份拷贝，防止被修改
        std::vector<ai_msgs::Target> targets = msgCenter_ptr->numbers_det.targets;
        //============================================================================================
        // 1.排除太过边缘的数字以及置信度太低的数字
        targets.erase(
            std::remove_if(targets.begin(), targets.end(),
                [this](const ai_msgs::Target& target)
                {
                    double center_x = target.rois[0].rect.x_offset + target.rois[0].rect.width / 2;
                    int pos_number = this->msgCenter_ptr->currentGoal.number;
                    bool flag;
                    if (std::find(this->msgCenter_ptr->enlarge_points_list.begin(), this->msgCenter_ptr->enlarge_points_list.end(), pos_number)
                        != this->msgCenter_ptr->enlarge_points_list.end())
                    {
                        // 放大就正常算
                        flag = (center_x > 640 - this->msgCenter_ptr->params_server->getParameter<double>("exclude_threshold_enlarge", 90))
                               || (center_x < this->msgCenter_ptr->params_server->getParameter<double>("exclude_threshold_enlarge", 90));
                    }
                    else
                    {
                        // 不放大需要特殊换算
                        // 大于640 - 阈值 - 白边
                        // 小于 阈值 + 白边
                        double white_width = (640 - this->msgCenter_ptr->params_server->getParameter<int>("target_width", 640)) / 2;
                        flag = (center_x > 640 - white_width - this->msgCenter_ptr->params_server->getParameter<double>("exclude_threshold", 90))
                               || (center_x < this->msgCenter_ptr->params_server->getParameter<double>("exclude_threshold", 90) + white_width);
                    }
                    return (target.rois[0].confidence < msgCenter_ptr->params_server->getParameter<double>("number_confidence_threshold", 0.9))
                           || flag;
                }),
            targets.end());
        // ============================================================================================
        // 2.处理重叠的识别框
        if (targets.size() > 1)
        {
            std::vector<ai_msgs::Target> filtered_targets;
            for (size_t i = 0; i < targets.size(); ++i)
            {
                bool overlap_too_much = false;
                for (size_t j = i + 1; j < targets.size(); ++j)
                {
                    // 计算两个框的重叠面积
                    double overlap_area = calculate_overlap_area(targets[i].rois[0].rect, targets[j].rois[0].rect);
                    double area_i = targets[i].rois[0].rect.height * targets[i].rois[0].rect.width;
                    double area_j = targets[j].rois[0].rect.height * targets[j].rois[0].rect.width;

                    // 计算重叠比例
                    double overlap_ratio = overlap_area / std::min(area_i, area_j);

                    // 如果重叠比例超过阈值，则去掉其中一个
                    if (overlap_ratio > 0.8) // 重叠比例阈值可以根据实际情况调整
                    {
                        // 比较面积并决定哪个框需要移除
                        if (area_i < area_j)
                        {
                            overlap_too_much = true; // 当前i框需要被移除
                        }
                        // 否则，j框会被在后续处理中处理
                        break;
                    }
                }
                if (!overlap_too_much)
                {
                    filtered_targets.push_back(targets[i]);
                }
            }
            // 结果赋值给targets
            targets = filtered_targets;
        }

        // 3.最后根据x坐标排序,得到这一帧的最终结果
        std::sort(targets.begin(), targets.end(), [](const ai_msgs::Target& a, const ai_msgs::Target& b)
            { return (a.rois[0].rect.x_offset + a.rois[0].rect.width / 2) < (b.rois[0].rect.x_offset + b.rois[0].rect.width / 2); });

        if (!targets.empty())
        {
            // 保存结果
            frames_targets.push_back(targets);
            return true;
        }
        else
        {
            return false;
        }
    }

    void double_number_voice(uint8_t number1_ID, uint8_t number2_ID, int position_number)
    {
        // 开始发送消息
        std_msgs::UInt8 msg;
        static double voice_speed = 0.4;
        // 点号播报
        msg.data = 20 + position_number;
        for (int i = 0; i < 3; i++)
        {
            msgCenter_ptr->voice_pub.publish(msg);
        }
        ros::Duration(0.1).sleep();
        // 第一个数字
        msg.data = number1_ID;
        if (number1_ID != 20)
        {
            for (int i = 0; i < 3; i++)
            {
                msgCenter_ptr->voice_pub.publish(msg);
            }
            ros::Duration(voice_speed).sleep();
        }
        // 十
        msg.data = 50;
        if (number1_ID != 20)
        {
            for (int i = 0; i < 3; i++)
            {
                msgCenter_ptr->voice_pub.publish(msg);
            }
            ros::Duration(voice_speed).sleep();
        }
        // 第二个数字
        msg.data = number2_ID;
        if (number2_ID != 20)
        {
            for (int i = 0; i < 3; i++)
            {
                msgCenter_ptr->voice_pub.publish(msg);
            }
            ros::Duration(voice_speed).sleep();
        }
        if (number1_ID == 20 && number2_ID == 20)
        {
            msg.data = 20;
            for (size_t i = 0; i < 3; i++)
            {
                msgCenter_ptr->voice_pub.publish(msg);
            }
        }
    }

    void single_number_voice(uint8_t res_number, std::string log_number, int position_number)
    {
        // 开始发送消息
        std_msgs::UInt8 msg;
        static double voice_speed = 0.4;
        // 点号播报
        msg.data = 20 + position_number;
        for (int i = 0; i < 3; i++)
        {
            msgCenter_ptr->voice_pub.publish(msg);
        }
        ros::Duration(0.1).sleep();

        // 根据识别到的类别找对应的ID
        // 第一个数字
        msg.data = res_number;
        for (int i = 0; i < 3; i++)
        {
            msgCenter_ptr->voice_pub.publish(msg);
        }
        std::cout << "识别单个数字结果为" << log_number << std::endl;
        ros::Duration(voice_speed).sleep();
    }

    double calculate_overlap_area(const sensor_msgs::RegionOfInterest& rect1, const sensor_msgs::RegionOfInterest& rect2)
    {
        double x1 = std::max(rect1.x_offset, rect2.x_offset);
        double y1 = std::max(rect1.y_offset, rect2.y_offset);
        double x2 = std::min(rect1.x_offset + rect1.width, rect2.x_offset + rect2.width);
        double y2 = std::min(rect1.y_offset + rect1.height, rect2.y_offset + rect2.height);

        if (x2 > x1 && y2 > y1)
        {
            return (x2 - x1) * (y2 - y1);
        }
        return 0.0;
    }

    std::vector<std::string> frameVoting()
    {
        std::map<std::string, int> twoDigitCount;    // 统计两个数字组合的出现次数
        std::map<std::string, int> singleDigitCount; // 统计单个数字的出现次数
        // 遍历识别结果
        for (auto&& target : frames_targets)
        {
            if (target.size() == 2)
            {
                // 使用两个不同的数字构造组合键
                std::string key = target[0].type + "," + target[1].type;
                twoDigitCount[key]++;
            }
            else if (target.size() == 1)
            {
                singleDigitCount[target[0].type]++;
            }
        }
        if (!twoDigitCount.empty())
        {
            // 找出出现次数最多的两个数字组合
            std::string mostFrequentTwoDigit;
            int maxCount = 0;
            for (const auto& pair : twoDigitCount)
            {
                if (pair.second > maxCount)
                {
                    maxCount = pair.second;
                    mostFrequentTwoDigit = pair.first;
                }
            }
            std::vector<std::string> result;
            size_t commaPos = mostFrequentTwoDigit.find(',');
            result.push_back(mostFrequentTwoDigit.substr(0, commaPos));
            result.push_back(mostFrequentTwoDigit.substr(commaPos + 1));
            return result;
        }
        else if (!singleDigitCount.empty())
        {
            // 找出出现次数最多的单个数字
            std::string mostFrequentSingleDigit;
            int maxCount = 0;
            for (const auto& pair : singleDigitCount)
            {
                if (pair.second > maxCount)
                {
                    maxCount = pair.second;
                    mostFrequentSingleDigit = pair.first;
                }
            }
            return {mostFrequentSingleDigit};
        }
        else
        {
            return {}; // 没有识别结果
        }
    }

    BT::NodeStatus tick() override
    {
        ros::Duration(0.1).sleep();
        // 先清空容器
        frames_targets.clear();
        // 取得多帧
        for (int i = 0; i < 10; i++)
        {
            ros::spinOnce();
            ros::Duration(0.02).sleep();
            msgCenter_ptr->classifyFifteenAndNumbers();
            if (!msgCenter_ptr->numbers_det.targets.empty())
            {
                // 识别结果非空
                identify();
            }
            else
            {
                // 未能识别数字
                continue;
            }
        }

        // 处理这10帧，使用多帧投票法
        if (!frames_targets.empty())
        {
            std::cout << "数字多帧投票法成功" << std::endl;
            std::vector<std::string> res = frameVoting();

            std::cout << "************************************" << std::endl;
            for (auto&& it : res)
            {
                std::cout << it << std::endl;
            }
            std::cout << "************************************" << std::endl;

            if (res.size() == 2)
            {
                // 两个数字
                std::cout << "识别数字结果1为" << res[0] << std::endl;
                std::cout << "识别数字结果2为" << res[1] << std::endl;
                uint8_t number1_ID = msgCenter_ptr->number_map.find(res[0])->second;
                uint8_t number2_ID = msgCenter_ptr->number_map.find(res[1])->second;
                std::thread voiceThread(
                    std::bind(&IdentifyNumber::double_number_voice, this, number1_ID, number2_ID, msgCenter_ptr->currentGoal.number));
                // 将线程分离，使其在后台独立运行
                voiceThread.detach();
                std::cout << "数字语音线程已创建(2位数)" << std::endl;
                return BT::NodeStatus::SUCCESS;
            }
            else if (res.size() == 1)
            {
                // 一个数字
                // 识别数字为一个
                uint8_t res_number = msgCenter_ptr->number_map.find(res[0])->second;
                std::string log_number = res[0];
                std::thread voiceThread(
                    std::bind(&IdentifyNumber::single_number_voice, this, res_number, log_number, msgCenter_ptr->currentGoal.number));
                // 将线程分离，使其在后台独立运行
                voiceThread.detach();
                std::cout << "数字语音线程已创建(1位数)" << std::endl;
                return BT::NodeStatus::SUCCESS;
            }
            else
            {
                std::cout << "未识别到数字" << std::endl;
            }
        }
        else
        {
            std::cout << "数字多帧投票法失败" << std::endl;
            return BT::NodeStatus::FAILURE;
        }
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
    std::vector<std::vector<ai_msgs::Target>> frames_targets;
};

// 细致调整
class PTZRotationSlight : public BT::SyncActionNode
{
public:
    PTZRotationSlight(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        ros::Duration(0.1).sleep();
        std::cout << "细致调整" << std::endl;
        double temp_x = msgCenter_ptr->ptz_x_rough_plan;
        double temp_y = msgCenter_ptr->ptz_y_rough_plan;

        // 识别结果为空,尝试扫描
        static double step = 100;
        static double range = 500;
        geometry_msgs::Twist msg;
        std::cout << FCYN("扫描中") << msgCenter_ptr->actual_scan_times << std::endl;
        // 先向左扫描,然后向右扫描
        if (msgCenter_ptr->actual_scan_times <= msgCenter_ptr->expect_scan_times / 2)
        { // 4 <= 4
            std::cout << "temp_x count < 4 " << temp_x << std::endl;
            msg.linear.x = temp_x - step * msgCenter_ptr->actual_scan_times;
            std::cout << "count < 4 " << msg.linear.x << std::endl;
            msg.linear.y = temp_y;
            if (msg.linear.x > (temp_x - range) && msg.linear.x > 0)
            {
                std::cout << "publish count < 4 " << msg.linear.x << std::endl;
                msgCenter_ptr->degree_pub.publish(msg);
                msgCenter_ptr->actual_scan_times++;
            }
            else
            {
                // 优化，如果已经达到了扫描范围，则停止这个方向的扫描，直接到下一个方向
                std::cout << "count < 4 已经到了扫描范围，直接到下一个方向" << std::endl;
                msgCenter_ptr->actual_scan_times = msgCenter_ptr->expect_scan_times / 2 + 1;
                return BT::NodeStatus::FAILURE;
            }
        }
        else if (msgCenter_ptr->actual_scan_times > msgCenter_ptr->expect_scan_times / 2)
        {
            // 计算当前分段索引（从0开始）
            int right_step_index = msgCenter_ptr->actual_scan_times - (msgCenter_ptr->expect_scan_times / 2) - 1;
            msg.linear.x = temp_x + step * right_step_index; // 分步递增坐标

            msg.linear.y = temp_y;
            if (msg.linear.x < (temp_x + range) && msg.linear.x < 4096)
            {
                msgCenter_ptr->degree_pub.publish(msg);
                msgCenter_ptr->actual_scan_times++;
            }
            else
            {
                msgCenter_ptr->actual_scan_times = msgCenter_ptr->expect_scan_times + 2;
                return BT::NodeStatus::SUCCESS;
            }
        }

        if (msgCenter_ptr->actual_scan_times > msgCenter_ptr->expect_scan_times + 1)
        {
            std::cout << "物资和数字都识别失败了" << std::endl;
            return BT::NodeStatus::SUCCESS;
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

// 识别物资结束之后云台回正
class PTZback : public BT::SyncActionNode
{
public:
    PTZback(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        msgCenter_ptr->isAutoInspectSiteEnabled.store(false, std::memory_order_release);
        geometry_msgs::Twist msg;
        msg.linear.x = 2047;
        msg.linear.y = 2047;
        msg.angular.x = 3000;
        msg.angular.y = 3000;
        msgCenter_ptr->degree_pub.publish(msg);
        msgCenter_ptr->is_first_material = true;
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 放开云台的控制权(让自动巡视接管云台)
class PTZRelease : public BT::SyncActionNode
{
public:
    PTZRelease(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        msgCenter_ptr->isAutoInspectSiteEnabled.store(true, std::memory_order_release);
        std::cout << BOLD(FRED("--------------")) << std::endl;
        std::cout << BOLD(FRED("！！识别物资节点已放开云台！！")) << std::endl;
        std::cout << BOLD(FRED("--------------")) << std::endl;
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 接管云台控制权(不让自动巡视接管云台)
class PTZTakeover : public BT::SyncActionNode
{
public:
    PTZTakeover(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        msgCenter_ptr->isAutoInspectSiteEnabled.store(false, std::memory_order_release);
        std::cout << BOLD(FRED("--------------")) << std::endl;
        std::cout << BOLD(FRED("！！识别物资节点已接管云台！！")) << std::endl;
        std::cout << BOLD(FRED("--------------")) << std::endl;
        return BT::NodeStatus::SUCCESS;
    }
    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 动态计算延迟节点
class DelayByAngleNode : public BT::SyncActionNode
{
public:
    DelayByAngleNode(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        ros::spinOnce();
        // 计算旋转角度
        // std::cout << "ptz_y_rough_plan: " << msgCenter_ptr->ptz_y_rough_plan << " ptz_x_rough_plan: " << msgCenter_ptr->ptz_x_rough_plan <<
        // std::endl;
        double angle = fabs(atan2(msgCenter_ptr->ptz_y_rough_plan - 2047, msgCenter_ptr->ptz_x_rough_plan - 2047));
        double angle_weight = msgCenter_ptr->params_server->getParameter<double>("angle_weight", 800);
        std::cout << "angle_weight: " << angle_weight << std::endl;
        long int ms = static_cast<long int>(round(angle * angle_weight)) + 550;
        // // 计算斜边长度
        // double hypotenuse = std::sqrt(msgCenter_ptr->ptz_y_rough_plan * msgCenter_ptr->ptz_y_rough_plan + msgCenter_ptr->ptz_x_rough_plan *
        // msgCenter_ptr->ptz_x_rough_plan); double hypotenuse_weight = msgCenter_ptr->params_server->getParameter<double>("hypotenuse_weight", 0.05);
        // long int ms = static_cast<long int>(round(hypotenuse * hypotenuse_weight))+550;3pixel
        // std::cout << "ms: " << ms << std::endl;
        // 执行延迟
        std::this_thread::sleep_for(std::chrono::milliseconds(ms));
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 检测是否需要重新收集物资
class ZeroMaterial : public BT::SyncActionNode
{
public:
    ZeroMaterial(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}
    static BT::PortsList providedPorts()
    {
        return {};
    }
    BT::NodeStatus tick() override
    {
        const ros::Time start_time = ros::Time::now(); // 记录开始时间
        const double timeout = 4;
        // msgCenter_ptr->completedCollect2Inspect = true;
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
            if (msgCenter_ptr->remedy_self_goals.empty()) // 补救时,一个点都没去过,所以remedy_self_goals为空
            {
                msgCenter_ptr->currentGoal = msgCenter_ptr->self_goals.back();                // 从尾部取一个goal
                msgCenter_ptr->remedy_self_goals.push_back(msgCenter_ptr->self_goals.back()); // 补救时,已经去过的点,就是true
                std::cout << "重新发送收集失败的点" << msgCenter_ptr->currentGoal.number << std::endl;
                return BT::NodeStatus::FAILURE;
            }
            else
            {
                std::cout << "有一个点收集两次还没收集到" << std::endl;
                return BT::NodeStatus::SUCCESS;
            }
        }
        else
        {
            return BT::NodeStatus::SUCCESS;
        }
    }

private:
    MsgCenter* msgCenter_ptr;
};

class DetectEnemyMaterial : public BT::SyncActionNode
{
public:
    DetectEnemyMaterial(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}
    static BT::PortsList providedPorts()
    {
        return {};
    }
    BT::NodeStatus tick() override
    {
        const ros::Time start_time = ros::Time::now(); // 记录开始时间
        const double wait_time = 2.0;
        // 等待期间持续处理回调
        while (ros::ok() && (ros::Time::now() - start_time).toSec() < wait_time)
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
            if (msgCenter_ptr->enemy_goals.size() > 1)
            {
                for (size_t i = 0; i < msgCenter_ptr->enemy_goals.size(); i++)
                {
                    for (size_t j = 0; j < msgCenter_ptr->visited_enemy_goals.size(); j++)
                    {
                        if (msgCenter_ptr->enemy_goals[i].number == msgCenter_ptr->visited_enemy_goals[j].number)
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
            else if ((msgCenter_ptr->enemy_goals.size() == 1) && msgCenter_ptr->visited_enemy_goals.empty())
            {
                std::cout << "同时满足敌人物资点数=1,并且没有收集过物资" << std::endl;
                msgCenter_ptr->currentGoal = msgCenter_ptr->enemy_goals[0];
                msgCenter_ptr->visited_enemy_goals.push_back(msgCenter_ptr->enemy_goals[0]);
                return BT::NodeStatus::FAILURE;
            }
            else
            {
                std::cout << "敌人物资点数<=1,但是已收集过物资" << std::endl;
                return BT::NodeStatus::SUCCESS;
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

// 判断是否是图像需要放大的点
class IsEnlarge : public BT::SyncActionNode
{
public:
    IsEnlarge(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}
    static BT::PortsList providedPorts()
    {
        return {};
    }
    BT::NodeStatus tick() override
    {
        if (std::find(msgCenter_ptr->enlarge_points_list.begin(), msgCenter_ptr->enlarge_points_list.end(), msgCenter_ptr->currentGoal.number)
            != msgCenter_ptr->enlarge_points_list.end())
        {
            std::cout << "需要放大" << std::endl;
            std_msgs::Bool msg;
            msg.data = true;
            for (int i = 0; i < 3; i++)
            {
                msgCenter_ptr->image_enlarge_pub.publish(msg);
            }
        }
        else
        {
            std::cout << "不需要放大" << std::endl;
            std_msgs::Bool msg;
            msg.data = false;
            for (int i = 0; i < 3; i++)
            {
                msgCenter_ptr->image_enlarge_pub.publish(msg);
            }
        }
        return BT::NodeStatus::SUCCESS;
    }

private:
    MsgCenter* msgCenter_ptr;
};

#endif