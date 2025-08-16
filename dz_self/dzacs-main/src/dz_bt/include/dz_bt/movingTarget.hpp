#ifndef MOVINGTARGET_HPP
#define MOVINGTARGET_HPP
#include <actionlib/client/simple_action_client.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <behaviortree_cpp/bt_factory.h>
#include <cmath> // 包含 M_PI
#include <dz_bt/MsgCenter.hpp>
#include <dz_bt/utils.hpp>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Vector3.h>
#include <iostream>
#include <move_base_msgs/MoveBaseAction.h>
#include <ros/ros.h>
#include <std_srvs/Empty.h>
#include <tf/tf.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vector>

#define PI 3.1415926

// 判断当前目标点是否去打靶子
class IsShootTargetRequired : public BT::SyncActionNode
{
public:
    IsShootTargetRequired(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr), material_arr({3, 4, 5, 8, 7, 9, 12, 14, 18})
    {}

    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus tick() override
    {
        int number = msgCenter_ptr->currentGoal.number;
        for (auto&& i : material_arr)
        {
            if (number == i)
            {
                return BT::NodeStatus::SUCCESS;
            }
        }
        return BT::NodeStatus::FAILURE;
    }

private:
    MsgCenter* msgCenter_ptr;
    std::vector<int> material_arr;
};

// 将目标设置为射击移动靶的区域
class ChangeGoal2MovingTarget : public BT::SyncActionNode
{
public:
    ChangeGoal2MovingTarget(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        msgCenter_ptr->currentGoal = msgCenter_ptr->target_area[0];
        std::cout << "已将目标点设置为打靶区域" << std::endl;
        return BT::NodeStatus::SUCCESS;
    }
    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 在射击移动靶的区域中停车
class TargetStop : public BT::SyncActionNode
{
public:
    TargetStop(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}
    BT::NodeStatus tick() override
    {
        // 停车的两种情况:到达点或者已经可以打靶了
        if (isArrive() || checkAble2Shoot())
        {
            std::cout << "打靶停车成功！" << std::endl;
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

    bool isArrive()
    {
        ros::spinOnce();
        double x = msgCenter_ptr->car_pose.pose.pose.position.x;
        double y = msgCenter_ptr->car_pose.pose.pose.position.y;
        double distance = sqrt(pow(x - msgCenter_ptr->currentGoal.pos_x, 2) + pow(y - msgCenter_ptr->currentGoal.pos_y, 2));
        // std::cout << "distance:" << distance << std::endl;
        double distance2park = msgCenter_ptr->params_server->getParameter<double>("movingTargetDistance2Park", 0.7);
        if (distance < distance2park)
        {
            std::cout << "距离到了" << std::endl;
            return true;
        }
        else
        {
            return false;
        }
    }

    bool checkAble2Shoot()
    {
        ros::spinOnce();

        if (msgCenter_ptr->classifyTargetsAndVehicles())
        {
            this->targets = msgCenter_ptr->light_on_move.targets;
            // 排序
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
            targets.erase(std::remove_if(targets.begin(), targets.end(), [this](const ai_msgs::Target& target)
                              { return !(target.rois[0].confidence >= 0.7 && (target.rois[0].rect.width * target.rois[0].rect.height) >= 400); }),
                targets.end());
            if (!this->targets.empty())
            {
                // 设置面积阈值
                static double area_threshold = 2500;
                double area = targets.begin()->rois[0].rect.height * targets.begin()->rois[0].rect.width;
                if (area > area_threshold && targets.begin()->rois[0].confidence > 0.85)
                {
                    std::cout << "我看到了,进入射击区域: " << area << std::endl;
                    std::cout << "confidence: " << targets.begin()->rois[0].confidence << std::endl;
                    return true;
                }
                else
                {
                    return false;
                }
            }
            else
            {
                return false;
            }
        }
        else
        {
            return false;
        }
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
    std::vector<ai_msgs::Target> targets;
};

// 这个节点的原理类似于识别八号物资,即不管在哪个方位,小车的云台相机都能较为精准的转向移动靶的中心位置
class CameraAimAtTarget : public BT::SyncActionNode
{
public:
    CameraAimAtTarget(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {
        movingTarget.x = 1.17;
        movingTarget.y = 1.95;
        movingTarget.z = 1.57; // yaw角
    }
    double calculateYawBasedOnMaterialNumber()
    {
        double dx = movingTarget.x - x_;
        double dy = movingTarget.y - y_;
        return (dx == 0) ? 0 : atan(dx / dy);
    }
    void publishTwist()
    {
        geometry_msgs::Twist twist;

        // 当前小车的yaw回到世界坐标x轴转换关系（用云台的旋转来表现，实际小车并没有旋转，云台摄像头与x轴平行）
        double yaw_1_theta = 512 * (theta_ / (PI / 4));

        // 从世界坐标x轴转到理想位置所需的yaw !!!
        yaw_1_theta -= 1023;

        // 计算图片与小车的夹角;
        double yaw_2 = calculateYawBasedOnMaterialNumber();
        // 转换为云台角度
        double yaw_2_theta = 512 * (yaw_2 / (PI / 4));

        twist.linear.x = 2047 + yaw_1_theta + yaw_2_theta;

        if (twist.linear.x < 0)
        {
            twist.linear.x += 4096;
        }
        if (twist.linear.x > 4096)
        {
            twist.linear.x -= 4096;
        }

        // std::cout << "==调试twist.linear.x: " << twist.linear.x << std::endl;
        twist.linear.y = 1960;

        twist.angular.x = 3000;
        twist.angular.y = 3000;

        msgCenter_ptr->degree_pub.publish(twist);
    }

    BT::NodeStatus tick() override
    {
        ros::Duration(1.0).sleep();
        if (msgCenter_ptr)
        {
            ros::spinOnce();
            x_ = msgCenter_ptr->car_pose.pose.pose.position.x;
            y_ = msgCenter_ptr->car_pose.pose.pose.position.y;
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
    geometry_msgs::Vector3 movingTarget; // 此处是因为不想自己自定义结构体，所以复用geometry_msgs/Vector3
    // geometry_msgs::Vector3 movingTargetGoalCar; // 小车需要去的目标点，到这个点打移动靶
    double x_;
    double y_;
    double theta_;
};

class ShootMovingTarget : public BT::SyncActionNode
{
public:
    ShootMovingTarget(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr), last_shot_count(0), timeout(2)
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
        std::cout << "开始打移动靶" << std::endl;
        std::cout << "最大射击次数:" << msgCenter_ptr->max_shot_target_times << std::endl;
        ros::Duration(1.0).sleep();
        ros::Time start_time = ros::Time::now();
        ros::Rate rate(30);
        const ros::Duration shot_interval(0.7); // 激光发射间隔1秒
        while (ros::ok())
        {
            ros::spinOnce();
            if (msgCenter_ptr->classifyTargetsAndVehicles())
            {
                int width = 640;
                int height = 480;
                // 拷贝
                this->light_det_copy = msgCenter_ptr->light_det.targets;

                std::sort(light_det_copy.begin(), light_det_copy.end(),
                    [](const ai_msgs::Target& a, const ai_msgs::Target& b)
                    {
                        if (a.rois[0].rect.y_offset == b.rois[0].rect.y_offset)
                        {
                            // 如果高度相等就比较面积大小,面积大的优先级高
                            return a.rois[0].rect.height * a.rois[0].rect.width >= b.rois[0].rect.height * b.rois[0].rect.width;
                        }
                        return a.rois[0].rect.y_offset > b.rois[0].rect.y_offset;
                    });
                // std::sort(light_det_copy.begin(), light_det_copy.end(), [](const ai_msgs::Target& a, const ai_msgs::Target& b)
                //     { return a.rois[0].rect.height * a.rois[0].rect.width >= b.rois[0].rect.height * b.rois[0].rect.width; });

                // 移除
                light_det_copy.erase(std::remove_if(light_det_copy.begin(), light_det_copy.end(),
                                         [this](const ai_msgs::Target& target)
                                         {
                                             return !(target.rois[0].confidence
                                                          >= msgCenter_ptr->params_server->getParameter<double>("confidence_threthold", 0.9)
                                                      && (target.rois[0].rect.width * target.rois[0].rect.height)
                                                             >= msgCenter_ptr->params_server->getParameter<double>("area_threthold", 1000));
                                         }),
                    light_det_copy.end());

                if (!this->light_det_copy.empty())
                {
                    // 更新等待时间
                    start_time = ros::Time::now();
                    // 计算偏差
                    double box_center_x = light_det_copy.begin()->rois[0].rect.x_offset + light_det_copy.begin()->rois[0].rect.width / 2;
                    double box_center_y = light_det_copy.begin()->rois[0].rect.y_offset + light_det_copy.begin()->rois[0].rect.height / 2;

                    int box_length = std::max(light_det_copy.begin()->rois[0].rect.height, light_det_copy.begin()->rois[0].rect.width);
                    std::cout << "识别框的高为:" << light_det_copy.begin()->rois[0].rect.height
                              << " 识别框的宽为:" << light_det_copy.begin()->rois[0].rect.width << std::endl;
                    int buchan = int(double(box_length) * 0.45 - 19.6);
                    std::cout << "buchan: " << buchan << std::endl;
                    double displace_coefficientdouble = msgCenter_ptr->params_server->getParameter<double>("displace_coefficientdouble", 1.1);
                    // int error_laser_camera = msgCenter_ptr->params_server->getParameter<int>("error_laser_camera", 10);
                    msgCenter_ptr->offset_center_x = box_center_x - width / 2;
                    msgCenter_ptr->offset_center_y = box_center_y - height / 2 + buchan;
                    target_ptz_pos.linear.x = msgCenter_ptr->ptz_pos.linear.x + displace_coefficientdouble * msgCenter_ptr->offset_center_x;
                    double pitch_y = msgCenter_ptr->ptz_pos.linear.y + msgCenter_ptr->offset_center_y;
                    target_ptz_pos.linear.y = pitch_y < 2000.0 ? 2000.0 : pitch_y;
                    target_ptz_pos.angular.x = ptzPidControl(target_ptz_pos.linear.x, msgCenter_ptr->ptz_pos.linear.x);
                    target_ptz_pos.angular.y = ptzPidControl(target_ptz_pos.linear.y, msgCenter_ptr->ptz_pos.linear.y);
                    msgCenter_ptr->degree_pub.publish(target_ptz_pos); // 发布云台位姿与舵机速度

                    double limit_x = light_det_copy.begin()->rois[0].rect.width;
                    double limit_y = light_det_copy.begin()->rois[0].rect.height;
                    double centerDC_move = msgCenter_ptr->params_server->getParameter<double>("centerDC_move", 0.6);
                    double offset_center_x_limit = centerDC_move * limit_x;
                    double offset_center_y_limit = centerDC_move * limit_y;
                    if (abs(msgCenter_ptr->offset_center_x) < offset_center_x_limit
                        && abs(msgCenter_ptr->offset_center_y) < (offset_center_y_limit + abs(buchan))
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
                    // std::cout << "没检测到移动靶,只检测到了no_loight,等待中..." << std::endl;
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
    int last_shot_count;
    int current_shot_count;
    std::vector<ai_msgs::Target> light_det_copy;
    geometry_msgs::Twist target_ptz_pos;
    // 超时时间
    double timeout;

    // 记录之前的PID参数
    double prev_p;
    double prev_i;
    double prev_d;
    double prev_error;
    double prev_max_speed;
    double prev_sampling_time;
    ros::Time last_shot_time_ = ros::Time(0);
};
#endif