#ifndef ATTACKENEMY_HPP
#define ATTACKENEMY_HPP
#include <ai_msgs/PerceptionTargets.h>
#include <algorithm>
#include <behaviortree_cpp/behavior_tree.h>
#include <behaviortree_cpp/bt_factory.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <dz_bt/MsgCenter.hpp>
#include <dz_bt/goal.hpp>
#include <dz_bt/utils.hpp>
#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/Twist.h>
#include <iomanip>
#include <iostream>
#include <nav_msgs/OccupancyGrid.h>
#include <opencv2/opencv.hpp>
#include <random>
#include <ros/ros.h>
#include <sensor_msgs/RegionOfInterest.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/convert.h>
#include <tf2/utils.h>
#include <thread>
#define PI 3.1415926

class AttackEnemyStateMachine : public BT::SyncActionNode
{
public:
    AttackEnemyStateMachine(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr), last_shot_count(0)
    {
        // 记录之前的PID参数(初始化)
        prev_p = msgCenter_ptr->params_server->getParameter<double>("eKp", 1.0);                          // 稳定的比例增益
        prev_i = msgCenter_ptr->params_server->getParameter<double>("eKi", 0);                            // 更低的积分增益
        prev_d = msgCenter_ptr->params_server->getParameter<double>("eKd", 0);                            // 减小的微分增益
        prev_max_speed = msgCenter_ptr->params_server->getParameter<double>("e_max_speed", 3000);         // 最大速度限制
        prev_sampling_time = msgCenter_ptr->params_server->getParameter<double>("e_sampling_time", 0.01); // 采样时间 (10Hz)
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

    static BT::PortsList providedPorts()
    {
        return {};
    }

    // 筛选灯光
    void filter_light_best_results(std::vector<ai_msgs::Target>& targets)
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
                                  target.rois[0].confidence >= msgCenter_ptr->params_server->getParameter<double>("ecar_confidence_threthold", 0.9)
                                  && (target.rois[0].rect.width * target.rois[0].rect.height)
                                         >= msgCenter_ptr->params_server->getParameter<double>("ecar_area_threthold", 1000));
                          }),
            targets.end());
    }

    // 筛选车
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

    BT::NodeStatus tick()
    {
        // 检测是否看到敌人
        ros::spinOnce();
        if (msgCenter_ptr->classifyTargetsAndVehicles())
        {
            // 拷贝一份
            this->car_copy = msgCenter_ptr->car_det.targets;
            this->light_on_car_copy = msgCenter_ptr->light_on_car.targets;
            // 筛选车
            filter_car_best_results(car_copy);
            if (!car_copy.empty())
            {
                std::cout << "AttackEnemyStateMachine: 识别到敌人" << std::endl;
                filter_light_best_results(light_on_car_copy);
                // 计算距离
                if (!light_on_car_copy.empty())
                {
                    // 计算距离首先判断light_on_car_copy是否为空,如果不为空,则使用light来计算距离
                    std::cout << "使用light计算距离" << std::endl;
                    calculateDistance(light_on_car_copy);
                    attack_by_light();
                    return BT::NodeStatus::SUCCESS;
                }
                else
                {
                    // 为空,用car来计算距离
                    std::cout << "使用car计算距离" << std::endl;
                    calculateDistance(car_copy);
                    attack_by_car();
                    return BT::NodeStatus::SUCCESS;
                }
            }
            else
            {
                // std::cout << "AttackEnemyStateMachine: car为空,可能是置信度太低了" << std::endl;
                return BT::NodeStatus::FAILURE;
            }
        }
        else
        {
            // pointCloudProcess();
            // std::cout << "AttackEnemyStateMachine: light_and_car_det为空,没有看到敌人" << std::endl;
            return BT::NodeStatus::FAILURE;
        }
    }

    void attack_by_car()
    {
        // 先判断距离能不能打
        if (msgCenter_ptr->distance2Enemy < msgCenter_ptr->params_server->getParameter<double>("enemy_distance_threshold", 0.5))
        {
            std::cout << "car距离可以打击敌人" << std::endl;
            // 根据car的识别框找到light
            track_light();
        }
        else
        {
            std::cout << "car距离不能打击敌人" << std::endl;
        }
    }

    void track_light()
    {
        double center_x = car_copy.begin()->rois[0].rect.x_offset + car_copy.begin()->rois[0].rect.width / 2;
        double offset = center_x - 320;
        double k = 1.2;
        geometry_msgs::Twist twist;
        twist.linear.x = msgCenter_ptr->ptz_pos.linear.x + k * offset;
        twist.linear.y = 2047;
        twist.angular.x = 2000;
        twist.angular.y = 2000;
        msgCenter_ptr->degree_pub.publish(twist);
        ros::Duration(0.5).sleep();

        // 检查是不是有灯光
        ros::spinOnce();
        if (!msgCenter_ptr->light_det.targets.empty())
        {
            std::cout << "转头发现敌人!" << std::endl;
            // 发现就直接打
            shot_by_light();
            return;
        }
        else
        {
            std::cout << "转头后没有发现敌人" << std::endl;
            return;
        }
    }

    void attack_by_light()
    {
        std::cout << "light判断是否能打击敌人 distance2Enemy: " << msgCenter_ptr->distance2Enemy << std::endl;
        // 先判断距离能不能打
        if (msgCenter_ptr->distance2Enemy < msgCenter_ptr->params_server->getParameter<double>("enemy_distance_threshold", 0.5))
        {
            std::cout << "light距离可以打击敌人" << std::endl;
            geometry_msgs::Twist twist;
            twist.linear.x = 0;
            twist.angular.z = 0;
            for (int i = 0; i < 3; i++)
            {
                msgCenter_ptr->cmd_vel_pub.publish(twist);
            }
            std::cout << "light停车成功,开始打击敌人" << std::endl;
            // 用light来计算
            shot_by_light();
            std::cout << "light射击完毕,正在退出.." << std::endl;
            return;
        }
        else
        {
            std::cout << "light距离不能打击敌人" << std::endl;
        }
    }

    void shot_by_light()
    {
        std::cout << "最大射击次数:" << msgCenter_ptr->params_server->getParameter<int>("max_enemy_shot_times", 5) << std::endl;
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
                this->light_on_car_copy = msgCenter_ptr->light_det.targets;

                // 对识别结果根据置信度来排序,从大到小
                std::sort(light_on_car_copy.begin(), light_on_car_copy.end(),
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
                light_on_car_copy.erase(std::remove_if(light_on_car_copy.begin(), light_on_car_copy.end(),
                                            [this](const ai_msgs::Target& target)
                                            {
                                                // 删除条件：置信度小于阈值 || 面积小于阈值
                                                return (target.rois[0].confidence
                                                           < msgCenter_ptr->params_server->getParameter<double>("ecar_confidence_threthold", 0.9))
                                                       || (target.rois[0].rect.width * target.rois[0].rect.height
                                                           < msgCenter_ptr->params_server->getParameter<int>("ecar_area_threthold", 1000));
                                            }),
                    light_on_car_copy.end());

                if (!this->light_on_car_copy.empty())
                {
                    // 更新等待时间
                    start_time = ros::Time::now();
                    // 计算偏差
                    double box_center_x = light_on_car_copy.begin()->rois[0].rect.x_offset + light_on_car_copy.begin()->rois[0].rect.width / 2;
                    double box_center_y = light_on_car_copy.begin()->rois[0].rect.y_offset + light_on_car_copy.begin()->rois[0].rect.height / 2;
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
                            std::cout << "打击敌人射击次数" << msgCenter_ptr->target_shot_times << std::endl;
                        }
                        int max_enemy_shot_times = msgCenter_ptr->params_server->getParameter<int>("max_enemy_shot_times", 5);
                        if (msgCenter_ptr->target_shot_times >= max_enemy_shot_times)
                        {
                            std::cout << "msgCenter_ptr->target_shot_times: " << msgCenter_ptr->target_shot_times << std::endl;
                            std::cout << "射击次数够了,正在退出..." << std::endl;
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
                        std::cout << "超时,执行度或面积太低了" << std::endl;
                        return;
                    }
                    std::cout << "执行度或面积太低了,等待中..." << std::endl;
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

    void calculateDistance(std::vector<ai_msgs::Target>& computational_object)
    {
        // 敌方车辆中心点
        double enemy_car_center_x = computational_object.begin()->rois[0].rect.x_offset + computational_object.begin()->rois[0].rect.width / 2;
        double enemy_car_center_y = computational_object.begin()->rois[0].rect.y_offset + computational_object.begin()->rois[0].rect.height / 2;

        // 相机内参矩阵
        cv::Mat K = (cv::Mat_<double>(3, 3) << 993.0897, 0, 331.9970, 0, 993.1167, 251.0711, 0, 0, 1);

        // 畸变系数 (k1, k2, p1, p2, k3)
        cv::Mat dist_coeffs = (cv::Mat_<double>(5, 1) << 0.0111, 0.1097, 0, 0, 0);
        double res = pixel_to_angle(enemy_car_center_x, enemy_car_center_y, K, dist_coeffs);
        msgCenter_ptr->enemy2camera_angle = res;
        std::cout << "CameraTargetAngleCalculator: (degree)" << std::to_string(res * (180.0 / M_PI)) << std::endl;

        // 角度有了之后计算距离的位置
        if (pointCloudProcess())
        {
            return;
        }
        else
        {
            return;
        }
    }

    // 计算角度
    double pixel_to_angle(double enemy_car_center_x, double enemy_car_center_y, const cv::Mat& K, const cv::Mat& dist_coeffs)
    {
        // 归一化
        double x_norm = (enemy_car_center_x - K.at<double>(0, 2)) / K.at<double>(0, 0);
        double y_norm = (enemy_car_center_y - K.at<double>(1, 2)) / K.at<double>(1, 1);

        // 径向畸变校正
        double k1 = dist_coeffs.at<double>(0, 0);
        double k2 = dist_coeffs.at<double>(1, 0);
        double r2 = x_norm * x_norm + y_norm * y_norm;
        double x_corr = x_norm * (1 + k1 * r2 + k2 * r2 * r2);
        double y_corr = y_norm * (1 + k1 * r2 + k2 * r2 * r2);

        // 计算角度
        double theta_x = std::atan(x_corr);
        double theta_y = std::atan(y_corr);

        return theta_x;
    }

    void publishMarker(const geometry_msgs::PoseStamped& point)
    {
        visualization_msgs::Marker marker;
        marker.header = point.header;
        marker.ns = "target";
        marker.id = 0;
        marker.type = visualization_msgs::Marker::SPHERE;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose.position = point.pose.position;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = marker.scale.y = marker.scale.z = 0.1; // 10cm球体
        marker.color.r = 1.0;
        marker.color.g = 0.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0;                 // 红色不透明
        marker.lifetime = ros::Duration(0.1); // 显示100ms

        msgCenter_ptr->enemy_marker_pub.publish(marker);
    }

    bool pointCloudProcess()
    {
        // 确保有有效的目标角度
        if (msgCenter_ptr->enemy2camera_angle == 0.0)
        {
            ROS_WARN("No target angle set, skipping scan processing");
            return false;
        }

        // 1. 获取变换关系
        geometry_msgs::TransformStamped base_to_camera, base_to_laser;

        try
        {
            // 获取base_link到camera_link的变换,这里使用雷达扫描的真实时间戳
            base_to_camera = msgCenter_ptr->tf_buffer.lookupTransform("base_link", "camera_link", msgCenter_ptr->lidar_point_cloud.header.stamp,
                ros::Duration(1.0));

            // 获取base_link到laser的变换
            base_to_laser = msgCenter_ptr->tf_buffer.lookupTransform("base_link", msgCenter_ptr->lidar_point_cloud.header.frame_id,
                msgCenter_ptr->lidar_point_cloud.header.stamp, ros::Duration(1.0));
        }
        catch (tf2::TransformException& ex)
        {
            ROS_WARN("TF lookup failed: %s", ex.what());
            return false;
        }

        // 2. 处理雷达点云
        int laser_id = 0;
        int min_yawdiff_id = 0;
        double min_yawdiff = 100; // 寻找到的点云角度和计算的角度的差值
        // std::cout << "相机坐标系中的敌人与x轴的夹角弧度值:" << msgCenter_ptr->enemy2camera_angle
        // << std::endl;
        for (size_t i = 0; i < msgCenter_ptr->lidar_point_cloud.ranges.size(); ++i)
        {
            // 跳过无效点
            if (!std::isfinite(msgCenter_ptr->lidar_point_cloud.ranges[i])
                || msgCenter_ptr->lidar_point_cloud.ranges[i] < msgCenter_ptr->lidar_point_cloud.range_min
                || msgCenter_ptr->lidar_point_cloud.ranges[i] > msgCenter_ptr->lidar_point_cloud.range_max)
            {
                continue;
            }
            // 计算当前点的角度（雷达坐标系）
            double angle = msgCenter_ptr->lidar_point_cloud.angle_min + i * msgCenter_ptr->lidar_point_cloud.angle_increment;
            // 创建点（雷达坐标系）
            geometry_msgs::PointStamped point_laser;
            point_laser.header = msgCenter_ptr->lidar_point_cloud.header;
            // 雷达提供的是极坐标系上的点,需要转换成笛卡尔坐标系,即直角坐标系
            point_laser.point.x = msgCenter_ptr->lidar_point_cloud.ranges[i] * cos(angle);
            point_laser.point.y = msgCenter_ptr->lidar_point_cloud.ranges[i] * sin(angle);
            point_laser.point.z = 0.0; // 2D激光雷达

            // 转换到camera_link坐标系
            geometry_msgs::PointStamped point_camera;
            msgCenter_ptr->tf_buffer.transform(point_laser, point_camera, "camera_link");
            // std::cout << "相机坐标系的x:" << point_camera.point.x << std::endl;
            // std::cout << "相机坐标系的y:" << point_camera.point.y << std::endl;
            // 计算点在相机坐标系中的弧度
            double point_angle_camera = -atan2(point_camera.point.y, point_camera.point.x);
            // std::cout << "雷达发出去的点在相机坐标系中的弧度:" << point_angle_camera <<
            // std::endl;
            // 计算弧度差
            double yaw_diff = fabs(point_angle_camera - msgCenter_ptr->enemy2camera_angle);
            // std::cout << "雷达点云(相机坐标系)和敌人实际中心点的弧度之差:" << yaw_diff <<
            // std::endl;
            // std::cout << "雷达发出的第" << i << "个点与雷达的距离:" <<
            // msgCenter_ptr->lidar_point_cloud.ranges[i] << std::endl;
            // 寻找最接近目标弧度的点
            if (yaw_diff < min_yawdiff)
            {
                min_yawdiff = yaw_diff;
                min_yawdiff_id = i;
            }
        }
        laser_id = min_yawdiff_id;
        msgCenter_ptr->distance2Enemy = getEnemyPose(laser_id);
        std::cout << FRED("SearchEnemyPose: 敌人和我的距离") << msgCenter_ptr->distance2Enemy << std::endl;
        return true;
    }

    double getEnemyPose(int laser_id)
    {
        geometry_msgs::PoseStamped pose_base;       // 敌人相对base_link的坐标
        geometry_msgs::PoseStamped best_pose_laser; // 最佳的雷达点
        geometry_msgs::PoseStamped pose_map;        // 敌人相对map的坐标

        double scan_angle = msgCenter_ptr->lidar_point_cloud.angle_min + laser_id * msgCenter_ptr->lidar_point_cloud.angle_increment;

        best_pose_laser.pose.position.x = msgCenter_ptr->lidar_point_cloud.ranges[laser_id] * cos(scan_angle);
        best_pose_laser.pose.position.y = msgCenter_ptr->lidar_point_cloud.ranges[laser_id] * sin(scan_angle);
        best_pose_laser.pose.position.z = 0;
        tf2::Quaternion q;
        q.setRPY(0, 0, scan_angle);
        best_pose_laser.pose.orientation = tf2::toMsg(q);
        best_pose_laser.header = msgCenter_ptr->lidar_point_cloud.header;

        msgCenter_ptr->tf_buffer.transform(best_pose_laser, pose_base, "base_link", ros::Duration(0.05));
        msgCenter_ptr->tf_buffer.transform(best_pose_laser, pose_map, "map", ros::Duration(0.05));
        msgCenter_ptr->enemy_pose_base = pose_base;
        msgCenter_ptr->enemy_pose_map = pose_map;
        publishMarker(msgCenter_ptr->enemy_pose_base);

        double enemy_x = msgCenter_ptr->enemy_pose_map.pose.position.x;
        double enemy_y = msgCenter_ptr->enemy_pose_map.pose.position.y;
        double x_ = msgCenter_ptr->car_pose.pose.pose.position.x;
        double y_ = msgCenter_ptr->car_pose.pose.pose.position.y;
        double enemy2me_distance = sqrt(pow(x_ - enemy_x, 2) + pow(y_ - enemy_y, 2));
        // std::cout << "lidar_point_cloud.ranges[laser_id]:" <<
        // msgCenter_ptr->lidar_point_cloud.ranges[laser_id] << std::endl;
        return enemy2me_distance;
    }

private:
    MsgCenter* msgCenter_ptr;
    std::vector<ai_msgs::Target> car_copy;
    std::vector<ai_msgs::Target> light_on_car_copy;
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

// 攻击敌人具体实现
class AttackEnemy : public BT::SyncActionNode
{
private:
    KalmanBoxTracker kalmanTracker;
    PIDController_ pidController_x;
    PIDController_ pidController_y;

public:
    AttackEnemy(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr), light_of_car(std::vector<ai_msgs::Target>{}), isOnCar(false),kalmanTracker(msgCenter_ptr)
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
    }

    void filter_light_best_results(std::vector<ai_msgs::Target>& targets)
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
                                  target.rois[0].confidence >= msgCenter_ptr->params_server->getParameter<double>("ecar_confidence_threthold", 0.9)
                                  && (target.rois[0].rect.width * target.rois[0].rect.height)
                                         >= msgCenter_ptr->params_server->getParameter<double>("ecar_area_threthold", 1000));
                          }),
            targets.end());
    }

    void calculate_offset_center()
    {
        ros::spinOnce();
        msgCenter_ptr->classifyTargetsAndVehicles();
        // 拷贝一份(车上的灯光)
        this->light_of_car = msgCenter_ptr->light_det.targets;
        int width = 640;
        int height = 480;

        if (!light_of_car.empty())
        {
            // 从车上的靶子中选择一个最有价值的（比如置信度最高的）来计算偏移量
            double box_center_x = light_of_car.begin()->rois[0].rect.x_offset + light_of_car.begin()->rois[0].rect.width / 2;
            double box_center_y = light_of_car.begin()->rois[0].rect.y_offset + light_of_car.begin()->rois[0].rect.height / 2;

            //========计算敌人偏移量==========//
            // new:使用卡尔曼滤波计算
            if (kalmanTracker.is_find)
            {
                kalmanTracker.update(
                    cv::Rect(box_center_x, box_center_y, light_of_car.begin()->rois[0].rect.width, light_of_car.begin()->rois[0].rect.height));
                cv::Rect predict_box = kalmanTracker.predict();
                msgCenter_ptr->offset_center_x = predict_box.x - width / 2;
                msgCenter_ptr->offset_center_y = predict_box.y - height / 2;
                // cv::Rect box_state = kalmanTracker.get_state();
                // msgCenter_ptr->offset_center_x = box_state.x - width / 2;
                // msgCenter_ptr->offset_center_y = box_state.y - height / 2;
            }
            else
            {
                kalmanTracker.init_Kalman(
                    cv::Rect(box_center_x, box_center_y, light_of_car.begin()->rois[0].rect.width, light_of_car.begin()->rois[0].rect.height));
                // cv::Rect predict_box = kalmanTracker.predict();
                msgCenter_ptr->offset_center_x = box_center_x - width / 2;
                msgCenter_ptr->offset_center_y = box_center_y - height / 2;
            }

            // old
            // msgCenter_ptr->offset_center_x = box_center_x - width / 2;
            // msgCenter_ptr->offset_center_y = box_center_y - height / 2;

            // this->car_result = msgCenter_ptr->car_det.targets;
            // filter_car_best_results(car_result);
            // isOnCar = msgCenter_ptr->isInside(light_of_car.begin()->rois[0].rect,
            // msgCenter_ptr->car_det.targets.begin()->rois[0].rect);
        }
        else
        {
            if (kalmanTracker.is_find)
            {
                kalmanTracker.update_nobbox();
                cv::Rect box_state = kalmanTracker.get_state();
                msgCenter_ptr->offset_center_x = box_state.x - width / 2;
                msgCenter_ptr->offset_center_y = box_state.y - height / 2;
            }
        }
    }

    double ptzPidControl(int target_pose, int current_pose)
    {
        // 静态变量用于存储 PID 状态
        static double prev_error = 0.0;
        static double integral = 0.0;
        static double filtered_derivative = 0.0;

        double eKp = msgCenter_ptr->params_server->getParameter<double>("eKp", 2.0);                        // 稳定的比例增益
        double eKi = msgCenter_ptr->params_server->getParameter<double>("eKi", 0.01);                       // 更低的积分增益
        double eKd = msgCenter_ptr->params_server->getParameter<double>("eKd", 0.03);                       // 减小的微分增益
        double max_speed = msgCenter_ptr->params_server->getParameter<double>("e_max_speed", 3700);         // 最大速度限制
        double sampling_time = msgCenter_ptr->params_server->getParameter<double>("e_sampling_time", 0.01); // 采样时间 (10Hz)

        // 检测是否参数发生变化
        if (eKp != prev_p || eKi != prev_i || eKd != prev_d || max_speed != prev_max_speed || sampling_time != prev_sampling_time)
        {
            // 参数有变化,清空积分项和微分项
            integral = 0.0;
            filtered_derivative = 0.0;
            prev_error = 0.0;
            // 重新记录参数
            prev_p = eKp;
            prev_i = eKi;
            prev_d = eKd;
            prev_max_speed = max_speed;
            prev_sampling_time = sampling_time;
            std::cout << "PID参数已更新" << std::endl;
        }

        // 计算误差
        double error = static_cast<double>(target_pose - current_pose);

        // 更新积分项（带限幅）
        integral += error * sampling_time;
        integral = std::clamp(integral, -max_speed / (2.0 * eKi), max_speed / (2.0 * eKi));

        // 微分项更新并滤波
        double derivative = (error - prev_error) / sampling_time;
        filtered_derivative = 0.8 * filtered_derivative + 0.2 * derivative;

        // PID 控制计算
        double speed = eKp * error + eKi * integral + eKd * filtered_derivative;
        // double speed = kp * error;

        // 对速度取绝对值
        speed = std::abs(speed);

        // 使用 std::clamp 限幅
        speed = std::clamp(speed, 0.0, max_speed);

        // 更新前一次误差
        prev_error = error;

        return speed;
    }

    void publishLaser()
    {
        ros::spinOnce();
        if (!msgCenter_ptr->light_and_car_det.targets.empty())
        {
            calculate_offset_center();
            double k_x_p = msgCenter_ptr->params_server->getParameter<double>("k_x_p", 1);
            double k_y_p = msgCenter_ptr->params_server->getParameter<double>("k_y_p", 1);
            double buchan = msgCenter_ptr->params_server->getParameter<double>("buchan", 0.01);

            double offset_x = pidController_x.calculate(msgCenter_ptr->offset_center_x);
            double offset_y = pidController_y.calculate(msgCenter_ptr->offset_center_y);

            target_ptz_pos.linear.x = msgCenter_ptr->ptz_pos.linear.x + offset_x;
            target_ptz_pos.linear.y = msgCenter_ptr->ptz_pos.linear.y + offset_y + buchan;

            // target_ptz_pos.linear.x = msgCenter_ptr->ptz_pos.linear.x + k_x_p * msgCenter_ptr->offset_center_x;
            // target_ptz_pos.linear.y = msgCenter_ptr->ptz_pos.linear.y + k_y_p * msgCenter_ptr->offset_center_y + buchan;

            // target_ptz_pos.angular.x = ptzPidControl(target_ptz_pos.linear.x, msgCenter_ptr->ptz_pos.linear.x);
            // target_ptz_pos.angular.y = ptzPidControl(target_ptz_pos.linear.y, msgCenter_ptr->ptz_pos.linear.y);
            if (abs(msgCenter_ptr->offset_center_x) < 30 && abs(msgCenter_ptr->offset_center_y) < 30)
            {
                target_ptz_pos.angular.x = 2000;
                target_ptz_pos.angular.y = 2000;
            }
            else
            {
                target_ptz_pos.angular.x = 3000;
                target_ptz_pos.angular.y = 3000;
            }

            msgCenter_ptr->degree_pub.publish(target_ptz_pos); // 发布云台位姿与舵机速度
            double offset_center_x_limit = msgCenter_ptr->params_server->getParameter<double>("offset_center_x_limit", 10);
            double offset_center_y_limit = msgCenter_ptr->params_server->getParameter<double>("offset_center_y_limit", 10);

            if (abs(msgCenter_ptr->offset_center_x) < offset_center_x_limit && abs(msgCenter_ptr->offset_center_y) < offset_center_y_limit)
            {
                std_msgs::UInt8 shotdata;
                shotdata.data = 1;
                msgCenter_ptr->laser_pub.publish(shotdata);
                ros::Duration(0.01).sleep();
                shotdata.data = 0;
                msgCenter_ptr->laser_pub.publish(shotdata);
            }
            else if (msgCenter_ptr->light_and_car_det.targets.empty())
            {
                // 未检测到目标
                std_msgs::UInt8 shotdata;
                shotdata.data = 0;
                msgCenter_ptr->laser_pub.publish(shotdata);
            }
        }
        else
        {
            std::cout << "AttackEnemy: light_and_car_det.targets为空" << std::endl;
        }
    }
    BT::NodeStatus tick() override
    {
        publishLaser();
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
    geometry_msgs::Twist target_ptz_pos;
    std::vector<ai_msgs::Target> light_of_car;
    std::vector<ai_msgs::Target> car_result;
    bool isOnCar;
    // 记录之前的PID参数
    double prev_p;
    double prev_i;
    double prev_d;
    double prev_error;
    double prev_max_speed;
    double prev_sampling_time;
};

// 根据距离判断是否需要追踪
class IsTrackEnemyRequired : public BT::SyncActionNode
{
public:
    IsTrackEnemyRequired(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        if (msgCenter_ptr->distance2Enemy > msgCenter_ptr->params_server->getParameter<double>("pursuit_distance_threshold", 1.0))
        {
            std::cout << "IsTrackEnemyRequired: 这个距离需要追踪" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        else
        {
            std::cout << "IsTrackEnemyRequired: 这个距离不需要追踪" << std::endl;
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

// 检测是否被敌人攻击(用于反击)
class DetectionAttack : public BT::SyncActionNode
{
public:
    DetectionAttack(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        ros::Duration(0.1).sleep();
        ros::spinOnce();
        // 判断是否被攻击
        std::cout << "检测是否被攻击" << std::endl;
        std::cout << std::to_string(msgCenter_ptr->hit_and_hp.data[2]) << std::endl;

        if (msgCenter_ptr->hit_and_hp.data[2] == 0x10)
        {
            std::cout << "44444444" << std::endl;
            // 如果没有被攻击,就直接返回SUCCESS，选择节点不执行下面的节点
            return BT::NodeStatus::SUCCESS;
        }
        else
        {
            // 被攻击了，就返回FAILURE，选择节点会执行下面的节点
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

// 反击的具体实现
class BeatBack : public BT::SyncActionNode
{
public:
    BeatBack(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus tick() override
    {
        // 左侧 1024 2047
        std::cout << "1111111" << std::endl;
        std::cout << std::to_string(msgCenter_ptr->hit_and_hp.data[2]) << std::endl;
        if (msgCenter_ptr->hit_and_hp.data[2] == 0x02)
        {
            std::cout << "左侧" << std::endl;
            geometry_msgs::Twist twist;
            twist.linear.x = 1024;
            twist.linear.y = 2047;
            twist.angular.x = 3000;
            twist.angular.y = 3000;
            msgCenter_ptr->degree_pub.publish(twist);
            std::cout << "左侧被攻击，进行反击" << std::endl;
            ros::Duration(0.1).sleep();
            return BT::NodeStatus::FAILURE;
        }

        // 前侧 2047 2047
        else if (msgCenter_ptr->hit_and_hp.data[2] == 0x01)
        {
            std::cout << "222222" << std::endl;
            geometry_msgs::Twist twist;
            twist.linear.x = 2047;
            twist.linear.y = 2047;
            twist.angular.x = 3000;
            twist.angular.y = 3000;
            msgCenter_ptr->degree_pub.publish(twist);
            std::cout << "前侧被攻击，进行反击" << std::endl;
            ros::Duration(0.1).sleep();
            return BT::NodeStatus::FAILURE;
        }
        // 右侧 3071 2047
        else if (msgCenter_ptr->hit_and_hp.data[2] == 0x03)
        {
            geometry_msgs::Twist twist;
            twist.linear.x = 3071;
            twist.linear.y = 2047;
            twist.angular.x = 3000;
            twist.angular.y = 3000;
            msgCenter_ptr->degree_pub.publish(twist);
            std::cout << "右侧被攻击，进行反击" << std::endl;
            ros::Duration(0.1).sleep();
            return BT::NodeStatus::FAILURE;
        }

        // 后侧 0 2047
        else if (msgCenter_ptr->hit_and_hp.data[2] == 0x04)
        {
            geometry_msgs::Twist twist;
            twist.linear.x = 0;
            twist.linear.y = 2047;
            twist.angular.x = 3000;
            twist.angular.y = 3000;
            msgCenter_ptr->degree_pub.publish(twist);
            std::cout << "后侧被攻击，进行反击" << std::endl;
            ros::Duration(0.1).sleep();
            return BT::NodeStatus::FAILURE;
        }
        // 无意义,消除警告
        std::cout << "BeatBack消除警告" << std::endl;
        return BT::NodeStatus::FAILURE;
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 计算敌人位置
class CalculateEnemyPosition : public BT::SyncActionNode
{
public:
    CalculateEnemyPosition(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}
    static BT::PortsList providedPorts()
    {
        return {};
    }

    void publishMarker(const geometry_msgs::PoseStamped& point)
    {
        visualization_msgs::Marker marker;
        marker.header = point.header;
        marker.ns = "target";
        marker.id = 0;
        marker.type = visualization_msgs::Marker::SPHERE;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose.position = point.pose.position;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = marker.scale.y = marker.scale.z = 0.1; // 10cm球体
        marker.color.r = 1.0;
        marker.color.g = 0.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0;                 // 红色不透明
        marker.lifetime = ros::Duration(0.1); // 显示100ms

        msgCenter_ptr->enemy_marker_pub.publish(marker);
    }
    void pointCloudProcess()
    {
        ros::spinOnce();
        // 确保有有效的目标角度
        if (msgCenter_ptr->enemy2camera_angle == 0.0)
        {
            ROS_WARN("No target angle set, skipping scan processing");
            return;
        }

        // 1. 获取变换关系
        geometry_msgs::TransformStamped base_to_camera, base_to_laser;

        try
        {
            // 获取base_link到camera_link的变换,这里使用雷达扫描的真实时间戳
            base_to_camera = msgCenter_ptr->tf_buffer.lookupTransform("base_link", "camera_link", msgCenter_ptr->lidar_point_cloud.header.stamp,
                ros::Duration(1.0));

            // 获取base_link到laser的变换
            base_to_laser = msgCenter_ptr->tf_buffer.lookupTransform("base_link", msgCenter_ptr->lidar_point_cloud.header.frame_id,
                msgCenter_ptr->lidar_point_cloud.header.stamp, ros::Duration(1.0));
        }
        catch (tf2::TransformException& ex)
        {
            ROS_WARN("TF lookup failed: %s", ex.what());
            return;
        }

        // 2. 处理雷达点云
        int laser_id = 0;
        int min_yawdiff_id = 0;
        double min_yawdiff = 100; // 寻找到的点云角度和计算的角度的差值
        // std::cout << "相机坐标系中的敌人与x轴的夹角弧度值:" << msgCenter_ptr->enemy2camera_angle
        // << std::endl;
        for (size_t i = 0; i < msgCenter_ptr->lidar_point_cloud.ranges.size(); ++i)
        {
            // 跳过无效点
            if (!std::isfinite(msgCenter_ptr->lidar_point_cloud.ranges[i])
                || msgCenter_ptr->lidar_point_cloud.ranges[i] < msgCenter_ptr->lidar_point_cloud.range_min
                || msgCenter_ptr->lidar_point_cloud.ranges[i] > msgCenter_ptr->lidar_point_cloud.range_max)
            {
                continue;
            }
            // 计算当前点的角度（雷达坐标系）
            double angle = msgCenter_ptr->lidar_point_cloud.angle_min + i * msgCenter_ptr->lidar_point_cloud.angle_increment;
            // 创建点（雷达坐标系）
            geometry_msgs::PointStamped point_laser;
            point_laser.header = msgCenter_ptr->lidar_point_cloud.header;
            // 雷达提供的是极坐标系上的点,需要转换成笛卡尔坐标系,即直角坐标系
            point_laser.point.x = msgCenter_ptr->lidar_point_cloud.ranges[i] * cos(angle);
            point_laser.point.y = msgCenter_ptr->lidar_point_cloud.ranges[i] * sin(angle);
            point_laser.point.z = 0.0; // 2D激光雷达

            // 转换到camera_link坐标系
            geometry_msgs::PointStamped point_camera;
            msgCenter_ptr->tf_buffer.transform(point_laser, point_camera, "camera_link");

            // std::cout << "相机坐标系的x:" << point_camera.point.x << std::endl;
            // std::cout << "相机坐标系的y:" << point_camera.point.y << std::endl;

            // 计算点在相机坐标系中的弧度
            double point_angle_camera = -atan2(point_camera.point.y, point_camera.point.x);
            // std::cout << "雷达发出去的点在相机坐标系中的弧度:" << point_angle_camera <<
            // std::endl;

            // 计算弧度差
            double yaw_diff = fabs(point_angle_camera - msgCenter_ptr->enemy2camera_angle);
            // std::cout << "雷达点云(相机坐标系)和敌人实际中心点的弧度之差:" << yaw_diff <<
            // std::endl;

            // std::cout << "雷达发出的第" << i << "个点与雷达的距离:" <<
            // msgCenter_ptr->lidar_point_cloud.ranges[i] << std::endl;

            // 寻找最接近目标弧度的点
            if (yaw_diff < min_yawdiff)
            {
                min_yawdiff = yaw_diff;
                min_yawdiff_id = i;
            }
        }
        laser_id = min_yawdiff_id;
        msgCenter_ptr->distance2Enemy = getEnemyPose(laser_id);
        std::cout << FRED("SearchEnemyPose: 敌人和我的距离") << msgCenter_ptr->distance2Enemy << std::endl;
    }
    double getEnemyPose(int laser_id)
    {
        geometry_msgs::PoseStamped pose_base;       // 敌人相对base_link的坐标
        geometry_msgs::PoseStamped best_pose_laser; // 最佳的雷达点
        geometry_msgs::PoseStamped pose_map;        // 敌人相对map的坐标

        double scan_angle = msgCenter_ptr->lidar_point_cloud.angle_min + laser_id * msgCenter_ptr->lidar_point_cloud.angle_increment;

        best_pose_laser.pose.position.x = msgCenter_ptr->lidar_point_cloud.ranges[laser_id] * cos(scan_angle);
        best_pose_laser.pose.position.y = msgCenter_ptr->lidar_point_cloud.ranges[laser_id] * sin(scan_angle);
        best_pose_laser.pose.position.z = 0;
        tf2::Quaternion q;
        q.setRPY(0, 0, scan_angle);
        best_pose_laser.pose.orientation = tf2::toMsg(q);
        best_pose_laser.header = msgCenter_ptr->lidar_point_cloud.header;

        msgCenter_ptr->tf_buffer.transform(best_pose_laser, pose_base, "base_link", ros::Duration(0.05));
        msgCenter_ptr->tf_buffer.transform(best_pose_laser, pose_map, "map", ros::Duration(0.05));
        msgCenter_ptr->enemy_pose_base = pose_base;
        msgCenter_ptr->enemy_pose_map = pose_map;
        publishMarker(msgCenter_ptr->enemy_pose_base);

        double enemy_x = msgCenter_ptr->enemy_pose_map.pose.position.x;
        double enemy_y = msgCenter_ptr->enemy_pose_map.pose.position.y;
        double x_ = msgCenter_ptr->car_pose.pose.pose.position.x;
        double y_ = msgCenter_ptr->car_pose.pose.pose.position.y;
        double enemy2me_distance = sqrt(pow(x_ - enemy_x, 2) + pow(y_ - enemy_y, 2));
        // std::cout << "lidar_point_cloud.ranges[laser_id]:" <<
        // msgCenter_ptr->lidar_point_cloud.ranges[laser_id] << std::endl;
        return enemy2me_distance;
    }

    void filter_light_best_results(std::vector<ai_msgs::Target>& targets)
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
                                  target.rois[0].confidence >= msgCenter_ptr->params_server->getParameter<double>("ecar_confidence_threthold", 0.9)
                                  && (target.rois[0].rect.width * target.rois[0].rect.height)
                                         >= msgCenter_ptr->params_server->getParameter<double>("ecar_area_threthold", 1000));
                          }),
            targets.end());
    }

    BT::NodeStatus tick() override
    {
        ros::Duration(0.1).sleep(); // TODO: 可以修改
        ros::spinOnce();
        msgCenter_ptr->classifyTargetsAndVehicles();
        // 选择车上靶子来计算
        if (msgCenter_ptr->light_on_car.targets.empty())
        {
            // 这个情况不太可能
            std::cout << "CameraTargetAngleCalculator: light_on_car为空" << std::endl;
            return BT::NodeStatus::SUCCESS; // TODO:修改,可以返回Failure
        }

        light_target = msgCenter_ptr->light_on_car.targets;

        // 筛选
        filter_light_best_results(light_target);

        if (!light_target.empty())
        {
            // 敌方车辆中心点
            double enemy_car_center_x = light_target.begin()->rois[0].rect.x_offset + light_target.begin()->rois[0].rect.width / 2;
            double enemy_car_center_y = light_target.begin()->rois[0].rect.y_offset + light_target.begin()->rois[0].rect.height / 2;

            // 相机内参矩阵
            cv::Mat K = (cv::Mat_<double>(3, 3) << 993.0897, 0, 331.9970, 0, 993.1167, 251.0711, 0, 0, 1);

            // 畸变系数 (k1, k2, p1, p2, k3)
            cv::Mat dist_coeffs = (cv::Mat_<double>(5, 1) << 0.0111, 0.1097, 0, 0, 0);
            double res = pixel_to_angle(enemy_car_center_x, enemy_car_center_y, K, dist_coeffs);
            msgCenter_ptr->enemy2camera_angle = res;
            std::cout << "CameraTargetAngleCalculator: (degree)" << std::to_string(res * (180.0 / M_PI)) << std::endl;

            // 角度有了之后计算距离的位置
            pointCloudProcess();
            return BT::NodeStatus::SUCCESS;
        }
        else
        {
            std::cout << "CameraTargetAngleCalculator: light_target为空" << std::endl;
            return BT::NodeStatus::FAILURE;
        }
    }

    // 计算角度
    double pixel_to_angle(double enemy_car_center_x, double enemy_car_center_y, const cv::Mat& K, const cv::Mat& dist_coeffs)
    {
        // 归一化
        double x_norm = (enemy_car_center_x - K.at<double>(0, 2)) / K.at<double>(0, 0);
        double y_norm = (enemy_car_center_y - K.at<double>(1, 2)) / K.at<double>(1, 1);

        // 径向畸变校正
        double k1 = dist_coeffs.at<double>(0, 0);
        double k2 = dist_coeffs.at<double>(1, 0);
        double r2 = x_norm * x_norm + y_norm * y_norm;
        double x_corr = x_norm * (1 + k1 * r2 + k2 * r2 * r2);
        double y_corr = y_norm * (1 + k1 * r2 + k2 * r2 * r2);

        // 计算角度
        double theta_x = std::atan(x_corr);
        double theta_y = std::atan(y_corr);

        return theta_x;
    }

private:
    MsgCenter* msgCenter_ptr;
    std::vector<ai_msgs::Target> light_target;
};

// 转动云台,巡视场地(试图寻找敌人)
class InspectSite : public BT::SyncActionNode
{
public:
    InspectSite(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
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
            static std::thread ptzRotationThread(std::bind(&InspectSite::ptzRotation, this));
            // 将线程分离，使其在后台独立运行
            ptzRotationThread.detach();
            is_first_time = false;
            std::cout << "线程已创建" << std::endl;
        }
        return BT::NodeStatus::SUCCESS;
    }

    void ptzRotation()
    {
        geometry_msgs::Twist ptz_pos;
        int count = 1;
        ptz_pos.angular.x = 3000;
        ptz_pos.angular.y = 3000;
        ptz_pos.linear.y = 2200;
        int step = 100;
        while (ros::ok())
        {
            ros::Duration(0.5).sleep();
            // if (msgCenter_ptr->isAutoInspectSiteEnabled)
            // {
            //     // 先左转
            //     if (count <= 4)
            //     {
            //         ptz_pos.linear.x = 2047 + count * step;
            //         msgCenter_ptr->degree_pub.publish(ptz_pos);
            //         count++;
            //     }
            //     // 再右转
            //     else if (count > 4 && count <= 8)
            //     {
            //         ptz_pos.linear.x = 2047 - (count - 4) * step;
            //         msgCenter_ptr->degree_pub.publish(ptz_pos);
            //         count++;
            //     }
            //     else
            //     {
            //         count = 1;
            //     }
            // }
        }
    }

private:
    MsgCenter* msgCenter_ptr;
};

class StartAWM : public BT::SyncActionNode
{
public:
    StartAWM(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        static int count = 3;
        geometry_msgs::Twist twist;
        std_msgs::UInt8 shotdata;
        for (int i = 0; i < 10; i++)
        {
            twist.linear.x = 1360;
            twist.linear.y = 2040;
            twist.angular.x = 3000;
            twist.angular.y = 3000;
            msgCenter_ptr->degree_pub.publish(twist);
            std::cout << "转头击打" << std::endl;
            ros::Duration(0.1).sleep();
        }
        ros::Duration(0.2).sleep();
        for (int j = 0; j < count; j++)
        {
            shotdata.data = 1;
            msgCenter_ptr->laser_pub.publish(shotdata);
            ros::Duration(0.2).sleep();
            shotdata.data = 0;
            msgCenter_ptr->laser_pub.publish(shotdata);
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
                return BT::NodeStatus::FAILURE;
            }
            else
            {
                std::cout << "DetectEnemyVisibility: 置信度太低了" << std::endl;
                // return BT::NodeStatus::FAILURE;
                return BT::NodeStatus::SUCCESS;
            }
        }
        else
        {
            std::cout << "DetectEnemyVisibility: 没有识别到灯光和靶子和车" << std::endl;
            // return BT::NodeStatus::FAILURE;
            return BT::NodeStatus::SUCCESS;
        }
    }

private:
    MsgCenter* msgCenter_ptr;
    std::vector<ai_msgs::Target> car_copy;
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
        see_enemy();

        // 确保动作服务器就绪
        if (!msgCenter_ptr->ac_send_goal_ptr->waitForServer(ros::Duration(0.1)))
        {
            ROS_WARN("Action server not available!");
            return BT::NodeStatus::FAILURE;
        }
        this->light_on_car_copy = msgCenter_ptr->light_det.targets;
        double distance = calculateEnemyDistance(light_on_car_copy);
        ros::spinOnce();
        // 将当前目标点设置为敌人位置
        std::cout << "敌人位置: x = " << msgCenter_ptr->enemy_pose_map.pose.position.x << " y = " << msgCenter_ptr->enemy_pose_map.pose.position.y
                  << std::endl;
        geometry_msgs::PoseStamped goal_pose = pickSafeGoal();
        msgCenter_ptr->currentGoal = Position(goal_pose);
        move_base_msgs::MoveBaseGoal move_base_goal;
        move_base_goal.target_pose = goal_pose; // 将 PoseStamped 赋值给 MoveBaseGoal 的字段
        msgCenter_ptr->ac_send_goal_ptr->sendGoal(move_base_goal);

        // // 发送目标
        // if (is_enemy_visible == false)
        // {
        //     msgCenter_ptr->ac_send_goal_ptr->sendGoal(move_base_goal);
        // }

        return BT::NodeStatus::FAILURE;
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

    void see_enemy()
    {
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
                is_enemy_visible = true;
            }
            else
            {
                std::cout << "DetectEnemyVisibility: 置信度太低了" << std::endl;
                is_enemy_visible = false;
                ;
            }
        }
        else
        {
            std::cout << "DetectEnemyVisibility: 没有识别到灯光和靶子和车" << std::endl;
            is_enemy_visible = false;
        }
    }

    double getEnemyPose(int laser_id)
    {
        geometry_msgs::PoseStamped pose_base;       // 敌人相对base_link的坐标
        geometry_msgs::PoseStamped best_pose_laser; // 最佳的雷达点
        geometry_msgs::PoseStamped pose_map;        // 敌人相对map的坐标

        double scan_angle = msgCenter_ptr->lidar_point_cloud.angle_min + laser_id * msgCenter_ptr->lidar_point_cloud.angle_increment;

        best_pose_laser.pose.position.x = msgCenter_ptr->lidar_point_cloud.ranges[laser_id] * cos(scan_angle);
        best_pose_laser.pose.position.y = msgCenter_ptr->lidar_point_cloud.ranges[laser_id] * sin(scan_angle);
        best_pose_laser.pose.position.z = 0;
        tf2::Quaternion q;
        q.setRPY(0, 0, scan_angle);
        best_pose_laser.pose.orientation = tf2::toMsg(q);
        best_pose_laser.header = msgCenter_ptr->lidar_point_cloud.header;

        msgCenter_ptr->tf_buffer.transform(best_pose_laser, pose_base, "base_link", ros::Duration(0.05));
        msgCenter_ptr->tf_buffer.transform(best_pose_laser, pose_map, "map", ros::Duration(0.05));
        msgCenter_ptr->enemy_pose_base = pose_base;
        msgCenter_ptr->enemy_pose_map = pose_map;
        publishMarker(msgCenter_ptr->enemy_pose_base);

        double enemy_x = msgCenter_ptr->enemy_pose_map.pose.position.x;
        double enemy_y = msgCenter_ptr->enemy_pose_map.pose.position.y;
        double x_ = msgCenter_ptr->car_pose.pose.pose.position.x;
        double y_ = msgCenter_ptr->car_pose.pose.pose.position.y;
        double enemy2me_distance = sqrt(pow(x_ - enemy_x, 2) + pow(y_ - enemy_y, 2));
        // std::cout << "lidar_point_cloud.ranges[laser_id]:" <<
        // msgCenter_ptr->lidar_point_cloud.ranges[laser_id] << std::endl;
        return enemy2me_distance;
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

    double calculateEnemyDistance(std::vector<ai_msgs::Target>& computational_object)
    {
        if (computational_object.empty())
        {
            std::cerr << "Empty computational object, cannot calculate distance" << std::endl;
            return -1.0;
        }

        // 1. 计算目标中心点像素坐标
        ai_msgs::Roi rect = computational_object.begin()->rois[0];
        double enemy_car_center_x = rect.rect.x_offset + rect.rect.width / 2;
        double enemy_car_center_y = rect.rect.y_offset + rect.rect.height / 2;

        // 2. 像素坐标转角度（弧度）
        // 相机内参矩阵
        cv::Mat K = (cv::Mat_<double>(3, 3) << 993.0897, 0, 331.9970, 0, 993.1167, 251.0711, 0, 0, 1);
        // 畸变系数
        cv::Mat dist_coeffs = (cv::Mat_<double>(5, 1) << 0.0111, 0.1097, 0, 0, 0);

        // 归一化处理
        double x_norm = (enemy_car_center_x - K.at<double>(0, 2)) / K.at<double>(0, 0);
        double y_norm = (enemy_car_center_y - K.at<double>(1, 2)) / K.at<double>(1, 1);

        // 径向畸变校正
        double k1 = dist_coeffs.at<double>(0);
        double k2 = dist_coeffs.at<double>(1);
        double r2 = x_norm * x_norm + y_norm * y_norm;
        double x_corr = x_norm * (1 + k1 * r2 + k2 * r2 * r2);
        double y_corr = y_norm * (1 + k1 * r2 + k2 * r2 * r2);

        // 计算角度（水平方向）
        double target_angle = std::atan(x_corr);
        msgCenter_ptr->enemy2camera_angle = target_angle;
        std::cout << "Target angle: " << std::fixed << std::setprecision(2) << (target_angle * (180.0 / M_PI)) << " degrees" << std::endl;

        // 3. 获取坐标变换
        if (msgCenter_ptr->lidar_point_cloud.ranges.empty())
        {
            std::cerr << "Lidar data not available" << std::endl;
            return -1.0;
        }

        geometry_msgs::TransformStamped base_to_camera, base_to_laser;
        try
        {
            base_to_camera = msgCenter_ptr->tf_buffer.lookupTransform("base_link", "camera_link", msgCenter_ptr->lidar_point_cloud.header.stamp,
                ros::Duration(1.0));

            base_to_laser = msgCenter_ptr->tf_buffer.lookupTransform("base_link", msgCenter_ptr->lidar_point_cloud.header.frame_id,
                msgCenter_ptr->lidar_point_cloud.header.stamp, ros::Duration(1.0));
        }
        catch (tf2::TransformException& ex)
        {
            std::cerr << "TF lookup failed: " << ex.what() << std::endl;
            return -1.0;
        }

        // 4. 在点云中搜索最近角度匹配点
        int best_point_idx = -1;
        double min_angle_diff = std::numeric_limits<double>::max();

        for (size_t i = 0; i < msgCenter_ptr->lidar_point_cloud.ranges.size(); ++i)
        {
            // 跳过无效点
            if (!std::isfinite(msgCenter_ptr->lidar_point_cloud.ranges[i])
                || msgCenter_ptr->lidar_point_cloud.ranges[i] < msgCenter_ptr->lidar_point_cloud.range_min
                || msgCenter_ptr->lidar_point_cloud.ranges[i] > msgCenter_ptr->lidar_point_cloud.range_max)
            {
                continue;
            }

            // 计算当前激光点的角度
            double laser_angle = msgCenter_ptr->lidar_point_cloud.angle_min + i * msgCenter_ptr->lidar_point_cloud.angle_increment;

            // 创建激光坐标系中的点
            geometry_msgs::PointStamped laser_point;
            laser_point.header = msgCenter_ptr->lidar_point_cloud.header;
            laser_point.point.x = msgCenter_ptr->lidar_point_cloud.ranges[i] * std::cos(laser_angle);
            laser_point.point.y = msgCenter_ptr->lidar_point_cloud.ranges[i] * std::sin(laser_angle);
            laser_point.point.z = 0.0;

            try
            {
                // 转换到相机坐标系
                geometry_msgs::PointStamped camera_point;
                msgCenter_ptr->tf_buffer.transform(laser_point, camera_point, "camera_link");

                // 计算点在相机坐标系中的角度
                double point_angle = -std::atan2(camera_point.point.y, camera_point.point.x);

                // 计算角度差
                double angle_diff = std::abs(point_angle - target_angle);
                if (angle_diff < min_angle_diff)
                {
                    min_angle_diff = angle_diff;
                    best_point_idx = i;
                }
            }
            catch (tf2::TransformException& ex)
            {
                std::cerr << "Point transform failed: " << ex.what() << std::endl;
            }
        }

        if (best_point_idx == -1)
        {
            std::cerr << "No valid point found in point cloud" << std::endl;
            return -1.0;
        }

        // 5. 计算敌人位置和距离
        // 计算激光点在地图坐标系中的位置
        double angle = msgCenter_ptr->lidar_point_cloud.angle_min + best_point_idx * msgCenter_ptr->lidar_point_cloud.angle_increment;

        geometry_msgs::PoseStamped laser_pose;
        laser_pose.header = msgCenter_ptr->lidar_point_cloud.header;
        laser_pose.pose.position.x = msgCenter_ptr->lidar_point_cloud.ranges[best_point_idx] * std::cos(angle);
        laser_pose.pose.position.y = msgCenter_ptr->lidar_point_cloud.ranges[best_point_idx] * std::sin(angle);
        laser_pose.pose.position.z = 0;

        // 设置方向
        tf2::Quaternion q;
        q.setRPY(0, 0, angle);
        laser_pose.pose.orientation = tf2::toMsg(q);

        // 转换到地图坐标系
        geometry_msgs::PoseStamped map_pose;
        try
        {
            msgCenter_ptr->tf_buffer.transform(laser_pose, map_pose, "map", ros::Duration(0.1));
        }
        catch (tf2::TransformException& ex)
        {
            std::cerr << "Map transform failed: " << ex.what() << std::endl;
            return -1.0;
        }

        // 存储敌人位置
        msgCenter_ptr->enemy_pose_map = map_pose;

        // 发布标记
        visualization_msgs::Marker marker;
        marker.header = map_pose.header;
        marker.ns = "target";
        marker.id = 0;
        marker.type = visualization_msgs::Marker::SPHERE;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose.position = map_pose.pose.position;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = marker.scale.y = marker.scale.z = 0.1;
        marker.color.r = 1.0;
        marker.color.g = 0.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0;
        marker.lifetime = ros::Duration(0.1);
        msgCenter_ptr->enemy_marker_pub.publish(marker);

        // 计算与自车的欧氏距离
        double dx = msgCenter_ptr->car_pose.pose.pose.position.x - map_pose.pose.position.x;
        double dy = msgCenter_ptr->car_pose.pose.pose.position.y - map_pose.pose.position.y;
        double distance = std::sqrt(dx * dx + dy * dy);

        // 更新消息中心
        msgCenter_ptr->distance2Enemy = distance;

        return distance;
    }

    void calculateDistance(std::vector<ai_msgs::Target>& computational_object)
    {
        // 敌方车辆中心点
        double enemy_car_center_x = computational_object.begin()->rois[0].rect.x_offset + computational_object.begin()->rois[0].rect.width / 2;
        double enemy_car_center_y = computational_object.begin()->rois[0].rect.y_offset + computational_object.begin()->rois[0].rect.height / 2;

        // 相机内参矩阵
        cv::Mat K = (cv::Mat_<double>(3, 3) << 993.0897, 0, 331.9970, 0, 993.1167, 251.0711, 0, 0, 1);

        // 畸变系数 (k1, k2, p1, p2, k3)
        cv::Mat dist_coeffs = (cv::Mat_<double>(5, 1) << 0.0111, 0.1097, 0, 0, 0);
        double res = pixel_to_angle(enemy_car_center_x, enemy_car_center_y, K, dist_coeffs);
        msgCenter_ptr->enemy2camera_angle = res;
        std::cout << "CameraTargetAngleCalculator: (degree)" << std::to_string(res * (180.0 / M_PI)) << std::endl;

        // 角度有了之后计算距离的位置
        if (pointCloudProcess())
        {
            return;
        }
        else
        {
            return;
        }
    }

    // 计算角度
    double pixel_to_angle(double enemy_car_center_x, double enemy_car_center_y, const cv::Mat& K, const cv::Mat& dist_coeffs)
    {
        // 归一化
        double x_norm = (enemy_car_center_x - K.at<double>(0, 2)) / K.at<double>(0, 0);
        double y_norm = (enemy_car_center_y - K.at<double>(1, 2)) / K.at<double>(1, 1);

        // 径向畸变校正
        double k1 = dist_coeffs.at<double>(0, 0);
        double k2 = dist_coeffs.at<double>(1, 0);
        double r2 = x_norm * x_norm + y_norm * y_norm;
        double x_corr = x_norm * (1 + k1 * r2 + k2 * r2 * r2);
        double y_corr = y_norm * (1 + k1 * r2 + k2 * r2 * r2);

        // 计算角度
        double theta_x = std::atan(x_corr);
        double theta_y = std::atan(y_corr);

        return theta_x;
    }

    void publishMarker(const geometry_msgs::PoseStamped& point)
    {
        visualization_msgs::Marker marker;
        marker.header = point.header;
        marker.ns = "target";
        marker.id = 0;
        marker.type = visualization_msgs::Marker::SPHERE;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose.position = point.pose.position;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = marker.scale.y = marker.scale.z = 0.1; // 10cm球体
        marker.color.r = 1.0;
        marker.color.g = 0.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0;                 // 红色不透明
        marker.lifetime = ros::Duration(0.1); // 显示100ms

        msgCenter_ptr->enemy_marker_pub.publish(marker);
    }

    bool pointCloudProcess()
    {
        // 确保有有效的目标角度
        if (msgCenter_ptr->enemy2camera_angle == 0.0)
        {
            ROS_WARN("No target angle set, skipping scan processing");
            return false;
        }

        // 1. 获取变换关系
        geometry_msgs::TransformStamped base_to_camera, base_to_laser;

        try
        {
            // 获取base_link到camera_link的变换,这里使用雷达扫描的真实时间戳
            base_to_camera = msgCenter_ptr->tf_buffer.lookupTransform("base_link", "camera_link", msgCenter_ptr->lidar_point_cloud.header.stamp,
                ros::Duration(1.0));

            // 获取base_link到laser的变换
            base_to_laser = msgCenter_ptr->tf_buffer.lookupTransform("base_link", msgCenter_ptr->lidar_point_cloud.header.frame_id,
                msgCenter_ptr->lidar_point_cloud.header.stamp, ros::Duration(1.0));
        }
        catch (tf2::TransformException& ex)
        {
            ROS_WARN("TF lookup failed: %s", ex.what());
            return false;
        }

        // 2. 处理雷达点云
        int laser_id = 0;
        int min_yawdiff_id = 0;
        double min_yawdiff = 100; // 寻找到的点云角度和计算的角度的差值
        // std::cout << "相机坐标系中的敌人与x轴的夹角弧度值:" << msgCenter_ptr->enemy2camera_angle
        // << std::endl;
        for (size_t i = 0; i < msgCenter_ptr->lidar_point_cloud.ranges.size(); ++i)
        {
            // 跳过无效点
            if (!std::isfinite(msgCenter_ptr->lidar_point_cloud.ranges[i])
                || msgCenter_ptr->lidar_point_cloud.ranges[i] < msgCenter_ptr->lidar_point_cloud.range_min
                || msgCenter_ptr->lidar_point_cloud.ranges[i] > msgCenter_ptr->lidar_point_cloud.range_max)
            {
                continue;
            }
            // 计算当前点的角度（雷达坐标系）
            double angle = msgCenter_ptr->lidar_point_cloud.angle_min + i * msgCenter_ptr->lidar_point_cloud.angle_increment;
            // 创建点（雷达坐标系）
            geometry_msgs::PointStamped point_laser;
            point_laser.header = msgCenter_ptr->lidar_point_cloud.header;
            // 雷达提供的是极坐标系上的点,需要转换成笛卡尔坐标系,即直角坐标系
            point_laser.point.x = msgCenter_ptr->lidar_point_cloud.ranges[i] * cos(angle);
            point_laser.point.y = msgCenter_ptr->lidar_point_cloud.ranges[i] * sin(angle);
            point_laser.point.z = 0.0; // 2D激光雷达

            // 转换到camera_link坐标系
            geometry_msgs::PointStamped point_camera;
            msgCenter_ptr->tf_buffer.transform(point_laser, point_camera, "camera_link");
            // std::cout << "相机坐标系的x:" << point_camera.point.x << std::endl;
            // std::cout << "相机坐标系的y:" << point_camera.point.y << std::endl;
            // 计算点在相机坐标系中的弧度
            double point_angle_camera = -atan2(point_camera.point.y, point_camera.point.x);
            // std::cout << "雷达发出去的点在相机坐标系中的弧度:" << point_angle_camera <<
            // std::endl;
            // 计算弧度差
            double yaw_diff = fabs(point_angle_camera - msgCenter_ptr->enemy2camera_angle);
            // std::cout << "雷达点云(相机坐标系)和敌人实际中心点的弧度之差:" << yaw_diff <<
            // std::endl;
            // std::cout << "雷达发出的第" << i << "个点与雷达的距离:" <<
            // msgCenter_ptr->lidar_point_cloud.ranges[i] << std::endl;
            // 寻找最接近目标弧度的点
            if (yaw_diff < min_yawdiff)
            {
                min_yawdiff = yaw_diff;
                min_yawdiff_id = i;
            }
        }
        laser_id = min_yawdiff_id;
        msgCenter_ptr->distance2Enemy = getEnemyPose(laser_id);
        std::cout << FRED("SearchEnemyPose: 敌人和我的距离") << msgCenter_ptr->distance2Enemy << std::endl;
        return true;
    }

private:
    MsgCenter* msgCenter_ptr;
    std::vector<ai_msgs::Target> light_on_car_copy; // 拷贝一份灯光识别结果
    std::vector<ai_msgs::Target> car_copy;
    bool is_enemy_visible = -1; // 是否识别到敌人
};

class Stop2Shot : public BT::SyncActionNode
{
public:
    Stop2Shot(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr), last_shot_time_(0), current_shot_count(0), last_shot_count(0), chase(false),
          this_round_shot_count(0)
    {}

    BT::NodeStatus tick() override
    {
        msgCenter_ptr->target_shot_times = 0; // 重置射击次数
        if (chase == true)
        {
            return BT::NodeStatus::FAILURE;
        }
        std::cout << "不管距离先停车打击" << std::endl;
        geometry_msgs::Twist twist;
        twist.linear.x = 0;
        twist.angular.z = 0;
        for (int i = 0; i < 3; i++)
        {
            msgCenter_ptr->cmd_vel_pub.publish(twist);
        }
        // 这里写打击
        shot_by_light();

        return BT::NodeStatus::FAILURE;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }
    void shot_by_light()
    {
        ros::Rate rate(15);
        const ros::Duration shot_interval(1.0);  // 激光发射间隔1秒
        ros::Time start_time = ros::Time::now(); // 进入函数的时间
        int shot_count = 0;                      // 本次进入函数的射击次数计数器

        while (ros::ok() && shot_count < 4)
        {
            // 检查是否超时
            if ((ros::Time::now() - start_time).toSec() > 8)
            {
                std::cout << "超时,退出射击函数" << std::endl;
                return;
            }

            ros::spinOnce(); // 更新数据

            // 目标检测逻辑
            bool has_target = false;
            if (msgCenter_ptr->classifyTargetsAndVehicles() && !msgCenter_ptr->light_det.targets.empty())
            {
                // 复制并排序目标
                this->light_on_car_copy = msgCenter_ptr->light_det.targets;
                std::sort(light_on_car_copy.begin(), light_on_car_copy.end(),
                    [](const ai_msgs::Target& a, const ai_msgs::Target& b)
                    {
                        if (a.rois[0].confidence == b.rois[0].confidence)
                        {
                            return a.rois[0].rect.height * a.rois[0].rect.width >= b.rois[0].rect.height * b.rois[0].rect.width;
                        }
                        return a.rois[0].confidence > b.rois[0].confidence;
                    });

                // 使用最佳目标
                const auto& best_target = light_on_car_copy.front();
                int width = 640;
                int height = 480;

                // 计算目标中心偏差
                double box_center_x = best_target.rois[0].rect.x_offset + best_target.rois[0].rect.width / 2;
                double box_center_y = best_target.rois[0].rect.y_offset + best_target.rois[0].rect.height / 2;
                msgCenter_ptr->offset_center_x = box_center_x - width / 2;
                msgCenter_ptr->offset_center_y = box_center_y - height / 2;

                // 计算云台位置
                target_ptz_pos.linear.x = msgCenter_ptr->ptz_pos.linear.x + msgCenter_ptr->offset_center_x;
                target_ptz_pos.linear.y = msgCenter_ptr->ptz_pos.linear.y + msgCenter_ptr->offset_center_y;
                target_ptz_pos.angular.x = ptzPidControl(target_ptz_pos.linear.x, msgCenter_ptr->ptz_pos.linear.x);
                target_ptz_pos.angular.y = ptzPidControl(target_ptz_pos.linear.y, msgCenter_ptr->ptz_pos.linear.y);

                // 发布云台控制
                msgCenter_ptr->degree_pub.publish(target_ptz_pos);
                has_target = true;
            }

            // 目标存在且满足射击条件
            if (has_target)
            {
                double offset_center_x_limit = msgCenter_ptr->params_server->getParameter<double>("offset_center_x_limit", 10);
                double offset_center_y_limit = msgCenter_ptr->params_server->getParameter<double>("offset_center_y_limit", 10);

                if (abs(msgCenter_ptr->offset_center_x) < offset_center_x_limit && abs(msgCenter_ptr->offset_center_y) < offset_center_y_limit
                    && (ros::Time::now() - last_shot_time_ >= shot_interval))
                {
                    // 执行射击
                    std_msgs::UInt8 shotdata;
                    shotdata.data = 1;
                    msgCenter_ptr->laser_pub.publish(shotdata);
                    last_shot_time_ = ros::Time::now();

                    // 更新射击计数
                    shot_count++;
                    std::cout << "执行第 " << shot_count << "/4 次射击" << std::endl;

                    // 重置超时计时器（每次射击后重置超时）
                    start_time = ros::Time::now();
                }
            }
            else
            {
                std::cout << "未检测到目标，等待中..." << std::endl;
            }

            rate.sleep();
        }

        std::cout << "完成四次射击，退出函数" << std::endl;
    }
    /*
        void shot_by_light()
        {
            // last_shot_count = static_cast<int>(msgCenter_ptr->hit_and_hp.data[3]); // 全局射击计数初始值
            std::cout << "最大射击次数:" << msgCenter_ptr->params_server->getParameter<int>("max_enemy_shot_times", 5) << std::endl;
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
                    this->light_on_car_copy = msgCenter_ptr->light_det.targets;

                    // 对识别结果根据置信度来排序,从大到小
                    std::sort(light_on_car_copy.begin(), light_on_car_copy.end(),
                        [](const ai_msgs::Target& a, const ai_msgs::Target& b)
                        {
                            if (a.rois[0].confidence == b.rois[0].confidence)
                            {
                                // 如果置信度相等就比较面积大小,面积大的优先级高
                                return a.rois[0].rect.height * a.rois[0].rect.width >= b.rois[0].rect.height * b.rois[0].rect.width;
                            }
                            return a.rois[0].confidence > b.rois[0].confidence;
                        });
                    // // 移除
                    // light_on_car_copy.erase(std::remove_if(light_on_car_copy.begin(), light_on_car_copy.end(),
                    //                             [this](const ai_msgs::Target& target)
                    //                             {
                    //                                 // 删除条件：置信度小于阈值 || 面积小于阈值
                    //                                 return (target.rois[0].confidence
                    //                                            < msgCenter_ptr->params_server->getParameter<double>("ecar_confidence_threthold",
       0.9))
                    //                                        || (target.rois[0].rect.width * target.rois[0].rect.height
                    //                                            < msgCenter_ptr->params_server->getParameter<int>("ecar_area_threthold", 1000));
                    //                             }),
                    //     light_on_car_copy.end());

                    if (!this->light_on_car_copy.empty())
                    {
                        // 更新等待时间
                        start_time = ros::Time::now();
                        // 计算偏差
                        double box_center_x = light_on_car_copy.begin()->rois[0].rect.x_offset + light_on_car_copy.begin()->rois[0].rect.width / 2;
                        double box_center_y = light_on_car_copy.begin()->rois[0].rect.y_offset + light_on_car_copy.begin()->rois[0].rect.height / 2;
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
                        for (int i = 0; i < 4; i++)
                        {
                            if (abs(msgCenter_ptr->offset_center_x) < offset_center_x_limit && abs(msgCenter_ptr->offset_center_y) <
       offset_center_y_limit
                                && (ros::Time::now() - last_shot_time_ >= shot_interval))
                            {
                                std_msgs::UInt8 shotdata;
                                shotdata.data = 1;
                                msgCenter_ptr->laser_pub.publish(shotdata);
                                last_shot_time_ = ros::Time::now(); // 更新上次发射时间
                                std::cout << "第" << static_cast<int>(msgCenter_ptr->hit_and_hp.data[3]) << "次发射激光!" << std::endl;

                                current_shot_count = static_cast<int>(msgCenter_ptr->hit_and_hp.data[3]);
                                std::cout << "这次射击计数" << current_shot_count << std::endl;
                                std::cout << "上次射击计数" << last_shot_count << std::endl;
                                if (current_shot_count > last_shot_count)
                                {
                                    int diff_shot = current_shot_count - last_shot_count;
                                    last_shot_count = current_shot_count;
                                    msgCenter_ptr->target_shot_times += diff_shot;
                                    this_round_shot_count += diff_shot; // 本轮射击计数
                                    std::cout << "本轮射击次数 :" << i << std::endl;
                                    // std::cout << "本轮射击计数" << this_round_shot_count << std::endl;
                                    std::cout << "打击敌人射击次数" << msgCenter_ptr->target_shot_times << std::endl;
                                }
                                int max_enemy_shot_times = msgCenter_ptr->params_server->getParameter<int>("max_enemy_shot_times", 5);
                                rate.sleep();
                                continue;

                                // if (msgCenter_ptr->target_shot_times >= max_enemy_shot_times)
                                // {
                                //     std::cout << "msgCenter_ptr->target_shot_times: " << msgCenter_ptr->target_shot_times << std::endl;
                                //     std::cout << "射击次数够了,正在退出..." << std::endl;
                                //     msgCenter_ptr->target_shot_times = 0;
                                //     rate.sleep();
                                //     chase = true;
                                //     return;
                                // }
                                // else
                                // {
                                //     rate.sleep();
                                //     continue;
                                // }
                            }
                            else
                            {
                                rate.sleep();
                            }
                        }
                        return;
                    }
                    else
                    {
                        // 未检测到目标,判断是否超时
                        if ((ros::Time::now() - start_time).toSec() > timeout)
                        {
                            std::cout << "超时,执行度或面积太低了" << std::endl;
                            return;
                        }
                        std::cout << "执行度或面积太低了,等待中..." << std::endl;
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
    */
    double ptzPidControl(int target_pose, int current_pose)
    {
        // 静态变量用于存储 PID 状态
        static double prev_error = 0.0;
        static double integral = 0.0;
        static double filtered_derivative = 0.0;

        double eKp = msgCenter_ptr->params_server->getParameter<double>("eKp", 2.0);                        // 稳定的比例增益
        double eKi = msgCenter_ptr->params_server->getParameter<double>("eKi", 0.01);                       // 更低的积分增益
        double eKd = msgCenter_ptr->params_server->getParameter<double>("eKd", 0.03);                       // 减小的微分增益
        double max_speed = msgCenter_ptr->params_server->getParameter<double>("e_max_speed", 3700);         // 最大速度限制
        double sampling_time = msgCenter_ptr->params_server->getParameter<double>("e_sampling_time", 0.01); // 采样时间 (10Hz)

        // 检测是否参数发生变化
        if (eKp != prev_p || eKi != prev_i || eKd != prev_d || max_speed != prev_max_speed || sampling_time != prev_sampling_time)
        {
            // 参数有变化,清空积分项和微分项
            integral = 0.0;
            filtered_derivative = 0.0;
            prev_error = 0.0;
            // 重新记录参数
            prev_p = eKp;
            prev_i = eKi;
            prev_d = eKd;
            prev_max_speed = max_speed;
            prev_sampling_time = sampling_time;
            std::cout << "PID参数已更新" << std::endl;
        }

        // 计算误差
        double error = static_cast<double>(target_pose - current_pose);

        // 更新积分项（带限幅）
        integral += error * sampling_time;
        integral = std::clamp(integral, -max_speed / (2.0 * eKi), max_speed / (2.0 * eKi));

        // 微分项更新并滤波
        double derivative = (error - prev_error) / sampling_time;
        filtered_derivative = 0.8 * filtered_derivative + 0.2 * derivative;

        // PID 控制计算
        double speed = eKp * error + eKi * integral + eKd * filtered_derivative;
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
    std::vector<ai_msgs::Target> car_copy;
    std::vector<ai_msgs::Target> light_on_car_copy;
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
    bool chase = false;

    int this_round_shot_count = 0; // 本轮射击计数
};
#endif