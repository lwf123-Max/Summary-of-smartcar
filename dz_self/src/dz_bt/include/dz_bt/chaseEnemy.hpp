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

class ChaseEnemy : public BT::SyncActionNode
{
public:
    ChaseEnemy(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        ros::spinOnce;
        // while (ros::ok())
        // {
        //     if (msgCenter_ptr->see_enemy == true)
        //     {
        //         if (!light_on_car_copy.empty())
        //         {
        //             double distance = calculateEnemyDistance(light_on_car_copy);
        //             attack_by_light();
        //             return BT::NodeStatus::SUCCESS;
        //         }
        //         else if (!car_copy.empty())
        //         {
        //             double distance = calculateEnemyDistance(car_copy);
        //             attack_by_car();
        //             return BT::NodeStatus::SUCCESS;
        //         }
        //     }
        // }

        if (msgCenter_ptr->see_enemy == true)
        {
            if (!light_on_car_copy.empty())
            {
                double distance = calculateEnemyDistance(light_on_car_copy);
                attack_by_light();
                return BT::NodeStatus::SUCCESS;
            }
            else if (!car_copy.empty())
            {
                double distance = calculateEnemyDistance(car_copy);
                attack_by_car();
                return BT::NodeStatus::SUCCESS;
            }
        }
    }

    static BT::PortsList providedPorts()
    {
        return {};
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

    void sendGoalToEnemy()
    {
        ros::spinOnce();

        // 打印敌人位置信息
        const auto& enemy_pose = msgCenter_ptr->enemy_pose_map.pose.position;
        std::cout << "敌人位置: x = " << enemy_pose.x << " y = " << enemy_pose.y << std::endl;

        // 选择安全目标点并发送
        geometry_msgs::PoseStamped goal_pose = pickSafeGoal();
        msgCenter_ptr->currentGoal = Position(goal_pose);

        move_base_msgs::MoveBaseGoal move_base_goal;
        move_base_goal.target_pose = goal_pose;
        msgCenter_ptr->ac_send_goal_ptr->sendGoal(move_base_goal);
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

    void attack_by_light()
    {
        std::cout << "不管距离先停车打击" << std::endl;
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

        ros::spinOnce();

        // std::cout << "light判断是否能打击敌人 distance2Enemy: " << msgCenter_ptr->distance2Enemy << std::endl;
        if (!msgCenter_ptr->light_on_car.targets.empty() || !msgCenter_ptr->car_det.targets.empty())
        {
            std::cout << "敌人仍在视野中，不执行追击" << std::endl;
        }
        else
        {
            std::cout << "敌人已消失，执行追击" << std::endl;
            sendGoalToEnemy();
        }
    }

    bool IsTrackEnemyRequired()
    {
        if (msgCenter_ptr->distance2Enemy > msgCenter_ptr->params_server->getParameter<double>("pursuit_distance_threshold", 1.0))
        {
            std::cout << "IsTrackEnemyRequired: 这个距离需要追踪" << std::endl;
            return true;
        }
        else
        {
            std::cout << "IsTrackEnemyRequired: 这个距离不需要追踪" << std::endl;
            return false;
        }
    }

    void attack_by_car()
    {
        std::cout << "不管距离先停车打击" << std::endl;
        geometry_msgs::Twist twist;
        twist.linear.x = 0;
        twist.angular.z = 0;
        for (int i = 0; i < 3; i++)
        {
            msgCenter_ptr->cmd_vel_pub.publish(twist);
        }
        std::cout << "car停车成功,开始打击敌人" << std::endl;
        // 用light来计算
        shot_by_light();

        if (!msgCenter_ptr->light_on_car.targets.empty() || !msgCenter_ptr->car_det.targets.empty())
        {
            std::cout << "敌人仍在视野中，不执行追击" << std::endl;
        }
        else
        {
            std::cout << "敌人已消失，执行追击" << std::endl;
            sendGoalToEnemy();
        }

        // std::cout << "car判断是否能打击敌人 distance2Enemy: " << msgCenter_ptr->distance2Enemy << std::endl;
        // // 打完根据距离判断追击
        // if (IsTrackEnemyRequired() == true)
        // {
        //     std::cout << "car距离要追击" << std::endl;
        //     sendGoalToEnemy();
        // }
        // else
        // {
        //     std::cout << "car距离不追击" << std::endl;
        //     return;
        // }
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
        // msgCenter_ptr->degree_pub.publish(twist);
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

    void shot_by_light()
    {
        bool should_exit = false;
        std::cout << "最大射击次数:" << msgCenter_ptr->params_server->getParameter<int>("max_enemy_shot_times", 5) << std::endl;

        int shot_count = 0;                                                    // 本次任务射击次数计数器
        last_shot_count = static_cast<int>(msgCenter_ptr->hit_and_hp.data[3]); // 全局射击计数初始值

        std::cout << "初始全局射击计数: " << last_shot_count << std::endl;
        ros::Rate rate(15);
        const ros::Duration shot_interval(0.5); // 激光发射间隔1秒
        ros::Time start_time = ros::Time::now();
        ros::Time last_detection_time = ros::Time::now(); // 目标检测时间
        while (ros::ok() && should_exit == false)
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
                // light_on_car_copy.erase(std::remove_if(light_on_car_copy.begin(), light_on_car_copy.end(),
                //                             [this](const ai_msgs::Target& target)
                //                             {
                // 删除条件：置信度小于阈值 || 面积小于阈值
                //                                 return (target.rois[0].confidence
                //                                            < msgCenter_ptr->params_server->getParameter<double>("ecar_confidence_threthold", 0.9))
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

                    // msgCenter_ptr->degree_pub.publish(target_ptz_pos); // 发布云台位姿与舵机速度
                    double offset_center_x_limit = msgCenter_ptr->params_server->getParameter<double>("offset_center_x_limit", 10);
                    double offset_center_y_limit = msgCenter_ptr->params_server->getParameter<double>("offset_center_y_limit", 10);
                    if (abs(msgCenter_ptr->offset_center_x) < offset_center_x_limit && abs(msgCenter_ptr->offset_center_y) < offset_center_y_limit
                        && (ros::Time::now() - last_shot_time_ >= shot_interval))
                    {
                        std_msgs::UInt8 shotdata;
                        shotdata.data = 1;
                        msgCenter_ptr->laser_pub.publish(shotdata);
                        // 等待消息更新（关键！）
                        ros::Duration(0.05).sleep();
                        ros::spinOnce();
                        last_shot_time_ = ros::Time::now(); // 更新上次发射时间
                        std::cout << "上次射击计数：" << std::to_string(last_shot_count) << std::endl;
                        std::cout << "这次射击计数：" << std::to_string(current_shot_count) << std::endl;
                        // 调试输出
                        std::cout << "射击前计数: " << last_shot_count << " | 射击后计数: " << current_shot_count
                                  << " | 本次任务计数: " << shot_count << std::endl;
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
                            should_exit = true;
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
        // 重置射击计数
        msgCenter_ptr->target_shot_times = 0;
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

    // void see_enemy()
    // {
    //     // 识别到敌人的标准是:1.车本体的识别结果达到要求 2.能识别到车上的靶子
    //     msgCenter_ptr->classifyTargetsAndVehicles();
    //     if (!msgCenter_ptr->light_on_car.targets.empty())
    //     {
    //         // 拷贝一份(车的识别结果)
    //         this->car_copy = msgCenter_ptr->car_det.targets;
    //         filter_car_best_results(car_copy);
    //         if (!car_copy.empty())
    //         {
    //             std::cout << "DetectEnemyVisibility: 识别到敌人" << std::endl;
    //             msgCenter_ptr->see_enemy = true;
    //         }
    //         else
    //         {
    //             std::cout << "DetectEnemyVisibility: 置信度太低了" << std::endl;
    //             msgCenter_ptr->see_enemy = false;
    //         }
    //     }
    //     else
    //     {
    //         std::cout << "DetectEnemyVisibility: 没有识别到灯光和靶子和车" << std::endl;
    //         msgCenter_ptr->see_enemy = false;
    //     }
    // }

    bool checkAble2Shoot()
    {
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

private:
    MsgCenter* msgCenter_ptr;
    std::vector<ai_msgs::Target> car_copy;
    std::vector<ai_msgs::Target> light_on_car_copy;
    geometry_msgs::Twist target_ptz_pos;
    std::vector<ai_msgs::Target> targets;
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