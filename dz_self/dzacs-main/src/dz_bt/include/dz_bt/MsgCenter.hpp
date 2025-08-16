#ifndef MSGCENTER_HPP_
#define MSGCENTER_HPP_
#include <actionlib/client/simple_action_client.h>
#include <ai_msgs/PerceptionTargets.h>
#include <cmath>
#include <costmap_2d/costmap_2d_ros.h>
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
#include <atomic>

// 消息中心
class MsgCenter
{
public:
    MsgCenter()
        : goal_index(0), ptz_x_rough_plan(2047), ptz_y_rough_plan(2047), expect_scan_times(8), actual_scan_times(1),
          params_server(ParamsServer::getInstance()), target_shot_times(0), is_first_material(true),
          tf_listener(tf_buffer), bullets_number(10), max_shot_target_times(10), see_enemy(false), patrol_index(0), isParkFire(false),
          isParkingTimeReachedThreshold(false), completedCollect2Inspect(false), global_start_time(ros::Time::now()),isAutoInspectSiteEnabled(true)
    {
        std::cout << "创建消息中心成功" << std::endl;
        nh_ = ros::NodeHandle();
        nh_ptz = ros::NodeHandle();
        nh_ptz.setCallbackQueue(&(this->ptz_queue));

        degree_pub_ptz = nh_ptz.advertise<geometry_msgs::Twist>("/ptz_control", 1);
        laser_pub_ptz = nh_ptz.advertise<std_msgs::UInt8>("/LaserShot_Command", 1);

        light_sub_ptz = nh_ptz.subscribe("/lights_and_car", 1, &MsgCenter::light_and_car_callback_ptz, this);
        car_sub_ptz = nh_ptz.subscribe("/amcl_pose", 1, &MsgCenter::carPoseCallback_ptz, this);
        sub_hphit_ptz = nh_ptz.subscribe("/hp_and_hit", 10, &MsgCenter::hitmsgCallback_ptz, this);
        ptz_pose_sub_ptz = nh_ptz.subscribe("/ptz_pose", 10, &MsgCenter::ptz_pose_callback_ptz, this);

        // 清除代价地图
        clearCostmapsClient_ = nh_.serviceClient<std_srvs::Empty>("/move_base/clear_costmaps");
        // 发送目标点的动作服务器
        ac_send_goal_ptr = new actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>("/move_base", true);
        // 发送停车速度的发布者
        cmd_vel_pub = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
        // 发射激光命令发布者
        laser_pub = nh_.advertise<std_msgs::UInt8>("/LaserShot_Command", 1);
        // 语音发布者
        voice_pub = nh_.advertise<std_msgs::UInt8>("/voice_switch", 10);
        // 云台控制发布者
        degree_pub = nh_.advertise<geometry_msgs::Twist>("/ptz_control", 10);
        // 敌人可视化标记发布者
        enemy_marker_pub = nh_.advertise<visualization_msgs::Marker>("/enemy_marker", 10);
        // 是否要放大图像
        image_enlarge_pub = nh_.advertise<std_msgs::Bool>("/enlarge_img", 1);
        // 创建初始位置发布者，发布到 /initialpose 话题,用于撞车重启
        pose_pub = nh_.advertise<geometry_msgs::PoseWithCovarianceStamped>("/initialpose", 10);
        // 所有可以收集的物资点
        judge_material_sub = nh_.subscribe("/all_material_number", 10, &MsgCenter::judgeNumberCallback, this);
        self_material_sub = nh_.subscribe("/self_material_number", 10, &MsgCenter::selfNumberCallback, this);
        enemy_material_sub = nh_.subscribe("/enemy_material_number", 10, &MsgCenter::enemyNumberCallback, this);
        // 受击和双方血量以及子弹消息订阅者
        sub_hphit = nh_.subscribe("/hp_and_hit", 10, &MsgCenter::hitmsgCallback, this);
        // 机器人位置订阅者
        car_pose_sub = nh_.subscribe("/amcl_pose", 10, &MsgCenter::carPoseCallback, this);
        // teb规划的速度订阅者
        teb_vel_sub = nh_.subscribe("/cmd_vel_move_base", 1, &MsgCenter::tebVelCallback, this);
        // 物资推理结果订阅者
        material_det_sub = nh_.subscribe("/materials", 10, &MsgCenter::material_callback, this);
        // 车和靶子订阅者
        light_and_car_det_sub = nh_.subscribe("/lights_and_car", 10, &MsgCenter::light_and_car_callback, this);
        // 云台位姿订阅者
        ptz_pose_sub = nh_.subscribe("/ptz_pose", 10, &MsgCenter::ptz_pose_callback, this);
        // 雷达scan话题订阅者
        lidar_cloud_sub = nh_.subscribe("/scan", 10, &MsgCenter::scan_callback, this);
        // 全局代价地图发布者
        global_costmap_sub = nh_.subscribe("/move_base/global_costmap/costmap", 10, &MsgCenter::globalCostmapCallback, this);

        judge_number.data.resize(8);
        judge_number.data.clear();
        hit_and_hp.data = {10, 10, 16, 0, 10};
        // 初始化代价地图,目的是拿到代价值
        initCostmap();
        allSelfGoals = getGoalPositions();
        allEnemyGoals = getEnemyGoalPositions();
        self_goals = std::vector<Position>{allSelfGoals[params_server->getParameter<int>("self_goal1", 1)],
            allSelfGoals[params_server->getParameter<int>("self_goal2", 17)], allSelfGoals[params_server->getParameter<int>("self_goal3", 13)],
            allSelfGoals[params_server->getParameter<int>("self_goal4", 19)]};
        enemy_goals = std::vector<Position>{allEnemyGoals[params_server->getParameter<int>("enemy_goal1", 1)],
            allEnemyGoals[params_server->getParameter<int>("enemy_goal2", 14)], allEnemyGoals[params_server->getParameter<int>("enemy_goal3", 12)],
            allEnemyGoals[params_server->getParameter<int>("enemy_goal4", 5)]}; // 3 14 12 5
        lastGoal = self_goals[0];
        currentGoal = self_goals[0];
        base_pos = allSelfGoals[0];
        from_enemy2base_pos = allEnemyGoals[0];
        turtle_pose = Position(-0.5, -0.5, 0.785, 22, 0.0);
        material_positions = getMaterialPositions();
        enemy_material_positions = getEnemyMatetialPositions();

        // 物资类别与对应编号的映射
        category_map = {{"wrench", 1}, {"soldering_iron", 2}, {"electrodrill", 3}, {"tape_measure", 4}, {"screwdriver", 5}, {"pliers", 6},
            {"oscillograph", 7}, {"multimeter", 8}, {"printer", 9}, {"keyboard", 10}, {"mobile_phone", 11}, {"mouse", 12}, {"headphones", 13},
            {"monitor", 14}, {"speaker", 15}};
        // "识别到数字为" 16
        // "十" 30
        number_map = {{"0", 20}, {"1", 41}, {"2", 42}, {"3", 43}, {"4", 44}, {"5", 45}, {"6", 46}, {"7", 47}, {"8", 48}, {"9", 49}};

        // 打靶区域
        target_area.push_back(Position(1.18, 1.80, 1.56, 21, 0.0));
        // 需要放大图像的物资点位
        enlarge_points_list = {3, 5, 12, 14};
    }
    void light_and_car_callback(const ai_msgs::PerceptionTargets::ConstPtr& msg)
    {
        light_and_car_det = *msg;
    }
    void carPoseCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& pose)
    {
        car_pose = *pose;
    }
    void carPoseCallback_ptz(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& pose)
    {
        car_pose_ptz = *pose;
    }
    void ptz_pose_callback(const geometry_msgs::Twist::ConstPtr& pose)
    {
        ptz_pos = *pose;
    }
    void ptz_pose_callback_ptz(const geometry_msgs::Twist::ConstPtr& pose)
    {
        ptz_pos_ptz = *pose;
    }
    void tebVelCallback(const geometry_msgs::Twist::ConstPtr& msg)
    {
        teb_vel = *msg;
    }
    void material_callback(const ai_msgs::PerceptionTargets::ConstPtr& msg)
    {
        materials_number_det = *msg;
    }
    void judgeNumberCallback(const std_msgs::UInt8MultiArray::ConstPtr& msg)
    {
        judge_number = *msg;
    }
    void enemyNumberCallback(const std_msgs::UInt8MultiArray::ConstPtr& msg)
    {
        enemy_number = *msg;
    }
    void selfNumberCallback(const std_msgs::UInt8MultiArray::ConstPtr& msg)
    {
        self_number = *msg;
    }
    void hitmsgCallback(const std_msgs::UInt8MultiArray::ConstPtr& msg)
    {
        hit_and_hp = *msg;
    }
    void hitmsgCallback_ptz(const std_msgs::UInt8MultiArray::ConstPtr& msg)
    {
        hit_and_hp_ptz = *msg;
    }
    void scan_callback(const sensor_msgs::LaserScan::ConstPtr& msg)
    {
        lidar_point_cloud = *msg;
    }
    void globalCostmapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg)
    {
        // 提取地图元数据
        cost_resolution = msg->info.resolution;
        cost_width = msg->info.width;
        cost_height = msg->info.height;
        cost_origin_x = msg->info.origin.position.x;
        cost_origin_y = msg->info.origin.position.y;
        cost_data_ptr = std::make_shared<std::vector<int8_t>>(msg->data);
    }
    void light_and_car_callback_ptz(const ai_msgs::PerceptionTargets::ConstPtr& msg)
    {
        light_and_car_det_ptz = *msg;
    }
    void MaterialSelfEnemy()
    {
        std::string team_color = params_server->getParameter<std::string>("team_color", "red");
        std::vector<int> self_original_indices;  // 存储我方物资点原始索引
        std::vector<int> enemy_original_indices; // 存储敌方物资点原始索引
        
        // 清空容器
        self_goals.clear();
        enemy_goals.clear();
        
        if (judge_number.data.size() == 0)
        {
            std::cout << "检查裁判系统是否开启" << std::endl;
            exit(1);
        }
        
        for (size_t i = 0; i < judge_number.data.size(); i++)
        {
            if (judge_number.data[i] <= 0)
            {
                std::cout << "退出程序" << std::endl;
                break;
            }
            
            int raw_value = static_cast<int>(judge_number.data[i]);
            if (team_color == "red")
            {
                if (raw_value < 100)
                {
                    self_goals.push_back(allSelfGoals[raw_value]);
                    self_original_indices.push_back(raw_value); 
                }
                else if (raw_value > 100)
                {
                    int adjusted_idx = raw_value - 100;
                    enemy_goals.push_back(allEnemyGoals[adjusted_idx]);
                    enemy_original_indices.push_back(adjusted_idx);
                }
            }
            else if (team_color == "blue")
            {
                std::cout << raw_value << std::endl;
                if (raw_value < 100)
                {
                    enemy_goals.push_back(allEnemyGoals[raw_value]);
                    enemy_original_indices.push_back(raw_value);
                }
                else if (raw_value > 100)
                {
                    int adjusted_idx = raw_value - 100;
                    self_goals.push_back(allSelfGoals[adjusted_idx]);
                    self_original_indices.push_back(adjusted_idx); 
                }
            }
        }
        
        // 对我方物资点排序（self_goals）
        if (self_goals.size() > 1)
        {
            // 定义己方物资点优先级映射（值越小优先级越高）
            auto get_self_priority = [](int point_id) {
                if (point_id == 17) return 0;
                if (point_id == 5) return 1;
                if (point_id == 3) return 2;
                if (point_id == 8) return 3;
                if (point_id == 18) return 4;
                if (point_id == 1) return 5;
                if (point_id == 4) return 6;
                
                // 普通点组 (7,9,13,19,12,14)
                const std::set<int> common_points = {7,9,13,19,12,14};
                if (common_points.count(point_id)) return 7;
                
                // 特殊点组
                if (point_id == 20) return 8;
                if (point_id == 2) return 9;
                if (point_id == 6) return 10;
                if (point_id == 10) return 11;
                if (point_id == 11) return 12;
                if (point_id == 15) return 13;
                if (point_id == 16) return 14;
                
                return 15; // 其他点
            };
            
            // 创建索引数组
            std::vector<size_t> indices(self_goals.size());
            std::iota(indices.begin(), indices.end(), 0);
            
            // 排序规则
            std::sort(indices.begin(), indices.end(), [&](size_t a, size_t b) {
                int id_a = self_original_indices[a];
                int id_b = self_original_indices[b];
                int pri_a = get_self_priority(id_a);
                int pri_b = get_self_priority(id_b);
                
                if (pri_a != pri_b) {
                    return pri_a < pri_b; // 优先级高的先执行
                }
                
                // 相同优先级时按ID升序
                return id_a < id_b;
            });
            
            // 重新排列self_goals
            std::vector<decltype(self_goals)::value_type> sorted_goals;
            for (auto idx : indices) {
                sorted_goals.push_back(self_goals[idx]);
            }
            self_goals = std::move(sorted_goals);
        }
        
        // 对敌方物资点排序（enemy_goals）
        if (enemy_goals.size() > 1)
        {
            // 定义敌方物资点优先级映射
            auto get_enemy_priority = [](int point_id) {
                if (point_id == 11) return 0;
                if (point_id == 14) return 1;
                if (point_id == 12) return 2;
                if (point_id == 10) return 3;
                if (point_id == 15) return 4;
                if (point_id == 9) return 5;
                if (point_id == 7) return 6;
                if (point_id == 13) return 7;
                return 8; // 其他点
            };
            
            // 创建索引数组
            std::vector<size_t> indices(enemy_goals.size());
            std::iota(indices.begin(), indices.end(), 0);
            
            // 排序规则
            std::sort(indices.begin(), indices.end(), [&](size_t a, size_t b) {
                int id_a = enemy_original_indices[a];
                int id_b = enemy_original_indices[b];
                int pri_a = get_enemy_priority(id_a);
                int pri_b = get_enemy_priority(id_b);
                
                if (pri_a != pri_b) {
                    return pri_a < pri_b; // 优先级高的先执行
                }
                
                // 相同优先级时按ID升序
                return id_a < id_b;
            });
            
            // 重新排列enemy_goals
            std::vector<decltype(enemy_goals)::value_type> sorted_goals;
            for (auto idx : indices) {
                sorted_goals.push_back(enemy_goals[idx]);
            }
            enemy_goals = std::move(sorted_goals);
        }
    }
    void classifyFifteenAndNumbers()
    {
        if (!materials_number_det.targets.empty())
        {
            materials_det.targets.clear();
            numbers_det.targets.clear();
            // 接下来为分类实现
            for (const auto& target : materials_number_det.targets)
            {
                bool isNumber = true;
                for (char c : target.rois[0].type)
                {
                    if (!isdigit(c))
                    {
                        isNumber = false;
                        break;
                    }
                }
                if (isNumber)
                {
                    numbers_det.targets.push_back(target);
                }
                else
                {
                    materials_det.targets.push_back(target);
                }
            }
        }
        else
        {
            materials_det.targets.clear();
            numbers_det.targets.clear();
            std::cout << "MsgCenter: 识别物资和数字为空" << std::endl;
        }
    }

    bool isInside(const sensor_msgs::RegionOfInterest& target_rect, const sensor_msgs::RegionOfInterest& car_rect)
    {
        // 判断 target_rect 是否在 car_rect 内
        // 1. 车的识别框的左上角x坐标小于灯的识别框的左上角x坐标
        // 2. 车的识别框的左上角y坐标小于灯的识别框的左上角y坐标
        // 3. 灯识别框的右上角x坐标 小于等于 车识别框的右上角x坐标 + 10
        // 4. 灯识别框的左下角y坐标 - 车识别框左下角y坐标 小于 10
        int y_diff = (target_rect.y_offset + target_rect.height) - (car_rect.y_offset + car_rect.height);
        return (target_rect.x_offset >= car_rect.x_offset && target_rect.y_offset >= car_rect.y_offset
                && (target_rect.x_offset + target_rect.width) <= (car_rect.x_offset + car_rect.width + 10) && y_diff <= 10);
    }
    bool classifyTargetsAndVehicles()
    {
        if (!light_and_car_det.targets.empty())
        {
            car_det.targets.clear();
            light_det.targets.clear();
            light_on_move.targets.clear();
            light_on_car.targets.clear();
            no_light_det.targets.clear();
            for (auto& target : light_and_car_det.targets)
            {
                if (target.rois[0].type == std::string("car"))
                {
                    car_det.targets.push_back(target);
                }
                else if (target.rois[0].type == std::string("light"))
                {
                    light_det.targets.push_back(target);
                }
                else if (target.rois[0].type == std::string("no_light"))
                {
                    no_light_det.targets.push_back(target);
                }
            }
            if (!car_det.targets.empty())
            {
                for (auto& light_target : light_det.targets)
                {
                    bool is_on_car = false;
                    for (const auto& car_target : car_det.targets)
                    {
                        // 假设 roi.rect 包含 x_offset, y_offset, width, height
                        if (isInside(light_target.rois[0].rect, car_target.rois[0].rect))
                        {
                            is_on_car = true;
                        }
                    }
                    if (is_on_car)
                    {
                        light_on_car.targets.push_back(light_target);
                    }
                    else
                    {
                        light_on_move.targets.push_back(light_target);
                    }
                }
            }
            else
            {
                for (auto& light_target : light_det.targets)
                {
                    light_on_move.targets.push_back(light_target);
                }
            }
            return true;
        }
        else
        {
            car_det.targets.clear();
            light_det.targets.clear();
            light_on_move.targets.clear();
            light_on_car.targets.clear();
            return false;
        }
    }

    bool classifyTargetsAndVehiclesPTZ()
    {
        if (!light_and_car_det_ptz.targets.empty())
        {
            car_det_ptz.targets.clear();
            light_det_ptz.targets.clear();
            light_on_move_ptz.targets.clear();
            light_on_car_ptz.targets.clear();
            no_light_det_ptz.targets.clear();
            for (auto& target : light_and_car_det_ptz.targets)
            {
                if (target.rois[0].type == std::string("car"))
                {
                    car_det_ptz.targets.push_back(target);
                }
                else if (target.rois[0].type == std::string("light"))
                {
                    light_det_ptz.targets.push_back(target);
                }
                else if (target.rois[0].type == std::string("no_light"))
                {
                    no_light_det_ptz.targets.push_back(target);
                }
            }
            if (!car_det_ptz.targets.empty())
            {
                for (auto& light_target : light_det_ptz.targets)
                {
                    bool is_on_car = false;
                    for (const auto& car_target : car_det_ptz.targets)
                    {
                        // 假设 roi.rect 包含 x_offset, y_offset, width, height
                        if (isInside(light_target.rois[0].rect, car_target.rois[0].rect))
                        {
                            is_on_car = true;
                        }
                    }
                    if (is_on_car)
                    {
                        light_on_car_ptz.targets.push_back(light_target);
                    }
                    else
                    {
                        light_on_move_ptz.targets.push_back(light_target);
                    }
                }
            }
            else
            {
                for (auto& light_target : light_det_ptz.targets)
                {
                    light_on_move_ptz.targets.push_back(light_target);
                }
            }
            return true;
        }
        else
        {
            car_det_ptz.targets.clear();
            light_det_ptz.targets.clear();
            light_on_move_ptz.targets.clear();
            light_on_car_ptz.targets.clear();
            return false;
        }
    }

    void initCostmap()
    {
        try
        {
            global_costmap = new costmap_2d::Costmap2DROS("global_costmap", tf_buffer);
            // 不需要手动调用 start()，因为 Costmap2DROS 会自动处理
        }
        catch (const std::exception& e)
        {
            ROS_ERROR("无法初始化全局代价地图: %s", e.what());
            throw; // 或者进行其他错误处理
        }
    }

    // 更新敌人可见状态
    void updateEnemyVisibility()
    {
        // 重置状态
        see_enemy = false;

        // 检查灯光目标是否在车上
        if (!light_on_car.targets.empty())
        {
            // 过滤有效的车辆目标
            std::vector<ai_msgs::Target> valid_cars;
            for (const auto& car : car_det.targets)
            {
                // 检查置信度
                const double min_confidence = params_server->getParameter<double>("car_det_confidence_threthold", 0.9);

                // 检查面积
                const int min_area = params_server->getParameter<int>("car_det_area_threthold", 3000);
                const int area = car.rois[0].rect.width * car.rois[0].rect.height;

                if (car.rois[0].confidence >= min_confidence && area >= min_area)
                {
                    valid_cars.push_back(car);
                }
            }

            // 如果有有效车辆目标
            see_enemy = !valid_cars.empty();

            // 调试输出
            if (see_enemy)
            {
                ROS_DEBUG_THROTTLE(1.0, "Enemy detected! Valid cars: %zu", valid_cars.size());
            }
        }

        // 更新检测时间戳
        last_detection_time = ros::Time::now();
    }

    // 获取敌人可见状态（带超时检查）
    bool isEnemyVisible() const
    {
        // 如果超过1秒没有更新数据，认为敌人消失
        const ros::Duration timeout(1.0);
        return see_enemy && (ros::Time::now() - last_detection_time < timeout);
    }

    // ########ROS########//
    //  参数服务器
    ParamsServer* params_server;
    ros::NodeHandle nh_;
    // ptz的句柄
    ros::NodeHandle nh_ptz;
    // ptz线程的回调队列
    ros::CallbackQueue ptz_queue;
    // ptz线程灯光识别结果回调
    ros::Subscriber light_sub_ptz;
    ros::Subscriber car_sub_ptz;
    // ptz云台控制发布
    ros::Publisher degree_pub_ptz;
    // 清除代价地图客户端
    ros::ServiceClient clearCostmapsClient_;
    // 小车速度发布者
    ros::Publisher cmd_vel_pub;
    // 语音发布者
    ros::Publisher voice_pub;
    // 云台控制发布者
    ros::Publisher degree_pub;
    // 小车位姿订阅者
    ros::Subscriber car_pose_sub;
    ros::Subscriber car_pose_sub_ptz;
    // teb_local_planner速度订阅者
    ros::Subscriber teb_vel_sub;
    // 发送目标点的action服务器
    actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>* ac_send_goal_ptr;
    // 发射激光命令发布者
    ros::Publisher laser_pub_ptz;
    ros::Publisher laser_pub;
    // 敌人可视化标记发布者
    ros::Publisher enemy_marker_pub;
    // 发布初始位姿的发布者
    ros::Publisher pose_pub;
    // 推理结果订阅者
    ros::Subscriber light_and_car_det_sub; // 靶子订阅
    ros::Subscriber material_det_sub;      // 物资订阅
    // 裁判系统物资点订阅者
    ros::Subscriber judge_material_sub;
    ros::Subscriber enemy_material_sub;
    ros::Subscriber self_material_sub;
    // 接收裁判系统发布的受击和双方血量以及子弹详细信息订阅
    ros::Subscriber sub_hphit;
    ros::Subscriber sub_hphit_ptz;
    // 雷达scan话题订阅者
    ros::Subscriber lidar_cloud_sub;
    // 云台位姿订阅者
    ros::Subscriber ptz_pose_sub;
    ros::Subscriber ptz_pose_sub_ptz;
    // 全局代价地图订阅者
    ros::Subscriber global_costmap_sub;
    //  TF 缓冲区和监听器
    tf2_ros::Buffer tf_buffer;
    tf2_ros::TransformListener tf_listener;
    // 全局代价地图实例
    costmap_2d::Costmap2DROS* global_costmap;
    // 让推理节点放大图像
    ros::Publisher image_enlarge_pub;
    // ########ROS########//

    // ########共享变量########//
    //  己方物资收集点的容器
    std::vector<Position> allSelfGoals;
    // 敌方物资收集点的容器
    std::vector<Position> allEnemyGoals;
    // 所有己方物资坐标的容器
    std::vector<MPosition> material_positions;
    // 所有敌方物资坐标的容器
    std::vector<MPosition> enemy_material_positions;
    // 收集完己方回到基地的位资
    Position base_pos;
    // 收集完敌方回到基地的位姿
    Position from_enemy2base_pos;
    // 小车执行完所有任务的龟缩角落
    Position turtle_pose;
    // 小车目前的目标
    Position currentGoal;
    // 小车上一次的目标
    Position lastGoal;
    // 己方的4个物资点
    std::vector<Position> self_goals;
    std::vector<Position> original_self_goals;
    // 敌方的4个物资点
    std::vector<Position> enemy_goals;
    std::vector<Position> original_enemy_goals;
    // 去过的己方收集失败的目标(remedy:补救)
    std::vector<Position> remedy_self_goals;
    // 第一轮已去执行的目标
    std::vector<Position> visited_self_goals;
    // 去过的敌方目标
    std::vector<Position> visited_enemy_goals;
    // 导航点的索引
    int goal_index;
    int current_enemy_goal_index;
    // 物资类别
    std::map<std::string, int> category_map;
    // 数字类别
    std::map<std::string, int> number_map;
    // 云台粗略转动要转到的位置
    double ptz_x_rough_plan;
    double ptz_y_rough_plan;
    // 图片中心点与识别框中心点的偏移量
    double offset_center_x = 0;
    double offset_center_y = 0;
    // 图片中心点与识别框中心点的偏移量(ptz线程使用)
    // double offset_center_x_ptz = 0;
    // double offset_center_y_ptz = 0;
    // 期望云台扫描次数
    size_t expect_scan_times;
    // 实际云台扫描次数
    size_t actual_scan_times;
    // 相机与敌人的角度偏差
    double enemy2camera_angle;
    // 自身与敌人的距离
    double distance2Enemy;
    double max_shot_target_times;
    // 敌人的位置
    geometry_msgs::PoseStamped enemy_pose_base;
    geometry_msgs::PoseStamped enemy_pose_map;
    // 打靶区域的坐标
    std::vector<Position> target_area;
    // 打靶子次数计数
    int target_shot_times;
    // 是否启用自动巡视场地
    std::atomic<bool> isAutoInspectSiteEnabled;  // 声明为原子变量
    // 靶子是否在车上
    bool isOnCar;
    // 是否是第一次创建语音线程(物资)
    bool is_first_material;
    // 是否看到敌人
    bool see_enemy;
    // 子弹数
    int bullets_number;
    ros::Time last_detection_time;
    // 巡逻的点
    std::vector<Position> PatrolPoses;
    // 巡逻点的索引
    int patrol_index;
    // 巡逻点的数量
    int patrol_pose_count;
    // 发现敌人是否停车击打
    bool isParkFire;
    // 停车时间是否达到阈值
    bool isParkingTimeReachedThreshold;
    bool completedCollect2Inspect;
    std::mutex isStartTimer_mtx;
    std::vector<int> enlarge_points_list;
    // ########共享变量########//

    // ########订阅结果########//
    //  云台位姿
    geometry_msgs::Twist ptz_pos;
    geometry_msgs::Twist ptz_pos_ptz;
    // teb规划的速度
    geometry_msgs::Twist teb_vel;
    // 小车的位姿
    geometry_msgs::PoseWithCovarianceStamped car_pose;
    geometry_msgs::PoseWithCovarianceStamped car_pose_ptz;
    // 灯光和车识别结果
    ai_msgs::PerceptionTargets light_and_car_det;
    // 物资和数字的识别结果
    ai_msgs::PerceptionTargets materials_number_det;
    // 物资识别结果
    ai_msgs::PerceptionTargets materials_det;
    // 手写数字识别结果
    ai_msgs::PerceptionTargets numbers_det;
    // 敌方车辆识别结果
    ai_msgs::PerceptionTargets car_det;
    // 灯光识别结果
    ai_msgs::PerceptionTargets light_det;
    // 移动靶上的灯光
    ai_msgs::PerceptionTargets light_on_move;
    // 车上的灯光
    ai_msgs::PerceptionTargets light_on_car;
    // 没亮的靶子
    ai_msgs::PerceptionTargets no_light_det;
    // 裁判系统物资点
    std_msgs::UInt8MultiArray judge_number;
    // 红方收集到的物资
    std_msgs::UInt8MultiArray enemy_number;
    // 蓝方收集到的物资
    std_msgs::UInt8MultiArray self_number;
    // 受击和双方血量以及子弹详细信息
    std_msgs::UInt8MultiArray hit_and_hp;
    std_msgs::UInt8MultiArray hit_and_hp_ptz;
    // 雷达2d点云数据
    sensor_msgs::LaserScan lidar_point_cloud;
    // 云台线程用的灯光识别结果
    ai_msgs::PerceptionTargets light_and_car_det_ptz;
    // 敌方车辆识别结果
    ai_msgs::PerceptionTargets car_det_ptz;
    // 灯光识别结果
    ai_msgs::PerceptionTargets light_det_ptz;
    // 移动靶上的灯光
    ai_msgs::PerceptionTargets light_on_move_ptz;
    // 车上的灯光
    ai_msgs::PerceptionTargets light_on_car_ptz;
    // 没亮的靶子
    ai_msgs::PerceptionTargets no_light_det_ptz;

    ros::Time global_start_time;

    // 代价地图数据结构
    double cost_resolution;                             // 栅格分辨率（米/单元格）
    int cost_width;                                     // 地图宽度（栅格数）
    int cost_height;                                    // 地图高度（栅格数）
    double cost_origin_x;                               // 地图原点 x 坐标
    double cost_origin_y;                               // 地图原点 y 坐标
    std::shared_ptr<std::vector<int8_t>> cost_data_ptr; // 代价值数组
    // ########订阅结果########//
};

#endif