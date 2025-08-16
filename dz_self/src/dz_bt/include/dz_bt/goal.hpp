#ifndef GOAL_HPP_
#define GOAL_HPP_

#include <actionlib/client/simple_action_client.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <behaviortree_cpp/bt_factory.h>
#include <fstream>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <iostream>
#include <move_base_msgs/MoveBaseAction.h>
#include <ros/ros.h>
#include <std_srvs/Empty.h>
#include <string>
#include <tf/tf.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/convert.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vector>
#include <yaml-cpp/yaml.h>

typedef struct Position_t
{
    // 位置
    double pos_x;
    double pos_y;
    // 编号
    int number;
    // 四元数
    double qx;
    double qy;
    double qz;
    double qw;
    // 偏航
    double yaw;
    // 俯仰
    double pitch;
    // 翻滚
    double roll;
    // 重要性
    double importance;
    bool is_visited = false;
    Position_t() : pos_x(0), pos_y(0), number(0), qx(0), qy(0), qz(0), qw(0), importance(0) {}
    Position_t(double pos_x, double pos_y, double qx, double qy, double qz, double qw, int number, double importance)
        : pos_x(pos_x), pos_y(pos_y), number(number), qx(qx), qy(qy), qz(qz), qw(qw), importance(importance)
    {
        // 自动将四元数转化为欧拉角
        tf2::Quaternion quat(qx, qy, qz, qw);
        tf2::Matrix3x3 mat(quat);
        mat.getRPY(this->roll, this->pitch, this->yaw);
    }

    Position_t(double pos_x, double pos_y, double yaw, int number, double importance)
        : pos_x(pos_x), pos_y(pos_y), yaw(yaw), number(number), importance(importance)
    {
        tf2::Quaternion q;
        q.setRPY(0, 0, yaw);
        auto orientation = tf2::toMsg(q);
        qx = q.getX();
        qy = q.getY();
        qz = q.getZ();
        qw = q.getW();
    }

    Position_t(const geometry_msgs::PoseStamped& pose) : pos_x(pose.pose.position.x), pos_y(pose.pose.position.y), number(200), importance(100)
    {
        // 自动将四元数转化为欧拉角
        // tf2::Quaternion quat(qx, qy, qz, qw);
        tf2::Quaternion tf2_q;
        tf2::fromMsg(pose.pose.orientation, tf2_q);
        tf2::Matrix3x3 mat(tf2_q);
        mat.getRPY(this->roll, this->pitch, this->yaw);
        qx = pose.pose.orientation.x;
        qy = pose.pose.orientation.y;
        qz = pose.pose.orientation.z;
        qw = pose.pose.orientation.w;
    }

    Position_t(const Position_t& other)
    {
        this->pos_x = other.pos_x;
        this->pos_y = other.pos_y;
        this->yaw = other.yaw;
        this->number = other.number;
        this->qx = other.qx;
        this->qy = other.qy;
        this->qz = other.qz;
        this->qw = other.qw;
        this->roll = other.roll;
        this->pitch = other.pitch;
        this->importance = other.importance;
    }
} Position;

std::vector<Position> getGoalPositions()
{
    auto goalPositions = std::vector<Position>();
    // 从yaml文件读取点的坐标
    YAML::Node read_points;
    try
    {
        std::ifstream fin("/home/duzhong/dzacs/src/dz_bt/param/goalPosition.yaml");
        read_points = YAML::Load(fin);
    }
    catch (const YAML::Exception& e)
    {
        std::cerr << "Error loading YAML file: " << e.what() << std::endl;
    }
    for (size_t point_num = 0; point_num < 21; point_num++)
    {
        std::string point_name = std::string("point") + std::to_string(point_num);
        YAML::Node point = read_points[point_name];
        if (!point)
        {
            std::cerr << "Point " << point_name << " not found in YAML file." << std::endl;
            continue;
        }
        double x = point["x"].as<double>();
        double y = point["y"].as<double>();
        double yaw = point["yaw"].as<double>();
        int number = point["number"].as<int>();
        double importance = point["importance"].as<double>();
        goalPositions.emplace_back(x, y, yaw, number, importance);
        // std::cout<<point_num << ": " << x << " " << y << " " << yaw << " " << number << " " << importance << std::endl;
    }
    return goalPositions;
}
std::vector<Position> getEnemyGoalPositions()
{
    auto EnemygoalPositions = std::vector<Position>();
    // 从yaml文件读取点的坐标
    YAML::Node read_points;
    try
    {
        std::ifstream fin("/home/duzhong/dzacs/src/dz_bt/param/enemyGoalPosition.yaml");
        read_points = YAML::Load(fin);
    }
    catch (const YAML::Exception& e)
    {
        std::cerr << "Error loading YAML file: " << e.what() << std::endl;
    }
    for (size_t point_num = 100; point_num < 121; point_num++)
    {
        std::string point_name = std::string("point") + std::to_string(point_num);
        YAML::Node point = read_points[point_name];
        if (!point)
        {
            std::cerr << "Point " << point_name << " not found in YAML file." << std::endl;
            continue;
        }
        double x = point["x"].as<double>();
        double y = point["y"].as<double>();
        double yaw = point["yaw"].as<double>();
        int number = point["number"].as<int>();
        double importance = point["importance"].as<double>();
        EnemygoalPositions.emplace_back(x, y, yaw, number, importance);
        // std::cout<<point_num << ": " << x << " " << y << " " << yaw << " " << number << " " << importance << std::endl;
    }
    return EnemygoalPositions;
}
typedef struct MaterialPostion_t
{
    double pos_x;
    double pos_y;
    double number;
    MaterialPostion_t(double pos_x, double pos_y, double number) : pos_x(pos_x), pos_y(pos_y), number(number) {}

    MaterialPostion_t() : pos_x(0), pos_y(0), number(0) {}

    MaterialPostion_t(const MaterialPostion_t& other)
    {
        this->pos_x = other.pos_x;
        this->pos_y = other.pos_y;
        this->number = other.number;
    }
} MPosition;

std::vector<MPosition> getMaterialPositions()
{
    auto materialPositions = std::vector<MPosition>();
    // 从yaml文件读取点的坐标
    YAML::Node read_points;
    try
    {
        std::ifstream fin("/home/duzhong/dzacs/src/dz_bt/param/materialPosition.yaml");
        read_points = YAML::Load(fin);
    }
    catch (const YAML::Exception& e)
    {
        std::cerr << "Error loading YAML file: " << e.what() << std::endl;
    }

    for (size_t point_num = 0; point_num < 21; point_num++)
    {
        std::string point_name = std::string("point") + std::to_string(point_num);
        YAML::Node point = read_points[point_name];
        if (!point)
        {
            std::cerr << "Point " << point_name << " not found in YAML file." << std::endl;
            continue;
        }
        double x = point["x"].as<double>();
        double y = point["y"].as<double>();
        int number = point["number"].as<int>();
        materialPositions.emplace_back(x, y, number);
        // std::cout << point_num << ": " << x << " " << y << " " << number << " " << std::endl;
    }
    return materialPositions;
}

std::vector<MPosition> getEnemyMatetialPositions()
{
    auto enemyMaterialPositions = std::vector<MPosition>();
    // 从yaml文件读取点的坐标
    YAML::Node read_points;
    try
    {
        std::ifstream fin("/home/duzhong/dzacs/src/dz_bt/param/enemyMaterialPosition.yaml");
        read_points = YAML::Load(fin);
    }
    catch (const YAML::Exception& e)
    {
        std::cerr << "Error loading YAML file: " << e.what() << std::endl;
    }
    for (size_t point_num = 0; point_num < 21; point_num++)
    {
        std::string point_name = std::string("point") + std::to_string(point_num);
        YAML::Node point = read_points[point_name];
        if (!point)
        {
            std::cerr << "Point " << point_name << " not found in YAML file." << std::endl;
            continue;
        }
        double x = point["x"].as<double>();
        double y = point["y"].as<double>();
        int number = point["number"].as<int>();
        enemyMaterialPositions.emplace_back(x, y, number);
        // std::cout << point_num << ": " << x << " " << y << " " << number << " " << std::endl;
    }
    return enemyMaterialPositions;
}

//{playid:0,voice:我是颠佬}
  //{playid:1,voice:扳手}
  //{playid:2,voice:电烙铁}
  //{playid:3,voice:电钻}
  //{playid:4,voice:卷尺}
  //{playid:5,voice:螺丝刀}
  //{playid:6,voice:钳子}
  //{playid:7,voice:示波器}
  //{playid:8,voice:万用表}
  //{playid:9,voice:打印机}
  //{playid:10,voice:键盘}
  //{playid:11,voice:手机}
  //{playid:12,voice:鼠标}
  //{playid:13,voice:头戴式耳机}
  //{playid:14,voice:显示器}
  //{playid:15,voice:音响}
  //{playid:20,voice:零}
  //{playid:21,voice:一号位置识别到}
  //{playid:22,voice:二号位置识别到}
  //{playid:23,voice:三号位置识别到}
  //{playid:24,voice:四号位置识别到}
  //{playid:25,voice:五号位置识别到}
  //{playid:26,voice:六号位置识别到}
  //{playid:27,voice:七号位置识别到}
  //{playid:28,voice:八号位置识别到}
  //{playid:29,voice:九号位置识别到}
  //{playid:30,voice:十号位置识别到}
  //{playid:31,voice:十一号位置识别到}
  //{playid:32,voice:十二号位置识别到}
  //{playid:33,voice:十三号位置识别到}
  //{playid:34,voice:十四号位置识别到}
  //{playid:35,voice:十五号位置识别到}
  //{playid:36,voice:十六号位置识别到} 
  //{playid:37,voice:十七号位置识别到}
  //{playid:38,voice:十八号位置识别到}
  //{playid:39,voice:十九号位置识别到}
  //{playid:40,voice:二十号位置识别到}
  //{playid:41,voice:一}
  //{playid:42,voice:二}
  //{playid:43,voice:三}
  //{playid:44,voice:四}
  //{playid:45,voice:五}
  //{playid:46,voice:六}
  //{playid:47,voice:七}
  //{playid:48,voice:八}
  //{playid:49,voice:九}
  //{playid:50,voice:十}

#endif