#ifndef UTILS_HPP_
#define UTILS_HPP_
#include <actionlib/client/simple_action_client.h>
#include <ai_msgs/PerceptionTargets.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <behaviortree_cpp/bt_factory.h>
#include <chrono>
#include <cmath>
#include <dz_bt/MsgCenter.hpp>
#include <dz_bt/ParamsServer.hpp>
#include <dz_bt/goal.hpp>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <iostream>
#include <move_base_msgs/MoveBaseAction.h>
#include <opencv2/opencv.hpp>
#include <ros/ros.h>
#include <std_srvs/Empty.h>
#include <tf/tf.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

/* FOREGROUND */
#define RST "\x1B[0m"
#define KRED "\x1B[31m"
#define KGRN "\x1B[32m"
#define KYEL "\x1B[33m"
#define KBLU "\x1B[34m"
#define KMAG "\x1B[35m"
#define KCYN "\x1B[36m"
#define KWHT "\x1B[37m"

#define FRED(x) KRED x RST // 红色
#define FGRN(x) KGRN x RST // 绿色
#define FYEL(x) KYEL x RST // 黄色
#define FBLU(x) KBLU x RST // 蓝色
#define FMAG(x) KMAG x RST // 品红色
#define FCYN(x) KCYN x RST // 青色
#define FWHT(x) KWHT x RST // 白色

#define BOLD(x) "\x1B[1m" x RST
#define UNDL(x) "\x1B[4m" x RST

// 行为树结束之后提示
class PromptOnCompletion : public BT::SyncActionNode
{
public:
    PromptOnCompletion(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        std::cout << "行为树已结束，按任意键结束...." << std::endl;
        std::cin.get(); // 等待按下任意键
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 用于捕获序列节点的失败
class SequenceWithFallback : public BT::ControlNode
{
public:
    SequenceWithFallback(const std::string& name, const BT::NodeConfig& config) : BT::ControlNode(name, config) {}

    BT::NodeStatus tick() override
    {
        BT::NodeStatus status = BT::NodeStatus::FAILURE;

        for (size_t i = 0; i < children().size(); ++i)
        {
            status = children()[i]->executeTick();
            if (status != BT::NodeStatus::SUCCESS)
            {
                break;
            }
        }

        if (status == BT::NodeStatus::FAILURE)
        {
            std::cerr << "Sequence failed!" << std::endl;
        }

        return status;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }
};

// 循环
class Loop : public BT::DecoratorNode
{
public:
    Loop(const std::string& name, const BT::NodeConfig& config) : BT::DecoratorNode(name, config) {}

    void halt() override
    {
        haltChild(); // 推荐方式，封装了访问权限
    }

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("times", "循环的次数")};
    }
    BT::NodeStatus tick() override
    {
        BT::Expected<int> num = this->getInput<int>("times");
        times_ = num.value();
        for (int i = 0; (i < times_ && ros::ok()); ++i)
        {
            BT::NodeStatus status = child()->executeTick();
            if (status != BT::NodeStatus::SUCCESS)
            {
                return status;
            }
        }
        return BT::NodeStatus::SUCCESS;
    }

    int times_;
};

// 循环直到达到某个条件
class LoopUntilSuccess : public BT::DecoratorNode
{
public:
    LoopUntilSuccess(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::DecoratorNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        while (ros::ok())
        {
            BT::NodeStatus status = child()->executeTick();
            if (status == BT::NodeStatus::SUCCESS)
            {
                return BT::NodeStatus::SUCCESS;
            }
            else
            {}
        }
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

    MsgCenter* msgCenter_ptr;
};

// 输入四个的目标点
class InputFourPoints : public BT::SyncActionNode
{
public:
    InputFourPoints(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        int point1, point2, point3, point4;
        std::cout << "请输入四个点:(用空格分隔)" << std::endl;
        std::cin >> point1 >> point2 >> point3 >> point4;
        std::cout << "你输入的点为:" << point1 << " " << point2 << " " << point3 << " " << point4 << std::endl;
        msgCenter_ptr->self_goals[0] = msgCenter_ptr->allSelfGoals[point1];
        msgCenter_ptr->self_goals[1] = msgCenter_ptr->allSelfGoals[point2];
        msgCenter_ptr->self_goals[2] = msgCenter_ptr->allSelfGoals[point3];
        msgCenter_ptr->self_goals[3] = msgCenter_ptr->allSelfGoals[point4];
        msgCenter_ptr->currentGoal = msgCenter_ptr->self_goals[0];
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

class RececiveJudgePoints : public BT::SyncActionNode
{
public:
    RececiveJudgePoints(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        // ros::Rate rate(1);
        setlocale(LC_ALL, "");
        const ros::Time start_time = ros::Time::now(); // 记录开始时间
        const double timeout = 2.0;
        while (ros::ok())
        {
            // std::cout << "等待Judge指令..." << std::endl;
            // 是否异常
            bool flag = false;
            ros::spinOnce();
            if ((ros::Time::now() - start_time).toSec() > timeout)
            {
                ROS_ERROR("等待Judge指令超时(%.1f秒)!", timeout);
                return BT::NodeStatus::FAILURE; // 或执行其他错误处理
            }
            msgCenter_ptr->self_goals.clear();
            msgCenter_ptr->enemy_goals.clear();
            ros::Duration(0.3).sleep();
            if (msgCenter_ptr->judge_number.data.size() == 0)
            {
                std::cout << "debug:接受到的judge_number为空" << std::endl;
                continue;
            }
            std::string team_color = msgCenter_ptr->params_server->getParameter<std::string>("team_color", "red");
            std::vector<int> self_original_indices;  // 存储我方物资点原始索引
            std::vector<int> enemy_original_indices; // 存储敌方物资点原始索引

            for (size_t i = 0; i < msgCenter_ptr->judge_number.data.size(); i++)
            {
                if (msgCenter_ptr->judge_number.data[i] <= 0)
                {
                    std::cout << "退出程序" << std::endl;
                    break;
                }

                int raw_value = static_cast<int>(msgCenter_ptr->judge_number.data[i]);
                if (team_color == "red")
                {
                    if (raw_value < 100)
                    {
                        msgCenter_ptr->self_goals.push_back(msgCenter_ptr->allSelfGoals[raw_value]);
                        self_original_indices.push_back(raw_value);
                    }
                    else if (raw_value > 100)
                    {
                        int adjusted_idx = raw_value - 100;
                        msgCenter_ptr->enemy_goals.push_back(msgCenter_ptr->allEnemyGoals[adjusted_idx]);
                        enemy_original_indices.push_back(adjusted_idx);
                    }
                }
                else if (team_color == "blue")
                {
                    std::cout << raw_value << std::endl;
                    if (raw_value < 100)
                    {
                        msgCenter_ptr->enemy_goals.push_back(msgCenter_ptr->allEnemyGoals[raw_value]);
                        enemy_original_indices.push_back(raw_value);
                    }
                    else if (raw_value > 100)
                    {
                        int adjusted_idx = raw_value - 100;
                        msgCenter_ptr->self_goals.push_back(msgCenter_ptr->allSelfGoals[adjusted_idx]);
                        self_original_indices.push_back(adjusted_idx);
                    }
                }
            }

            // 对我方物资点排序（self_goals）
            if (msgCenter_ptr->self_goals.size() > 1)
            {
                // 定义己方物资点优先级映射（值越小优先级越高）
                auto get_self_priority = [](int point_id)
                {
                    if (point_id == 17)
                        return 0;
                    if (point_id == 5)
                        return 1;
                    if (point_id == 3)
                        return 2;
                    if (point_id == 8)
                        return 3;
                    if (point_id == 18)
                        return 4;
                    if (point_id == 1)
                        return 5;
                    if (point_id == 4)
                        return 6;

                    // 普通点组 (7,9,13,19,12,14)
                    const std::set<int> common_points = {7, 9, 13, 19, 12, 14};
                    if (common_points.count(point_id))
                        return 7;

                    // 特殊点组
                    if (point_id == 20)
                        return 8;
                    if (point_id == 2)
                        return 9;
                    if (point_id == 6)
                        return 10;
                    if (point_id == 10)
                        return 11;
                    if (point_id == 11)
                        return 12;
                    if (point_id == 15)
                        return 13;
                    if (point_id == 16)
                        return 14;

                    return 15; // 其他点
                };

                // 创建索引数组
                std::vector<size_t> indices(msgCenter_ptr->self_goals.size());
                std::iota(indices.begin(), indices.end(), 0);

                // 排序规则
                std::sort(indices.begin(), indices.end(),
                    [&](size_t a, size_t b)
                    {
                        int id_a = self_original_indices[a];
                        int id_b = self_original_indices[b];
                        int pri_a = get_self_priority(id_a);
                        int pri_b = get_self_priority(id_b);

                        if (pri_a != pri_b)
                        {
                            return pri_a < pri_b; // 优先级高的先执行
                        }

                        // 相同优先级时按ID升序
                        return id_a < id_b;
                    });

                // 重新排列self_goals
                std::vector<decltype(msgCenter_ptr->self_goals)::value_type> sorted_goals;
                for (auto idx : indices)
                {
                    sorted_goals.push_back(msgCenter_ptr->self_goals[idx]);
                }
                msgCenter_ptr->self_goals = std::move(sorted_goals);
            }

            // 对敌方物资点排序（enemy_goals）
            if (msgCenter_ptr->enemy_goals.size() > 1)
            {
                // 定义敌方物资点优先级映射
                auto get_enemy_priority = [](int point_id)
                {
                    if (point_id == 11)
                        return 0;
                    if (point_id == 14)
                        return 1;
                    if (point_id == 12)
                        return 2;
                    if (point_id == 10)
                        return 3;
                    if (point_id == 15)
                        return 4;
                    if (point_id == 9)
                        return 5;
                    if (point_id == 7)
                        return 6;
                    if (point_id == 13)
                        return 7;
                    return 8; // 其他点
                };

                // 创建索引数组
                std::vector<size_t> indices(msgCenter_ptr->enemy_goals.size());
                std::iota(indices.begin(), indices.end(), 0);

                // 排序规则
                std::sort(indices.begin(), indices.end(),
                    [&](size_t a, size_t b)
                    {
                        int id_a = enemy_original_indices[a];
                        int id_b = enemy_original_indices[b];
                        int pri_a = get_enemy_priority(id_a);
                        int pri_b = get_enemy_priority(id_b);

                        if (pri_a != pri_b)
                        {
                            return pri_a < pri_b; // 优先级高的先执行
                        }

                        // 相同优先级时按ID升序
                        return id_a < id_b;
                    });

                // 重新排列enemy_goals
                std::vector<decltype(msgCenter_ptr->enemy_goals)::value_type> sorted_goals;
                for (auto idx : indices)
                {
                    sorted_goals.push_back(msgCenter_ptr->enemy_goals[idx]);
                }
                msgCenter_ptr->enemy_goals = std::move(sorted_goals);
            }
            // debug
            if (team_color == "red")
            {
                std::cout << "我是红方,我的物资点有:" << std::endl;
                for (const auto& i : msgCenter_ptr->self_goals)
                {
                    std::cout << "第" << i.number << "号物资的y坐标为:" << i.pos_y << std::endl;
                }
                std::cout << "我是红方,敌方物资点有:" << std::endl;
                for (const auto& i : msgCenter_ptr->enemy_goals)
                {
                    std::cout << "第" << i.number + 100 << "号物资的y坐标为:" << i.pos_y << std::endl;
                }
            }
            if (team_color == "blue")
            {
                std::cout << "我是蓝方,我的物资点有:" << std::endl;
                for (const auto& i : msgCenter_ptr->self_goals)
                {
                    std::cout << "第" << i.number + 100 << "号物资的y坐标为:" << i.pos_y << std::endl;
                }
                std::cout << "我是蓝方,敌方物资点有:" << std::endl;
                for (const auto& i : msgCenter_ptr->enemy_goals)
                {
                    std::cout << "第" << i.number << "号物资的y坐标为:" << i.pos_y << std::endl;
                }
            }
            if (!flag)
            {
                msgCenter_ptr->currentGoal = msgCenter_ptr->self_goals[0];
                std::cout << "发点完成" << std::endl;
                return BT::NodeStatus::SUCCESS;
            }
            // rate.sleep();
        }
        // 没有意义,避免报错
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 等待发车指令
class WaitForStart : public BT::SyncActionNode
{
public:
    WaitForStart(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        ros::Rate loop_rate(10);
        std::cout << "你现在的己方颜色是：" << msgCenter_ptr->params_server->getParameter<std::string>("team_color", "yellow") << std::endl;
        std::cout << "你现在使用的行为树是：" << msgCenter_ptr->params_server->getParameter<std::string>("bt_file", "main_10") << std::endl;

        // 准备出发
        std::cout << "----------->PRESS ENTER TO START !<---------------" << std::endl;
        ros::spinOnce();
        while (ros::ok())
        {
            // 判断用户输入，即输入回车发车
            if (std::cin.peek() != std::char_traits<char>::eof())
            {
                std::string input;
                std::getline(std::cin, input); // 读取输入到字符串

                if (input.empty())
                {
                    std::cout << "  ______        ______        ______        __ __ " << std::endl;
                    std::cout << "  / ____/____   / ____/____   / ____/____   / // /" << std::endl;
                    std::cout << " / / __ / __ \\ / / __ / __ \\ / / __ / __ \\ / // / " << std::endl;
                    std::cout << "/ /_/ // /_/ // /_/ // /_/ // /_/ // /_/ //_//_/  " << std::endl;
                    std::cout << "\\____/ \\____/ \\____/ \\____/ \\____/ \\____/(_)(_)   " << std::endl;
                    return BT::NodeStatus::SUCCESS;
                }
                else
                {
                    std::cout << "等待发车指令" << std::endl;
                    exit(0);
                }
            }
            loop_rate.sleep();
        }
        // 无意义,消除警告
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

// 输入一个目标点
class InputSinglePoint : public BT::SyncActionNode
{
public:
    InputSinglePoint(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        int point1;
        std::cout << "请输入1个点:(用空格分隔)" << std::endl;
        std::cin >> point1;
        std::cout << "你输入的点为: " << point1 << std::endl;
        // msgCenter_ptr->self_goals[0] = msgCenter_ptr->goals[point1]; TODO:
        // msgCenter_ptr->currentGoal = msgCenter_ptr->self_goals[0];

        msgCenter_ptr->enemy_goals[0] = msgCenter_ptr->allEnemyGoals[point1];
        msgCenter_ptr->currentGoal = msgCenter_ptr->enemy_goals[0];
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {};
    }

private:
    MsgCenter* msgCenter_ptr;
};

class PIDController_
{
public:
    // 构造函数
    PIDController_(double Kp = 0.0, double Ki = 0.0, double Kd = 0.0, double integralLimit = 2000.0)
        : Kp_(Kp), Ki_(Ki), Kd_(Kd), integralLimit_(integralLimit), integral_(0.0), lastError_(0.0), lastTime_(std::chrono::steady_clock::now())
    {}

    // 设置 PID 参数
    void setGains(double Kp, double Ki, double Kd)
    {
        Kp_ = Kp;
        Ki_ = Ki;
        Kd_ = Kd;
    }

    // 设置积分限幅
    void setIntegralLimit(double limit)
    {
        integralLimit_ = limit;
    }

    // 重置 PID 状态
    void reset()
    {
        integral_ = 0.0;
        lastError_ = 0.0;
        lastTime_ = std::chrono::steady_clock::now();
    }

    // 计算 PID 输出
    double calculate(double error)
    {
        // 比例项
        double P = Kp_ * error;

        // 积分项
        integral_ += error;
        if (std::abs(integral_) > integralLimit_)
        {
            integral_ = std::copysign(integralLimit_, integral_);
        }
        double I = Ki_ * integral_;

        // 微分项
        double derivative = error - lastError_;
        double D = Kd_ * derivative;

        // 更新状态
        lastError_ = error;

        return P + I + D;
    }

private:
    double Kp_;                                                   // 比例增益
    double Ki_;                                                   // 积分增益
    double Kd_;                                                   // 微分增益
    double integralLimit_;                                        // 积分限幅
    double integral_;                                             // 积分项累计值
    double lastError_;                                            // 上次误差值
    std::chrono::time_point<std::chrono::steady_clock> lastTime_; // 上次计算时间
};

// 卡尔曼滤波追踪器类
class KalmanBoxTracker
{
private:
    cv::KalmanFilter kf;
    cv::Mat state;
    MsgCenter* msgCenter_ptr;

public:
    int count_not_detected;
    bool is_find = false;
    KalmanBoxTracker(MsgCenter* msgCenter_ptr) : msgCenter_ptr(msgCenter_ptr) {}

    void init_Kalman(cv::Rect bbox)
    {
        // 初始化卡尔曼滤波器：4个状态变量 (x, y, w, h)
        // 4个测量变量 (x, y, w, h)
        kf = cv::KalmanFilter(8, 4);

        // 状态转移矩阵 F（假设匀速模型）
        // double dt = 0.02;  // 时间步长（帧之间）
        double dt = msgCenter_ptr->params_server->getParameter<double>("kelman_dt", 1);

        kf.transitionMatrix = (cv::Mat_<float>(8, 8) << 1, 0, 0, 0, dt, 0, 0, 0, 0, 1, 0, 0, 0, dt, 0, 0, 0, 0, 1, 0, 0, 0, dt, 0, 0, 0, 0, 1, 0, 0,
            0, dt, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 1);

        // 测量矩阵 H
        kf.measurementMatrix =
            (cv::Mat_<float>(4, 8) << 1, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0);

        // 过程噪声协方差 Q
        kf.processNoiseCov = cv::Mat::eye(8, 8, CV_32F) * 1e-2;

        // 测量噪声协方差 R
        kf.measurementNoiseCov = cv::Mat::eye(4, 4, CV_32F) * 1e-1;

        // 初始状态为输入的 bounding box
        kf.statePost = cv::Mat::zeros(8, 1, CV_32F);

        kf.statePost.at<float>(0) = bbox.x;
        kf.statePost.at<float>(1) = bbox.y;
        kf.statePost.at<float>(2) = bbox.width;
        kf.statePost.at<float>(3) = bbox.height;

        count_not_detected = 0;
        is_find = true;
    }

    // 预测下一帧位置
    cv::Rect predict()
    {
        cv::Mat prediction = kf.predict();
        return cv::Rect(prediction.at<float>(0), prediction.at<float>(1), prediction.at<float>(2), prediction.at<float>(3));
    }

    cv::Rect get_state()
    {
        return cv::Rect(state.at<float>(0), state.at<float>(1), state.at<float>(2), state.at<float>(3));
    }

    // 使用检测框更新追踪器
    void update(cv::Rect bbox)
    {
        cv::Mat measurement = (cv::Mat_<float>(4, 1) << bbox.x, bbox.y, bbox.width, bbox.height);
        cv::Mat corrected = kf.correct(measurement);
    }
    // 在没有检测框的情况下更新追踪器
    bool update_nobbox()
    {
        kf.statePost = kf.predict();
        count_not_detected++;
        // 对丢失帧数判断,多于50帧则返回false
        if (count_not_detected > 50)
        {
            is_find = false;
        }
        return is_find;
    }
};

bool filter_best(std::vector<ai_msgs::Target>& targets, const double confidence_threthold, const int area_threthold)
{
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
    // 移除面积小于阈值或者置信度小于阈值的元素
    targets.erase(std::remove_if(targets.begin(), targets.end(),
                      [&confidence_threthold, &area_threthold](const ai_msgs::Target& target)
                      {
                          return (target.rois[0].confidence < confidence_threthold)
                                 || ((target.rois[0].rect.width * target.rois[0].rect.height) < area_threthold);
                      }),
        targets.end());

    if (!targets.empty())
    {
        return true;
    }
    else
    {
        return false;
    }
}

// 计算剩余时间
class FigureElapsed : public BT::SyncActionNode
{
public:
    FigureElapsed(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        static int self_index = 0;
        static int enemy_index = 0;
        ros::Duration elapsed = ros::Time::now() - msgCenter_ptr->global_start_time;
        double seconds = elapsed.toSec();
        if (seconds > 10000)
        {
            ros::spinOnce();
            if (msgCenter_ptr->judge_number.data.size() == 0)
            {
                std::cout << "捡漏失败QAQ" << std::endl;
                return BT::NodeStatus::FAILURE;
            }
            static bool first_run = true;
            if (first_run)
            {
                msgCenter_ptr->self_goals.clear();
                msgCenter_ptr->enemy_goals.clear();
                msgCenter_ptr->MaterialSelfEnemy();

                // 保存初始状态到新容器
                msgCenter_ptr->original_self_goals = msgCenter_ptr->self_goals;
                msgCenter_ptr->original_enemy_goals = msgCenter_ptr->enemy_goals;

                first_run = false;
            }
            std::cout << "捡漏!^!,时间已过去" << seconds << "秒" << std::endl;
            if (!msgCenter_ptr->original_self_goals.empty())
            {
                if (self_index < msgCenter_ptr->original_self_goals.size())
                {
                    msgCenter_ptr->currentGoal = msgCenter_ptr->original_self_goals[self_index];
                    self_index++;
                    return BT::NodeStatus::SUCCESS;
                }
                else
                {
                    return BT::NodeStatus::FAILURE;
                }
                //
            }
            // else if (!msgCenter_ptr->original_enemy_goals.empty())
            // {
            //     // if(enemy_index < msgCenter_ptr->original_enemy_goals.size())
            //     // {
            //     //     msgCenter_ptr->currentGoal = msgCenter_ptr->original_enemy_goals[enemy_index];
            //     //     enemy_index++;
            //     //     return BT::NodeStatus::FAILURE;
            //     // }
            // }
            return BT::NodeStatus::FAILURE;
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

class NoRunFight : public BT::SyncActionNode
{
public:
    NoRunFight(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
        : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
    {}

    BT::NodeStatus tick() override
    {
        msgCenter_ptr->completedCollect2Inspect = true;
        // std::cout << BOLD(FRED("！！开始巡视！！")) << std::endl;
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
