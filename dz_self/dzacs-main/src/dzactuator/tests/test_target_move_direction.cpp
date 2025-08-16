#include <ros/ros.h>
#include <ai_msgs/PerceptionTargets.h>
#include <deque>
#include <cmath>

std::deque<double> target_x_offsets;

void targetCallback(const ai_msgs::PerceptionTargets::ConstPtr& msg)
{
    if (msg->targets.empty()) {
        ROS_WARN("No targets detected.");
        return;
    }

    const auto& target = msg->targets[0];
    if (target.rois.empty()) {
        ROS_WARN("No ROIs in target.");
        return;
    }

    const auto& roi = target.rois[0];
    double current_x_offset = roi.rect.x_offset;

    // 储存当前帧的 x_offset
    target_x_offsets.push_back(current_x_offset);

    // 如果储存的帧数少于4帧，直接返回不做判断
    if (target_x_offsets.size() < 4) {
        return;
    }

    // 取出最早的一帧和当前帧进行比较（间隔3帧）
    double previous_x_offset = target_x_offsets.front();
    target_x_offsets.pop_front(); // 移除最早的一帧，保持队列长度

    double delta_x = current_x_offset - previous_x_offset;

    if (delta_x > 0) {
        ROS_INFO("Target is moving to the right.");
    } else if (delta_x < 0) {
        ROS_INFO("Target is moving to the left.");
    } else {
        ROS_INFO("Target is stationary.");
    }
}

int main(int argc, char** argv)
{
    // 初始化 ROS 节点
    ros::init(argc, argv, "target_motion_detector");
    ros::NodeHandle nh;

    // 创建订阅者，订阅目标信息
    ros::Subscriber sub = nh.subscribe("/lights", 10, targetCallback);

    // ROS 事件循环
    ros::spin();

    return 0;
}