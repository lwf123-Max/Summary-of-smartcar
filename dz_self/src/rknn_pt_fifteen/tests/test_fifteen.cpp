#include <ros/ros.h>
#include <ai_msgs/PerceptionTargets.h>
#include <iostream> 

// 回调函数，处理接收到的消息
void perceptionTargetsCallback(const ai_msgs::PerceptionTargets::ConstPtr& msg)
{
    std::cout<<"======================="<<std::endl;
    for(auto && target :msg->targets)
    {
        std::cout<<"**************************"<<std::endl;
        std::cout<<"target.type: " <<target.type<<std::endl;
        std::cout<<"target.rois[0].confidence: "<<target.rois[0].confidence<<std::endl;
        std::cout<<"target.rois[0].rect.x_offset: "<<target.rois[0].rect.x_offset<<std::endl;
        std::cout<<"target.rois[0].rect.y_offset: "<<target.rois[0].rect.y_offset<<std::endl;
        std::cout<<"target.rois[0].rect.width: "<<target.rois[0].rect.width<<std::endl;
        std::cout<<"target.rois[0].rect.height: "<<target.rois[0].rect.height<<std::endl;

    }
    
}

int main(int argc, char **argv)
{
    // 初始化 ROS 节点
    ros::init(argc, argv, "perception_targets_subscriber");
    ros::NodeHandle nh;

    // 订阅 /materials 话题
    ros::Subscriber sub = nh.subscribe("/lights_and_car", 10, perceptionTargetsCallback);

    // 进入 ROS 事件循环
    ros::spin();

    return 0;
}