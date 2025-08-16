#include <ros/ros.h>
#include <std_msgs/String.h>
#include <thread>
#include <queue>
#include <ros/callback_queue.h>

// 主线程回调函数
void mainCallback(const std_msgs::String::ConstPtr& msg)
{
    ROS_INFO_STREAM("Main Thread received: " << msg->data);
}

// 子线程回调函数
void childCallback(const std_msgs::String::ConstPtr& msg)
{
    ROS_INFO_STREAM("Child Thread received: " << msg->data);
}

void childThread(ros::NodeHandle& nh, ros::CallbackQueue& queue)
{
    // 创建一个订阅者，指定使用子线程的回调队列
    ros::Subscriber sub = nh.subscribe("chatter", 10, childCallback);
    // 处理子线程的回调队列
    while (ros::ok())
    {
        queue.callAvailable(ros::WallDuration(0.1)); // 使用正确的参数类型
    }
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "multi_thread_subscriber");
    ros::NodeHandle nh;

    // 创建主线程的订阅者
    ros::Subscriber main_sub = nh.subscribe("chatter", 10, mainCallback);

    // 创建一个子线程的回调队列
    ros::CallbackQueue child_queue;
    ros::NodeHandle child_nh;
    child_nh.setCallbackQueue(&child_queue);

    // 创建子线程
    std::thread child_thread(childThread, std::ref(child_nh), std::ref(child_queue));

    // 处理主线程的回调队列
    ros::spin();

    // 等待子线程完成
    child_thread.join();

    return 0;
}