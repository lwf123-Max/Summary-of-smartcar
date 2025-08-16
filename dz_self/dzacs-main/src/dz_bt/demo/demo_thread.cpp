#include <iostream>
#include <thread>
#include <chrono>
#include "/home/duzhong/dzacs/src/dz_bt/demo/ParamsServer.hpp"

ParamsServer *param_ptr = ParamsServer::getInstance();

// 线程函数
void threadFunction()
{
    // 模拟一些工作
    std::cout << "Thread is working..." << std::endl;

    while (true)
    {
        // 检查特定条件（例如：某个任务完成）
        bool conditionMet = param_ptr->getParameter<bool>("is_stop", false); // 假设条件满足
        std::cout<<"conditionMet: "<<conditionMet<<std::endl;
    
        if (conditionMet)
        {
            std::cout << "Condition met in the thread. Thread will exit automatically." << std::endl;
            break;
        }
        else
        {
            std::cout << "sleep..." << std::endl;
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
    }
    
    // 当线程函数结束时，线程对象会被自动释放
}

int main()
{
    // 创建一个线程，执行 threadFunction 函数
    std::thread workerThread(threadFunction);

    // 将线程分离，使其在后台独立运行
    workerThread.detach();

    std::cout << "Main thread continues to run..." << std::endl;

    // 主线程继续执行其他任务
    std::this_thread::sleep_for(std::chrono::seconds(10));

    std::cout << "Main thread finished." << std::endl;

    return 0;
}


// class DetectEnemyVisibility : public BT::SyncActionNode
// {
// public:
//     DetectEnemyVisibility(const std::string& name, const BT::NodeConfiguration& config, MsgCenter* msgCenter_ptr)
//         : BT::SyncActionNode(name, config), msgCenter_ptr(msgCenter_ptr)
//     {}

//     static BT::PortsList providedPorts()
//     {
//         return {};
//     }

//     void filter_car_best_results(std::vector<ai_msgs::Target>& targets)
//     {
//         std::sort(targets.begin(), targets.end(),
//             [](const ai_msgs::Target& a, const ai_msgs::Target& b)
//             {
//                 if (a.rois[0].confidence == b.rois[0].confidence)
//                 {
//                     // 如果置信度相等就比较面积大小,面积大的优先级高
//                     return a.rois[0].rect.height * a.rois[0].rect.width >= b.rois[0].rect.height * b.rois[0].rect.width;
//                 }
//                 return a.rois[0].confidence > b.rois[0].confidence;
//             });

//         targets.erase(std::remove_if(targets.begin(), targets.end(),
//                           [this](const ai_msgs::Target& target)
//                           {
//                               return !(
//                                   target.rois[0].confidence >= msgCenter_ptr->params_server->getParameter<double>("car_det_confidence_threthold", 0.9)
//                                   && (target.rois[0].rect.width * target.rois[0].rect.height)
//                                          >= msgCenter_ptr->params_server->getParameter<double>("car_det_area_threthold", 3000));
//                           }),
//             targets.end());
//     }
//     void detectEnemy()
//     {
//         msgCenter_ptr->classifyTargetsAndVehicles();
//         if (!msgCenter_ptr->light_on_car.targets.empty())
//         {
//             // 拷贝一份(车的识别结果)
//             this->car_copy = msgCenter_ptr->car_det.targets;
//             filter_car_best_results(car_copy);
//             if (!car_copy.empty())
//             {
//                 std::cout << "DetectEnemyVisibility: 识别到敌人" << std::endl;
//             }
//             else
//             {
//                 std::cout<<"DetectEnemyVisibility: 置信度太低了"<< std::endl;
//             }
        
//         }
//         else
//         {
//             std::cout << "DetectEnemyVisibility: 没有识别到车上靶子" << std::endl;
//         }
//     }
//     BT::NodeStatus tick() override
//     {
//         // 识别到敌人的标准是:1.车本体的识别结果达到要求 2.能识别到车上的靶子
//         ros::spinOnce();
//         static bool is_first_time = true;
//         if(is_first_time)
//         {
//             static std::thread detectEnemyThread(std::bind(&DetectEnemyVisibility::detectEnemy, this));
//             detectEnemyThread.detach();
//             is_first_time = false;
//             std::cout << "识别敌人线程已创建" << std::endl;
//         }
//     }

// private:
//     MsgCenter* msgCenter_ptr;
//     std::vector<ai_msgs::Target> car_copy;
// };