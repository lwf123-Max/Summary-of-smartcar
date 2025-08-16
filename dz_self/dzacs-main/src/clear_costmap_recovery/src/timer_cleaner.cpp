#include <ros/ros.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <std_srvs/Empty.h>
#include <thread>

class CostmapClearer
{
public:
    CostmapClearer() : nh_("timer_cleaner")
    {
        setlocale(LC_ALL,"");
        clear_costmaps_client_ = nh_.serviceClient<std_srvs::Empty>("/move_base/clear_costmaps");
    }

    void clear()
    {
        std_srvs::Empty srv;
        if (clear_costmaps_client_.call(srv))
        {
            ROS_INFO("成功清除代价地图！");
        }
        else
        {
            ROS_ERROR("代价地图清除失败.");
        }
    }

private:
    ros::NodeHandle nh_;
    ros::ServiceClient clear_costmaps_client_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "timer_cleaner");
    CostmapClearer clearer;
    // 每隔2秒清除一次代价地图
    ros::Rate r(0.5);
    while (ros::ok())
    {
        clearer.clear();
        r.sleep();
        ros::spinOnce();
    }
    
    return 0;
}