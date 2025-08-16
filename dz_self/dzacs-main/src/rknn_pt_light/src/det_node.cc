#include <iostream>
#include <memory>
#include <ros/ros.h>
#include <std_msgs/Int32MultiArray.h>
#include <stdio.h>
#include <sys/time.h>

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <ai_msgs/PerceptionTargets.h>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/opencv.hpp>

#include "rknnPool.hpp"
#include "rkpt.hpp"

#include <yaml-cpp/yaml.h>

cv::Mat ros_frame;
bool new_frame = false;

// ---------- 滑动窗口 FPS 计算器 ----------
class FPSCounter
{
public:
    explicit FPSCounter(size_t win = 30) : win_(win), idx_(0), ready_(false)
    {
        stamps_.resize(win_);
    }

    void tick()
    {
        stamps_[idx_] = ros::Time::now();
        idx_ = (idx_ + 1) % win_;
        if (idx_ == 0)
            ready_ = true;
    }

    double fps() const
    {
        size_t valid = ready_ ? win_ : idx_;
        if (valid < 2)
            return 0.0;

        ros::Duration dur = stamps_[(idx_ + win_ - 1) % win_] - stamps_[idx_ % win_];
        return (valid - 1) / dur.toSec();
    }

private:
    size_t win_;
    size_t idx_;
    bool ready_;
    std::vector<ros::Time> stamps_;
};

void imageCallback(const sensor_msgs::ImageConstPtr& msg)
{
    try
    {
        ros_frame = cv_bridge::toCvShare(msg, "bgr8")->image.clone();
        new_frame = true;
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("No image convert to : %s", e.what());
        return;
    }
}

void init_model(std::string& model_name_, std::string& window_name_, bool& draw_)
{
    // 从yaml文件读取
    YAML::Node read_cfg;
    try
    {
        std::ifstream fin("/home/duzhong/dzacs/src/dz_bt/param/params.yaml");
        read_cfg = YAML::Load(fin);
    }
    catch (const YAML::Exception& e)
    {
        std::cerr << "Error loading YAML file: " << e.what() << std::endl;
    }
    std::string color_ = read_cfg["team_color"].as<std::string>();
    if (color_ == "blue")
    {
        // 己方是蓝队就加载红
        model_name_ = "/home/duzhong/dzacs/src/rknn_pt_light/model/red/red_802.rknn";
        window_name_ = "red";
    }
    else if (color_ == "red")
    {
        // 己方是红队就加载蓝
        model_name_ = "/home/duzhong/dzacs/src/rknn_pt_light/model/blue/blue_9.rknn";
        window_name_ = "blue";
    }
    else
    {
        std::cerr << "队伍颜色参数错了!!!" << std::endl;
        exit(1);
    }
    draw_ = read_cfg["draw_light"].as<bool>();
    std::cout << "================" << std::endl;
    std::cout << "team_color: " << color_ << std::endl;
    std::cout << "model_name: " << model_name_ << std::endl;
    std::cout << "draw: " << draw_ << std::endl;
    std::cout << "================" << std::endl;
    std::cout << "初始化完成" << std::endl;
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "det_node");
    ros::NodeHandle nh;

    ros::Publisher blue_pub = nh.advertise<ai_msgs::PerceptionTargets>("/lights_and_car", 1);
    image_transport::ImageTransport it(nh);
    image_transport::Subscriber image_sub = it.subscribe("/usb_cam/image_raw", 1, imageCallback);

    std::string model_name = "/home/duzhong/dzacs/src/rknn_pt_light/model/red/red_light_car_s.rknn";
    std::string window_name = "red";
    bool draw = true;

    // 如果要用默认的参数就注释下面这个函数
    init_model(model_name, window_name, draw);

    int threadNum = 3;

    rknnPool<RkPt, cv::Mat, DetectResultsGroup> detectPool(model_name, threadNum);
    if (detectPool.init() != 0)
    {
        printf("rknnPool init fail!\n");
        return -1;
    }

    FPSCounter fps_counter(30);
    int total_processed_frames = 0;
    auto program_start = ros::Time::now();

    ros::Rate loop_rate(60);

    while (ros::ok())
    {
        ros::spinOnce();

        if (new_frame && !ros_frame.empty())
        {
            detectPool.put(ros_frame, total_processed_frames);
            new_frame = false;
        }

        DetectResultsGroup results_group;
        while (detectPool.get_nonblock(results_group) == 0 && !results_group.cur_img.empty())
        {
            fps_counter.tick();
            total_processed_frames++;

            double current_fps = fps_counter.fps();
            char fpsText[32];
            snprintf(fpsText, sizeof(fpsText), "%.1f FPS", current_fps);

            int w = results_group.cur_img.cols;
            int h = results_group.cur_img.rows;

            cv::line(results_group.cur_img, cv::Point(w / 2, h / 2 + 60), cv::Point(w / 2, h / 2 - 60), cv::Scalar(0, 255, 0), 2);
            cv::line(results_group.cur_img, cv::Point(w / 2 + 60, h / 2), cv::Point(w / 2 - 60, h / 2), cv::Scalar(0, 255, 0), 2);

            cv::putText(results_group.cur_img, fpsText, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(0, 255, 0), 2);

            ai_msgs::PerceptionTargets msg;
            msg.header.stamp = ros::Time::now();
            msg.header.frame_id = "camera";

            for (const auto& res : results_group.dets)
            {
                ai_msgs::Target target;
                target.type = res.det_name;

                ai_msgs::Roi roi;
                roi.type = res.det_name;
                roi.confidence = res.score;
                roi.rect.x_offset = res.box.x;
                roi.rect.y_offset = res.box.y;
                roi.rect.width = res.box.width;
                roi.rect.height = res.box.height;
                target.rois.push_back(roi);
                msg.targets.push_back(target);

                /* 计算面积并显示在框内 */
                int area = res.box.width * res.box.height;
                char text[128];
                std::sprintf(text, "%s %.2f  A:%d", res.det_name.c_str(), res.score, area);

                cv::rectangle(results_group.cur_img, cv::Rect(res.box.x, res.box.y, res.box.width, res.box.height), cv::Scalar(0, 255, 0), 2);
                /* 把文字画在框内上方 5 像素处 */
                cv::putText(results_group.cur_img, text, cv::Point(res.box.x, res.box.y + 10), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255),
                    1);
            }
            blue_pub.publish(msg);

            if (draw)
            {
                cv::imshow(window_name, results_group.cur_img);
                if (cv::waitKey(1) == 'q')
                    break;
            }
        }
        loop_rate.sleep();
    }

    double total_time = (ros::Time::now() - program_start).toSec();
    if (total_time > 0)
    {
        double avg_fps = total_processed_frames / total_time;
        ROS_INFO("\n================ 最终统计 ================");
        ROS_INFO("总运行时间: %.2f s", total_time);
        ROS_INFO("总处理帧数: %d", total_processed_frames);
        ROS_INFO("平均 FPS: %.1f", avg_fps);
        ROS_INFO("==========================================");
    }

    cv::destroyAllWindows();
    return 0;
}