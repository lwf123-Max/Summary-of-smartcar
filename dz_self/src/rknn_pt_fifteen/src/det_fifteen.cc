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
#include <std_msgs/Bool.h>
#include <yaml-cpp/yaml.h>

cv::Mat ros_frame;
bool new_frame = false;

// 是否要放大图像
bool is_enlarge = false;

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

void enlargeCallback(const std_msgs::BoolConstPtr& msg)
{
    if (is_enlarge != msg->data)
    {
        is_enlarge = msg->data;
    }
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "det_fifteen");
    ros::NodeHandle nh;

    ros::Publisher det_pub = nh.advertise<ai_msgs::PerceptionTargets>("/materials", 10);
    ros::Subscriber enlarge_sub = nh.subscribe<std_msgs::Bool>("/enlarge_img", 1, std::bind(&enlargeCallback, std::placeholders::_1));
    image_transport::ImageTransport it(nh);
    image_transport::Subscriber image_sub = it.subscribe("/usb_cam/image_raw", 1, imageCallback);

    std::string model_name = "/home/duzhong/dzacs/src/rknn_pt_fifteen/model/fifteen_test_4_s.rknn";
    bool draw = true;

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
    draw = read_cfg["draw_fifteen"].as<bool>();

    int threadNum = 6;

    rknnPool<RkPt, cv::Mat, DetectResultsGroup> detectPool(model_name, threadNum);
    if (detectPool.init() != 0)
    {
        printf("rknnPool init fail!\n");
        return -1;
    }

    FPSCounter fps_counter(30); // 30 帧滑动窗口
    int total_processed_frames = 0;
    auto program_start = ros::Time::now();
    int target_width = read_cfg["target_width"].as<int>();
    int target_height = read_cfg["target_height"].as<int>();
    // 计算居中位置
    int x_offset = (640 - target_width) / 2;  // 水平居中
    int y_offset = (480 - target_height) / 2; // 垂直居中
    ros::Rate loop_rate(30);                  // 调节推理节点发布频率,相当于调节帧率

    while (ros::ok())
    {
        ros::spinOnce();

        /* 1. 有新帧立即送入线程池 */
        if (new_frame && !ros_frame.empty())
        {
            if (!is_enlarge)
            {
                // 缩放图片到目标尺寸
                cv::resize(ros_frame, ros_frame, cv::Size(target_width, target_height), 0, 0, cv::INTER_AREA);

                // 创建640x480的白色背景
                cv::Mat result = cv::Mat::zeros(cv::Size(640, 480), ros_frame.type());
                result = cv::Scalar(255, 255, 255); // 设置为白色

                // 将缩放后的图像复制到居中位置
                cv::Rect roi(x_offset, y_offset, target_width, target_height);
                ros_frame.copyTo(result(roi));

                detectPool.put(result, total_processed_frames);
                new_frame = false;
            }
            else
            {
                detectPool.put(ros_frame, total_processed_frames);
                new_frame = false;
            }
        }

        /* 2. 非阻塞取所有已推理完的结果 */
        DetectResultsGroup results_group;
        while (detectPool.get_nonblock(results_group) == 0 && !results_group.cur_img.empty())
        {
            fps_counter.tick(); // 记录本帧时间
            total_processed_frames++;

            double current_fps = fps_counter.fps();
            char fpsText[32];
            snprintf(fpsText, sizeof(fpsText), "%.1f FPS", current_fps);

            int w = results_group.cur_img.cols;
            int h = results_group.cur_img.rows;

            cv::line(results_group.cur_img, cv::Point(w / 2, h / 2 + 60), cv::Point(w / 2, h / 2 - 60), cv::Scalar(0, 255, 0), 2);
            cv::line(results_group.cur_img, cv::Point(w / 2 + 60, h / 2), cv::Point(w / 2 - 60, h / 2), cv::Scalar(0, 255, 0), 2);

            cv::putText(results_group.cur_img, fpsText, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(0, 255, 0), 2);

            /* 处理检测结果并发布 ROS 消息 */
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

                char text[128];
                std::sprintf(text, "%s %.2f", res.det_name.c_str(), res.score);
                cv::rectangle(results_group.cur_img, cv::Rect(res.box.x, res.box.y, res.box.width, res.box.height), cv::Scalar(0, 255, 0), 2);
                cv::putText(results_group.cur_img, text, cv::Point(res.box.x, res.box.y - 10), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255),
                    1);
            }
            det_pub.publish(msg);

            if (draw)
            {
                cv::imshow("fifteen", results_group.cur_img);
                if (cv::waitKey(1) == 'q')
                    break;
            }
        }
        loop_rate.sleep();
    }

    /* 3. 程序结束前打印总平均 FPS */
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