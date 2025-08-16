#include <stdio.h>
#include <memory>
#include <sys/time.h>
#include <ros/ros.h>
#include <std_msgs/Int32MultiArray.h>
#include <iostream>

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>

cv::Mat ros_frame;
bool new_frame = false;

void imageCallback(const sensor_msgs::ImageConstPtr &msg)
{
    try
    {
        ros_frame = cv_bridge::toCvShare(msg, "bgr8")->image.clone();
        new_frame = true;
    }
    catch (cv_bridge::Exception &e)
    {
        ROS_ERROR("No image convert to : %s", e.what());
        return;
    }
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "det_node_fifteen");
    ros::NodeHandle nh;

    image_transport::ImageTransport it(nh);
    image_transport::Subscriber image_sub = it.subscribe("/usb_cam/image_raw", 1, imageCallback);

    struct timeval time;
    gettimeofday(&time, nullptr);
    auto startTime = time.tv_sec * 1000 + time.tv_usec / 1000;
    auto programStartTime = startTime; // 保存程序开始时间

    bool draw = true;
    int frames = 0;
    int total_frames = 0; // 记录总帧数
    auto lastTime = startTime;
    double current_fps = 0.0; // 存储当前FPS值

    ros::Rate loop_rate(120);
    while (ros::ok())
    {
        ros::spinOnce();
        
        if (new_frame && !ros_frame.empty())
        {
            gettimeofday(&time, nullptr);
            auto currentTime = time.tv_sec * 1000 + time.tv_usec / 1000;
            
            // 每秒更新一次FPS值
            if (currentTime - lastTime >= 1000 && frames > 0)
            {
                current_fps = frames * 1000.0 / (currentTime - lastTime);
                printf("Average FPS: %.1f\n", current_fps);
                total_frames += frames; // 累加到总帧数
                frames = 0;
                lastTime = currentTime;
            }
            frames++;

            // 使用稳定的current_fps值显示
            char fpsText[32];
            snprintf(fpsText, sizeof(fpsText), "%.1f FPS", current_fps);
            cv::putText(ros_frame, fpsText, cv::Point(10, 30), 
                        cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(0, 255, 0), 2);

            if (draw)
            {
                cv::imshow("src_fifteen", ros_frame);
                if (cv::waitKey(1) == 'q')
                    break;
            }
            new_frame = false;
        }

        loop_rate.sleep();
    }
    cv::destroyAllWindows();

    gettimeofday(&time, nullptr);
    auto endTime = time.tv_sec * 1000 + time.tv_usec / 1000;
    auto totalDuration = endTime - programStartTime;

    // 计算最终平均FPS
    if (totalDuration > 0) {
        double avg_fps = total_frames * 1000.0 / totalDuration;
        printf("Total runtime: %ld ms\n", totalDuration);
        printf("Total frames processed: %d\n", total_frames);
        printf("Average FPS: %.1f\n", avg_fps);
    } else {
        printf("Program ran for 0ms, cannot calculate FPS\n");
    }

    return 0;
}