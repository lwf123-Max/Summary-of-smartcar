#include <stdio.h>
#include <memory>
#include <ros/ros.h>
#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>

cv::Mat ros_frame;
bool is_recording = false;
cv::VideoWriter video_writer;
std::string video_filename = "/home/duzhong/dzacs/src/rknn_pt_light/videos/output.mp4";

void imageCallback(const sensor_msgs::ImageConstPtr &msg)
{
    try
    {
        ros_frame = cv_bridge::toCvShare(msg, "bgr8")->image.clone();
    }
    catch (cv_bridge::Exception &e)
    {
        ROS_ERROR("No image convert to : %s", e.what());
        return;
    }
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "capture_video_node");
    ros::NodeHandle nh;

    image_transport::ImageTransport it(nh);
    image_transport::Subscriber image_sub = it.subscribe("/usb_cam/image_raw", 1, imageCallback);

    int frames = 1;
    ros::Rate r(60); // 设置帧率为30FPS

    while (ros::ok())
    {
        r.sleep();
        ros::spinOnce();

        if (!ros_frame.empty())
        {
            cv::imshow("capture_video", ros_frame);

            char key = cv::waitKey(1);
            if (key == 's') // 按下's'开始录制
            {
                if (!is_recording)
                {
                    // 如果之前没有开始录制，则初始化VideoWriter
                    video_writer.open(video_filename, cv::VideoWriter::fourcc('M','J','P','G'), 30, ros_frame.size());
                    if (video_writer.isOpened())
                    {
                        ROS_INFO("开始录制视频到: %s", video_filename.c_str());
                        is_recording = true;
                    }
                    else
                    {
                        ROS_ERROR("无法创建视频文件");
                    }
                }
                else
                {
                    ROS_WARN("已经在录制中");
                }
            }
            else if (key == 'q') // 按下'q'停止录制
            {
                if (is_recording)
                {
                    video_writer.release();
                    ROS_INFO("视频录制已停止，文件已保存到: %s", video_filename.c_str());
                    is_recording = false;
                }
                else
                {
                    ROS_WARN("没有正在录制的视频");
                }
            }

            // 如果正在录制，则将当前帧写入视频
            if (is_recording && video_writer.isOpened())
            {
                video_writer << ros_frame;
            }
        }
        else
        {
            ROS_WARN("图像为空");
        }
    }

    // 如果程序退出时还在录制，则释放资源
    if (is_recording)
    {
        video_writer.release();
        ROS_INFO("视频录制已停止，文件已保存到: %s", video_filename.c_str());
    }

    cv::destroyAllWindows();
    return 0;
}