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
    ros::init(argc, argv, "capture_pic_node");
    ros::NodeHandle nh;

    image_transport::ImageTransport it(nh);
    image_transport::Subscriber image_sub = it.subscribe("/usb_cam/image_raw", 1, imageCallback);

    bool draw = true;

    int frames = 1;
    ros::Rate r(120);
    while (ros::ok())
    {
        r.sleep();
        ros::spinOnce();
        if (!ros_frame.empty())
        {
            if (draw)
            {
                cv::imshow("capture_pic", ros_frame);
            }
            char key = cv::waitKey(1);
            if (key == 's')
            {
                std::string filename = std::string("/home/duzhong/dzacs/src/rknn_pt_light/pictures/") + std::string("image_") + std::to_string(frames) + ".jpg";
                bool res = cv::imwrite(filename, ros_frame);
                if(res)
                {
                    std::cout << "图片已保存为: " << filename << std::endl;
                    frames++;
                }
                else
                {
                    std::cout<<"保存失败"<<std::endl;
                }
            }
        }
        else
        {
            std::cout << "图像为空" << std::endl;
        }
    }

    cv::destroyAllWindows();
    return 0;
}
