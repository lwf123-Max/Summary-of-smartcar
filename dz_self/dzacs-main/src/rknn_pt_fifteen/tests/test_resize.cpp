#include <opencv2/opencv.hpp>

int main()
{
    // 创建一张640x480的示例图片（替换为你的图片路径）
    cv::Mat img = cv::imread("/home/duzhong/dzacs/src/rknn_pt_fifteen/tests/image_1.jpg");
    if (img.empty())
    {
        std::cerr << "Error: Could not load image." << std::endl;
        return -1;
    }

    // 确保原始尺寸是640x480
    if (img.cols != 640 || img.rows != 480)
    {
        cv::resize(img, img, cv::Size(640, 480));
    }

    // 计算3:2比例的目标尺寸（保持宽高比）
    int target_width = 420;          // 基于高度计算宽度 (3:2比例)
    int target_height = 280; // 高度计算 (480*2/3=320)

    // 缩放图片到目标尺寸
    cv::Mat resized_img;
    cv::resize(img, resized_img, cv::Size(target_width, target_height), 0, 0, cv::INTER_AREA);

    // 创建640x480的白色背景
    cv::Mat result = cv::Mat::zeros(cv::Size(640, 480), img.type());
    result = cv::Scalar(255, 255, 255); // 设置为白色

    // 计算居中位置
    int x_offset = (640 - target_width) / 2;  // 水平居中
    int y_offset = (480 - target_height) / 2; // 垂直居中

    // 将缩放后的图像复制到居中位置
    cv::Rect roi(x_offset, y_offset, target_width, target_height);
    resized_img.copyTo(result(roi));

    // 保存结果
    cv::imwrite("/home/duzhong/dzacs/src/rknn_pt_fifteen/tests/output.jpg", result);

    // 显示结果（可选）
    cv::imshow("Result", result);
    cv::waitKey(0);

    return 0;
}