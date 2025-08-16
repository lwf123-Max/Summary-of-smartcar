#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <visualization_msgs/Marker.h>

class TargetTracker {
public:
    TargetTracker() : tf_listener_(tf_buffer_) {
        // 初始化ROS节点
        ros::NodeHandle nh;
        
        // 订阅激光雷达数据
        lidar_sub_ = nh.subscribe("/scan", 1000, &TargetTracker::scanCallback, this);
        
        // 发布目标点位置
        target_pub_ = nh.advertise<geometry_msgs::PointStamped>("target_position", 10);
        
        // 发布可视化标记
        marker_pub_ = nh.advertise<visualization_msgs::Marker>("target_marker", 10);
        
        // 初始化目标角度偏差
        target_angle_ = 0.0;
    }
    
    // 设置目标角度偏差
    void setTargetAngle(double error) {
        target_angle_ = error;
    }
    
    // 激光雷达回调函数
    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& scan) {
        // 确保有有效的目标角度
        if (target_angle_ == 0.0) {
            ROS_WARN("No target angle set, skipping scan processing");
            return;
        }
        
        // 1. 获取变换关系
        geometry_msgs::TransformStamped base_to_camera, base_to_laser;
        
        try {
            // 获取当前时间的变换
            ros::Time now = ros::Time::now();
            
            // 获取base_link到camera_link的变换
            base_to_camera = tf_buffer_.lookupTransform(
                "base_link", "camera_link", now, ros::Duration(1.0));
            
            // 获取base_link到laser的变换
            base_to_laser = tf_buffer_.lookupTransform(
                "base_link", scan->header.frame_id, now, ros::Duration(1.0));
        } 
        catch (tf2::TransformException &ex) {
            ROS_WARN("TF lookup failed: %s", ex.what());
            return;
        }
        
        // 2. 处理雷达点云
        double best_match_distance = 999.0; // 初始化为大值
        geometry_msgs::PointStamped best_point_base;
        bool found_target = false;
        
        for (size_t i = 0; i < scan->ranges.size(); ++i) {
            // 跳过无效点
            if (!std::isfinite(scan->ranges[i]) || scan->ranges[i] < scan->range_min || scan->ranges[i] > scan->range_max) {
                continue;
            }
            
            // 计算当前点的角度（雷达坐标系）
            double angle = scan->angle_min + i * scan->angle_increment;
            
            // 创建点（雷达坐标系）
            geometry_msgs::PointStamped point_laser;
            point_laser.header = scan->header;
            point_laser.point.x = scan->ranges[i] * cos(angle);
            point_laser.point.y = scan->ranges[i] * sin(angle);
            point_laser.point.z = 0.0; // 2D激光雷达
            
            // 转换到base_link坐标系
            geometry_msgs::PointStamped point_base;
            try {
                tf_buffer_.transform(point_laser, point_base, "base_link");
            } 
            catch (tf2::TransformException &ex) {
                ROS_WARN("Point transform to base_link failed: %s", ex.what());
                continue;
            }
            
            // 转换到camera_link坐标系
            geometry_msgs::PointStamped point_camera;
            try {
                tf_buffer_.transform(point_base, point_camera, "camera_link");
            } 
            catch (tf2::TransformException &ex) {
                ROS_WARN("Point transform to camera_link failed: %s", ex.what());
                continue;
            }
            
            // 计算点在相机坐标系中的角度
            double point_angle = atan2(point_camera.point.y, point_camera.point.x);
            
            // 计算角度差
            double angle_diff = fabs(point_angle - target_angle_);
            
            // 寻找最接近目标角度的点
            if (angle_diff < best_match_distance) {
                best_match_distance = angle_diff;
                best_point_base = point_base;
                found_target = true;
            }
        }
        
        // 3. 发布结果
        if (found_target) {
            ROS_INFO("Target found! Distance: %.2f m, Angle diff: %.4f rad", 
                    sqrt(pow(best_point_base.point.x, 2) + pow(best_point_base.point.y, 2)),
                    best_match_distance);
            
            // 发布目标点位置
            best_point_base.header.stamp = ros::Time::now();
            target_pub_.publish(best_point_base);
            
            // 发布可视化标记
            publishMarker(best_point_base);
        } else {
            ROS_WARN("No matching point found for target angle: %.4f rad", target_angle_);
        }
    }
    
    // 发布可视化标记
    void publishMarker(const geometry_msgs::PointStamped& point) {
        visualization_msgs::Marker marker;
        marker.header = point.header;
        marker.ns = "target";
        marker.id = 0;
        marker.type = visualization_msgs::Marker::SPHERE;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose.position = point.point;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = marker.scale.y = marker.scale.z = 0.1; // 10cm球体
        marker.color.r = 1.0;
        marker.color.g = 0.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0; // 红色不透明
        marker.lifetime = ros::Duration(0.1); // 显示100ms
        
        marker_pub_.publish(marker);
    }
    
private:
    ros::Subscriber lidar_sub_;
    ros::Publisher target_pub_;
    ros::Publisher marker_pub_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    double target_angle_;
};

// 假设从服务中获取目标角度
double getTargetAngleFromService() {
    // 这里应该是你从motion_controller服务获取角度偏差的代码
    // 返回一个double值，单位是弧度
    return 0.12; // 示例值
}
/*
我现在要通过/scan话题获取目标的2d点云数据，比如有500个点，现在500个点是雷达坐标系上的点（base_link->laser的tf静态坐标变换数据已知，
base_link->camera_link的tf动态坐标变换也已经用广播器发布），通过动态坐标变换将laser坐标系的点转到camera_link上，对500个点进行遍历，
找到与“目标物体相对于相机中心的角度偏差（弧度）”一致（偏差最小）的那个点，这个点就是我们要的目标点，
然后再通过动态坐标变换，将点转回base_link坐标系上，此时我们就可以实时获取到目标点（敌人）的坐标系。
注：1.目标物体相对于相机中心的角度偏差（弧度），即：double error = motion_controller_->srv_.response.d_x;
2.订阅scan话题：ros::Subscriber lidar_cloud_sub = n.subscribe<sensor_msgs::LaserScan>("/scan", 1000, scanCallback);
*/
int main(int argc, char** argv) {
    ros::init(argc, argv, "target_tracker");
    
    TargetTracker tracker;
    ros::Rate rate(10); // 10Hz
    
    while (ros::ok()) {
        // 从服务获取目标角度（在你的实际情况中可能由回调触发）
        double error = getTargetAngleFromService();
        
        // 设置目标角度
        tracker.setTargetAngle(error);
        
        // 处理ROS回调
        ros::spinOnce();
        rate.sleep();
    }
    
    return 0;
}