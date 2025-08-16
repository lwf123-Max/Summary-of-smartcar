#include <ros/ros.h>
// #include <std>
void execute()
{
    bool flag = 1; // 判断是否需要旋转
    bool has_board = false;
    int mid_id = 0;
    int left_id = 0;
    int right_id = 0;
    int times = 0; // 根据未识别次数判断是否需要再次识别
    // rotate(-0.23, 1.5);
    while (ros::ok())
    {
        ros::spinOnce();
        bool is_decet;
        motion_controller_->str2 = motion_controller_->str1;
        motion_controller_->deceter_client(motion_controller_->str2);
        ros::service::waitForService("deceter", ros::Duration(2.0));
        if (motion_controller_->str2 == "未检测到物体")
        {
            is_decet = false;
            times++;
            if (times > 1)
            {
                std::cout << "在路口未发现目标" << endl;
                is_detect_second = true;
                return;
            }
            if (flag)
            {
                rotate(-1.0, 1.5);
                std::cout << "旋转第" << times + 1 << "次" << endl;
            }
            continue;
        }
        double error = motion_controller_->srv_.response.d_x;
        std::cout << "相对于相机的角度差" << error << endl;
        if(navigation_controller_->is_rotate_alignment)
        {
            rotate(error, 1.0);
            motion_controller_->str2 = motion_controller_->str1;
            motion_controller_->deceter_client(motion_controller_->str2);
            ros::service::waitForService("deceter", ros::Duration(2.0));
            error = motion_controller_->srv_.response.d_x+0.07;
            std::cout << "对准后角度差" << error << endl;
        }
        int id = (M_PI+error) / sensor_manager_->laser_angle_increment;
        std::cout << "未转换前的id" << id << endl;
        double max_yawdiff = 0.08;
        double yaw_diff = 1;
        int max_times = 0;
        double min_yawdiff = 100;
        int min_yawdiff_id = 0;
        for (int i = 180; i < 540; i++)
        {
            double scan_angle = sensor_manager_->laser_angle_min + sensor_manager_->laser_angle_increment * i;
            double dx = sensor_manager_->laser_ranges[i] * cos(scan_angle-0.07)-0.25;
            double dy = sensor_manager_->laser_ranges[i] * sin(scan_angle-0.07);
            double yaw_view = atan2(dy, dx);
            yaw_diff = fabs(yaw_view - error);
            if (yaw_diff < min_yawdiff)
            {
                min_yawdiff = yaw_diff;
                min_yawdiff_id = i;
            }
        }
        id = min_yawdiff_id;
        motion_controller_->marker_publisher(sensor_manager_->getPosefromRange(sensor_manager_->laser, id));
        std::cout << "相对于雷达的角度差" << sensor_manager_->laser_angle_min + sensor_manager_->laser_angle_increment * id << endl;
        std::cout << "转换后的id" << id << endl;
        
        left_id = id;
        right_id = id;
        
        findSmoothRegion(sensor_manager_->laser.ranges, id,navigation_controller_->find_board_max_range_diff, left_id, right_id);
        std::cout << "left_id" << left_id << endl;
        std::cout << "right_id" << right_id << endl;
    }
}