
#include "dzactuator.h"
#include "Quaternion_Solution.h"

#include <algorithm>
#include <tf2/convert.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

sensor_msgs::Imu Mpu6050;

turn_on_robot::turn_on_robot()
    : Power_voltage(0), linear_Speed(0), ThetaSpeed(0), ticksPerMeter(0), ticksPer2PI(0), leftDistance(0), rightDistance(0), calibrate_lineSpeed(0)
{
    // 清空数据
    memset(&Robot_Pos, 0, sizeof(Robot_Pos));
    memset(&Robot_Vel, 0, sizeof(Robot_Vel));
    memset(&Receive_Data, 0, sizeof(Receive_Data));
    memset(&Send_Data, 0, sizeof(Send_Data));
    memset(&Mpu6050_Data, 0, sizeof(Mpu6050_Data));
    memset(&moveBaseControl, 0, sizeof(sMartcarControl));
    moveBaseControl.Position_0 = 2047;
    moveBaseControl.Position_1 = 2047;
    moveBaseControl.Speed_0 = 200;
    moveBaseControl.Speed_1 = 200;
    moveBaseControl.Time_0 = 0;
    moveBaseControl.Time_1 = 0;
    moveBaseControl.VoiceSwitch = 0;

    ros::NodeHandle private_nh("~"); // 创建节点句柄
    // private_nh.param()入口参数分别对应：参数服务器上的名称  参数变量名  初始值
    private_nh.param<std::string>("serial_port_name", serial_port_name, "/dev/ttyACM0"); // 固定串口号
    private_nh.param<int>("serial_baud_rate", serial_baud_rate, 115200);                 // 和下位机通信波特率115200
    private_nh.param<std::string>("odom_frame_id", odom_frame_id, "odom");               // 里程计话题对应父TF坐标
    private_nh.param<std::string>("robot_frame_id", robot_frame_id, "base_link");        // 里程计话题对应子TF坐标
    private_nh.param<std::string>("gyro_frame_id", gyro_frame_id, "imu_link");           // IMU话题对应TF坐标
    private_nh.param("calibrate_lineSpeed", calibrate_lineSpeed, calibrate_lineSpeed);
    private_nh.param("ticksPerMeter", ticksPerMeter, ticksPerMeter);
    private_nh.param("ticksPer2PI", ticksPer2PI, ticksPer2PI);

    voltage_publisher = n.advertise<std_msgs::Float32>("/PowerVoltage", 10);        // 创建电池电压话题发布者
    odom_publisher = n.advertise<nav_msgs::Odometry>("/odom", 50);                  // 创建里程计话题发布者
    imu_publisher = n.advertise<sensor_msgs::Imu>("/raw", 20);                      // 创建IMU话题发布者
    pub_diff = n.advertise<sensor_msgs::Imu>("/imu_data", 20);                      // 对比上面的imu_publisher,这是一个经过滤波后的imu数据
    pub_LaserShot_Command = n.advertise<std_msgs::UInt8>("/LaserShot_Command", 10); // 创建Lidar在线标志位
    voice_pub = n.advertise<std_msgs::UInt8>("/voice_switch", 10);
    // 速度控制命令订阅回调函数设置
    sub_cmd_vel = n.subscribe("/cmd_vel", 1, &turn_on_robot::callback_cmd_vel_angle, this);          // 速度控制回调
    sub_moter_control = n.subscribe("/ptz_control", 1, &turn_on_robot::callback_ptz_control, this);  // 云台控制回调
    sub_voice_switch = n.subscribe("/voice_switch", 1, &turn_on_robot::callback_voice_switch, this); // 语音播报回调
    pub_curYuntaiPose = n.advertise<geometry_msgs::Twist>("/ptz_pose", 10);

    imu_buff.clear();
    imu_state.clear();

    imu_flag = 0;
    g0 = 9.8;
    num_imu = 40;

    ROS_INFO_STREAM("Data ready"); // 提示信息

    std::cout << FYEL("Copyright©2016-2020 dzactuator. All rights reserved ") << std::endl;
    std::cout << FYEL("*****dzactuator:parameters*******************") << std::endl;
    std::cout << FGRN("serial_port_name:") << serial_port_name << std::endl;
    std::cout << FGRN("serial_baud_rate:") << serial_baud_rate << std::endl;
    std::cout << FGRN("calibrate_lineSpeed:") << calibrate_lineSpeed << std::endl;
    std::cout << FGRN("ticksPerMeter:") << ticksPerMeter << std::endl;
    std::cout << FGRN("ticksPer2PI:") << ticksPer2PI << std::endl;
    std::cout << FGRN("gyro_frame_id:") << gyro_frame_id << std::endl;
    std::cout << FYEL("*****dzactuator:parameters end***************") << std::endl;

    // 如果开启串口失败，打印错误信息
    try
    {
        // 尝试初始化与开启串口
        Stm32_Serial.setPort(serial_port_name);                     // 选择要开启的串口号
        Stm32_Serial.setBaudrate(serial_baud_rate);                 // 设置波特率
        serial::Timeout _time = serial::Timeout::simpleTimeout(30); // 超时等待
        Stm32_Serial.setTimeout(_time);
        Stm32_Serial.open(); // 开启串口
    }
    catch (serial::IOException& e)
    {
        ROS_ERROR_STREAM("dzactuator can not open serial port,Please check the serial port cable! "); // 如果开启串口失败，打印错误信息
    }
    if (Stm32_Serial.isOpen())
    {
        ROS_INFO_STREAM("dzactuator serial port opened"); // 串口开启成功提示
    }
}

turn_on_robot::~turn_on_robot()
{
    unsigned char buf[23] = {0};
    buf[0] = 0xa5; // hdr1
    buf[1] = 0x5a; // hdr2
    buf[2] = 20;   // len - 数据长度 22 - 3 = 19字节
    // 角度 TargetAngle 转换成整形后放入 buf[3] 和 buf[4]
    int16_t angle = static_cast<int16_t>(moveBaseControl.TargetAngle * 10); // 假设角度以0.1度为单位
    buf[3] = (angle >> 8) & 0xFF;                                           // 高字节
    buf[4] = angle & 0xFF;                                                  // 低字节
    // 速度符号 SpeedDirection 放入 buf[5],这里设置成0x00
    buf[5] = 0x00;
    // printf("moveBaseControl.TargetSpeed = %d\n",moveBaseControl.TargetSpeed);
    // 目标速度 TargetSpeed 放入 buf[6]（占1字节）
    buf[6] = 0x00;
    // 备用
    buf[7] = 0x00;
    // 云台电机0位置 Position_O 放入 buf[8] 和 buf[9]
    // buf是1个字节，moveBaseControl.Position_0是两个字节，使用了小端模式，
    // buf[8] = 0x00 buf[9] = 0x00
    // 假设moveBaseControl.Position_0是0x03E8，那么buf[8]是0x03，buf[9]是0xE8
    buf[8] = (moveBaseControl.Position_0 >> 8) & 0xFF; // 高字节
    buf[9] = moveBaseControl.Position_0 & 0xFF;        // 低字节
    // 云台电机1位置 Position_1 放入 buf[10] 和 buf[11]
    buf[10] = (moveBaseControl.Position_1 >> 8) & 0xFF; // 高字节
    buf[11] = moveBaseControl.Position_1 & 0xFF;        // 低字节
    // 云台电机0速度 Speed_0 放入 buf[12] 和 buf[13]
    buf[12] = (moveBaseControl.Speed_0 >> 8) & 0xFF; // 高字节
    buf[13] = moveBaseControl.Speed_0 & 0xFF;        // 低字节
    // 云台电机1速度 Speed_1 放入 buf[14] 和 buf[15]
    buf[14] = (moveBaseControl.Speed_1 >> 8) & 0xFF; // 高字节
    buf[15] = moveBaseControl.Speed_1 & 0xFF;        // 低字节
    // 云台电机0时间 Time_0 放入 buf[16]
    buf[16] = static_cast<unsigned char>(moveBaseControl.Time_0);
    // 云台电机1时间 Time_1 放入 buf[17]
    buf[17] = static_cast<unsigned char>(moveBaseControl.Time_1);
    // 功能模式
    buf[18] = static_cast<unsigned char>(moveBaseControl.Fun);
    // 使用ID
    buf[19] = static_cast<unsigned char>(moveBaseControl.Orin_ID);
    // 重置ID
    buf[20] = static_cast<unsigned char>(moveBaseControl.Set_ID_Num);

    // 预留位 Reservel
    buf[21] = static_cast<unsigned char>(moveBaseControl.VoiceSwitch);
    // 校验和
    unsigned char sum = 0;
    for (int i = 2; i < 22; ++i) // 从 buf[2] 到 buf[18] 计算校验和
        sum += buf[i];
    buf[22] = sum;
    try
    {
        Stm32_Serial.write(buf, 23); // 向串口发数据
    }
    catch (serial::IOException& e)
    {
        ROS_INFO("Unable to send data through serial port"); // 如果发送数据失败,打印错误信息
    }
    Stm32_Serial.close();      // 关闭串口
    ROS_INFO("Shutting down"); // 提示信息
}

// 循环RUN()函数
void turn_on_robot::Control()
{
    Robot_Pos.X = 0;
    Robot_Pos.Y = 0;
    Robot_Pos.Z = 0;
    ros::Time current_time, last_time;
    last_time = ros::Time::now();
    ros::Rate rate(30);
    while (ros::ok())
    {
        ros::spinOnce();           // 循环等待回调函数
        if (Get_Sensor_Data_New()) // 通过串口读取并校验下位机发送过来的数据，然后数据转换为国际单位
        {
            // 这一段是根据车轮编码值计算里程计数据x,y,yaw
            leftDistance += Robot_Vel.Left;
            rightDistance += Robot_Vel.Right;
            // 计算左右轮的速度
            double leftSpeed = Robot_Vel.Left / ticksPerMeter;
            double rightSpeed = Robot_Vel.Right / ticksPerMeter;

            linear_Speed = (leftSpeed + rightSpeed) / 2.0;

            ThetaSpeed = (Robot_Vel.Right - Robot_Vel.Left) * (2 * M_PI) / ticksPer2PI; // 使用打死情况下的编码器值计算角度变化

            if (linear_Speed != 0)
            {
                montion_flag = true;

                Robot_Pos.Z += ThetaSpeed; // 绕Z轴的角位移yaw，单位：rad
                Robot_Pos.Z = normalizeAngle(Robot_Pos.Z);
                Robot_Pos.X += linear_Speed * cos(Robot_Pos.Z); // 计算X方向的位移，单位：m
                Robot_Pos.Y += linear_Speed * sin(Robot_Pos.Z);
            }
            Publish_Odom(); // 发布里程计话题

            if (calibrate_lineSpeed == 1)
            {
                printf("left=%.2f,right = %.2f,x=%.2f,y=%.2f,th=%.2f,linear_Speed=%f,leftDistance = %.2f,rightDistance = %.2f,Power_voltage = %.2f\n",
                    Robot_Vel.Left, Robot_Vel.Right, Robot_Pos.X, Robot_Pos.Y, Robot_Pos.Z, linear_Speed, leftDistance, rightDistance, Power_voltage);
            }
            // 通过IMU绕三轴角速度与三轴加速度计算三轴姿态
            // ============================================================================
            Quaternion_Solution(Mpu6050.angular_velocity.x, Mpu6050.angular_velocity.y, Mpu6050.angular_velocity.z, Mpu6050.linear_acceleration.x,
                Mpu6050.linear_acceleration.y, Mpu6050.linear_acceleration.z);

            Publish_ImuSensor();    // 发布IMU话题
            Publish_Voltage();      // 发布电源电压话题
            sendCarInfoKernel();    // 向STM32发送控制指令
            Publish_CurYuntaiPos(); // 发布云台当前位姿(x,y)
            PublishTF_base_link2camera();
            rate.sleep();
        }
    }
}

void turn_on_robot::PublishTF_base_link2camera()
{
    // 云台位置计算成角度
    // x : Position_1, y : Position_0
    double x_angle = ((2047 - curYuntai_feedback_data.Position_1) / 512.0) * (M_PI / 4);
    // int y_angle = ((2047 - curYuntai_feedback_data.Position_0) / 512) * (M_PI / 4);
    // std::cout << "curYuntai_feedback_data.Position_1: " << curYuntai_feedback_data.Position_1 << " " << "curYuntai_feedback_data.Position_0: " <<
    // curYuntai_feedback_data.Position_0 << std::endl; 发布静态坐标变换 base_link -> camera_link
    //=========================================
    // 创建坐标系信息
    geometry_msgs::TransformStamped ts;
    //----设置头信息
    ts.header.seq = 100;
    ts.header.stamp = ros::Time::now();
    ts.header.frame_id = "base_link";
    //----设置子级坐标系
    ts.child_frame_id = "camera_joint";
    //----设置子级相对于父级的偏移量
    ts.transform.translation.x = 0.073;
    ts.transform.translation.y = 0.0;
    ts.transform.translation.z = 0.193;
    //----设置四元数:将 欧拉角数据转换成四元数
    tf2::Quaternion qtn;
    qtn.setRPY(0, 0, x_angle);
    ts.transform.rotation.x = qtn.getX();
    ts.transform.rotation.y = qtn.getY();
    ts.transform.rotation.z = qtn.getZ();
    ts.transform.rotation.w = qtn.getW();
    // ==========================================
    // camera_link -> camera
    // 创建坐标系信息
    geometry_msgs::TransformStamped ts2;
    //----设置头信息
    ts2.header.seq = 100;
    ts2.header.stamp = ros::Time::now();
    ts2.header.frame_id = "camera_joint";
    //----设置子级坐标系
    ts2.child_frame_id = "camera_link";
    //----设置子级相对于父级的偏移量
    ts2.transform.translation.x = 0.074;
    ts2.transform.translation.y = 0.0;
    ts2.transform.translation.z = 0.0;
    //----设置四元数:将 欧拉角数据转换成四元数
    tf2::Quaternion qtn2;
    qtn2.setRPY(0, 0, 0);
    ts2.transform.rotation.x = qtn2.getX();
    ts2.transform.rotation.y = qtn2.getY();
    ts2.transform.rotation.z = qtn2.getZ();
    ts2.transform.rotation.w = qtn2.getW();

    // 广播器发布坐标系信息
    broadcaster.sendTransform(ts);
    broadcaster.sendTransform(ts2);
}

void turn_on_robot::Publish_CurYuntaiPos()
{
    geometry_msgs::Twist msg;
    msg.linear.x = curYuntai_feedback_data.Position_1;
    msg.linear.y = curYuntai_feedback_data.Position_0;
    msg.angular.x = curYuntai_feedback_data.Speed_1;
    msg.angular.y = curYuntai_feedback_data.Speed_0;
    pub_curYuntaiPose.publish(msg);
}
void turn_on_robot::Cal_state_error()
{
    int size = imu_state.size();

    if (size < num_imu)
    {
        printf("wait imu data !\n");

        return;
    }
    else
    {
        printf("start caculate state error!");

        double ax, ay, az, gx, gy, gz;

        ax = 0;
        ay = 0;
        az = 0;
        gx = 0;
        gy = 0;
        gz = 0;

        for (int i = 5; i < size; i++)
        {
            ax += imu_state[i].linear_acceleration.x;
            ay += imu_state[i].linear_acceleration.y;
            az += imu_state[i].linear_acceleration.z;

            gx += imu_state[i].angular_velocity.x;
            gy += imu_state[i].angular_velocity.y;
            gz += imu_state[i].angular_velocity.z;
        }

        err_ax = ax / (size - 5);
        err_ay = ay / (size - 5);
        err_az = az / (size - 5) - g0;

        err_gx = gx / (size - 5);
        err_gy = gy / (size - 5);
        err_gz = gz / (size - 5);

        imu_flag = 1;
        imu_state.clear();
        std::cout << " imu init sucess ! " << std::endl;
    }
}

void turn_on_robot::Average_filtering()
{
    sensor_msgs::Imu average_imu;
    average_imu.header.stamp = ros::Time::now();
    average_imu.header.frame_id = gyro_frame_id;
    int size = imu_buff.size();

    double ax, ay, az, gx, gy, gz;
    ax = 0;
    ay = 0;
    az = 0;
    gx = 0;
    gy = 0;
    gz = 0;

    while (imu_buff.size() > 3)
    {
        imu_buff.pop_front();
    }

    for (int i = 0; i < size; i++)
    {
        ax += imu_buff[i].linear_acceleration.x;
        ay += imu_buff[i].linear_acceleration.y;
        az += imu_buff[i].linear_acceleration.z;

        gx += imu_buff[i].angular_velocity.x;
        gy += imu_buff[i].angular_velocity.y;
        gz += imu_buff[i].angular_velocity.z;
    }

    ax = ax / size;
    ay = ay / size;
    az = az / size;

    gx = gx / size;
    gy = gy / size;
    gz = gz / size;

    average_imu.angular_velocity.x = gx - err_gx;
    average_imu.angular_velocity.y = gy - err_gy;
    average_imu.angular_velocity.z = gz - err_gz;

    average_imu.linear_acceleration.x = ax - err_ax;
    average_imu.linear_acceleration.y = ay - err_ay;
    average_imu.linear_acceleration.z = az - err_az;

    if (montion_flag)
    {
        average_imu.orientation_covariance[0] = 1e6; // 三轴姿态协方差矩阵
        average_imu.orientation_covariance[4] = 1e6;
        average_imu.orientation_covariance[8] = 1e-6;

        average_imu.angular_velocity_covariance[0] = 1e6; // 三轴角速度协方差矩阵
        average_imu.angular_velocity_covariance[4] = 1e6;
        average_imu.angular_velocity_covariance[8] = 1e-6;

        Quaternion_Solution(average_imu.angular_velocity.x, average_imu.angular_velocity.y, average_imu.angular_velocity.z,
            average_imu.linear_acceleration.x, average_imu.linear_acceleration.y, average_imu.linear_acceleration.z);
    }
    else
    {
        average_imu.orientation_covariance[0] = 1e6; // 三轴姿态协方差矩阵
        average_imu.orientation_covariance[4] = 1e6;
        average_imu.orientation_covariance[8] = 1e6;

        average_imu.angular_velocity_covariance[0] = 1e6; // 三轴角速度协方差矩阵
        average_imu.angular_velocity_covariance[4] = 1e6;
        average_imu.angular_velocity_covariance[8] = 1e6;
    }
    montion_flag = false;

    average_imu.orientation = tf::createQuaternionMsgFromYaw(Robot_Pos.Z);

    average_imu.linear_acceleration.z = az - err_az;

    pub_diff.publish(average_imu);
}

/**
 * @description: The function normalizes angle values.
 * @param {double} angle
 * @return {double}  angle
 * @author: Senerity
 */
double turn_on_robot::normalizeAngle(double angle)
{
    while (angle > M_PI)
    {
        angle -= 2.0 * M_PI;
    }
    while (angle < -M_PI)
    {
        angle += 2.0 * M_PI;
    }
    return angle;
}

/**************************************
Date: January 28, 2021
Function: Data conversion function
功能: 数据转换函数
***************************************/
short turn_on_robot::IMU_Trans(uint8_t Data_High, uint8_t Data_Low)
{
    short transition_16;
    transition_16 = 0;
    transition_16 |= Data_High << 8;
    transition_16 |= Data_Low;
    return transition_16;
}

float turn_on_robot::Odom_Trans(uint8_t Data_High, uint8_t Data_Low)
{
    float data_return;
    short transition_16;
    transition_16 = 0;
    transition_16 |= Data_High << 8; // 获取数据的高8位
    transition_16 |= Data_Low;       // 获取数据的低8位
    data_return = transition_16;     //(transition_16 / 1000)+(transition_16 % 1000)*0.001;
    // 速度单位从mm/s转换为m/s
    return data_return;
}

void turn_on_robot::callback_cmd_vel_angle(const geometry_msgs::Twist::ConstPtr& msg)
{
    float v = msg->linear.x;
    float w = msg->angular.z;

    moveBaseControl.TargetSpeed = abs(std::clamp(v * 23 / 0.33, -255.0, 255.0));
    if (!v == 0)
    {
        moveBaseControl.TargetAngle = round(atan(CARL * w / v) * 57.3);
    }
    else
    {
        moveBaseControl.TargetAngle = 0;
    }
    moveBaseControl.TargetAngle += 60;

    // std::cout << " msg->linear.x = " << moveBaseControl.TargetSpeed << " msg->angular.z =  " <<  moveBaseControl.TargetAngle <<std::endl;

    // printf("linear X = %.2f,gngularZ = %.2f,%d,angle = %d\n",msg->linear.x,msg->angular.z,
    // abs(moveBaseControl.TargetSpeed),abs(moveBaseControl.TargetAngle));
    if (moveBaseControl.TargetAngle < 20)
    {
        moveBaseControl.TargetAngle = 20;
    }
    if (moveBaseControl.TargetAngle > 100)
    {
        moveBaseControl.TargetAngle = 100;
    }
    // linear speed
    if (msg->linear.x > 0)
        moveBaseControl.SpeedDirection = 0x00;
    else if (msg->linear.x < 0)
        moveBaseControl.SpeedDirection = 0x01;
    else if (msg->linear.x == 0)
        moveBaseControl.SpeedDirection = 0x00;
    // // angle
    // if (moveBaseControl.TargetAngle > 0)
    //   moveBaseControl.TargetShiftPosition = 0x20; // turn left
    // else if (moveBaseControl.TargetAngle < 0)
    //   moveBaseControl.TargetShiftPosition = 0x10; // turn right
    // else if (moveBaseControl.TargetAngle == 0)
    //   moveBaseControl.TargetShiftPosition = 0x00; // turn left
}

void turn_on_robot::callback_voice_switch(const std_msgs::UInt8::ConstPtr& msg)
{
    moveBaseControl.VoiceSwitch = static_cast<int>(msg->data);
    // std::cout << "moveBaseControl.VoiceSwitch = " << moveBaseControl.VoiceSwitch << std::endl;
}

void turn_on_robot::callback_ptz_control(const geometry_msgs::Twist::ConstPtr& msg)
{
    moveBaseControl.Position_1 = msg->linear.x;

    moveBaseControl.Position_0 = msg->linear.y;
    
    if (msg->angular.y > 0)
    {
        moveBaseControl.Speed_0 = msg->angular.y;
    }
    else
    {
        moveBaseControl.Speed_0 = 1000;
    }

    if (msg->angular.x > 0)
    {
        moveBaseControl.Speed_1 = msg->angular.x;
    }
    else
    {
        moveBaseControl.Speed_1 = 1000;
    }

    moveBaseControl.Time_0 = 0;
    moveBaseControl.Time_1 = 0;
    moveBaseControl.Fun = msg->linear.z;
    moveBaseControl.Orin_ID = 1;
    moveBaseControl.Set_ID_Num = 1;
}

void turn_on_robot::sendCarInfoKernel()
{
    unsigned char buf[23] = {0};
    buf[0] = 0xa5; // hdr1
    buf[1] = 0x5a; // hdr2
    buf[2] = 20;   // len - 数据长度 22 - 3 = 19字节
    // 角度 TargetAngle 转换成整形后放入 buf[3] 和 buf[4]
    int16_t angle = static_cast<int16_t>(moveBaseControl.TargetAngle * 10); // 假设角度以0.1度为单位
    buf[3] = (angle >> 8) & 0xFF;                                           // 高字节
    buf[4] = angle & 0xFF;                                                  // 低字节
    // 速度符号 SpeedDirection 放入 buf[5]
    buf[5] = static_cast<unsigned char>(moveBaseControl.SpeedDirection);
    // printf("moveBaseControl.TargetSpeed = %d\n",moveBaseControl.TargetSpeed);
    // 目标速度 TargetSpeed 放入 buf[6]（占1字节）
    buf[6] = static_cast<unsigned char>(moveBaseControl.TargetSpeed);

    // 备用
    buf[7] = 0x01;
    // 云台电机0位置 Position_O 放入 buf[8] 和 buf[9]
    buf[8] = (moveBaseControl.Position_0 >> 8) & 0xFF; // 高字节
    buf[9] = moveBaseControl.Position_0 & 0xFF;        // 低字节
    // 云台电机1位置 Position_1 放入 buf[10] 和 buf[11]
    buf[10] = (moveBaseControl.Position_1 >> 8) & 0xFF; // 高字节
    buf[11] = moveBaseControl.Position_1 & 0xFF;        // 低字节
    // 云台电机0速度 Speed_0 放入 buf[12] 和 buf[13]
    buf[12] = (moveBaseControl.Speed_0 >> 8) & 0xFF; // 高字节
    buf[13] = moveBaseControl.Speed_0 & 0xFF;        // 低字节
    // 云台电机1速度 Speed_1 放入 buf[14] 和 buf[15]
    buf[14] = (moveBaseControl.Speed_1 >> 8) & 0xFF; // 高字节
    buf[15] = moveBaseControl.Speed_1 & 0xFF;        // 低字节
    // 云台电机0时间 Time_0 放入 buf[16]
    buf[16] = static_cast<unsigned char>(moveBaseControl.Time_0);
    // 云台电机1时间 Time_1 放入 buf[17]
    buf[17] = static_cast<unsigned char>(moveBaseControl.Time_1);
    // 功能模式
    buf[18] = static_cast<unsigned char>(moveBaseControl.Fun);
    // 使用ID
    buf[19] = static_cast<unsigned char>(moveBaseControl.Orin_ID);
    // 重置ID
    buf[20] = static_cast<unsigned char>(moveBaseControl.Set_ID_Num);
    // std::cout << " moveBaseControl.Position_0  =" << moveBaseControl.Position_0 << " moveBaseControl.Position_1 = " << moveBaseControl.Position_1
    // << std::endl;

    // 预留位 Reservel
    buf[21] = static_cast<unsigned char>(moveBaseControl.VoiceSwitch);
    // 校验和
    unsigned char sum = 0;
    for (int i = 2; i < 22; ++i) // 从 buf[2] 到 buf[18] 计算校验和
        sum += buf[i];
    buf[22] = sum;

    // for (int j = 0; j < 24; j++)
    // {
    //   printf("buf[%d] = %d ,", j, buf[j]);
    // }
    // printf("\n");
    // 通过串口发送数据
    try
    {
        Stm32_Serial.write(buf, 23); // 发送22字节的数据
    }
    catch (serial::IOException& e)
    {
        ROS_ERROR_STREAM("Unable to send data through serial port"); // 如果发送数据失败，打印错误信息
    }
}

/**************************************
Date: January 28, 2021
Function: Publish the IMU data topic
功能: 发布IMU数据话题
***************************************/
void turn_on_robot::Publish_ImuSensor()
{
    // auto Imu_Data_Pub = std::make_unique<sensor_msgs::Imu>();

    sensor_msgs::Imu Imu_Data_Pub; // 实例化IMU话题数据
    Imu_Data_Pub.header.stamp = ros::Time::now();
    Imu_Data_Pub.header.frame_id = gyro_frame_id;       // IMU对应TF坐标，使用robot_pose_ekf功能包需要设置此项
    Imu_Data_Pub.orientation.x = Mpu6050.orientation.x; // 四元数表达三轴姿态
    Imu_Data_Pub.orientation.y = Mpu6050.orientation.y;
    Imu_Data_Pub.orientation.z = Mpu6050.orientation.z;
    Imu_Data_Pub.orientation.w = Mpu6050.orientation.w;

    Imu_Data_Pub.angular_velocity.x = Mpu6050.angular_velocity.x; // 三轴角速度
    Imu_Data_Pub.angular_velocity.y = Mpu6050.angular_velocity.y;
    Imu_Data_Pub.angular_velocity.z = Mpu6050.angular_velocity.z;

    Imu_Data_Pub.linear_acceleration.x = Mpu6050.linear_acceleration.x; // 三轴线性加速度
    Imu_Data_Pub.linear_acceleration.y = Mpu6050.linear_acceleration.y;
    Imu_Data_Pub.linear_acceleration.z = Mpu6050.linear_acceleration.z;

    if (montion_flag)
    {
        Imu_Data_Pub.orientation_covariance[0] = 1e6; // 三轴姿态协方差矩阵
        Imu_Data_Pub.orientation_covariance[4] = 1e6;
        Imu_Data_Pub.orientation_covariance[8] = 1e-6;

        Imu_Data_Pub.linear_acceleration_covariance[0] = 1e-6; // 三轴姿态协方差矩阵
        Imu_Data_Pub.linear_acceleration_covariance[4] = 1e-6;
        Imu_Data_Pub.linear_acceleration_covariance[8] = 1e6;

        Imu_Data_Pub.angular_velocity_covariance[0] = 1e6; // 三轴角速度协方差矩阵
        Imu_Data_Pub.angular_velocity_covariance[4] = 1e6;
        Imu_Data_Pub.angular_velocity_covariance[8] = 1e-6;
    }
    else
    {
        Imu_Data_Pub.orientation_covariance[0] = 1e6; // 三轴姿态协方差矩阵
        Imu_Data_Pub.orientation_covariance[4] = 1e6;
        Imu_Data_Pub.orientation_covariance[8] = 1e6;

        Imu_Data_Pub.angular_velocity_covariance[0] = 1e6; // 三轴角速度协方差矩阵
        Imu_Data_Pub.angular_velocity_covariance[4] = 1e6;
        Imu_Data_Pub.angular_velocity_covariance[8] = 1e6;
        Imu_Data_Pub.linear_acceleration_covariance[0] = 1e6; // 三轴姿态协方差矩阵
        Imu_Data_Pub.linear_acceleration_covariance[4] = 1e6;
        Imu_Data_Pub.linear_acceleration_covariance[8] = 1e6;
    }

    imu_publisher.publish(Imu_Data_Pub); // 发布IMU原始数据

    if (imu_flag == 1)
    {
        imu_buff.push_back(Imu_Data_Pub);
        Average_filtering();
    }
    else
    {
        imu_state.push_back(Imu_Data_Pub);
        Cal_state_error();
    }
}

/**************************************
Date: January 28, 2021
Function: Publish the odometer topic, Contains position, attitude, triaxial velocity, angular velocity about triaxial, TF parent-child coordinates,
and covariance matrix 功能: 发布里程计话题，包含位置、姿态、三轴速度、绕三轴角速度、TF父子坐标、协方差矩阵
***************************************/
void turn_on_robot::Publish_Odom()
{
    // 把Z轴转角转换为四元数进行表达
    // geometry_msgs::Quaternion odom_quat = tf::createQuaternionMsgFromYaw(Robot_Pos.Z);

    if ((Robot_Pos.X == NAN) || (Robot_Pos.Y == NAN) || (Robot_Pos.Z == NAN))
    {
        printf("data no effect!\n");
        return;
    }

    geometry_msgs::Quaternion odom_quat = tf::createQuaternionMsgFromYaw(Robot_Pos.Z);

    nav_msgs::Odometry odom; // 实例化里程计话题数据
    odom.header.stamp = ros::Time::now();
    odom.header.frame_id = odom_frame_id;    // 里程计TF父坐标
    odom.pose.pose.position.x = Robot_Pos.X; // 位置
    odom.pose.pose.position.y = Robot_Pos.Y;
    odom.pose.pose.position.z = 0.2;        // ???
    odom.pose.pose.orientation = odom_quat; // 姿态，通过Z轴转角转换的四元数

    odom.child_frame_id = robot_frame_id;     // 里程计TF子坐标
    odom.twist.twist.linear.x = linear_Speed; // X方向速度
    odom.twist.twist.linear.y = 0.0;          // Y方向速度
    odom.twist.twist.angular.z = ThetaSpeed;  // 绕Z轴角速度

    // There are two types of this matrix, which are used when the robot is at rest and when it is moving.Extended Kalman Filtering officially
    // provides 2 matrices for the robot_pose_ekf feature pack
    // 这个矩阵有两种，分别在机器人静止和运动的时候使用。扩展卡尔曼滤波官方提供的2个矩阵，用于robot_pose_ekf功能包
    if (Robot_Vel.Left == 0 && Robot_Vel.Right == 0)
    // If the velocity is zero, it means that the error of the encoder will be relatively small, and the data of the encoder will be considered more
    // reliable 如果velocity是零，说明编码器的误差会比较小，认为编码器数据更可靠
    {
        memcpy(&odom.pose.covariance, odom_pose_covariance2, sizeof(odom_pose_covariance2));
        memcpy(&odom.twist.covariance, odom_twist_covariance2, sizeof(odom_twist_covariance2));
    }
    else
    // If the velocity of the trolley is non-zero, considering the sliding error that may be brought by the encoder in motion, the data of IMU is
    // considered to be more reliable 如果小车velocity非零，考虑到运动中编码器可能带来的滑动误差，认为imu的数据更可靠
    {
        memcpy(&odom.pose.covariance, odom_pose_covariance, sizeof(odom_pose_covariance));
        memcpy(&odom.twist.covariance, odom_twist_covariance, sizeof(odom_twist_covariance));
    }
    // printf("odom_publisher--> x=%.2f,y=%.2f,z=%.2f\n",odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z );
    odom_publisher.publish(std::move(odom)); // Pub odometer topic //发布里程计话题

    geometry_msgs::TransformStamped odom_trans;
    odom_trans.header.stamp = ros::Time::now();
    odom_trans.header.frame_id = odom_frame_id;
    odom_trans.child_frame_id = robot_frame_id;

    odom_trans.transform.translation.x = Robot_Pos.X;
    odom_trans.transform.translation.y = Robot_Pos.Y;
    odom_trans.transform.translation.z = 0;
    odom_trans.transform.rotation = odom_quat;
}

/**************************************
Date: January 28, 2021
Function: Publish voltage-related information
功能: 发布电压相关信息
***************************************/
void turn_on_robot::Publish_Voltage()
{
    std_msgs::Float32 voltage_msgs;
    voltage_msgs.data = Power_voltage; // The power supply voltage is obtained //电源供电的电压获取
    std_msgs::UInt8 voice_msg;
    if (Power_voltage < 11.0)
    {
        // std::cerr << "啊米诺斯，没电了!!!!!" << std::endl;
        voice_msg.data = 19;
        // voice_pub.publish(voice_msg);
    }
    voltage_publisher.publish(voltage_msgs); // Post the power supply voltage topic unit: V, volt //发布电源电压话题单位：V、伏特
                                             // printf("voltage_publisher->publish=%.5f\n",Power_voltage);
}

/**************************************
Date: January 28, 2021
Function: Serial port communication check function, packet n has a byte, the NTH -1 byte is the check bit, the NTH byte bit frame end.Bit XOR results
from byte 1 to byte n-2 are compared with byte n-1, which is a BCC check Input parameter: Count_Number: Check the first few bytes of the packet 功能:
串口通讯校验函数，数据包n有个字节，第n-1个字节为校验位，第n个字节位帧尾。第1个字节到第n-2个字节数据按位异或的结果与第n-1个字节对比，即为BCC校验
输入参数： Count_Number：数据包前几个字节加入校验   mode：对发送数据还是接收数据进行校验
***************************************/

unsigned char turn_on_robot::Check_Sum(unsigned char Count_Number, unsigned char mode)
{
    unsigned char check_sum = 0, k;

    if (mode == 0) // Receive data mode //接收数据模式
    {
        for (k = 0; k < Count_Number; k++)
        {
            check_sum = check_sum ^ Receive_Data.rx[k]; // By bit or by bit //按位异或
        }
    }
    if (mode == 1) // Send data mode //发送数据模式
    {
        for (k = 0; k < Count_Number; k++)
        {
            check_sum = check_sum ^ Send_Data.tx[k]; // By bit or by bit //按位异或
        }
    }
    return check_sum; // Returns the bitwise XOR result //返回按位异或结果
}

/**************************************
Date: November 18, 2021
Function: Read and verify the data sent by the lower computer frame by frame through the serial port, and then convert the data into international
units 功能: 通过串口读取并逐帧校验下位机发送过来的数据，然后数据转换为国际单位
***************************************/
bool turn_on_robot::Get_Sensor_Data_New()
{
    uint8_t head_Receive_Data[1] = {0};      // 临时变量，保存下位机数据
    Stm32_Serial.read(head_Receive_Data, 1); // 通过串口读取下位机发送的数据

    if (head_Receive_Data[0] != 0x7b)
        return false;

    uint8_t len_Receive_Data[1] = {0};      // 临时变量，保存下位机数据
    Stm32_Serial.read(len_Receive_Data, 1); // 通过串口读取下位机发送的数据

    if (len_Receive_Data[0] != 0x1f)
        return false;

    short transition_16 = 0, j = 0;
    uint8_t Receive_Data_Pr[RECEIVE_DATA_SIZE - 2] = {0};        // 临时变量，保存下位机数据
    Stm32_Serial.read(Receive_Data_Pr, sizeof(Receive_Data_Pr)); // 通过串口读取下位机发送的数据

    Receive_Data.rx[0] = head_Receive_Data[0];
    Receive_Data.rx[1] = len_Receive_Data[0];
    for (j = 0; j < sizeof(Receive_Data_Pr); j++)
    {
        Receive_Data.rx[j + 2] = Receive_Data_Pr[j];
    }

    // 开始解析各个数据字段

    // 解析左轮和右轮速度
    Robot_Vel.Left = Odom_Trans(Receive_Data.rx[2], Receive_Data.rx[3]);  // 左轮速度
    Robot_Vel.Right = Odom_Trans(Receive_Data.rx[4], Receive_Data.rx[5]); // 右轮速度

    // 解析电池电压
    transition_16 = 0;
    transition_16 |= Receive_Data.rx[6] << 8;
    transition_16 |= Receive_Data.rx[7];
    Power_voltage = transition_16 / 1000.0; // 单位转换为伏特

    // 解析IMU加速度数据
    Mpu6050_Data.accele_x_data = IMU_Trans(Receive_Data.rx[8], Receive_Data.rx[9]);   // X轴加速度
    Mpu6050_Data.accele_y_data = IMU_Trans(Receive_Data.rx[10], Receive_Data.rx[11]); // Y轴加速度
    Mpu6050_Data.accele_z_data = IMU_Trans(Receive_Data.rx[12], Receive_Data.rx[13]); // Z轴加速度

    // 解析陀螺仪数据
    Mpu6050_Data.gyros_x_data = IMU_Trans(Receive_Data.rx[14], Receive_Data.rx[15]); // X轴角速度
    Mpu6050_Data.gyros_y_data = IMU_Trans(Receive_Data.rx[16], Receive_Data.rx[17]); // Y轴角速度
    Mpu6050_Data.gyros_z_data = IMU_Trans(Receive_Data.rx[18], Receive_Data.rx[19]); // Z轴角速度

    // 加速度和角速度的单位转换
    // 加速度转成m/s^2
    Mpu6050.linear_acceleration.x = Mpu6050_Data.accele_x_data * 24 / 32768.0f * 9.8;
    Mpu6050.linear_acceleration.y = Mpu6050_Data.accele_y_data * 24 / 32768.0f * 9.8;
    Mpu6050.linear_acceleration.z = Mpu6050_Data.accele_z_data * 24 / 32768.0f * 9.8;
    // 角速度转成rad/s
    Mpu6050.angular_velocity.x = Mpu6050_Data.gyros_x_data * 1000 / 32768.0f / 57.3;
    Mpu6050.angular_velocity.y = Mpu6050_Data.gyros_y_data * 1000 / 32768.0f / 57.3;
    Mpu6050.angular_velocity.z = Mpu6050_Data.gyros_z_data * 1000 / 32768.0f / 57.3;

    // 解析位置、速度和负载数据
    // 位置 1
    curYuntai_feedback_data.Position_0 = Odom_Trans(Receive_Data.rx[20], Receive_Data.rx[21]);
    // 速度 1
    curYuntai_feedback_data.Speed_0 = Odom_Trans(Receive_Data.rx[22], Receive_Data.rx[23]);
    // 负载 1
    curYuntai_feedback_data.Load_0 = Odom_Trans(Receive_Data.rx[24], Receive_Data.rx[25]);
    // printf("Position 1: %d, Speed 1: %d, Load 1: %d\n", curYuntai_feedback_data.Position_0, curYuntai_feedback_data.Speed_0,
    // curYuntai_feedback_data.Load_0);

    // 位置 2
    curYuntai_feedback_data.Position_1 = Odom_Trans(Receive_Data.rx[26], Receive_Data.rx[27]);
    // 速度 2
    curYuntai_feedback_data.Speed_1 = Odom_Trans(Receive_Data.rx[28], Receive_Data.rx[29]);
    // 负载 2
    curYuntai_feedback_data.Load_1 = Odom_Trans(Receive_Data.rx[30], Receive_Data.rx[31]);
    // printf("Position 2: %d, Speed 2: %d, Load 2: %d\n", curYuntai_feedback_data.Position_1, curYuntai_feedback_data.Speed_1,
    // curYuntai_feedback_data.Load_1);

    // 处理预留位
    // Receive_Data.Flag_Reserved = Receive_Data.rx[32]; // 预留位

    // 最后返回true，表示数据解析成功
    return true;
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "dzactuator");
    turn_on_robot Robot_Control;
    Robot_Control.Control();
    return 0;
}
