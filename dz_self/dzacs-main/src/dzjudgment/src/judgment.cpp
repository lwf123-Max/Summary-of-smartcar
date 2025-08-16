#include "judgment.h"

dzjudgment::dzjudgment(ros::NodeHandle handle)
{
    m_baudrate = 115200;
    m_serialport = "/dev/ttyUSB1";

    handle.param("mcubaudrate", m_baudrate, m_baudrate);
    handle.param("mcuserialport", m_serialport, std::string("/dev/ttyUSB1"));

    // paramters
    std::cout << FYEL("*****dzjudgment:parameters*******************") << std::endl;
    std::cout << FGRN("judgment_baudrate: ") << m_baudrate << std::endl;
    std::cout << FGRN("judgment_serialport: ") << m_serialport << std::endl;
    std::cout << FYEL("*****dzjudgment:parameters end***************") << std::endl;
    done_msg.data = false;
    int retryCount = 3;
    while (retryCount > 0)
    {
        try
        {
            std::cout << "[dzjudgment-->]" << "Serial initialize start!" << std::endl;
            ser.setPort(m_serialport.c_str());
            ser.setBaudrate(m_baudrate);
            serial::Timeout to = serial::Timeout::simpleTimeout(30);
            ser.setTimeout(to);
            ser.open();
            break;
        }
        catch (serial::IOException& e)
        {
            std::cout << "[dzjudgment-->]" << "Unable to open port! Retrying..." << std::endl;
            retryCount--;
            ros::Duration(1).sleep();
        }
    }

    if (ser.isOpen())
    {
        std::cout << "[dzjudgment-->]" << "Serial initialize successfully!" << std::endl;
    }
    else
    {
        std::cout << "[dzjudgment-->]" << "Serial port failed after multiple attempts!" << std::endl;
        ros::shutdown();
    }

    sub_LaserShot_Command = handle.subscribe("LaserShot_Command", 2, &dzjudgment::callback_LaserShot_Command, this);

    // [0]: 蓝队血量 [1]: 红队血量 [2]:被攻击的位置 [3]:射击次数统计
    // 初始10发,抢占一次得到10发
    pub_hpandhit = handle.advertise<std_msgs::UInt8MultiArray>("/hp_and_hit", 10);
    // 所有物资
    pub_all_Material_Number = handle.advertise<std_msgs::UInt8MultiArray>("/all_material_number", 10);
    // 蓝色
    pub_enemy_Material_Number = handle.advertise<std_msgs::UInt8MultiArray>("/enemy_material_number", 10);
    // 红色
    pub_self_Material_Number = handle.advertise<std_msgs::UInt8MultiArray>("/self_material_number", 10);

}

dzjudgment::~dzjudgment()
{
    if (ser.isOpen())
    {
        ser.close();
        ROS_INFO("[dzjudgment-->] Serial port closed.");
    }
}
void dzjudgment::callback_LaserShot_Command(const std_msgs::UInt8::ConstPtr& msg)
{
    if (msg->data == 1)
    {
        sendLaserShot();
    }
}

void dzjudgment::run()
{
    int run_rate = 50; // HZ
    ros::Rate rate(run_rate);
    while (ros::ok())
    {
        ros::spinOnce();
        try
        {
            recvESP32Info();
        }
        catch (serial::IOException& e)
        {
            ROS_ERROR("[dzjudgment-->] Serial communication error: %s. Trying to reconnect...", e.what());
            if (!reconnectSerial())
            {
                ROS_ERROR("[dzjudgment-->] Failed to reconnect serial port.");
            }
        }

        rate.sleep();
    }
}

bool dzjudgment::reconnectSerial()
{
    if (ser.isOpen())
    {
        ser.close();
    }

    int retryCount = 3;
    while (ros::ok())
    {
        try
        {
            ROS_INFO("[dzjudgment-->] Reconnecting serial port...");
            ser.setPort(m_serialport.c_str());
            ser.setBaudrate(m_baudrate);
            serial::Timeout to = serial::Timeout::simpleTimeout(30);
            ser.setTimeout(to);
            ser.open();
            ROS_INFO("[dzjudgment-->] Serial port reconnected successfully!");
            return true;
        }
        catch (serial::IOException& e)
        {
            ROS_WARN("[dzjudgment-->] Unable to reconnect port! Retrying...");
            retryCount--;
            ros::Duration(1).sleep();
        }
    }
    return false;
}

void dzjudgment::recvESP32Info()
{
    while (true && ros::ok())
    {
        uint8_t header1, header2;

        if (previousHeader2 == 0xB5)
        {
            header1 = previousHeader2;
        }
        else
        {
            while (ser.available() > 0)
            {
                ser.read(&header1, 1);
                if (header1 == 0xB5)
                    break;
            }
        }

        if (ser.available() > 0)
        {
            ser.read(&header2, 1);
            previousHeader2 = header2;
        }

        if (header1 == 0xB5 && header2 == 0x5B)
        {
            uint8_t dataLength;
            if (ser.available() > 0)
            {
                ser.read(&dataLength, 1);
                if (ser.available() >= static_cast<size_t>(dataLength))
                {
                    uint8_t charArray[dataLength + 3];
                    charArray[0] = header1;
                    charArray[1] = header2;
                    charArray[2] = dataLength;
                    ser.read(&charArray[3], dataLength);

                    processData(charArray, dataLength);
                    break;
                }
            }
        }
    }
}

void dzjudgment::processData(uint8_t* charArray, uint8_t dataLength)
{
    if (charArray[0] == 0xB5 && charArray[1] == 0x5B)
    {
        validDataLength = dataLength - 2;
        if (validDataLength > MAX_VALID_DATA_LENGTH)
        {
            ROS_ERROR("[dzjudgment-->] Data length exceeds maximum limit!");
            return;
        }

        std_msgs::UInt8MultiArray msg;
        msg.data.clear();

        switch (charArray[3])
        {
        case 0x02:
            memset(all_Material_Number, 0, sizeof(all_Material_Number));
            for (int i = 0; i < validDataLength; i++)
            {
                all_Material_Number[i] = charArray[i + 4];
                msg.data.push_back(all_Material_Number[i]);
                // std::cout << "所有的物资点[" << i << "]: " << std::to_string(msg.data[i]) << std::endl;
            }
            pub_all_Material_Number.publish(msg);
            break;
        case 0x03:
            memset(enemy_Material_Number, 0, sizeof(enemy_Material_Number));
            for (int i = 0; i < validDataLength; i++)
            {
                enemy_Material_Number[i] = charArray[i + 4];
                msg.data.push_back(enemy_Material_Number[i]);
                // std::cout << "红方已收集到的物资点[" << i << "]: " << std::to_string(msg.data[i]) << std::endl;
            }
            pub_enemy_Material_Number.publish(msg);
            break;
        case 0x04:
            memset(self_Material_Number, 0, sizeof(self_Material_Number));
            for (int i = 0; i < validDataLength; i++)
            {
                self_Material_Number[i] = charArray[i + 4];
                msg.data.push_back(self_Material_Number[i]);
                // std::cout << "蓝方已收集到的物资点[" << i << "]: " << std::to_string(msg.data[i]) << std::endl;
            }
            pub_self_Material_Number.publish(msg);
            break;
        case 0x07:
            targethp = charArray[4];
            self_hp = charArray[5];
            Bing_hit = charArray[6];
            Shooting_Count = charArray[7];
            ammo = charArray[8];
            msg.data.push_back(charArray[4]);
            msg.data.push_back(charArray[5]);
            msg.data.push_back(charArray[6]);
            msg.data.push_back(charArray[7]);
            msg.data.push_back(charArray[8]);
            pub_hpandhit.publish(msg);
            break;
        default:
            break;
        }
    }
}

bool dzjudgment::sendLaserShot()
{
    unsigned char buf[6] = {0};
    buf[0] = 0xB5; // hdr1
    buf[1] = 0x5B; // hdr2
    buf[2] = 0x03; // len
    buf[3] = 0x21; //
    buf[4] = 0x01; //
    buf[5] = 0x25; // 校验位
    try
    {
        size_t writesize = ser.write(buf, 6);
        if (writesize != 6)
        {
            ROS_ERROR("[dzjudgment-->] Failed to send laser shot command!");
        }
    }
    catch (serial::IOException& e)
    {
        ROS_ERROR("[dzjudgment-->] Serial communication error while sending laser shot command: %s. Trying to reconnect...", e.what());
        if (!reconnectSerial())
        {
            ROS_ERROR("[dzjudgment-->] Failed to reconnect serial port.");
        }
    }
    return true;
}
