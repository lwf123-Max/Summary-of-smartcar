#ifndef PARAMSSERVER_HPP
#define PARAMSSERVER_HPP

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <string>
#include <yaml-cpp/yaml.h>

/// @brief  参数服务器
class ParamsServer
{
public:
    // 单例模式
    static ParamsServer* getInstance()
    {
        static ParamsServer* instance = new ParamsServer("/home/duzhong/dzacs/src/dz_bt/param/params.yaml");

        return instance;
    }

    // 禁止复制构造函数和赋值操作符
    ParamsServer(const ParamsServer&) = delete;
    ParamsServer& operator=(const ParamsServer&) = delete;

    // 允许指定返回类型
    template <typename T> T getParameter(const std::string& parameterName, const T& defaultValue)
    {
        // 对比文件修改时间判断文件是否需要修改
        std::filesystem::file_time_type lastWriteTime = std::filesystem::last_write_time(filename_);
        if (lastWriteTime > lastLoadTime_)
        {
            loadParameters();
        }

        // 找参数
        auto it = parameters_.find(parameterName);
        if (it != parameters_.end())
        {
            try
            {
                // 使用YAML-CPP的as方法转换为指定类型
                return it->second.as<T>();
            }
            catch (const YAML::TypedBadConversion<T>& e)
            {
                // 如果转换失败，输出错误信息并返回默认值
                std::cerr << "Error converting parameter " << parameterName << ": " << e.what() << std::endl;
            }
        }
        std::cout << "参数" << parameterName << "使用了默认值" << std::endl;
        return defaultValue;
    }
    // 设置YAML文件路径的方法
    void setYamlFilePath(const std::string& newPath)
    {
        filename_ = newPath;
        loadParameters(); // 更新文件路径后重新加载参数
    }

private:
    // 私有构造，确保外部不能直接实例化
    ParamsServer(const std::string& filename) : filename_(filename)
    {
        loadParameters();
    }
    // 加载参数
    void loadParameters()
    {
        std::ifstream file(filename_);
        if (!file.is_open())
        {
            std::cerr << "Error opening file: " << filename_ << std::endl;
            return;
        }

        try
        {
            YAML::Node config = YAML::Load(file);
            for (const auto& pair : config)
            {
                // 保存原始的YAML节点，不进行类型转换
                parameters_[pair.first.as<std::string>()] = pair.second;
            }
            lastLoadTime_ = std::filesystem::last_write_time(filename_);
        }
        catch (const YAML::Exception& e)
        {
            std::cerr << "Error parsing YAML file: " << e.what() << std::endl;
        }
    }

    std::string filename_;
    std::map<std::string, YAML::Node> parameters_; // 使用YAML::Node保存原始数据
    std::filesystem::file_time_type lastLoadTime_;
};

#endif