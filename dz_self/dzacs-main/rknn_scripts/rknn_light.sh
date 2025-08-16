source ./devel/setup.bash
roslaunch dzactuator dzrknnpt_light.launch
# 订阅ai-msgs话题
# （话题名：materials），
# 获取物资类别，
# 使用switch-case对每个类别赋予编号
# （编号消息std_msgs::UInt8 msg）