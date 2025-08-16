#!/bin/bash
export CMAKE_PREFIX_PATH=/opt/ros/foxy:$CMAKE_PREFIX_PATH
# 获取功能包名称
pkg_list=()

for dir in src/*; do
    if [ -d "$dir" ]; then
        pkg_list+=("${dir#src/}")  # Remove 'src/' prefix
    fi
done

# 打印功能包列表
echo "请选择要编译的功能包（输入数字组合，例如：1 2 3，编译所有功能包请输入 'all'）："
echo "功能包列表："
for i in "${!pkg_list[@]}"; do
    echo "$((i+1)))${pkg_list[$i]}"
done

# 读取用户输入
read -p "输入数字组合或 'all' 来编译所有功能包: " user_input

# 检查用户输入
if [ "$user_input" == "all" ]; then
    # 编译所有功能包
    # 先编译的包
    # catkin_make --pkg builtin_interfaces
    # catkin_make --pkg ai_msgs
    catkin_make -j8 -DCATKIN_WHITELIST_PACKAGES=""
else
    # 根据用户输入编译特定功能包
    IFS=',' read -ra ADDR <<< "$user_input"
    for i in "${ADDR[@]}"; do
        pkg="${pkg_list[$((i-1))]}"
        echo "编译功能包: $pkg"
        catkin_make -DCATKIN_WHITELIST_PACKAGES="$pkg"  -j8
    done
fi