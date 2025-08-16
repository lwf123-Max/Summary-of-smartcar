#!/bin/bash
if [ $# -ne 2 ]; then
    echo "请提供两个参数！"
    exit 1
fi

param1=$1
param2=$2

source devel/setup.bash
rosrun dzactuator test_ptz $param1 $param2