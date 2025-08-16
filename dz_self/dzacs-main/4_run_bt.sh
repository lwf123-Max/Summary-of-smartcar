#!/bin/bash
# run_main.sh  —— 杀掉 2000 端口进程并立即启动 dz_bt/main

PORT=2000

# 1. 获取占用端口 2000 的 PID
PIDS=$(lsof -t -i:"$PORT" 2>/dev/null)

if [ -n "$PIDS" ]; then
    echo "以下进程占用端口 $PORT："
    lsof -i:"$PORT"

    # 逐个优雅终止，3 秒后若仍在则强制
    for PID in $PIDS; do
        echo "正在终止 PID $PID ..."
        kill -TERM "$PID"
        sleep 1
        if kill -0 "$PID" 2>/dev/null; then
            echo "强制杀死 PID $PID ..."
            kill -KILL "$PID"
        fi
    done
    echo "端口 $PORT 已释放"
else
    echo "端口 $PORT 未被占用"
fi

# 2. 启动主程序
echo "启动 dz_bt/main ..."
source devel/setup.bash
exec rosrun dz_bt main