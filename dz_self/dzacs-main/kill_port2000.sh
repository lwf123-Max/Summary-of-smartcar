#!/bin/bash
# kill_port2000.sh  —— 关闭占用端口 2000 的进程

PORT=2000

# 获取占用端口 2000 的 PID
PIDS=$(lsof -t -i:"$PORT")

if [ -z "$PIDS" ]; then
    echo "端口 $PORT 未被占用"
    exit 0
fi

echo "以下进程占用端口 $PORT："
lsof -i:"$PORT"

# 逐个发送 SIGTERM，3 秒后再发送 SIGKILL
for PID in $PIDS; do
    echo "正在终止 PID $PID ..."
    kill -TERM "$PID"
    sleep 3
    # 如果仍在，则强制杀死
    if kill -0 "$PID" 2>/dev/null; then
        echo "强制杀死 PID $PID ..."
        kill -KILL "$PID"
    fi
done

echo "端口 $PORT 已释放"