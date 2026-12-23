# 最小化 RobStride 00 测试环境（仅 CLI，不含 GUI，镜像体积约 150MB）
FROM python:3.10-slim

# 不缓冲 stdout，方便在 docker logs / 终端实时看到扫描输出
ENV PYTHONUNBUFFERED=1

# 安装 SocketCAN 常用排查工具 (ip / candump)，不需要也可去掉
RUN apt-get update && apt-get install -y --no-install-recommends \
    iproute2 can-utils \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app

# 先拷贝依赖文件利用缓存：改业务代码时无需重装依赖
COPY requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt

# 拷贝程序本身（成品交付阶段把程序一起打进镜像）
COPY rs00_protocol.py scan_24v.py ./

# 默认运行零运动扫描，可按需覆盖参数
CMD ["python3", "scan_24v.py", "--channel", "can0"]
