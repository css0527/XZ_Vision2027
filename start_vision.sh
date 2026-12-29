#!/usr/bin/env zsh
# XZ_Vision2027 启动脚本：加载环境 -> 启动自瞄（不编译，改代码后请先手动 pixi run build）

echo "=== XZ Vision 2027 启动脚本 ==="

# 1. 进入工作空间（脚本所在目录）
SCRIPT_DIR="${0:A:h}"
cd "$SCRIPT_DIR" || exit 1

# 2. pixi 路径（systemd 下没有用户 PATH）；未编译过则直接退出
export PATH="$HOME/.pixi/bin:$PATH"
if [[ ! -f install/setup.zsh ]]; then
    echo "未找到 install/setup.zsh，请先执行 pixi run build"
    exit 1
fi

# 3. 设置环境变量
echo "设置环境变量..."
export LD_LIBRARY_PATH="$SCRIPT_DIR/.pixi/envs/default/lib:$SCRIPT_DIR/src/rm_utils/hikSDK/lib/amd64:$LD_LIBRARY_PATH"
export LD_PRELOAD="$SCRIPT_DIR/.pixi/envs/default/lib/libstdc++.so.6"
# 让 OpenVINO GPU 插件能找到系统 OpenCL ICD（核显加速）
export OCL_ICD_VENDORS="/etc/OpenCL/vendors"

# 4. 确保相机权限（-n：没有免密 sudo 时直接跳过，避免开机自启卡在输密码）
echo "检查相机权限..."
sudo -n chmod 666 /dev/bus/usb/*/* 2>/dev/null || echo "无法修改USB设备权限，请手动执行: sudo chmod 666 /dev/bus/usb/*/*"

# 5. 加载 ROS 环境：激活 pixi 环境（工作空间是用它编译的，Python 3.12）
#    不要 source /opt/ros/humble，否则 ros2 会用系统 Python 3.10 加载 pixi 的 rclpy 而崩溃
echo "加载 ROS 环境..."
eval "$(pixi shell-hook --shell zsh)"
source install/setup.zsh

# 6. 启动自瞄
echo "启动系统..."
echo "----------------------------------------"
ros2 launch rm_bringup bringup_SingleProcess.launch.py
