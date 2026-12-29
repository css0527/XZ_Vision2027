# XZ_Vision2027

新竹战队 RoboMaster 视觉项目，基于奇点战队开源的 [QD_Vision2026](https://github.com/NOMANE-0/QD_Vision2026) 修改。QD_Vision2026 的视觉框架源自中南大学 FYT 战队的 [FYT2024_vision](https://github.com/CSU-FYT-Vision/FYT2024_vision)。

## 相较 QD_Vision2026 的算法改动

本项目的主要算法改动在步兵自瞄的 `top2` 等板模式：**除了判断云台是否对准，还要判断弹丸到达时瞄准点是否有板。** 另外增加了目标超时保护和云台姿态过滤。

对比基线为 [QD_Vision2026 @ 82137bb](https://github.com/NOMANE-0/QD_Vision2026/tree/82137bb8231cc0cccf3dcf9f4762eef140b066a4)，XZ 侧采用本仓库的[默认启动配置](src/rm_bringup/config/launch_params.yaml)。

| 问题 | QD_Vision2026 | XZ_Vision2027 |
| :--- | :--- | :--- |
| 目标高速旋转时，两块板之间的空隙也会经过等待点 | 判断云台是否对准，以及计入开火延迟前后的瞄准点是否接近 | [top2 等板判定](src/rm_auto_aim/armor_solver/README.md)：逐块检查预计到达时的板面朝向和位置。没有板满足条件时继续跟踪，不建议开火 |
| 图像断流后，跟踪状态停留在上一帧 | 丢失计数依赖新帧，定时器仍可能使用旧目标 | [目标超时保护](src/rm_auto_aim/armor_solver/README.md)：在定时器中独立检查目标时间戳，超过 0.3 s 输出无目标指令 |
| 异常云台姿态会影响相机系到 `odom` 的变换 | 串口解包后直接生成 TF | [姿态过滤](src/rm_hardware_driver/rm_serial_driver/README.md)：发布前检查数值范围和帧间跳变，处理 yaw 回绕，并在连续拒绝后重建基准 |

**沿用的算法**：YOLOv5 四角点检测、PnP、三分法求 yaw、整车 EKF、平移模型、分级反陀螺和弹道迭代均来自上游。切换相机输入方式、推理设备回退和调整反陀螺切换阈值属于适配，详见[自瞄说明](src/rm_auto_aim/README.md)。[能量机关](src/rm_rune/README.md)的识别与预测算法未改动，默认不启动。

## 一、项目结构

```
.
│
├── rm_bringup (启动及参数文件)
│
├── rm_robot_description (机器人urdf文件，坐标系的定义)
│
├── rm_interfaces (自定义msg、srv)
│
├── rm_hardware_driver
│   │
│   ├── hik-camera (海康相机驱动)
│   │
│   └── rm_serial_driver (串口驱动)
│
├── rm_auto_aim (自瞄算法)
│
├── rm_rune (打符算法)
│
├── rm_utils (工具包) 
│   ├── math (包括PnP解算、弹道补偿等)
│   │
│   └── logger (日志库)
│
├── rm_upstart (自启动配置)
|
└── rm_auto_replay (自动播放录包)
```

步兵串口的帧格式参考[原始协议](src/rm_hardware_driver/infantry_protocol.cpp)，当前解包逻辑以[包内实现](src/rm_hardware_driver/rm_serial_driver/src/protocol/infantry_protocol.cpp)为准。
实际编译的文件、遥测消息类型和录包核对方式见[串口遥测对接](src/rm_hardware_driver/rm_serial_driver/串口遥测对接.md)。

## 二、环境配置

```bash
# 海康相机 udev 规则
sudo tee /etc/udev/rules.d/rm_hikrobot.rules >/dev/null <<'EOF'
ACTION=="add", SUBSYSTEM=="usb", ATTRS{idVendor}=="2bdf", MODE="0666", GROUP="plugdev"
EOF
# 串口 udev 规则
sudo tee /etc/udev/rules.d/rm_usb.rules >/dev/null <<'EOF'
KERNEL=="ttyUSB*", MODE:="0777", SYMLINK+="rm_usb0"
KERNEL=="ttyACM*", MODE:="0777", SYMLINK+="rm_usb0"
EOF
# 重新加载 udev 规则
sudo udevadm control --reload-rules
sudo udevadm trigger -v --action=add
```

### Docker

```bash
# x86
docker pull slirute/qidian:latest
# arm64
docker pull slirute/qidian:arm64v8 
```

使用 docker 部署环境，根据需要注释`docker-compose.yaml`里的`command`（只能有一条 command）

```bash
# 构建容器
docker compose up -d 
# 进入容器
docker exec -it rv_devel_ bash
# 进入工作空间
cd /ros_ws
```

### Local

#### 1. 基础

- Ubuntu 22.04
- ROS2 Humble

#### 2. APT 

```bash
sudo apt install libfmt-dev libceres-dev
```

### 3. openvino

参考[OpenVINO官方文档](https://docs.openvino.ai/2022.3/openvino_docs_install_guides_installing_openvino_from_archive_linux.html)，建议同时安装GPU相关依赖

### 4. ROS包

使用`rosdep`安装剩下依赖

```bash
rosdep install --from-paths src --ignore-src -r -y
sudo apt install ros-humble-asio-cmake-module       #该包不会自动安装
```

如果还有欠缺的请看根目录下的Dockerfile文件

### Pixi

```bash
# 安装 pixi
curl -fsSL https://pixi.sh/install.sh | sh
# 安装依赖
pixi install
```

## 三、编译与运行

修改[rm_bringup/config/launch_params.yaml](src/rm_bringup/config/launch_params.yaml)，选择需要启动的功能

以下两种编译方式**二选一**。如果切换过系统 ROS 和 Pixi，先将旧的 `build/` 和
`install/` 移到工作区外备份，避免复用不同环境的 CMake 缓存和环境脚本。

### Pixi

在仓库根目录直接运行，无需先进入 `pixi shell`，也不要再执行下面的 `colcon build`。

```bash
pixi run build
```

编译成功后再进入 `pixi shell`。如果终端启动脚本自动加载了系统 ROS 或其他工作区，
请先在未加载这些环境的终端中操作。

### Docker 或本地 ROS

```bash
# 本仓库包含的功能包过多，建议限制同时编译的线程数
# 推荐 8G 2线程 ，16G 4线程, 32G不用限制
colcon build --symlink-install --parallel-workers 4
```

### 运行

编译成功后，按当前 Shell 加载工作区：Zsh 使用 `source install/setup.zsh`，
Bash 使用 `source install/setup.bash`。以下以 Bash 为例：

```bash
source install/setup.zsh
ros2 launch rm_bringup bringup_SingleProcess.launch.py
```

默认日志和内录视频路径为`xz2027-log/`

## 四、自启动

### systemd 自启（Pixi 环境，当前步兵使用）

`tools/xz_vision.service` 开机后执行 `start_vision.sh`（`source install/setup.zsh` → 启动自瞄，不编译；改代码后需先手动 `pixi run build`），进程退出后 3 秒自动重启。

安装（只需一次）：

```bash
sudo cp tools/xz_vision.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now xz_vision.service
```

自启与手动调试切换：

```bash
tools/vision_mode.sh manual   # 停止服务，释放相机和串口，进入手动调试（下次开机仍自启）
tools/vision_mode.sh auto     # 调试完，重新启动自瞄服务
tools/vision_mode.sh status   # 查看运行状态、是否开机自启
tools/vision_mode.sh log      # 实时查看服务日志
tools/vision_mode.sh disable  # 关闭开机自启（长期调试）
tools/vision_mode.sh enable   # 恢复开机自启
```

> 服务运行时相机和串口被占用，手动 `ros2 launch` 或 `serial_link_check.py` 之前必须先 `manual`。

### Docker

注释`docker-compose.yaml`里的`command`

修改前
```bash
    command: bash
    # command: ros2 launch foxglove_bridge foxglove_bridge_launch.xml # foxglove 调试
    # command: bash -c "source /ros_ws/src/rm_upstart/rm_watch_dog.sh" # 自启动
```

修改后
```bash
    # command: bash
    # command: ros2 launch foxglove_bridge foxglove_bridge_launch.xml # foxglove 调试
    command: bash -c "source /ros_ws/src/rm_upstart/rm_watch_dog.sh" # 自启动
```

### Local

- 编译程序后，进入rm_upstart文件夹

```bash
cd rm_upstart
```

- 修改**rm_watch_dog.sh**中的`NAMESPACE`（ros命名空间）、`NODE_NAMES`（需要看门狗监控的节点）和`WORKING_DIR` （代码路径）

- 注册服务
  
```bash
sudo chmod +x ./register_service.sh
sudo ./register_service.sh

# 正常时有如下输出
# Creating systemd service file at /etc/systemd/system/rm.service...
# Reloading systemd daemon...
# Enabling service rm.service...
# Starting service rm.service...
# Service rm.service has been registered and started.
```

- 查看程序状态

```bash
systemctl status rm
```

- 查看终端输出

```
查看screen.output或xz2027-log下的日志
```  

- 关闭程序

```bash
systemctl stop rm
```

- 取消自启动

```bash
systemctl disable rm
```


## 开源许可证

```
Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
```

## 致谢

感谢以下开源项目：

- [QD_Vision2026](https://github.com/NOMANE-0/QD_Vision2026) 本项目的直接上游，提供装甲板识别、跟踪、反陀螺决策和弹道解算等实现
- [FYT2024_vision](https://github.com/CSU-FYT-Vision/FYT2024_vision) 提供上游使用的 ROS 2 视觉框架
- [北洋机甲2024视觉算法库](https://github.com/HHgzs/OpenRM-2024) 提供了三分法代码结构
- [上海交通大学](https://github.com/julyfun/rm.cv.fans) 提供三分法代价计算的代码和双模型切换思路
- [sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25) 提供 EKF 前哨战适配思路
- [深圳大学](https://github.com/broalantaps/RobotDetectionModel) 提供神经网络模型

## 上游更新日志（QD_Vision2026）

- 移植上交提出的三分法求YAW
- 加入录包功能
- 加入双头功能
- 制作了docker容器
- 加入平移模型
- 改成同济的 EKF 并适配新前哨

## 上游未来计划（原文保留，不代表本项目已实现）

- [ ] fix:平移模型时打中一块 armor 会转到另一块 armor 打（原因是打中后装甲板灯灭了）
- [ ] fix:马氏距离匹配没有设置允许通过阈值，只按最小的跟踪
- [ ] fix:装甲板在边缘旋转时匹配出错，做 nis 发散检测重置滤波器
- [ ] 测试车在坡上、存在 roll 、枪管装歪对自瞄的影响，判断是否需要更全面的坐标系建模（云台、底盘、枪管）
- [ ] fix:整理线程，优化性能调度
- [ ] 测试 龙格-库塔（RK4） 弹道解算
- [ ] feat:加入能量机关自瞄
- [ ] feat:加入同济 sp_vison_2025 开源出的 MPC轨迹规划
- [ ] refactor:重构双相机共头代码，改用 FOV 重叠切换相机逻辑
- [ ] feat:加入 robot 选择功能，操作手能选第一优先级 robot
- [ ] refactor: 重构全向感知逻辑，更具鲁棒性，便于调试、观测
- [ ] 测试 [jlu_vision_26](https://github.com/Fskaaaaaaaa/jlu_vision_26) 提出的 uv 系作为 EKF 观测量坐标系
- [ ] feat:加入网页前端调试，降低部署门槛
- [ ] refactor:重构整套代码，移除 ros 核心依赖，ros 只作为外部调试接口使用

## slirute/qidian

- `2.5`:加入Intel GPU驱动和 `rsync`
- `2.4`:改用`ros-humble-desktop`以使用rviz，加入`plotjuggler`和`tf-transformations`包
- `2.3`：移除`G2O` 和 `Sophus` 库
- `2.2`：完善 ARM 支持与启动脚本自动化
- `2.1`：引入多架构支持（AMD64/ARM64）与多阶段构建
- `2.0`:仅针对`FYT2024_vision`制作的镜像

## 开发实用技巧

### rsync

使用`rsync`同步文件

```bash
rsync -rlptzvP --delete \
--exclude='build/' \
--exclude='install/' \
--exclude='log/' \
--exclude='MvSDKLog/' \
--exclude='xz2027-log/' \
--exclude='record/' \
--exclude='rosbag/' \
--exclude='watchdog/' \
./ qidian@192.168.137.x:~/rmvision2025/
```

### 进入容器

在`~/.bashrc`中加入以下内容，每次进入容器只需要输入`rv`即可进入

```bash
echo "alias rv='docker exec -it rv_devel_ bash'" >> ~/.bashrc 
```

### commit 规范

- 提交信息应包含：类型 (Type)、描述 (Subject) 以及可选的 范围（scope）、正文 (Body) 和 脚注 (Footer)

```
<type>(<scope>): <subject>

<body>

<footer>
```

- 常用类型 (Type)

    | 类型 | 描述 |
    | :--- | :--- | 
    | **feat** | 新增功能 (feature) |
    | **fix** | 修复 Bug |
    | **docs** | 文档修改 (Documentation) | 
    | **style** | 代码格式修改 (不影响逻辑，如空格、分号等) | 
    | **refactor** | 代码重构 (既不是修复 Bug 也不是新增功能) | 
    | **perf** | 性能优化 (Performance) | 
    | **test** | 增加或修改测试用例 | 
    | **chore** | 构建过程、辅助工具或依赖库的变动 | 
