# rm_serial_driver

沿用 FYT 视觉串口模块。相较 QD_Vision2026，XZ_Vision2027 改用了步兵遥测输入，并在生成云台 TF 之前增加姿态检查。电控侧帧格式及实际解包字段见[串口遥测对接](串口遥测对接.md)。

## fyt::serial_driver::SerialDriverNode

### 姿态异常帧过滤（XZ 新增）

上游解包后直接使用姿态生成 TF。当前步兵协议按帧头、帧尾和长度检查帧格式，没有载荷校验。即使帧格式正确，异常角度也可能使同一目标变换到 `odom` 后的位置突然跳变，干扰后续跟踪。

[串口节点](src/serial_driver_node.cpp)在发布 `serial/receive` 和 TF 之前调用 `isAttitudeValid()`：

1. `pitch`、`yaw` 任一为 NaN 或无穷大，或 `|pitch| > 90°`、`|yaw| > 180°`，直接丢弃整帧。
2. 与**上一次接受的姿态**比较。pitch 取绝对差，yaw 取圆周上的最短角距离，例如从 +179° 到 −179° 只差 2°。任一角差超过 `max_angle_jump_deg`（当前 10°）即判为跳变。
3. 为避免错误基准或快速转动导致后续数据一直被拒绝，连续因跳变拒绝 10 帧后，用下一帧通过绝对范围检查的姿态重建基准。绝对范围检查始终有效。

这是整帧筛选，不是低通滤波。通过检查的角度原样写入遥测消息（单位 °），生成 TF 时才转换为弧度并对 pitch 取反。跳变阈值针对角差而非角速度，帧间隔变长时也可能拒绝真实转动。

### 输入来源与时间戳

| 项目 | QD_Vision2026 默认启动 | XZ_Vision2027 默认启动 |
| :--- | :--- | :--- |
| 物理协议 | `rune: false` 时启动文件覆盖为 `hero` | [启动文件](../../rm_bringup/launch/bringup_SingleProcess.launch.py)不再随 `rune` 切换协议，读取[串口参数](../../rm_bringup/config/node_params/serial_driver_params.yaml)中的 `infantry` |
| 模式 | 使用电控上行的 `mode` | `enemy_color` 覆盖解包得到的模式，`red` 为 0，`blue` 为 1，当前为 `red` |
| 时间戳 | `mcu_timestamp > 0` 时通过 `time_sync_.sync()` 对时 | 步兵帧不含 MCU 时间戳，遥测和 TF 分别使用视觉节点的 `now()` 加 `timestamp_offset`（当前 0 s） |
| 弹速 | 由上行数据解包 | 步兵帧没有弹速字段，解包函数填入常量 25 m/s，详见[解算说明](../../rm_auto_aim/armor_solver/README.md) |

姿态过滤只判断数值是否可信，不能恢复电控采样时刻，也不能消除串口传输延迟。

### 发布与订阅话题

- 发布 `serial/receive`（`rm_interfaces/msg/SerialReceiveData`）和 `/tf`（`tf2_msgs/msg/TFMessage`）。当前 `target_frame` 为 `odom`，云台子坐标系为 `gimbal_link`。
- [步兵协议](src/protocol/infantry_protocol.cpp)订阅 `armor_solver/cmd_gimbal`（`rm_interfaces/msg/GimbalCmd`）和 `/chassis_cmd`（`rm_interfaces/msg/ChassisCmd`）。

## fyt::serial_driver::VirtualSerialNode

虚拟串口不读取 UART，按参数 `roll`、`pitch`、`yaw`（单位 °）和 `vision_mode` 生成 `serial/receive` 与 `/tf`。该路径不经过物理串口的异常帧过滤。

### 单独验证虚拟串口

在已加载 ROS Humble、`rm_interfaces` 和 `rm_utils` 的工作区根目录执行。以下命令使用独立安装前缀，不覆盖原 `install/`：

```bash
ws=$(mktemp -d)
colcon --log-base "$ws/log" build --base-paths src/rm_hardware_driver/rm_serial_driver \
  --build-base "$ws/build" --install-base "$ws/install" \
  --cmake-args -DRM_SERIAL_VIRTUAL_ONLY=ON -DBUILD_TESTING=ON
source "$ws/install/setup.bash"
colcon --log-base "$ws/log" test --base-paths src/rm_hardware_driver/rm_serial_driver \
  --build-base "$ws/build" --install-base "$ws/install" --return-code-on-test-failure \
  --ctest-args -R '^virtual_telemetry$'
```

该配置只注册 `fyt::serial_driver::VirtualSerialNode`，不构建 UART 节点，也不调用模式服务。`RM_SERIAL_VIRTUAL_ONLY` 默认为 `OFF`，需显式开启。测试从当前安装前缀启动节点，在独立命名空间订阅 `serial/receive`，验证 20 条消息的姿态和时间戳；它不是 UART 字节帧或整套 bringup 的测试。
