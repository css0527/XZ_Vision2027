# rm_serial_driver

视觉统一串口包，沿用 FYT 视觉串口模块。协议基准为
[infantry_protocol.cpp](../infantry_protocol.cpp)；编译来源、遥测类型及录包说明见[串口遥测对接](串口遥测对接.md)。

## fyt::serial_driver::SerialDriverNode

串口驱动节点

### 发布话题

*  `serial/receive` (`auto_aim_interfaces/msg/SerialReceiveData`) - 下位机发送到上位机的数据
*  `tf` (`geometry_msgs/msg/TransformStamped`) - 云台的tf变换
  
### Subscribed Topics

* `cmd_gimbal` (`rm_interfaces/msg/GimbalCmd`) - 云台控制信息
* `cmd_chassis` (`rm_interfaces/msg/ChassisCmd`) - 底盘控制信息

### 参数

* `target_frame` (string, default: "gimbal") - 下位机欧拉角的相对坐标系
* `timestamp_offset` (double, default: 0.0) - tf数据的时间戳补偿
* `port_name` (string, default: "/dev/ttyUSB0") - 串口设备对应的文件名
* `protocol` (string, default: "sentry") - 节点自身的默认值，不代表启动配置或项目协议基准
* `enable_data_print` (bool, default: false) - 是否打印串口读出的原始数据

## fyt::serial_driver::VirtualSerialNode

仿真串口驱动节点

### 发布话题

*  `serial/receive` (`rm_interfaces/msg/SerialReceiveData`) - 虚拟遥测数据，不读取串口
*  `tf` (`geometry_msgs/msg/TransformStamped`) - 云台的tf变换（固定数据）
  
### 参数

* `pitch` (double, default: 0.0) - 固定的pitch角度 
* `yaw` (double, default: 0.0) - 固定的yaw角度 
* `vision_mode` (int, default: 0) - 视觉模式 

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

该配置只注册 `fyt::serial_driver::VirtualSerialNode`，不构建 UART 节点，也不调用模式服务。首次配置找不到 `auto_aim_interfaces` 时默认使用这个模式。测试从当前安装前缀启动节点，在独立命名空间订阅 `serial/receive`，验证 20 条消息的姿态和时间戳；它不是 UART 字节帧或整套 bringup 的测试。
