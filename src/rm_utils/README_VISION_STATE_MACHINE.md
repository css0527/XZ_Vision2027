# Vision State Machine 使用说明

`xz::utils::VisionStateMachine` 是同一进程内共享的状态机，管理相机、视觉模式、跟踪状态和最新一帧识别结果。与 QD_Vision2026 相比，XZ_Vision2027 改变了默认的取图路径，保留了识别到解算的共享帧机制。

## 相机输入

[启动参数](../rm_bringup/config/launch_params.yaml)中的 `use_state_machine_camera` 决定谁负责取图。以下对比针对物理相机，不包括视频和回放。

| 设置 | 初始化相机的节点 | [识别节点](../rm_auto_aim/armor_detector/src/armor_detector_node.cpp)如何取图 |
| :--- | :--- | :--- |
| `false`（XZ 默认） | [HikCameraNode](../rm_hardware_driver/hik-camera/src/hik_camera_node.cpp) 通过状态机初始化近距相机 | `imageCallback()` 订阅 `image_raw`，使用 `camera_info` 中的内参 |
| `true`（QD 默认） | `ArmorDetectorNode` 通过状态机分别初始化近距和远距相机 | `image_callback()` 在线程中直接调用状态机取图，不启动单独的相机节点 |

两条路径都使用状态机。`initialize()` 读取配置，`initializeCamera()` 打开指定相机并加载内参。当前相机节点使用 ROS 2 参数，调用过程可简化为：

```cpp
auto& state_machine = xz::utils::VisionStateMachine::getInstance();
if (!state_machine.initialize(this) ||
    !state_machine.initializeCamera(xz::utils::CameraType::CAMERA_NEAR_RANGE)) {
    RCLCPP_FATAL(this->get_logger(), "Failed to initialize camera");
    return;
}
```

采集时调用 `getCurrentImage(image, camera_info, timestamp)`，同时取得图像、内参和采集时间。标定与取图参数见[识别说明](../rm_auto_aim/armor_detector/README.md)。

## 识别到解算：只保留最新一帧

[状态机](src/vision_state_machine.cpp)只保存一个待处理的 `ArmorFrame`，不是逐帧排队。若解算尚未取走上一帧，新帧会覆盖它，避免历史图像积压。帧头、装甲板、图像和内参一起传递，保证解算与重投影使用同一帧的数据。

- 识别节点调用 `publishArmorFrame()` 写入结果，递增 `sequence` 并通知等待线程。即使没有识别到装甲板，也可以传入空列表。
- [解算线程](../rm_auto_aim/armor_solver/src/armor_solver_node.cpp)调用 `waitAndPopLatestArmorFrame()`，成功后取走并清空这一帧。默认等待 50 ms，超时后继续等待，不产生空观测。
- 因此，**空观测与断流不同**。前者会推进跟踪器的丢失计数，后者不会。XZ 在解算定时器中另做[目标超时检查](../rm_auto_aim/armor_solver/README.md)，不把一次等待超时当作目标丢失。

## 状态说明

`armor_detector/set_mode` 的回调根据自瞄红、蓝模式调用 `setVisionMode()`。仅这两种模式下 `shouldDetect()` 返回 `true`。跟踪器通过 `setTrackerState()` 同步跟踪状态。

### VisionMode（视觉模式）
- `AUTO_AIM_RED`: 自瞄红
- `AUTO_AIM_BLUE`: 自瞄蓝
- `SMALL_RUNE_RED`: 小符红
- `SMALL_RUNE_BLUE`: 小符蓝
- `BIG_RUNE_RED`: 大符红
- `BIG_RUNE_BLUE`: 大符蓝

### TrackerState（跟踪器状态）
- `LOST`: 完全丢失目标
- `DETECTING`: 短暂识别到目标，需要更多帧确认
- `TRACKING`: 正常跟踪目标
- `TEMP_LOST`: 短暂丢失目标，通过预测继续跟踪

### CameraType（相机类型）
- `CAMERA_NEAR_RANGE`：近距相机，参数前缀 `camera_6mm`。
- `CAMERA_FAR_RANGE`：远距相机，参数前缀 `camera_8mm`。

## 双相机切换条件

`updateTargetDistance()` 写入目标距离，`setTrackerState()` 更新跟踪状态。两者都会触发 `updateCameraSwitchLogic()`：

1. 初始使用近距相机。未丢失目标且距离大于 `camera_6mm.switch_to_8mm_distance` 时，尝试切至远距相机。
2. 距离小于 `camera_8mm.switch_to_6mm_distance` 或状态为 `LOST` 时，尝试切回近距相机。目标相机未初始化时保持当前相机。

**当前自瞄链路不按距离自动切换。** 默认只打开近距相机，且当前 `armor_solver` 未调用 `updateTargetDistance()`。仅将取图开关改为 `true` 不等于已经接入距离更新。

## 配置

默认使用[相机节点参数](../rm_bringup/config/node_params/camera_driver_params.yaml)，由 `initialize(this)` 读取 ROS 2 参数。若在代码中显式调用 `initialize(this, config_path)`，则由 `loadConfig()` 读取独立 YAML，格式如下。示例值不代表当前实车参数。

```yaml
camera_6mm:
  device_serial_number: "DA1564615"
  camera_info_url: "package://rm_bringup/config/camera_info.yaml"
  camera_name: "camera_6mm"
  target_frame: "camera_optical_frame"
  acquisition_frame_rate: 200.0
  exposure_time: 1800.0
  gain: 1.0
  pixel_format: "BayerRG8"
  adc_bit_depth: "ADCBitDepth_8"
  cvt_quality: 1
  switch_to_8mm_distance: 5.0
  switch_to_6mm_distance: 3.0

camera_8mm:
  device_serial_number: "DA1041822"
  camera_info_url: "package://rm_bringup/config/camera_info.yaml"
  camera_name: "camera_8mm"
  target_frame: "camera_optical_frame2"
  acquisition_frame_rate: 200.0
  exposure_time: 1800.0
  gain: 1.0
  pixel_format: "BayerRG8"
  adc_bit_depth: "ADCBitDepth_8"
  cvt_quality: 1
  switch_to_8mm_distance: 5.0
  switch_to_6mm_distance: 3.0
```
