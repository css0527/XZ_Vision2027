# rm_auto_aim

XZ_Vision2027 的装甲板识别与跟踪功能包，基于 [QD_Vision2026](https://github.com/NOMANE-0/QD_Vision2026) 修改，保留 FYT 视觉框架及其对 [rm_vision](https://gitlab.com/rm_vision) 的参考。

## 自瞄流程

```text
海康相机 ── image_raw、camera_info ──→ armor_detector（YOLOv5、PnP）
                                             │ 进程内 ArmorFrame
                                             ↓
步兵串口 ── 云台 TF、serial/receive ─→ armor_solver（三分法、EKF、选板及弹道解算）
                                             │
                                             ↓
                                   armor_solver/cmd_gimbal
```

[组合启动](../rm_bringup/launch/bringup_SingleProcess.launch.py)将识别和解算放在同一进程。`use_state_machine_camera: false` 只改变**相机到识别节点**的取图方式，不会关闭[共享状态机](../rm_utils/README_VISION_STATE_MACHINE.md)。识别节点仍用 `publishArmorFrame()` 写入图像、内参、装甲板和帧头；解算线程用 `waitAndPopLatestArmorFrame()` 取出最新一帧。`armor_detector/armors` 是调试输出，不是这条链路的输入。

## 与上游的区别

1. **图像与姿态输入**：上游默认由识别节点初始化近、远两路相机。当前由独立的 `HikCameraNode` 初始化近距相机，通过话题提供图像和内参，便于单独检查原图与标定。步兵串口在发布 TF 前过滤异常姿态，详见[串口说明](../rm_hardware_driver/rm_serial_driver/README.md)。
2. **[装甲板识别](armor_detector/README.md)**：沿用相同的模型和后处理，增加推理设备初始化失败时的 CPU 回退。传统灯条分支的参数调整不影响默认 YOLOv5 分支。
3. **[跟踪与解算](armor_solver/README.md)**：保留原有运动模型和选板逻辑，在 `top2` 增加预计到达时刻的有板判定，并在定时器中拦截过期目标。前者决定是否建议开火，后者决定是否还应使用这份目标状态。

## 原项目维护者及开源许可证

Maintainer : Chengfu Zou,  chengfuzou@outlook.com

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
