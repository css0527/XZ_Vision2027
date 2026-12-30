# armor_solver

装甲板跟踪与解算节点。沿用 QD_Vision2026 的三分法、整车 EKF、分级选板和弹道预测。XZ_Vision2027 主要改了两个判断：**等板时是否建议开火，断流后是否还使用上一帧目标**。

## 一、`top2` 等板时的开火判定

高速旋转时，云台可以不追着每块装甲板转，而是瞄准一个等待点，让装甲板转入视线。此时，**云台已经对准等待点，不等于弹丸到达时那里有板**。

### 上游如何判断

[Solver::get_aim](src/armor_solver.cpp) 对每块板做两次落点预测，两次都由 `solve_impact_state()` 迭代求解飞行时间：

| 预测结果 | 飞行时间以外的延迟 | 用途 |
| :--- | :--- | :--- |
| `hit_state_vec` | 当前时间 − 目标帧时间戳 + `predict2send_delay` | 选出当前瞄准点 |
| `command_hit_state_vec` | 在上一行的基础上再加 `controller_delay` | 估计现在发出开火指令，弹丸到达时各块板的位置，再选出对应的瞄准点 |

上游的 `isSuggestFire()` 检查云台与当前瞄准点的偏差，以及两个瞄准点之间的偏差。等板时，两次选出的都可能是同一个等待点。即使预测到达时刻恰好落在两块板之间，这两项检查也可能通过。

### XZ 新增：用预测板位复核等待点

仅当 `top_level == 2` 且原判定为 `SHOOT_NOW` 时，[`armor_at_aim_on_impact()`](src/armor_solver.cpp) 才执行以下检查：

1. 遍历 `command_hit_state_vec` 中的**各块板**，不再拿第二次选出的等待点作比较。将板的 yaw 与当前瞄准 yaw 之差归一化，绝对值大于或等于 90° 的板不参与判断。
2. 从预测状态还原板中心，经弹道和手动角度补偿得到该板的瞄准方向。分别计算它与当前瞄准方向的水平、俯仰角差。
3. 至少有一块板的两个方向都在窗口内，才保留开火建议。否则将 `SHOOT_NOW` 改为 `TRACKING`，`fire_advice = false`，**保留原瞄准点**。`top0`、`top1` 不增加这项检查。

窗口沿用原有的角差到距离误差的换算。对每个方向，距离为 $d$、角差为 $\Delta\theta$ 时，要求：

$$
2d\,|\sin(\Delta\theta / 2)| \leq \frac{L}{2}\cos(\alpha)\,k
$$

其中 $L$ 分别取 `shooting_range_width`、`shooting_range_height`（当前均为 0.135 m），$\alpha$ 为对应方向的板面倾角。$k$ 是新增的 `solver.top2.timing_error`，**无量纲，不是延迟秒数**。配置文件中该项为注释，代码默认取 1.0。减小它会缩窄允许通过的窗口；原判定仍使用 `solver.top2.max_out_error = 1.8`。这项复核依赖板位和时延预测，并不提供实际命中反馈。

## 二、图像断流时的目标超时保护

| 情况 | 处理方式 |
| :--- | :--- |
| 有新帧，但没有匹配到目标（沿用上游） | 跟踪器按帧间隔 `dt` 将 `tracker.lost_time_thres` 换算为丢帧阈值。由 `TRACKING` 进入 `TEMP_LOST` 时仍允许短时预测，持续丢失则进入 `LOST`。 |
| 不再收到新帧（XZ 新增） | 丢帧计数无法推进。[`timerCallback()`](src/armor_solver_node.cpp) 每 4 ms 独立检查当前时间与目标帧时间戳之差。超过同一个阈值（0.3 s）后，不再用旧目标解算。 |
| 无有效瞄准点（XZ 新增） | `top0` 没有朝向允许范围内的装甲板时解算返回 `IDLE`。`IDLE`、数值非有限或 `distance < 0` 一律按无目标下发（`distance = -1`、`fire_advice = false`），不再计算开火建议；等板预测在 `\|w\| < 1e-6` 时也按无目标处理，避免除零。 |
| 未处于自瞄模式 / 解算器未就绪（XZ 新增） | `timerCallback()` 同样按 250 Hz 发布无目标指令，电控收到 `distance < 0` 会清除残留的开火建议。 |

超时后，定时器继续发布无目标指令：`distance = -1`、`id = "0"`、`pitch = yaw = 0`、`fire_advice = false`。这与等板时保留瞄准点不同，也不会在定时器里强制重置 EKF。

视觉端在[步兵协议](../../rm_hardware_driver/rm_serial_driver/src/protocol/infantry_protocol.cpp)发送前再做一层兜底：`pitch/yaw/distance` 出现非有限值或 `distance <= 0` 时按 `distance = -1`、`fire = 0` 发送；电控侧 `Telemetry_AutoAim_Parse` 同样拒收非有限值，只清除 `fire`、不更新姿态。

## 三、参数适配

以下是[解算参数](../../rm_bringup/config/node_params/armor_solver_params.yaml)中已有参数的调整，不是新的运动模型。表中参数均位于 `solver` 下。

| 参数 | QD_Vision2026 | XZ_Vision2027 | 原因 |
| :--- | :--- | :--- | :--- |
| `top2.activate_threshold` / `deactivate_threshold` | 500 / 450 °/s | 150 / 120 °/s | 云台跟不上高速转动的板时，提前转入等板；使用不同的升降级阈值，避免临界转速附近频繁切换。 |
| `top0.max_orientation_angle` | 58.88° | 40° | 减少追踪偏转过大的侧向板。上一锁定板附近仍沿用额外放宽 15° 的逻辑。 |
| `controller_delay` | 0 s | 0.12 s | 将开火指令到出膛的延迟计入第二组预测。 |
| `angle_offset`（pitch / yaw） | 0° / 0° | +5° / −0.5° | 补偿本车的固定角度偏差，仅在水平距离 (0, 6) m、弹道补偿后高度 (−1, 1) m 范围内使用。 |

分级仍按目标角速度的绝对值逐级切换，达到升级阈值时升级，低于降级阈值时降级。`top1` 的 90 / 60 °/s 不变。`predict2send_delay` 仍为 0 s，弹道补偿器仍为 `ceres`。

**弹速来源**：`solver.bullet_speed` 配置为 23 m/s。串口回调会用大于 10 m/s 的上行值更新参数，但当前[步兵协议](../../rm_hardware_driver/rm_serial_driver/src/protocol/infantry_protocol.cpp)填的是常量 25 m/s，不是实测弹速。解算器对变化的输入做一阶低通滤波（系数 0.3），实际采用值见 `GimbalCmd.bullet_speed`。

## 四、xz::auto_aim::ArmorSolverNode

### 输入与发布话题

- 输入：[识别节点](../armor_detector/README.md)通过共享状态机写入 `ArmorFrame`，解算线程调用 `waitAndPopLatestArmorFrame()` 获取最新帧，不订阅调试话题 `armor_detector/armors`。另使用 TF 和 `serial/receive`（`rm_interfaces/msg/SerialReceiveData`）。
- 输出：`armor_solver/armors`（变换后的装甲板）、`armor_solver/target`（目标状态）、`armor_solver/measurement`（观测量）和 `armor_solver/cmd_gimbal`（云台指令）。
- 调试：当前 `debug: true`，发布 `armor_solver/result_img` 重投影图。XZ 在关闭调试时不再启动结果图发布线程。

### Tracker 与 ExtendedKalmanFilter（沿用上游）

[解算节点](src/armor_solver_node.cpp)按帧时间戳将装甲板位姿变换到 `odom`，滤除距离超过 10 m 的装甲板。`enable_solveYawPnp: true` 时，用三分法求解装甲板 yaw。

[跟踪器](src/armor_tracker.cpp)初始化时选择离图像中心最近的目标，从 `DETECTING` 开始确认。跟踪时，对每个同 ID 的观测遍历候选板位，选马氏距离最小的板位，依次更新 EKF。当前实现没有额外的马氏距离拒绝阈值。

[整车模型](include/armor_solver/motion_model.hpp)支持两板、三板和四板布局。状态与观测分别为：

```text
状态 x = [xc, vxc, yc, vyc, zc, vzc, yaw, v_yaw, r, dr, dz1, dz2]
观测 z = [板中心方位角, 板中心俯仰角, 板中心距离, 板面 yaw]
```

前八维描述车心位置、速度、朝向和角速度，后四维描述基准半径、半径差和高度差。预测时按帧间隔外推车心和朝向；更新时先由候选板位还原板中心，再投影到观测空间。另有六维单板平移模型，仅 `top0` 可选，当前 `solver.use_armor_top: false`。

![卡尔曼滤波器的预测与更新](docs/Kalman_filter_model.png)
