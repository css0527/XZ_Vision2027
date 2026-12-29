# armor_detector

## xz::auto_aim::ArmorDetectorNode

识别图像中的装甲板，利用角点和相机内参解算相机坐标系下的三维位姿。XZ_Vision2027 沿用 QD_Vision2026 的两条识别分支，默认使用 YOLOv5。改动集中在相机输入和推理设备初始化，没有更换网络或重新设计后处理。

### 输入与输出

- [当前启动配置](../../rm_bringup/config/launch_params.yaml)为 `use_state_machine_camera: false`。节点订阅 `image_raw`（`sensor_msgs/msg/Image`）与 `camera_info`（`sensor_msgs/msg/CameraInfo`），内参未就绪时跳过当前图像。
- [识别节点](src/armor_detector_node.cpp)将帧头、装甲板、图像和内参组成 `ArmorFrame`，经进程内状态机交给[解算节点](../armor_solver/README.md)，并发布 `armor_detector/camera_info`。`armor_detector/set_mode`（`rm_interfaces/srv/SetMode`）用于设置模式。
- `debug: true` 时发布 `armor_detector/armors`（`rm_interfaces/msg/Armors`）。传统分支另有 `armor_detector/debug_lights`、`armor_detector/debug_armors`、`armor_detector/binary_img` 和 `armor_detector/number_img`。重投影图 `armor_solver/result_img` 由解算节点发布。

### 相机与标定适配

上游默认从状态机直接取图，初始化近、远两路相机。当前由 `HikCameraNode` 只初始化 `camera_6mm` 这一路，原图与内参可以分别检查。当前关闭序列号匹配，[驱动](../../rm_utils/src/driver/HikCamera.cpp)会依次尝试设备，选择首个能打开的相机。[相机参数](../../rm_bringup/config/node_params/camera_driver_params.yaml)中，该路 `ReverseXY` 从 `false` 改为 `true`，曝光从 1000 µs 调整到 5000 µs，以适配安装方向和采集条件。

[相机标定文件](../../rm_bringup/config/camera_info.yaml)更新了内参和畸变系数；`gimbal2camera.xyz` 的 z 分量从 −0.0603874 m 改为 +0.0603874 m，并启用了 `enable_dynamic_camera_tf`。前者影响 PnP，外参影响解算节点将结果变换至 `odom` 的过程。两路相机配置目前都指向这一份标定文件，文件中的 `camera_name` 为 `camera_8mm`，不能仅按配置名判断镜头或标定是否匹配。

## YOLOv5（默认 `detector: yolo`）

[YOLOv5 检测器](src/yolov5_detector.cpp)使用 OpenVINO 加载 `model/IR/0526.xml` 和 `0526.bin`。输入图像等比缩放后放在 640 × 640 画布的左上角，其余区域填黑。网络输出四角点、置信度、颜色和类别。检测器按置信度和敌方颜色过滤候选，恢复原图角点，区分大小装甲板并进行非极大值抑制（NMS），再交给[位姿解算器](src/armor_pose_estimator.cpp)做 PnP。

- **沿用上游**：[识别参数](../../rm_bringup/config/node_params/armor_detector_params.yaml)中 `yolo.conf_threshold = 0.65`、`yolo.nms_threshold = 0.45`，模型和后处理不变。
- **XZ 的设备适配**：`initYoloDetector()` 优先使用配置的 `GPU`。若构造检测器时抛出 `std::exception`，再用同一模型和参数在 CPU 上重试，避免因 GPU 不可用而直接退出。只在初始化时回退，不会在推理过程中切换设备，也不处理模型文件缺失。

## TraditionalDetector（仅 `detector: tradition`）

相较上游，传统分支将 `binary_thres` 从 80 调到 180，以缩小参与灯条提取的亮区；将 `use_pca` 从 `false` 改为 `true`，用已有的 PCA 方法修正灯条端点。数字分类阈值 `classifier_threshold` 为 0.7，`ignore_classes` 为 `["negative"]`。**二值化和 PCA 不会作用于默认的 YOLOv5 检测结果。**

### preprocessImage
预处理

| ![](docs/raw.png) | ![](docs/hsv_bin.png) | ![](docs/gray_bin.png) |
| :---------------: | :-------------------: | :--------------------: |
|       原图        |    通过颜色二值化     |     通过灰度二值化     |

由于一般工业相机的动态范围不够大，导致若要能够清晰分辨装甲板的数字，得到的相机图像中灯条中心就会过曝，灯条中心的像素点的值往往都是 R=B。根据颜色信息来进行二值化效果不佳，因此此处选择了直接通过灰度图进行二值化，将灯条的颜色判断放到后续处理中。

### findLights
寻找灯条

通过 findContours 得到轮廓，再通过 minAreaRect 获得最小外接矩形，对其进行长宽比和倾斜角度的判断，可以高效的筛除形状不满足的亮斑。

对轮廓点的 R、B 分量分别求和。两者之差的绝对值除以轮廓点数，超过 `light.color_diff_thresh` 才判定颜色：`sum_r > sum_b` 为红色，否则为蓝色。未超过阈值时保留白色标记。

| ![](docs/red.png) | ![](docs/blue.png) |
| :---------------: | :----------------: |
| 提取出的红色灯条  |  提取出的蓝色灯条  |

### matchLights
配对灯条

根据 `detect_color` 选择对应颜色的灯条进行两两配对，首先筛除掉两条灯条中间包含另一个灯条的情况，然后根据两灯条的长度之比、两灯条中心的距离、配对出装甲板的倾斜角度来筛选掉条件不满足的结果，得到形状符合装甲板特征的灯条配对。

### NumberClassifier
数字分类器

#### extractNumbers
提取数字

| ![](docs/num_raw.png) | ![](docs/num_warp.png) | ![](docs/num_roi.png) | ![](docs/num_bin.png) |
| :-------------------: | :--------------------: | :-------------------: | :-------------------: |
|         原图          |        透视变换        |         取ROI         |        二值化         |

将每条灯条上下的角点拉伸到装甲板的上下边缘作为待变换点，进行透视变换，再对变换后的图像取ROI。考虑到数字图案实质上就是黑色背景+白色图案，所以此处使用了大津法进行二值化。

#### Classify
分类

传统分支使用上游的 LeNet-5 网络进行数字分类。上游训练时加入了椒盐噪声，以适应暗光环境。

网络结构：

![](docs/model.svg)

效果图：

![](docs/classify.png)

### 角点矫正

在原版rm_vision中，使用旋转矩形的上顶点作为灯条角点，这种方法很受二值化图像的影响，当给不同的二值化阈值或者环境光照不均匀时，识别到的角点位置会发生变化，如图旋转矩形顶点1和2。这会导致角点实际坐标与types.hpp中定义的物体坐标不对应，影响到PnP的准确性。

| ![](docs/origin1.png) | ![](docs/origin2.png) | ![](docs/pca2.png) | ![](docs/pca1.png) |
| :-------------------: | :--------------------: | :-------------------: | :-------------------: |
|         旋转矩形顶点1          |       旋转矩形顶点2        |         PCA1         |        PCA2         |

为了解决这个问题，传统分支使用 PCA 方法对灯条的角点进行矫正，先利用[主成分分析](https://docs.opencv.org/4.x/d1/dee/tutorial_introduction_to_pca.html)(Principal Component Analysis, PCA)方法获取灯条的对称轴，然后根据沿着对称轴方向寻找上下两个亮度变化最大的点（通常是图PCA2中那样的明暗交界处），作为灯条的角点。

如图PCA1和PCA2所示，这种方法获得的角点在不同光照下表现出一致性，可以提高PnP的准确性。

## BA 优化（历史方案）

当前未启用 BA。装甲板 yaw 由[解算节点](../armor_solver/README.md)使用三分法求解，以下为上游方案示意。

![](docs/BA.png)

<!-- 根据RoboMaster机器人制作规范，非平衡机器人在平地上，每块装甲板相对地面坐标系的姿态角应为Roll=0，Pitch=15°，Yaw=$\theta$，其中只有Yaw角度是未知的。可以根据这个特征求取装甲板的Yaw角度，参考上海交通大学2023年全国赛青工会上的展示。

我们使用BA优化的方式来求取Yaw角度，BA（光束法平差，Bundle Adjustment）优化是一种特殊的最小二乘问题，其通过最小化重投影误差来求取相机位姿。

假设装甲板Yaw角度为$\theta$，相机系下装甲板位姿为$(R^{camera}_{armor},t^{camera}_{armor})$，IMU系下相机姿态为$R^{imu}_{camera}$，相机内参为$K$，装甲板第$i$个角点在装甲板坐标系下为$P^{armor}_i$

则易得$R^{camera}_{armor}$为$\theta$的一元函数值
$$
R^{camera}_{armor} = {R^{imu}_{camera}}^T ·R^{imu}_{armor}=R^{camera}_{imu}·R(Z,\theta)·R(Y,15°)·R(X,0)=f(\theta)
$$
装甲板角点在图像中的未归一化投影坐标为：
$$
P^{img}_i=K·(R^{camera}_{armor}·P^{armor}_i+t^{camera}_{armor})
$$
其中$t^{camera}_{armor}$可用PnP的结果

设每个角点在图像中识别到的坐标为$P^{det}_i$，则有误差函数：
$$
e(\theta)=\sum^{n}_{i}||P^{det}_i-\frac{P^{img}_i}{P^{img}_i.z}||^2
$$
最小化该误差函数即可得到优化后的Yaw角度$\hat{\theta}$
$$
\hat{\theta}={argmin}_{\theta} \space e(\theta)
$$


可以使用各类数值优化方法，例如最速下降、高斯牛顿等方法求解，但更推荐使用一些现成的优化库，例如G2O、Ceres实现该问题的求解
 -->
