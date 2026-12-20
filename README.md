# FishBot | 2D 激光雷达与单目视觉融合行人测距

**ROS 2 Humble · C++ · Python · OpenCV · YOLOv8n · PyQt5**

FishBot 在两轮差速小车上实时检测行人，并为每个检测框寻找对应的激光雷达回波。相机负责识别画面中的人，雷达提供距离。系统将两路数据按时间和空间对齐，输出行人在雷达坐标系下的测量点、距离及关联状态。

[实车回放结果](#实车回放结果) · [快速启动](#快速启动) · [输出接口](#输出接口) 

## 融合流程

```mermaid
flowchart TD
    A["单目相机 · 480×320"] --> B["图像转正"]
    B --> C["YOLOv8n 行人检测"]
    D["2D 激光雷达"] --> E["偏航校正"]
    E --> F["自适应断点聚类"]
    B --> G["时间对齐与像素投影"]
    F --> G
    C --> H["检测框与雷达簇关联"]
    G --> H
    H --> I["行人距离、坐标与拒配原因"]
    H --> J["融合图像"]
```

一个行人框内可能同时出现腿部、墙面和家具的回波。直接取框内最近点容易选中前景障碍物，取全部点的平均值又可能混入背景。系统先把相邻回波分成簇，再判断哪些簇与检测框相符。

1. **[雷达聚类](src/lidar_cluster_detector/include/lidar_cluster_detector/clustering.hpp)** 将极坐标转换为平面坐标。相邻有效点的扫描索引差不超过 2，且点间距满足自适应阈值时归入同一簇。默认阈值为 `0.06 + 0.02 × min(r₁, r₂)` 米。完整扫描还会检查首尾簇能否合并，随后按点数和宽度筛选。
2. **[时间对齐与投影](src/lidar_camera_fusion/src/projection_node.cpp)** 将校正后的扫描与相机帧按时间戳配对，使用 [V7 标定参数](src/lidar_camera_fusion/config/FishBot_V7_candidate.yaml) 把扫描平面上的点变换到相机坐标系，再投影到转正图像。保留每个点的簇编号、像素位置和原始距离。
3. **[行人检测](src/fishbot_person/person_node.py)** 使用 YOLOv8n 提取 person 检测框。检测框与投影结果依据同一张相机图像的时间戳关联。
4. **[多目标关联](src/fishbot_person/association_node.py)** 根据框内点占比、水平位置、点数和簇宽度筛选候选，结合历史距离排除异常跳变。以 `1 − 关联得分` 为代价，用 SciPy 的 `linear_sum_assignment` 为检测框分配主簇，允许拒配，并检查可合并的分裂簇。
5. **距离估计** 对匹配簇的框内回波取距离中位数，选取最接近该中位数的实测点，输出它的距离和二维坐标。候选存在歧义时保留检测框并说明拒配原因。

## 实车回放结果

对约 65 秒的室内实车录包 `person_test_2` 进行离线对比。509 帧融合图像中，508 帧具备完整的对比输入，其中 420 帧检测到行人，88 帧没有行人框。三组实验使用同一批检测框和投影簇。

| 关联配置 | 至少输出一个距离的帧数 | 相邻帧距离跳变次数 |     |     |
| ---- | ----------: | --------: | --- | --- |
| 早期版本 |   264 / 420 |         4 |     |     |
| 当前配置 |   246 / 420 |         0 |     |     |


跳变统计仅比较原始帧号连续、两帧均只有一个检测框且均有有效距离的帧对，距离差超过 0.6 m 记一次。默认配置比早期版本少输出 18 帧距离，同时观察到的跳变从 4 次降至 0 次。拒配会减少可比较的帧对。该录包没有逐帧距离真值，以上数据仅反映输出覆盖情况与连续性，无法据此推算测距精度。

## 快速启动

### 1. 准备环境

实车环境为 Ubuntu 22.04、ROS 2 Humble 和 Python 3.10。使用配套单目相机、YDLIDAR 雷达和运行 micro-ROS 的 FishBot 底盘。雷达 SDK 随驱动源码提供。请先安装 ROS 2、colcon、rosdep 和 Docker，并完成 rosdep 初始化。

在仓库根目录执行以下命令。面板使用系统 Python，请确保 PyTorch、torchvision 和 Ultralytics 也安装在该解释器可访问的环境中。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
sudo apt install python3-pyqt5 python3-numpy python3-scipy python3-opencv python3-reportlab ros-humble-rqt-image-view
/usr/bin/python3 -c 'import cv2, cv_bridge, numpy, scipy, torch, torchvision, ultralytics, PyQt5, reportlab'
```

创建 `models/` 目录，将可信来源的 COCO YOLOv8n 权重放到 `models/yolov8n.pt`。也可以在启动前设置环境变量 `FISHBOT_WEIGHTS`，值为本地权重文件的绝对路径。模型权重与实车录包均未随仓库分发。

### 2. 编译并打开控制面板

```bash
./build_fishbot.sh
./start_fishbot.sh
```

[编译脚本](build_fishbot.sh) 执行 colcon 构建、检查 launch 参数、运行面板冒烟测试，并调用 [快捷方式脚本](make_shortcut.sh) 生成本机桌面入口。工作空间路径改变后请重新编译。日常使用直接运行 [启动脚本](start_fishbot.sh)。

打开面板后，[TF 启动文件](src/fishbot_bringup/launch/tf.launch.py) 自动启动里程计变换与机器人模型发布。关闭重复运行的驱动，接通设备后点击 **全部启动**，也可以单独启动相机、雷达或底盘控制。

| 模块 | 启动前检查 |
| --- | --- |
| 相机 | 原始图像为 480×320。当前安装方向需要旋转 180°，融合流程已处理。 |
| 雷达 | 串口桥监听 TCP 8889，设备连接后通过 `/tmp/tty_laser` 启动驱动。偏航校正只执行一次。 |
| 底盘 | micro-ROS Agent 使用 UDP 8888。面板以特权模式运行 `registry.cn-hangzhou.aliyuncs.com/fishros/micro-ros-agent:humble`，共享主机网络并挂载 `/dev` 和 `/dev/shm`。启动前请确认镜像可信。 |
| 融合 | [融合启动文件](src/fishbot_person/launch/association.launch.py) 启动投影、行人检测和关联节点。面板默认关闭静态背景学习。 |

### 3. 查看结果

在工作空间根目录另开终端执行以下命令，在 Image View 中选择 `/fusion/association_image`，显示旋转角度保持 **0°**。

```bash
source install/setup.bash
ros2 run rqt_image_view rqt_image_view
```

另开终端查看一次结构化输出。

```bash
source install/setup.bash
ros2 topic echo /fusion/targets --once
```

### 手机遥控

底盘上线后，将电脑与 iPhone 接入同一可信局域网。在面板中选择 **手机遥控 → 开启手机遥控**，用 Safari 扫码打开页面并解锁。遥控服务使用 HTTP 端口 8765，需要单独开启。

操作前确认车轮周围留有空间，停止其他速度控制节点。按住方向键移动，松开后发送零速度。电脑端在约 0.35 秒未收到有效控制输入后发送停车指令。通信故障可能影响指令送达，请保留实体断电手段，使用结束后关闭遥控服务。

## 输出接口

| 话题 | ROS 2 消息类型 | 用途 |
| --- | --- | --- |
| `/fishbot_camera_raw` | `sensor_msgs/msg/Image` | 相机原始图像 |
| `/scan`、`/scan_corrected` | `sensor_msgs/msg/LaserScan` | 原始扫描、偏航校正后的扫描 |
| `/fusion/person_boxes` | `vision_msgs/msg/Detection2DArray` | 转正图像上的行人框 |
| `/fusion/clusters` | [ClusterFrame](src/lidar_camera_fusion/msg/ClusterFrame.msg) | 雷达簇及投影点 |
| `/fusion/targets` | [TargetFrame](src/lidar_camera_fusion/msg/TargetFrame.msg) | 每个行人框的关联结果 |
| `/fusion/association_image` | `sensor_msgs/msg/Image` | 行人框、投影点与测距结果 |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 手机遥控速度指令 |

读取 [PersonMatch](src/lidar_camera_fusion/msg/PersonMatch.msg) 时先检查 `matched`。

- **匹配成功**时，`range_m` 表示从 `laser_link` 原点到目标表面测量点的平面距离。`x_m` 向前为正，`y_m` 向左为正，单位均为米。该距离与相机光心深度、人体中心距离有区别。
- **拒配**时，`cluster_id = -1`，距离和坐标为 `NaN`，具体原因见 `reason`。没有检测框时，`targets` 为空数组。
- **跨帧使用**时，`cluster_id` 只标识当前帧中的簇，不能用它判断前后两帧是否为同一人。



## 适用范围与代码来源

- V7 参数对应当前相机分辨率、安装朝向及雷达位置。更换传感器或调整安装姿态后，应重新核验标定和偏航补偿。
- 2D 雷达只扫描固定平面。近距离仅拍到腿部时，视觉模型可能漏检；远距离回波稀疏、多人遮挡或行人紧贴墙面时，系统可能拒配或误配。当前版本用于感知实验，不能单独承担避障制动功能。
- 项目沿用 FishROS 的[相机驱动](src/fishbot_camera)和[串口桥](src/ros_serial2wifi)，集成 [YDLIDAR 驱动及 SDK](src/ydlidar_ros2)。第三方代码和模型的使用与分发请遵循各自的许可条款。
