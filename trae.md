# Stereo USB Camera RTAB-Map SLAM 项目

## 📋 项目概述

这是一个 **ROS2 双目相机 SLAM 包**，实现从 USB 双目相机采集图像、立体校正，然后使用 [rtabmap](https://github.com/introlab/rtabmap) 进行实时定位与建图（Simultaneous Localization and Mapping）。

---

## 🏗️ 系统架构

```
┌─────────────────────────────────────────────────────────────────────────┐
│                          系统数据流                                      │
└─────────────────────────────────────────────────────────────────────────┘

  USB双目相机 (/dev/video41)                    标定文件 (YAML)
         │                                           │
         ▼                                           ▼
  ┌──────────────────┐                    ┌─────────────────────┐
  │ VideoCapture     │                    │ stereo_camera_      │
  │ (V4L2 驱动)      │                    │ publisher.py        │
  │ 1280x480 MJPG    │                    │                    │
  └────────┬─────────┘                    │ • 加载 intrinsics   │
           │                              │ • 加载 extrinsics   │
           │  raw frame                   │ • 立体校正映射      │
           ▼                              │ • 图像校正发布      │
  ┌──────────────────┐                    └────────┬──────────┘
  │ 图像分割          │                             │
  │ [:, :640] = 左    │                             │
  │ [:, 640:] = 右    │                             │
  └────────┬─────────┘                             │
           │                                       │
           ▼                                       │
  ┌──────────────────┐                    ┌──────▼───────────┐
  │ cv2.remap        │                    │   CameraInfo     │
  │ (立体校正)        │                    │   (内参+外参)     │
  └────────┬─────────┘                    └──────────────────┘
           │                                       │
           ▼                                       │
  ┌──────────────────┐                             │
  │ 左右校正图像      │                             │
  │ 640x480 BGR8      │                             │
  └────────┬─────────┘                             │
           │                                       │
           ▼                                       ▼
  ┌──────────────────────────────────────────────────────────┐
  │                   ROS2 Topics                            │
  │  /stereo_camera/left/image_rect    (Image)               │
  │  /stereo_camera/right/image_rect   (Image)               │
  │  /stereo_camera/left/camera_info   (CameraInfo)          │
  │  /stereo_camera/right/camera_info  (CameraInfo)           │
  └────────────────────────┬───────────────────────────────┘
                           │
                           ▼
  ┌──────────────────────────────────────────────────────────┐
  │                    rtabmap (立体模式)                    │
  │                                                          │
  │  ├── 双目里程计 (Stereo Odometry)                        │
  │  │     └→ 输出 odom → base_link 变换                     │
  │  │                                                       │
  │  ├── 双目稠密匹配 (Stereo Dense Matching)                │
  │  │     └→ SGBM 算法计算深度/视差                         │
  │  │                                                       │
  │  ├── 环路检测 (Loop Closure Detection)                   │
  │  │     └→ 基于外观和几何的闭环识别                       │
  │  │                                                       │
  │  └── 建图 (Mapping)                                      │
  │        └→ 生成 3D 点云地图                               │
  └────────────────────────┬───────────────────────────────┘
                           │
                           ▼
  ┌──────────────────────────────────────────────────────────┐
  │                      TF 树                               │
  │                                                          │
  │     map ──→ odom ──→ base_link ──→ camera_link           │
  │                                                          │
  │  static_transform_publisher:                            │
  │    base_link → camera_link                              │
  │    位置: (0, 0, 0)                                      │
  │    四元数: (-0.5, 0.5, -0.5, 0.5)                       │
  └──────────────────────────────────────────────────────────┘
                           │
                           ▼
                     RViz 可视化
                  (点云地图 + TF)
```

---

## 📁 目录结构

```
stereo_usb_camera/
├── .git/                              # Git 版本控制
├── launch/
│   └── stereo_rtabmap.launch.py       # 启动文件 (启动所有节点)
├── scripts/                           # 脚本目录 (预留)
├── stereo_usb_camera/
│   ├── __init__.py
│   └── stereo_camera_publisher.py    # ⭐ 核心节点：相机发布器
├── resource/                          # 资源目录
├── package.xml                        # ROS2 包清单
├── setup.py                           # Python 包安装配置
├── setup.cfg                          # 构建配置
└── tech.doc                           # 技术文档 (坐标系修复记录)
```

---

## 🔧 核心模块详解

### 1. stereo_camera_publisher.py

这是整个系统的数据源头，实现双目相机的采集、校正和发布。

#### 1.1 标定文件加载

```python
def load_opencv_yaml(path):
    """从 OpenCV YAML 文件加载双目标定参数"""
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    data = {}
    for name in ['M1', 'D1', 'M2', 'D2', 'R1', 'R2', 'P1', 'P2', 'R', 'T']:
        node = fs.getNode(name)
        if node.empty():
            continue
        data[name] = node.mat()
    fs.release()
    return data
```

**标定参数说明**：

| 参数 | 含义 | 用途 |
|------|------|------|
| M1, M2 | 左/右相机内参矩阵 (3x3) | 相机固有参数 |
| D1, D2 | 左/右相机畸变系数 | 去除镜头畸变 |
| R1, R2 | 左/右校正旋转矩阵 (3x3) | 立体校正旋转 |
| P1, P2 | 左/右投影矩阵 (3x4) | 包含内参+基线信息 |
| R | 左右相机相对旋转矩阵 | 相机间姿态 |
| T | 左右相机相对平移向量 | 相机间基线 |

#### 1.2 校正映射预计算

```python
# 从投影矩阵提取左右相机内参
K1 = np.array([
    [P1[0,0], 0, P1[0,2]],
    [0, P1[1,1], P1[1,2]],
    [0, 0, 1]
], dtype=np.float64)

# 预计算校正映射表 (只计算一次!)
map1_l, map2_l = cv2.initUndistortRectifyMap(M1, D1_np, R1_cv, K1, img_size, cv2.CV_16SC2)
map1_r, map2_r = cv2.initUndistortRectifyMap(M2, D2_np, R2_cv, K2, img_size, cv2.CV_16SC2)
```

**为什么要预计算映射表？**
- `initUndistortRectifyMap` 只在初始化时调用一次
- 运行时只需 `cv2.remap()` 查表即可，效率极高
- 避免每帧都进行复杂的畸变校正计算

#### 1.3 图像采集与发布

```python
# V4L2 驱动配置
self.cap = cv2.VideoCapture(camera_device, cv2.CAP_V4L2)
self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)   # 双目拼接宽度
self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)   # 高度
self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)       # 最小化缓冲区，降低延迟

# 图像分割 (左相机: 前640像素, 右相机: 后640像素)
left_raw = frame[:, :640]
right_raw = frame[:, 640:]

# 立体校正
left_rect = cv2.remap(left_raw, self._map1_l, self._map2_l, cv2.INTER_LINEAR)
right_rect = cv2.remap(right_raw, self._map1_r, self._map2_r, cv2.INTER_LINEAR)

# 发布
self.left_rect_pub.publish(left_msg)
self.right_rect_pub.publish(right_msg)
self.left_info_pub.publish(self.left_info_msg)
self.right_info_pub.publish(self.right_info_msg)
```

#### 1.4 参数配置

| 参数 | 默认值 | 说明 |
|------|--------|------|
| camera_device | `/dev/video41` | V4L2 设备节点 |
| intrinsics_path | `.../intrinsics.yml` | 内参文件路径 |
| extrinsics_path | `.../extrinsics.yml` | 外参文件路径 |
| frame_id | `camera_link` | 坐标系 ID |
| fps | 30.0 | 发布频率 |
| exposure_auto | True | 自动曝光 |
| exposure_absolute | 400 | 手动曝光值 |

---

### 2. stereo_rtabmap.launch.py

启动文件，负责启动所有相关节点和配置。

#### 2.1 节点启动顺序

```python
# 1. 双目相机发布器
Node(
    package='stereo_usb_camera',
    executable='stereo_camera_publisher',
    name='stereo_camera_publisher',
    parameters=[...]
)

# 2. TF 静态变换发布器
Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    name='base_to_camera_transform',
    arguments=[
        '0', '0', '0',              # x, y, z
        '-0.5', '0.5', '-0.5', '0.5',  # 四元数 qx, qy, qz, qw
        'base_link',
        'camera_link'
    ]
)

# 3. rtabmap SLAM
IncludeLaunchDescription(
    PythonLaunchDescriptionSource([rtabmap_launch_path]),
    launch_arguments={...}
)
```

#### 2.2 TF 坐标系变换

**这是项目中最关键、也最容易出问题的部分！**

```
base_link ──[旋转]──→ camera_link

四元数 (-0.5, 0.5, -0.5, 0.5) 执行的旋转：
• 将机器人坐标系转换为 OpenCV 相机光学坐标系
• 使得 camera_link 的 Z 轴朝前（镜头方向）
```

**为什么要旋转？**

| 坐标系标准 | X 轴 | Y 轴 | Z 轴 |
|-----------|------|------|------|
| 机器人坐标系 (REP-103) | 机器人前方 | 机器人左侧 | 朝上(天) |
| OpenCV 光学坐标系 | 图像右侧 | 图像下方 | 镜头正前方 |

这两个标准从定义上就完全不同，必须通过 TF 变换强制转换。

#### 2.3 rtabmap.launch 安装说明

> ⚠️ **重要说明**：
> 
> 项目中调用的 `rtabmap.launch` 是通过 `apt` 安装的，位于：
> ```
> /opt/ros/humble/share/rtabmap_launch/launch/
> ```
> 
> 在 `rtab_ws` 工作空间中也有 rtabmap 的源码，但那是**未编译的版本**，仅供学习参考。
> 
> - ✅ **具体启动方式和参数，以 apt 安装的版本为准**
> - 📚 **学习 rtabmap 内部逻辑时，可参考源码**：`~/rtab_ws/src/rtabmap_ros/` 和 `~/rtab_ws/src/rtabmap/`

### 2.4 rtabmap vs rtabmap_ros 区别

> 在 `~/rtab_ws/src/` 下有两个 rtabmap 相关目录，理解它们的区别很重要：

| 对比项 | `rtabmap` (核心库) | `rtabmap_ros` (ROS接口) |
|--------|-------------------|------------------------|
| **位置** | `~/rtab_ws/src/rtabmap/` | `~/rtab_ws/src/rtabmap_ros/` |
| **功能** | SLAM 核心算法实现 | ROS2 封装和节点 |
| **语言** | C++ | C++ / Python |
| **用途** | 纯算法，可独立运行 | 给算法套上 ROS2 的壳 |

#### 目录结构

**`rtabmap/` - 核心库**
```
├── corelib/          # 核心算法
│   ├── Memory.cpp    # 记忆管理
│   ├── RGBD_Slam.cpp # SLAM 主逻辑
│   └── GlobalMap.cpp # 全局地图
├── guilib/           # GUI界面
├── app/              # 命令行应用
└── tools/            # 工具
```

**`rtabmap_ros/` - ROS 接口**
```
├── rtabmap_slam/        # SLAM 主节点
├── rtabmap_odom/       # 里程计节点
├── rtabmap_launch/      # 启动文件
├── rtabmap_viz/         # 可视化节点
├── rtabmap_util/        # 地图管理等工具
├── rtabmap_sync/        # 话题同步
├── rtabmap_msgs/       # 消息定义
├── rtabmap_conversions/ # 消息转换
└── rtabmap_demos/       # 示例launch
```

#### 调用关系

```
你的 launch 文件
       │
       ▼
rtabmap_launch/launch/rtabmap.launch.py  (apt安装)
       │
       ▼
┌──────────────────────────────┐
│     rtabmap_ros 节点         │
│  (rtabmap_slam, rtabmap_odom)│
└──────────────┬───────────────┘
               │ 调用
               ▼
┌──────────────────────────────┐
│     rtabmap 核心库            │
│   (SLAM 算法实现)             │
└──────────────────────────────┘
```

> 💡 **总结**：
> - `rtabmap` = 纯算法
> - `rtabmap_ros` = ROS 封装层
> - 你的 launch 实际调用的是 `rtabmap_ros`，它内部会调用 `rtabmap` 核心库

### 2.5 rtabmap 参数配置

```python
rtabmap_args = (
    # 基础配置
    '--Rtabmap/DetectionRate 0'              # 0 = 被动模式，由里程计触发
    '--Mem/RehearsalSimilarity 1.0'          # 地图融合相似度阈值

    # 立体匹配配置
    '--Stereo/DenseStrategy 1'               # 1 = SGBM 稠密匹配
    '--StereoSGBM/MinDisparity 0'            # 最小视差
    '--StereoSGBM/NumDisparities 64'        # 视差搜索范围 (必须被16整除)
    '--StereoSGBM/BlockSize 9'               # 匹配块大小 (奇数)
    '--StereoSGBM/P1 2000'                   # 平滑惩罚参数1
    '--StereoSGBM/P2 8000'                   # 平滑惩罚参数2 (P2 > P1)
    '--StereoSGBM/Disp12MaxDiff 1'           # 左右视差一致性检查
    '--StereoSGBM/PreFilterCap 63'           # 预滤波截断值
    '--StereoSGBM/UniquenessRatio 12'        # 唯一性比率
    '--StereoSGBM/SpeckleWindowSize 150'     # 斑点滤波窗口大小
    '--StereoSGBM/SpeckleRange 12'           # 斑点滤波范围

    # 深度过滤
    '--RGBD/DepthMin 0.3'                    # 最小深度 (米)
    '--RGBD/DepthMax 5.0'                    # 最大深度 (米)

    # 点云降噪
    '--Grid/NoiseFilteringRadius 0.08'        # 噪声滤波半径
    '--Grid/NoiseFilteringMinNeighbors 3'    # 最小邻居数
)
```

**rtabmap launch 参数**：

```python
'stereo': 'true'                     # 启用立体模式
'rtabmap_viz': 'false'               # 禁用 rtabmap 可视化 (用 rviz)
'rviz': 'true'                       # 启用 RViz 可视化
'frame_id': 'base_link'              # 基准坐标系
'odom_frame_id': 'odom'              # 里程计坐标系
'map_frame_id': 'map'                # 地图坐标系

# 话题映射
'left_image_topic': '/stereo_camera/left/image_rect'
'right_image_topic': '/stereo_camera/right/image_rect'
'left_camera_info_topic': '/stereo_camera/left/camera_info'
'right_camera_info_topic': '/stereo_camera/right/camera_info'

'approx_sync': 'false'               # 精确时间同步
'wait_for_transform': '1.0'          # 等待 TF 超时时间
```

---

## 🚀 使用方法

### 编译

```bash
cd ~/rtab_ws
colcon build --packages-select stereo_usb_camera
source install/setup.bash
```

### 运行

```bash
# 默认配置
ros2 launch stereo_usb_camera stereo_rtabmap.launch.py

# 指定相机设备
ros2 launch stereo_usb_camera stereo_rtabmap.launch.py camera_device:=/dev/video2

# 调整帧率
ros2 launch stereo_usb_camera stereo_rtabmap.launch.py fps:=15.0

# 手动曝光
ros2 launch stereo_usb_camera stereo_rtabmap.launch.py exposure_auto:=false exposure_absolute:=200
```

### 查看话题

```bash
# 列出所有相关话题
ros2 topic list | grep stereo

# 查看图像话题
ros2 topic hz /stereo_camera/left/image_rect

# 查看相机信息
ros2 topic echo /stereo_camera/left/camera_info --no-arr
```

---

## 🔍 故障排查

### 1. 相机无法打开

```bash
# 检查 V4L2 设备
v4l2-ctl --list-devices

# 检查设备权限
ls -la /dev/video*
```

### 2. 图像畸变严重

- 检查标定文件路径是否正确
- 重新进行相机标定
- 确认使用的是同一组标定参数

### 3. SLAM 效果差

- 调整 SGBM 参数增加视差范围
- 检查光照条件（曝光参数）
- 确认 TF 变换正确（camera_link 朝前）
- 调整深度范围 (`DepthMin`/`DepthMax`)

### 4. 查看 TF 树

```bash
# 可视化 TF 树
ros2 run rqt_tf_tree rqt_tf_tree

# 查看特定变换
ros2 run tf2_ros static_transform_publisher echo base_link camera_link
```

---

## 📊 技术参数汇总

### 相机配置
| 项目 | 值 |
|------|-----|
| 分辨率 | 1280x480 (拼接) / 640x480 (单相机) |
| 格式 | MJPG |
| 帧率 | 30 FPS |
| 驱动 | V4L2 |

### rtabmap 配置
| 项目 | 值 |
|------|-----|
| 模式 | 立体 (Stereo) |
| 视差范围 | 64 |
| 深度范围 | 0.3m - 5.0m |
| 降噪 | 半径 0.08m, 邻居 ≥3 |

---

## 📝 注意事项

1. **标定文件硬编码**：目前标定文件路径是硬编码的，建议改为launch参数
2. **相机设备号**：需要根据实际连接的相机修改 `/dev/video41`
3. **坐标系问题**：任何 SLAM 方向问题，优先检查 TF 变换
4. **SGBM 参数**：参数对 SLAM 效果影响很大，需要根据场景调优

---

## 🔗 相关项目

- [rtabmap](https://github.com/introlab/rtabmap) - 实时外观建图
- [rtabmap_ros](https://github.com/introlab/rtabmap_ros) - ROS 接口
- [binocular_camera_solution](https://github.com/yuuKiwAw/binocular_camera_solution) - 双目标定