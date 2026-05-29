# Stereo USB Camera RTAB-Map SLAM

ROS2 双目相机 SLAM 项目，使用 rtabmap 进行实时定位与建图。

---

## 📋 目录

- [快速开始](#-快速开始)
- [环境安装](#-环境安装)
  - [ROS2 安装](#ros2-安装)
  - [rtabmap 安装](#rtabmap-安装)
  - [依赖安装](#依赖安装)
- [相机标定](#-相机标定)
- [运行方法](#-运行方法)
- [参数配置](#-参数配置)
- [故障排查](#-故障排查)
- [项目结构](#-项目结构)

---

## 🚀 快速开始

### 前提条件

- ROS2 Humble
- Ubuntu 22.04
- 双目 USB 相机（支持 V4L2）
- 已标定的相机参数文件

### 一键运行

```bash
# 1. 编译
cd ~/rtab_ws
colcon build --packages-select stereo_usb_camera
source install/setup.bash

# 2. 运行
ros2 launch stereo_usb_camera stereo_rtabmap.launch.py
```

---

## 🛠️ 环境安装

### ROS2 安装

#### 方法一：快速安装（推荐）

```bash
# 设置 locale
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# 添加 ROS2 apt 源
sudo apt update && sudo apt install -y software-properties-common
sudo add-apt-repository universe

# 添加 GPG 密钥
sudo apt update && sudo apt install -y curl gnupg lsb-release
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg

# 添加源
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(source /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 安装 ROS2
sudo apt update
sudo apt install -y ros-humble-desktop ros-humble-ros-base ros-humble-rtabmap-*

# 安装编译工具
sudo apt install -y python3-colcon-common-extensions python3-vcstool python3-rosdep

# 初始化 rosdep
sudo rosdep init
rosdep update

# 添加自动 source（可选）
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

#### 方法二：ARM/嵌入式平台安装

```bash
# 如果在 ARM 架构（如树莓派、NVIDIA Jetson）上安装，可能需要从源码编译
# 但大多数 ARM 设备可以直接使用 apt 安装 ros-humble-*

# 检查架构
dpkg --print-architecture
# 输出应为: arm64 或 armhf

# 安装 ROS2 base（更轻量）
sudo apt install -y ros-humble-ros-base

# 如果 ros-humble-rtabmap-* 在 ARM 上不可用，需要从源码编译
cd ~/rtab_ws/src
git clone https://github.com/introlab/rtabmap.git rtabmap
git clone https://github.com/introlab/rtabmap_ros.git rtabmap_ros
cd ..
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select rtabmap corelib guilib
colcon build --packages-select rtabmap_ros rtabmap_util rtabmap_launch
```

---

### rtabmap 安装

#### 通过 apt 安装（推荐）

```bash
# 安装 rtabmap 及相关包
sudo apt install -y ros-humble-rtabmap-*

# 验证安装
ros2 pkg list | grep rtabmap
# 应看到以下包:
# - rtabmap
# - rtabmap_conversions
# - rtabmap_odom
# - rtabmap_launch
# - rtabmap_slam
# - rtabmap_util
# - rtabmap_viz

# rtabmap.launch 文件位置
ls /opt/ros/humble/share/rtabmap_launch/launch/
```

#### 从源码安装

```bash
cd ~/rtab_ws/src

# 克隆 rtabmap 核心库
git clone https://github.com/introlab/rtabmap.git

# 克隆 rtabmap_ros
git clone https://github.com/introlab/rtabmap_ros.git

# 安装依赖
cd ~/rtab_ws
rosdep install --from-paths src --ignore-src -r -y

# 编译
colcon build --packages-select rtabmap
colcon build --packages-select rtabmap_ros rtabmap_launch rtabmap_util rtabmap_slam rtabmap_odom

# source
source install/setup.bash
```

**注意**：从源码安装的版本位于 `~/rtab_ws/src/rtabmap/` 和 `~/rtab_ws/src/rtabmap_ros/`，**仅供学习参考**。实际运行时使用的是 apt 安装的版本。

---

### 依赖安装

```bash
# OpenCV（通常 ROS2 已包含）
sudo apt install -y libopencv-dev python3-opencv

# PCL 点云库
sudo apt install -y libpcl-dev

# Eigen 线性代数库
sudo apt install -y libeigen3-dev

# 相机驱动（V4L2 通常已内置）
# 如果使用特定相机，可能需要额外驱动
sudo apt install -y v4l-utils
```

---

## 📷 相机标定

### 标定工具

使用 [binocular_camera_solution](https://github.com/yuuKiwAw/binocular_camera_solution) 进行标定：

```bash
# 克隆标定工具
cd ~
git clone https://github.com/yuuKiwAw/binocular_camera_solution.git
cd binocular_camera_solution

# 安装依赖
pip install -r requirements.txt

# 运行拍照程序，拍完后记住图片路径，一般是binocular_camera_solution/save_img/（某日期）
cd ~/binocular_camera_solution
python3 binocular_camera_shutter.py

#将本仓库下提供的make_xml.py文件放置在binocular_camera_solution/save_img/（某日期）下
python3 make_xml.py
```
#运行标定程序
cd ~/binocular_camera_solution/save_img/（某日期）

../../build/stereo_calib \
    -w=9 \
    -h=6 \
    -s=27.0 \
    stereo_calib.xml
    
### 标定参数文件

标定后会生成以下文件：
- `intrinsics.yml` - 内参（左相机、右相机内参 + 畸变系数）
- `extrinsics.yml` - 外参（左右相机相对位置）

**项目默认路径**（可在 launch 文件中修改）：
```python
intrinsics_path = '/home/elf/binocular_camera_solution/save_img/（某日期）/intrinsics.yml'
extrinsics_path = '/home/elf/binocular_camera_solution/save_img/（某日期）/extrinsics.yml'
```

---

## ▶️ 运行方法

### 基础运行

```bash
# 激活环境
source /opt/ros/humble/setup.bash
source ~/rtab_ws/install/setup.bash

# 启动
ros2 launch stereo_usb_camera stereo_rtabmap.launch.py
```

### 常用参数

```bash
# 指定相机设备
ros2 launch stereo_usb_camera stereo_rtabmap.launch.py camera_device:=/dev/video2

# 指定帧率
ros2 launch stereo_usb_camera stereo_rtabmap.launch.py fps:=15.0

# 手动曝光
ros2 launch stereo_usb_camera stereo_rtabmap.launch.py \
    exposure_auto:=false \
    exposure_absolute:=200

# RViz 可视化
rviz2 -d ~/rtab_ws/src/stereo_usb_camera/rviz/stereo_rtabmap.rviz
```

### 查看话题

```bash
# 列出所有相关话题
ros2 topic list | grep stereo

# 查看图像话题帧率
ros2 topic hz /stereo_camera/left/image_rect

# 查看相机信息
ros2 topic echo /stereo_camera/left/camera_info --no-arr

# 查看 rtabmap 状态
ros2 run rtabmap_util rtabmap_statistics
```

### 查看 TF 树

```bash
# 可视化 TF 树
ros2 run rqt_tf_tree rqt_tf_tree

# 查看特定变换
ros2 run tf2_ros static_transform_publisher echo base_link camera_link
```

---

## ⚙️ 参数配置

### 主要参数说明

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `Grid/RangeMin` | 0.3 m | 最小深度 |
| `Grid/RangeMax` | 3.0 m | 最大深度 |
| `Grid/NoiseFilteringRadius` | 0.15 m | 噪点过滤半径 |
| `Grid/NoiseFilteringMinNeighbors` | 2 | 最小邻居数 |
| `Grid/MinGroundHeight` | -0.5 m | 地面最小高度 |
| `Grid/MaxGroundHeight` | 0.5 m | 地面最大高度 |
| `StereoSGBM/NumDisparities` | 64 | 视差搜索范围 |
| `StereoSGBM/BlockSize` | 9 | SGBM 块大小 |

### 修改参数

编辑 `launch/stereo_rtabmap.launch.py` 中的 `rtabmap_args`：

```python
rtabmap_args = (
    '--Grid/RangeMin 0.3 '
    '--Grid/RangeMax 3.0 '
    '--Grid/NoiseFilteringRadius 0.15 '
    '--Grid/NoiseFilteringMinNeighbors 2 '
    '--StereoSGBM/NumDisparities 128 '  # 增大视差范围
    ...
)
```

---

## 🔧 故障排查

### 相机无法打开

```bash
# 检查 V4L2 设备
v4l2-ctl --list-devices

# 查看设备权限
ls -la /dev/video*
```

### 图像畸变严重

- 检查标定文件路径是否正确
- 重新进行相机标定
- 确认使用的是同一组标定参数

### SLAM 效果差

- 调整 SGBM 参数增加视差范围
- 检查光照条件（曝光参数）
- 确认 TF 变换正确（camera_link 朝前）
- 调整深度范围

### 查看 rtabmap 参数

```bash
# 查看参数列表
ros2 param list /rtabmap

# 获取参数值
ros2 param get /rtabmap Grid/RangeMax
```

---

## 📁 项目结构

```
stereo_usb_camera/
├── launch/
│   └── stereo_rtabmap.launch.py   # 启动文件
├── scripts/                        # 脚本目录
├── stereo_usb_camera/
│   ├── __init__.py
│   └── stereo_camera_publisher.py  # 核心节点
├── resource/                       # 资源目录
├── package.xml                     # 包清单
├── setup.py                        # 安装配置
├── setup.cfg
├── README.md                        # 本文件
├── LOG.md                          # 工作日志
├── tech.doc                        # 技术文档
└── trae.md                         # 项目详细文档
```

---

## 📚 相关资源

- [rtabmap 官方仓库](https://github.com/introlab/rtabmap)
- [rtabmap_ros 官方仓库](https://github.com/introlab/rtabmap_ros)
- [ROS2 官方文档](https://docs.ros.org/en/humble/)
- [binocular_camera_solution 标定工具](https://github.com/yuuKiwAw/binocular_camera_solution)

---

## 📝 更新日志

- **2026-05-29**: 修正 rtabmap 参数名称，添加网格过滤参数
