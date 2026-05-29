# Stereo USB Camera 工作日志

---

## 2026-05-29

### 一、项目了解

#### 1.1 项目概述
- **项目路径**：`/home/elf/rtab_ws/src/stereo_usb_camera`
- **功能**：ROS2 双目相机 SLAM 包，使用 rtabmap 进行实时定位与建图
- **工作空间**：`~/rtab_ws`

#### 1.2 项目结构
```
stereo_usb_camera/
├── launch/
│   └── stereo_rtabmap.launch.py    # 启动文件
├── scripts/                        # 脚本目录（空）
├── stereo_usb_camera/
│   ├── __init__.py
│   └── stereo_camera_publisher.py   # 核心节点：相机发布器
├── resource/                       # 资源目录
├── package.xml                     # ROS2 包清单
├── setup.py                        # Python 安装配置
├── setup.cfg
├── tech.doc                        # 技术文档（TF修复记录）
├── trae.md                         # 项目文档
└── LOG.md                          # 工作日志
```

#### 1.3 系统数据流
```
USB双目相机 (/dev/video41)
         ↓
  ┌──────────────────────────┐
  │ stereo_camera_publisher  │
  │ 1. 读取标定文件 (YAML)   │
  │ 2. 立体校正 (remap)      │
  │ 3. 发布话题              │
  └──────────────────────────┘
         ↓
  /stereo_camera/left/image_rect
  /stereo_camera/right/image_rect
  /stereo_camera/left/camera_info
  /stereo_camera/right/camera_info
         ↓
  ┌──────────────────────────┐
  │ rtabmap (立体模式)        │
  │ 1. SGBM 立体匹配         │
  │ 2. 双目里程计            │
  │ 3. 环路检测              │
  │ 4. 建图                  │
  └──────────────────────────┘
         ↓
       TF 树
  map → odom → base_link → camera_link
```

#### 1.4 rtabmap vs rtabmap_ros 区别
- **rtabmap** (`~/rtab_ws/src/rtabmap/`)：核心库，包含 SLAM 算法实现
  - `corelib/`：核心算法
  - `guilib/`：GUI界面
  - `app/`：命令行应用
- **rtabmap_ros** (`~/rtab_ws/src/rtabmap_ros/`)：ROS2 接口封装
  - `rtabmap_slam/`：SLAM 主节点
  - `rtabmap_odom/`：里程计节点
  - `rtabmap_launch/`：启动文件
  - `rtabmap_util/`：工具节点
- **安装位置**：`/opt/ros/humble/share/rtabmap_launch/launch/`

---

### 二、问题排查

#### 2.1 二维栅格地图问题

**现象**：地图几乎全是灰色和黑色，没有白色（空闲区域）

**分析过程**：

1. **错误的分析方向（trae_ws）**
   - 最初搜索到 `trae_ws/src/local_slam/src/local_mapper_node.cpp` 和 `blind_nav_node.cpp`
   - 这些是其他项目的文件，与当前项目无关
   - 纠正：项目是 `stereo_usb_camera`，只应关注此项目

2. **rtabmap 二维地图生成逻辑**
   - 白色格子 ← 地面点云投影到 XY 平面
   - 黑色格子 ← 障碍物点云投影
   - 灰色格子 ← 没有点云命中（未知区域）
   - **关键发现**：不是射线投射，是点云直接投影

3. **两侧黑点问题**
   - **原因**：SGBM 固有特性
   - 左图像最左侧像素在右图像中找不到匹配点（超出基线范围）
   - 视差=0 → 深度=∞ → NaN → 显示为黑点
   - 正常现象，NumDisparities 越大，无效区越小

4. **CameraInfo 畸变系数问题**
   - 代码中 `msg.d` 传递了原始畸变系数
   - 但 rtabmap 的 `disparityFromStereoImages()` 直接使用 SGBM，不依赖 D 值
   - **结论**：不影响立体匹配

#### 2.2 参数名称错误问题（重要！）

**问题**：之前使用的参数名 `--RGBD/DepthMin/Max` 在 rtabmap 中不存在

**验证过程**：
1. 在 `Parameters.h` 中搜索 `DepthMin`、`DepthMax`
2. 发现不存在名为 `RGBD/DepthMin` 或 `RGBD/DepthMax` 的参数
3. 正确的深度过滤参数是：
   - `--Grid/RangeMin` / `--Grid/RangeMax`：网格地图深度过滤
   - `--Vis/MinDepth`：`--Vis/MaxDepth`：视觉特征点深度过滤
   - `--OdomOpen3D/MaxDepth`：3D里程计深度过滤

**教训**：使用参数前应先在源码中验证参数名是否存在

---

### 三、参数修改

#### 3.1 修改内容

| 参数 | 原值 | 新值 | 说明 |
|------|------|------|------|
| `--RGBD/DepthMin` | 0.3 | **删除** | 参数不存在 |
| `--RGBD/DepthMax` | 5.0 | **删除** | 参数不存在 |
| `--Grid/RangeMin` | - | **0.3** | 最小深度 0.3m |
| `--Grid/RangeMax` | - | **3.0** | 最大深度 3m（从5m缩小） |
| `--Grid/NoiseFilteringRadius` | 0.08 | **0.15** | 搜索半径从8cm增到15cm |
| `--Grid/NoiseFilteringMinNeighbors` | 3 | **2** | 最小邻居从3减到2 |
| `--Grid/MinGroundHeight` | - | **-0.5** | 地面最小高度 |
| `--Grid/MaxGroundHeight` | - | **0.5** | 地面最大高度 |

#### 3.2 修改后的完整参数列表
```python
rtabmap_args = (
    '--Rtabmap/DetectionRate 0 '
    '--RGBD/LoopClosureReextractFeatures false '
    '--Mem/RehearsalSimilarity 1.0 '
    '--Stereo/DenseStrategy 1 '
    '--StereoSGBM/MinDisparity 0 '
    '--StereoSGBM/NumDisparities 64 '
    '--StereoSGBM/BlockSize 9 '
    '--StereoSGBM/P1 2000 '
    '--StereoSGBM/P2 8000 '
    '--StereoSGBM/Disp12MaxDiff 1 '
    '--StereoSGBM/PreFilterCap 63 '
    '--StereoSGBM/UniquenessRatio 12 '
    '--StereoSGBM/SpeckleWindowSize 150 '
    '--StereoSGBM/SpeckleRange 12 '
    '--Grid/RangeMin 0.3 '
    '--Grid/RangeMax 3.0 '
    '--Grid/NoiseFilteringRadius 0.15 '
    '--Grid/NoiseFilteringMinNeighbors 2 '
    '--Grid/MinGroundHeight -0.5 '
    '--Grid/MaxGroundHeight 0.5 '
)
```

---

### 四、邻居过滤策略分析

#### 4.1 源码位置
`/home/elf/rtab_ws/src/rtabmap/corelib/src/util3d_filtering.cpp:1269`

#### 4.2 算法实现
```cpp
pcl::IndicesPtr radiusFilteringImpl(...) {
    // 对每个候选点
    for(每个候选点 pt) {
        // 以 pt 为中心，半径 r 内搜索邻居
        int k = tree->radiusSearch(pt, radiusSearch, ...);
        
        // 如果邻居数 > minNeighborsInRadius（不含自己）
        if(k > minNeighborsInRadius) {
            // 保留这个点
            output.add(pt);
        }
    }
}
```

#### 4.3 调用位置
- `LocalMapMaker.hpp:186`：过滤地面点
- `LocalMapMaker.hpp:202`：过滤障碍物点

#### 4.4 问题
**不严格**：多个噪点互相靠近时会通过检查
```
噪点A ← 靠近 → 噪点B ← 靠近 → 噪点C
如果它们都在 15cm 半径内，都能通过检查
```

#### 4.5 待改进方案
1. 提高 `NoiseFilteringMinNeighbors` 到 5
2. 减小 `ClusterRadius` 到 0.05
3. 增加 `MinClusterSize` 到 20
4. 减小 `MaxGroundAngle` 到 30°

---

### 五、Git 操作

#### 5.1 仓库状态
- **路径**：`~/rtab_ws/src/stereo_usb_camera`
- **分支**：master
- **远程**：origin/master

#### 5.2 提交记录
```bash
git commit -m "fix: 修正rtabmap参数名称，修正网格深度过滤参数"
```
- 修改文件：`launch/stereo_rtabmap.launch.py`
- 新增文件：`trae.md`
- 状态：本地领先 origin/master 2 个提交

---

### 六、待办事项

- [ ] 编译并测试新的深度过滤参数（0.3m~3.0m）
- [ ] 验证高度过滤参数（-0.5m~0.5m）效果
- [ ] 测试邻居过滤（Radius=0.15m, MinNeighbors=2）
- [ ] 考虑改进邻居过滤策略（提高阈值或添加聚类）
- [ ] 推送代码到远程仓库
- [ ] 更新标定文件路径（目前硬编码）

---

### 七、关键教训

1. **参数名必须验证**：使用参数前先在 `Parameters.h` 中确认存在
2. **关注项目边界**：只分析当前项目，不要混淆其他项目的代码
3. **理解过滤层级**：
   - `Grid/*` → 网格地图
   - `Vis/*` → 视觉特征点
   - `OdomOpen3D/*` → 3D里程计
4. **rtabmap 不做填充**：SGBM 无效区域直接返回 NaN，不做处理

---

## 模板

### YYYY-MM-DD

#### 今日完成
- 

#### 问题与解决
- 

#### 参数修改
- 

#### 待办
- [ ]