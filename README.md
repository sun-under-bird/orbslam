# D435i + ORB-SLAM3 RGB-D 运行方案

本仓库用于在 **Ubuntu 22.04 + ROS2 Humble 虚拟机** 中运行 Intel RealSense D435i 和 ORB-SLAM3。当前实现优先跑通 **RGB-D 模式**：D435i 发布彩色图和对齐到彩色相机的深度图，`d435i_orbslam3` 节点同步两路图像后调用 ORB-SLAM3 的 `TrackRGBD`，并发布相机位姿、轨迹和可选 TF。

不建议第一步直接做 D435i 的双目 IR + IMU stereo-inertial，因为它对时间同步、左右 IR 内外参、IMU 外参和噪声参数要求更高。RGB-D 模式更适合先在虚拟机里验证 ORB-SLAM3 能稳定跑起来。

## 1. 虚拟机准备

1. 虚拟机要启用 USB 3.0 控制器。
2. 把 D435i 直通给 Ubuntu 虚拟机，不要让 Windows 主机占用。
3. Ubuntu 中先确认设备能被识别：

```bash
lsusb | grep -i intel
rs-enumerate-devices
```

如果 `rs-enumerate-devices` 不存在，先执行后面的安装脚本。
如果安装脚本结束后仍然没有该命令，说明虚拟机里缺少 RealSense SDK 工具包，可以按 Intel RealSense 官方 Ubuntu 22.04 安装说明补装 `librealsense2-utils`。

## 2. 安装和编译

在 Ubuntu 22.04 虚拟机中，进入本仓库根目录后运行：

```bash
bash scripts/setup_ubuntu22_humble_d435i_orbslam3.sh
```

脚本会做这些事：

- 安装 ROS2 Humble 下的 `realsense2_camera`、`cv_bridge`、`message_filters`、`tf2_ros` 等依赖。
- 安装或编译 Pangolin。
- 克隆并编译 `~/ORB_SLAM3`。
- 编译当前 ROS2 工作区。

每次打开新终端后执行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ORB_SLAM3_ROOT_DIR=$HOME/ORB_SLAM3
```

## 3. 先单独启动 D435i

```bash
ros2 launch d435i_orbslam3 d435i_camera.launch.py
```

另开终端检查话题：

```bash
ros2 topic list | grep camera
ros2 topic hz /camera/camera/color/image_raw
ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw
```

RGB-D 模式必须能看到下面两个话题：

- `/camera/camera/color/image_raw`
- `/camera/camera/aligned_depth_to_color/image_raw`

## 4. 生成本机 D435i 的 ORB-SLAM3 配置

默认配置文件只放了占位内参，正式运行前建议从相机实际 `CameraInfo` 自动生成：

```bash
python3 scripts/write_d435i_orbslam3_settings.py \
  --camera-info-topic /camera/camera/color/camera_info \
  --output ~/d435i_rgbd_orbslam3.yaml
```

这个脚本会读取彩色相机的 `fx/fy/cx/cy` 和畸变参数，并写成 ORB-SLAM3 可读取的 OpenCV YAML。

## 5. 启动 ORB-SLAM3 RGB-D

如果还没有单独启动相机，直接运行：

```bash
ros2 launch d435i_orbslam3 d435i_rgbd_orbslam3.launch.py \
  settings_file:=$HOME/d435i_rgbd_orbslam3.yaml
```

如果相机已经在另一个终端启动，可以仍使用同一命令；当前 launch 会默认同时启动相机。若后续需要改成“只启动 ORB-SLAM3 节点”，可以把 `launch_camera` 参数设为 `false`。

运行后会发布：

- `/d435i_orbslam3_rgbd/camera_pose`
- `/d435i_orbslam3_rgbd/trajectory`
- `map -> camera_color_optical_frame` TF

可以用 RViz2 查看：

```bash
rviz2
```

Fixed Frame 选择 `map`，添加 `Path` 显示 `/d435i_orbslam3_rgbd/trajectory`。

## 6. 常用启动参数

```bash
ros2 launch d435i_orbslam3 d435i_rgbd_orbslam3.launch.py \
  vocabulary_file:=$ORB_SLAM3_ROOT_DIR/Vocabulary/ORBvoc.txt \
  settings_file:=$HOME/d435i_rgbd_orbslam3.yaml \
  use_viewer:=false \
  publish_tf:=true \
  trajectory_file:=$HOME/d435i_orbslam3_rgbd_tum.txt
```

虚拟机中建议 `use_viewer:=false`，因为 Pangolin Viewer 对 OpenGL 和显示驱动比较敏感。先用 ROS 话题和 RViz 验证轨迹更稳。

## 7. 常见问题

### 看不到 D435i

优先检查虚拟机 USB 3.0 直通。如果 `lsusb` 看不到 Intel RealSense，ROS2 也无法启动相机。

### 有彩色图但没有对齐深度图

确认 `d435i_realsense_rgbd.yaml` 中开启了：

```yaml
align_depth.enable: true
enable_sync: true
```

然后检查：

```bash
ros2 topic echo --once /camera/camera/aligned_depth_to_color/camera_info
```

### ORB-SLAM3 启动时报词袋文件不存在

确认：

```bash
ls $ORB_SLAM3_ROOT_DIR/Vocabulary/ORBvoc.txt
```

如果没有，回到 `$ORB_SLAM3_ROOT_DIR` 重新运行：

```bash
chmod +x build.sh
./build.sh
```

### colcon 提示包目录没有 CMakeLists.txt

如果看到类似错误：

```text
The source directory ".../src/d435i_orbslam3" does not appear to contain CMakeLists.txt
```

说明 ROS2 包没有完整拷贝到虚拟机。正确目录结构应当是：

```text
~/orbslam/src/d435i_orbslam3/
├── CMakeLists.txt
├── package.xml
├── config/
├── include/
├── launch/
└── src/
```

修复后清理掉上一次失败生成的 CMake 缓存再重新编译：

```bash
cd ~/orbslam
rm -rf build/d435i_orbslam3 install/d435i_orbslam3 log
colcon build --packages-select d435i_orbslam3
```

### 轨迹抖动或很快丢失

优先检查这些点：

- 是否使用脚本生成了本机 D435i 的精确内参。
- D435i 是否对着纹理丰富、光照稳定的场景。
- 深度图是否有大量空洞或噪点。
- 相机运动是否过快。
- 虚拟机 USB 带宽是否导致图像掉帧。

## 8. 后续扩展

当前包先实现 RGB-D 模式。等 RGB-D 能稳定发布轨迹后，再扩展：

- 双目 IR 模式：订阅 `/infra1/image_rect_raw` 和 `/infra2/image_rect_raw`。
- Stereo-Inertial 模式：增加 IMU 预积分、D435i IMU 外参和噪声参数。
- 建图或避障：把轨迹、深度图或点云接入 RTAB-Map/Nav2/自定义避障节点。
