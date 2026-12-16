> **Fork 说明（kanuba0814）**
>
> 这是 [gjcliff/ORB_SLAM3_ROS2](https://github.com/gjcliff/ORB_SLAM3_ROS2) 的 fork。上游提交保持原样。我在其上做的 108 次修改，已经按日期整理成 16 个里程碑提交，用于让 ORB-SLAM3 在 **Yesense H30 IMU + USB 单目相机** 上稳定运行 mono-inertial：
>
> - IMU-相机线性插值同步、`SyncWithImu` 线程修复 IMU 数据丢失、支持预同步输入的启动文件；
> - 针对 bag 回放中频繁 reset 的封装层尝试：延长 IMU 初始化窗口、预热期扣除陀螺零偏、对齐官方封装的图像队列、低内点 / 低质量位姿门控。这些没有根治 reset，原因见下一段；
> - H30 回放审计工具（`tools/`）和批量回放矩阵。
>
> 历史里标为 `experiment:` 的提交是被回退的尝试。中间那一轮门控加固后来被认定方向错误：回放开头相机几乎没有运动，单目初始化反复失败，封装层的门控改变不了这一点。这是目前的根因判断，阈值与 reset 调用路径的对应关系还没有逐行核实，详见 cam-imu-sync 仓库中的说明。被诊断的核心库版本是 `a5ea5b1`，而子模块固定在 `331cc02`，两者不一致。

> 源码核对（子模块固定版本 `331cc02`）：两视图初始化要求视差大于 `minParallax = 1.0`，单位是**角度**（`src/TwoViewReconstruction.cc:116`，第 895 行用 `acos(...)*180/π` 计算），原根因文档写成了 “1.0 px”，单位写错了；IMU 单目模式下，参考帧超过 1.0 s 还没完成初始化就会被丢弃重来（`src/Tracking.cc:2503`）。日志里那组 0.02–0.49 的视差值是否同样以度为单位，还没有核实。
>
> 时间同步部分见 `cam-imu-sync` 仓库。上游仓库没有声明许可证，本 fork 仅用于展示个人修改。

# ORB_SLAM3_ROS2
Implementing ORB_SLAM3 in ROS 2 humble with some bonus features.

This repository is meant for running ORB_SLAM3 in ROS 2 humble with a D435i Realsense
camera. If you're looking to run ORB_SLAM3 on a dataset using ROS 2, I suggest
you look at other repositories.

This project is only set up for monocular and imu-monocular modes in orb_slam3
at the moment. I will add support for stereo and RGB-D modes in the next few
weeks (from today, 2024-12-03).

### Building the project

#### Setting up your workspace
The first thing I will do is explain how I set up my ROS 2 workspace for this project.

Make a directory for your ROS 2 workspace, then cd into it:
```sh
mkdir -p ws/src/ && cd ws/src/
```
inside the ```src``` directory, clone this repository and its submodules:
```sh
git clone --recurse-submodules -b main https://github.com/gjcliff/ORB_SLAM3_ROS2.git
```
#### Building ORB_SLAM3
Next, we have to build orbslam3 and its dependencies.

You need to install ORB_SLAM3's dependencies first. Go to [their repo](https://github.com/UZ-SLAMLab/ORB_SLAM3) and follow
their instructions

If you are compiling Pangolin on an Nvidia Jetson, you may need to go into
Pangolin's CMakelists.txt file and remove the -Werror option from ```add_compile_options()```

You can install eigen3 on Ubuntu 22.04 with
```bash
sudo apt install libeigen3-dev
```
and then create a symlink so that ORB_SLAM3 can find it:
```bash
sudo ln -s /usr/include/eigen3/Eigen/ /usr/include/Eigen/
```

Next, cd into the ORB_SLAM3 directory and run the ```build.sh``` script. Make sure the
script has execute permissions.
```sh
cd ORB_SLAM3_ROS2/ORB_SLAM3/
./build.sh
```
TODO: Make a dockerfile for the project so that dependencies are set up by default.

#### Building the ROS 2 project
Now you can source ros humble, and the build the project. cd into your ROS 2
workspace and type
```sh
cd -
colcon build
source install/setup.bash
```
### Running the project

There are multiple ways to use this project.

#### ORB_SLAM3

The command to run VIO SLAM using a D435i RealSense camera is:
```sh
ros2 launch orb_slam3_ros2 mapping.launch.xml
```
This will launch the ORB_SLAM3 system in imu-monocular mode by default. You should
see rviz pop up, and then shortly a Pangolin and an opencv window. You should
also see the 3D point cloud from ORB_SLAM3 and an occupancy grid being built
in RVIZ. The map you create will automatically be saved as a filtered
point cloud for the point cloud library (PCL). These files are stored in the
```maps``` directory.

You can record and play back rosbags with arguments to the launch file:
```sh
'record_bag':
    Whether or not to record a rosbag.
    (default: 'false')

'bag_name':
    The name of the bag if record_bag is true. By default, the name of the bag
    will be ORB_SLAM3_YYYY-MM-DD_HH-mm-ss
    (default: 'ORB_SLAM3_YYYY-MM-DD_HH-mm-ss')

'playback_bag':
    The rosbag to play during execution. If set, the realsense2_camera node
    will not launch. Otherwise, nothing will happen.
    (default: 'changeme')
```
Bags are recorded to the ```bags``` directory. The playbag_back argument shouldn't
be a full path to the bag, just the name of it.

For external rosbag2 datasets (for example under `~/slam_ws_v2/bags`),
use:
```sh
ros2 launch orb_slam3_ros2 bag_orb.launch.py \
  bag_path:=/absolute/path/to/your_bag \
  image_topic:=/sensing/camera/CAM_FRONT/image_raw \
  imu_topic:=/sensing/imu/imu_data
```
`imu_mono_node_cpp` now supports `image_topic` and `imu_topic` parameters so you
can directly subscribe to dataset topics without editing source code.

#### Localizing
The localization launch file is capable of finding the tf from one occupancy
grid to another. This is useful for localizing maps created by slam_toolbox or
rtabmap in maps create by ORB_SLAM3. To find the tf between the occupancy grids
I use ICP matching through libpointmatcher. The launch file is:
```sh
ros2 launch orb_slam3_ros2 localize.launch.xml
```
You must provide the following argument in order to run localization:
```sh
'reference_map_file':
    The reference map file to localize against
    (default: 'changeme.pcd')
```
This should just be the map file's name, not the full path. Maybe obviously,
you can use maps created by running mapping.launch.py as the reference map file.

### Troubleshooting
1. ORB_SLAM3 keeps resetting the map on its own.
    * Sometimes the map keeps getting lost over and over again over the course of a singular
    run. The best option is just to kill the program and try again.
2. IMU Initialization keeps failing
    * Try and make sure you're moving at the start of the program so that the IMU
    has enough data to initialize. Look for VIBA 1 and VIBA 2 in the terminal output
    (Visual Inertial Bundle Adjustment). However I've noticed that once VIBA 1
    has been completed, you'll likely be able to keep the map even if you stand
    relatively still.
3. Maps look strange or too unlike the real environment
    * I suggest calibrating your camera and IMU. I've provided files, scripts,
    and instructions for doing this [here](./camera_calibration/README.md)
