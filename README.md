# sentry_ws：Odin 建图、选点与比赛导航

本工作空间提供底盘与云台控制、裁判通信、自瞄、Nav2 和比赛27UL_Sentry_pb_omni_pid_pursuit_controller
行为树。当前使用 Odin 设备完成原生建图与重定位，主机完成点云适配、地形处理及导航。适配源码位于 `src/odin_integration`，三个 ROS 包名保持原样。

当前正式地图为 `maps/field_v2_20261024`，其 `native.bin`、`navigation_ground_continuous/navigation.yaml` 与 `waypoints.yaml` 成套使用。

- [完整使用说明](src/odin_integration/odin_3d_test/USAGE.md)
- [比赛行为树与模拟裁判](src/behavior/README.md)
- [迁移记录](src/odin_integration/MIGRATION.md)
- [底层服务与快捷操作](Makefile)

## 运行准备

先启动原有底盘、云台与 EtherCAT 服务。同一设备每次运行一套 Odin 入口；切换模式时，在原终端按 Ctrl+C 并等待退出。建图使用 DT7 手动操作；比赛树和模拟裁判在建图阶段保持退出。

每个新终端先加载：

```bash
source /opt/ros/humble/setup.bash
source "$HOME/sentry_ws/install/setup.bash"
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 OPENBLAS_NUM_THREADS=1 TZ=Asia/Shanghai
```

## 1. 扫描建图

终端 A 加载环境后执行。每次自动创建一个新地图目录，并把本轮目录记录在 log 中供保存终端读取：

```bash
ODIN_MAP_DIR="$HOME/sentry_ws/maps/field_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$ODIN_MAP_DIR" "$HOME/sentry_ws/log"
printf '%s\n' "$ODIN_MAP_DIR" > "$HOME/sentry_ws/log/odin_mapping_directory.txt"

env -u PYTHONNOUSERSITE ros2 launch odin_3d_test odin_3d.launch.py \
  mode:=mapping output:="$ODIN_MAP_DIR/native.bin"
```

先保持车辆静止，观察点云与车体坐标，再手动移动和转动云台覆盖场地。RViz 显示实时彩色点云与累计地图，底盘静止时也可通过云台观察补充新方向。

## 2. 保存原生图并生成导航图

保持终端 A 运行。终端 B 加载环境后执行：

```bash
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
ODIN_MAP_DIR="$(cat "$HOME/sentry_ws/log/odin_mapping_directory.txt")"

ros2 run odin_3d_test save_native_map.py \
  --output "$ODIN_MAP_DIR/native.bin" &&
ros2 run odin_3d_test map_to_ply_amd64 \
  "$ODIN_MAP_DIR/native.bin" "$ODIN_MAP_DIR/native.ply" &&
ros2 run odin_3d_test export_surface \
  "$ODIN_MAP_DIR/native.ply" "$ODIN_MAP_DIR/navigation_ground_continuous" \
  0 0 -0.43 0.05 8 flat 1 0.20
```

工具确认本次地图传输完成后继续导出。看到 `Saved geometry map and original input` 后再退出建图。保留整个地图目录，主要内容如下：

- `native.bin`：设备重定位地图。
- `navigation_ground_continuous/navigation.yaml` 和 `navigation.pgm`：导航栅格。
- `native.ply`、`terrain.csv`、`source_map.ply`：导图数据。

以上导图参数沿用当前平地和约 43 cm 安装高度。安装高度或地面变化时重新核对，参数说明见完整使用文档。

## 3. 在地图上选点

新终端加载环境后执行。以下默认使用当前正式地图；使用刚建的地图时，将 `ODIN_MAP_DIR` 一行换为上一节读取本轮目录的命令。

```bash
export ROS_DOMAIN_ID=85 ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1
ODIN_MAP_DIR="$HOME/sentry_ws/maps/field_v2_20261024"
ODIN_ROUTE_FILE="$ODIN_MAP_DIR/waypoints_$(date +%Y%m%d_%H%M%S).yaml"

ros2 launch odin_sentry_bringup route_picker.launch.py \
  map:="$ODIN_MAP_DIR/navigation_ground_continuous/navigation.yaml" \
  output_file:="$ODIN_ROUTE_FILE"
```

在 RViz 选择 **2D Goal Pose**，按路线顺序点击并拖出朝向。每个点立即保存到 `ODIN_ROUTE_FILE`。撤销末点：

```bash
ROS_DOMAIN_ID=85 ROS_LOCALHOST_ONLY=1 ros2 service call /odin_route/undo std_srvs/srv/Trigger '{}'
```

选点文件保存 `x/y/yaw`，比赛树读取 XML 中的 `goals`。新路线需要同步写入 [competition_phase1.xml](src/behavior/behavior_trees/competition_phase1.xml) 和 [competition_retreat.xml](src/behavior/behavior_trees/competition_retreat.xml)，前进顺序与撤退逆序保持配套：

```xml
<SendNav2ThroughPoses goals="x1;y1;yaw1|x2;y2;yaw2" action_name="navigate_through_poses"/>
```

当前六点已经写入比赛树。修改 XML 后重新启动行为树；本机 symlink-install 直接读取源码，普通安装方式重新构建 behavior 后加载环境。

## 4. 导航与原生全局定位

结束建图后，新终端加载环境并执行。新地图沿用第 3 节的目录选择方式。

```bash
ODIN_MAP_DIR="$HOME/sentry_ws/maps/field_v2_20261024"
env -u PYTHONNOUSERSITE ros2 launch odin_3d_test odin_3d.launch.py \
  mode:=navigation \
  native_map:="$ODIN_MAP_DIR/native.bin" \
  map:="$ODIN_MAP_DIR/navigation_ground_continuous/navigation.yaml"
```

该入口同时完成原生重定位、感知、TF 与 Nav2 启动。保持车辆静止，核对 `/odin_3d/state` 为 `READY`，以及 RViz 中位置和朝向与实车吻合。随后可用 **Nav2 Goal** 下发单点目标，或继续启动比赛行为树。

当前平移上限 4 m/s，平移加速度、减速度和横向加速度均为 2.5 m/s²；控制器继续按障碍、曲率和目标距离调速。正式参数来自适配包的 `config/nav2_competition.yaml` 与 `config/implementation_profile.yaml`。

## 5. 比赛行为树与模拟裁判

终端 2 加载运行环境，执行：

```bash
env -u PYTHONNOUSERSITE ros2 launch behavior pb2025_sentry_behavior_launch_new.py \
  params_file:="$HOME/sentry_ws/src/behavior/params/sentry_behavior_phase1.yaml"
```

当前路线前进依次经过六点、撤退按逆序返回。行进旋转为 4 rad/s，战斗和恢复为 7 rad/s，初始化扫描沿用原处理。

需要模拟裁判时，在终端 3 执行：

```bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
bash "$HOME/sentry_ws/src/behavior/scripts/run_competition_trial_recorded.sh"
```

该脚本会发布开赛信息并触发实车动作，先完成现场定位核对并准备遥控接管。真实裁判使用原有串口服务。详细阶段、录制位置与停止方式见 behavior 文档。

## 文件位置与构建

地图和选点保存到 `maps/<地图名>/`。模拟比赛记录位于 `log/behavior_spin_detail/`。原 `odin_ws` 与迁移备份保留，当前流程统一使用本工作空间安装。

需要重新构建适配包时：

```bash
cd "$HOME/sentry_ws"
colcon build --packages-select odin_ros_driver odin_sentry_bringup odin_3d_test \
  --symlink-install --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 安装 OpenVINO

[https://docs.openvino.ai/2024/get-started/install-openvino/install-openvino-apt.html](https://docs.openvino.ai/2024/get-started/install-openvino/install-openvino-apt.html)

```bash
wget https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB
sudo apt-key add GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB
sudo apt-get install gnupg
sudo apt update
sudo apt install openvino-2024.6.0
```

## MVS

[https://www.hikrobotics.com/cn2/source/support/software/MVS_Linux_STD_V4.6.3_260205.zip](https://www.hikrobotics.com/cn2/source/support/software/MVS_Linux_STD_V4.6.3_260205.zip)
