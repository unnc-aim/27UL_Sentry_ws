# sentry_ws 实车操作与维护手册

本工作区为哨兵机器人实车 ROS 2 Humble 运行环境，已集成 **RMSim 导航栈（`ClearancePlanner` + `PredictivePursuit` + `BackUpFreeSpace`）**、**`correlative_2d` 启动区确定性重定位**、**导航云台跟随与防摇头仲裁** 及 **小陀螺统一相位/漂移补偿**。

快捷 systemd 操作可参考 [Makefile](./Makefile) 与 [ros2_services.yaml](./ros2_services.yaml)。

---

## 1. 环境加载与开机自启服务

任意终端操作前先加载环境：

```bash
source /opt/ros/humble/setup.bash
source ~/sentry_ws/install/setup.bash
```

开机已自动运行 6 个底层 systemd 服务：

| 服务名 | 作用 |
| :--- | :--- |
| `ros2-soem-bringup.service` | EtherCAT 主站（已配置 `Restart=always`，从站掉线/慢起每 3s 自动重连） |
| `ros2-chassis-controller-lk.service` | LK 四舵轮底盘控制器（`100 W` 预算，扣 `20 W` 舵向后四驱 `80 W` 上限） |
| `ros2-universal-controller.service` | 整车 1000 Hz 仲裁与云台/底盘/发射执行器 |
| `ros2-dji-referee-protocol.service` | 裁判系统串口解析（发布 `/referee/parsed/common/self_color` 等） |
| `ros2-sp-vision-autoaim.service` | 视觉自瞄（`sentry.yaml`） |
| `ros2-foxglove-bridge.service` | Foxglove 可视化桥接 |

检查全部服务状态：

```bash
systemctl is-active ros2-soem-bringup.service ros2-chassis-controller-lk.service \
  ros2-universal-controller.service ros2-dji-referee-protocol.service \
  ros2-sp-vision-autoaim.service ros2-foxglove-bridge.service
```

---

## 2. 遥控器拨杆模式速查

| 左拨杆 | 右拨杆 | 模式说明 |
| :--- | :--- | :--- |
| **左下** | 任意 | **全局急停**（底盘/云台/发射全部断使能） |
| **左中** | 任意 | **手操模式**（关闭自瞄与导航话题） |
| **左上** | **右中** | **导航/RViz 测试模式**（允许 `/cmd_vel` 与自瞄，关闭摩擦轮和拨弹；中→上上升沿开启小陀螺） |
| **左上** | **右上** | **全自主比赛模式**（打开行为树、自瞄、摩擦轮、拨弹许可） |

> **小陀螺控制权说明**：未发导航目标时由遥控器控制（默认 `2.23 rad/s`，拨轮调速）；正在执行 Nav2 导航时由 `fake_vel_transform` 叠加 `/cmd_spin` 接管（行为树或手动发 `/cmd_spin` 控制）。

---

## 3. 怎么开扫图（SLAM 建图与保存地图）

### 3.1 启动建图模式
确保当前没有其他导航进程运行，然后启动 SLAM：

```bash
source /opt/ros/humble/setup.bash
source ~/sentry_ws/install/setup.bash

ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  slam:=True \
  use_robot_state_pub:=True
```

遥控器拨到 **左中**，缓慢推车遍历整个场地（尽量覆盖所有拐角与障碍物轮廓），在 RViz 中确认地图清晰无重影。

### 3.2 保存 2D 栅格地图（不要关闭建图终端，另开一个终端）

```bash
source /opt/ros/humble/setup.bash
source ~/sentry_ws/install/setup.bash

# 将 <map_name> 替换为地图名，例如 field_20261217
ros2 run nav2_map_server map_saver_cli \
  -f ~/sentry_ws/src/pb2025_sentry_nav/pb2025_nav_bringup/map/reality/<map_name>
```

保存后会生成 `<map_name>.yaml` 和 `<map_name>.pgm`。因为 `pb2025_nav_bringup` 使用 `--symlink-install`，重新编译一次该包即可在 `install/` 中生效：

```bash
cd ~/sentry_ws && colcon build --packages-select pb2025_nav_bringup --symlink-install
```

---

## 4. 怎么开导航（默认 RMSim 导航栈 + `correlative_2d` 重定位）

### 4.1 正式/测试地图一键启动（默认加载 `nav2_params_rmsim.yaml`）

```bash
source /opt/ros/humble/setup.bash
source ~/sentry_ws/install/setup.bash

ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  slam:=False \
  world:=field_20261217 \
  use_robot_state_pub:=True
```

- 默认启用 **`correlative_2d`** 启动区确定性重定位（依据 `/referee/parsed/common/self_color` 自动选择红/蓝出生点区域，360° 全向匹配 + 防 180° 翻转校验，通常数秒内锁定 AMCL）。
- 当前 `field_20261217` 蓝方默认重生点已设为 `(-0.83, -1.69, yaw=-1.35)`（历史地图 `field_20261212` 仍保留在 `map/reality/` 中可随时通过 `world:=field_20261212` 切回）。
- 启动无桌面/SSH 远程测试时可加 `use_rviz:=False`。

### 4.2 非出生点/无裁判测试时的重定位选项
如果车未摆在裁判阵营对应的出生点框内：
- **方法 A（推荐）**：在 RViz 中直接用 **`2D Pose Estimate`** 点一下车的大概位置和朝向；
- **方法 B**：启动时手动指定区域中心和搜索半径：
  ```bash
  ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
    slam:=False world:=field_20261217 use_robot_state_pub:=True \
    use_referee_color:=False initial_pose_x:=-0.83 initial_pose_y:=-1.69 \
    zone_half_x:=2.0 zone_half_y:=2.0
  ```
- **正式比赛多边形启动区**：可传 `starting_zones_file:=/path/to/starting-zones.json`（与 RMSim 同格式）。

### 4.3 单独打开 RViz 与手动开关导航小陀螺

```bash
# 打开导航 RViz 视图（可直接用 2D Goal Pose 发目标）
rviz2 -d ~/sentry_ws/install/pb2025_nav_bringup/share/pb2025_nav_bringup/rviz/nav2_default_view.rviz

# 导航期间开启 2.2 rad/s 小陀螺（想更快可改 3.0）
ros2 topic pub --once -w 1 /cmd_spin example_interfaces/msg/Float32 "{data: 2.2}"

# 关闭导航小陀螺
ros2 topic pub --once -w 1 /cmd_spin example_interfaces/msg/Float32 "{data: 0.0}"
```

### 4.4 切换回历史导航参数（随时可回退）

```bash
# 3.0 m/s 原快速版（OmniPidPursuitController）
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  slam:=False world:=field_20261217 use_robot_state_pub:=True \
  params_file:=/home/soyo/sentry_ws/install/pb2025_nav_bringup/share/pb2025_nav_bringup/config/reality/nav2_params_fast_3p0.yaml

# 1.0 m/s 原低速保守版
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  slam:=False world:=field_20261217 use_robot_state_pub:=True \
  params_file:=/home/soyo/sentry_ws/install/pb2025_nav_bringup/share/pb2025_nav_bringup/config/reality/nav2_params.yaml
```

---

## 5. 怎么开行为树

确保**第 4 节的导航栈已启动且 AMCL 定位已锁定**，再另开终端启动行为树：

### 5.1 正式比赛模式（依赖裁判系统，等 AMCL 定位就绪后自动开跑）
```bash
source /opt/ros/humble/setup.bash
source ~/sentry_ws/install/setup.bash

ros2 launch pb2025_sentry_behavior pb2025_sentry_behavior_reality_launch.py \
  start_referee_translator:=true
```

### 5.2 无裁判调试模式（手动触发巡逻）
```bash
# 终端 1：启动调试行为树
ros2 launch pb2025_sentry_behavior pb2025_sentry_behavior_debug_launch.py

# 终端 2：手动触发开始
ros2 topic pub --once /manual_start std_msgs/msg/Int32 "{data: 1}"
```

### 5.3 裁判调试模式 / 裁判链路连通性测试
```bash
# 裁判系统 + 全自动调试
ros2 launch pb2025_sentry_behavior pb2025_sentry_behavior_referee_debug_launch.py

# 仅测试裁判连接
ros2 launch pb2025_sentry_behavior referee_connection_test_launch.py
```

### 5.4 新版 `behavior` 包行为树（`competition_*`）
```bash
ros2 launch behavior pb2025_sentry_behavior_launch_new.py
```

---

## 6. 关键运动控制参数速查

配置文件：`src/universal_controller/config/controller_params.sentry.yaml`（改完重启服务生效：`sudo systemctl restart ros2-universal-controller.service`）

- **导航云台跟随**（仲裁优先级：`AUTOAIM > 行进中导航跟随 > 静止扫描`）：
  - `follow_max_yaw_rate: 1.5 rad/s`、`follow_max_yaw_accel: 3.0 rad/s²`、`follow_min_speed: 0.12 m/s`、`follow_input_timeout_s: 0.25 s`、`nav_vel_timeout_s: 0.25 s`
- **小陀螺补偿**（RC 与导航共用）：
  - `spin_phase_lead_s: 0.04 s`（消除小陀螺平移斜偏）
  - `spin_drift_vy_per_w: -0.0020`（抵消原地小陀螺向云台左侧漂移）
- **导航参数**：`src/pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params_rmsim.yaml`
  - 控制器：`PredictivePursuit`（`v_linear_max: 4.5 m/s`、`collision_reaction_time: 0.05 s`、`footprint_radius: 0.32 m`）
  - 局部代价地图：`12×12 m @ 12 Hz`、`obstacle_min_range: 0.42 m`、`mark_threshold: 1`

---

## 7. 常用编译与回归测试

```bash
cd ~/sentry_ws
source /opt/ros/humble/setup.bash

# 编译导航栈核心 4 包
colcon build \
  --packages-select pb_nav2_plugins pb_omni_pid_pursuit_controller fake_vel_transform pb2025_nav_bringup \
  --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON

# 编译执行控制器
colcon build --packages-select universal_controller --symlink-install --cmake-args -DBUILD_TESTING=ON

# 运行 C++ 单元测试
ctest --test-dir build/universal_controller -R test_navigation_gimbal --output-on-failure
ctest --test-dir build/fake_vel_transform -R test_navigation_heading --output-on-failure
ctest --test-dir build/pb_nav2_plugins -R test_navigation_layers --output-on-failure
ctest --test-dir build/pb_omni_pid_pursuit_controller -R "test_predictive|swept_footprint" --output-on-failure
```

---

## 8. 常见故障快速排查

1. **RViz 里定位疯狂乱跳 / 无法收敛**：多半是后台残留了旧的导航子进程（两套 `point_lio` / `amcl` 抢 `/tf`）。先彻底清理再重启：
   ```bash
   pkill -f "rm_navigation_reality_launch.py|component_container_isolated|pointlio_mapping|livox_ros_driver2_node|terrainAnalysis|robot_state_publisher|amcl_initializer.py" || true
   ```
2. **遥控器在线但整车始终急停（无法操控）**：查看 SOEM 日志 `journalctl -u ros2-soem-bringup.service -n 20`。若出现 `Slave id=1, sn=0, swrev=0`，说明云台 H750 从站板（`sn4653115`）单片机卡死；给整车断电 3 秒再上电即可（SOEM 已配 `Restart=always`，上电后 3 秒内自动恢复）。

---

## 9. 依赖安装参考

### 安装 OpenVINO
<https://docs.openvino.ai/2024/get-started/install-openvino/install-openvino-apt.html>

```bash
wget https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB
sudo apt-key add GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB
sudo apt-get install gnupg
sudo apt update
sudo apt install openvino-2024.6.0
```

### 海康 MVS
<https://www.hikrobotics.com/cn2/source/support/software/MVS_Linux_STD_V4.6.3_260205.zip>
