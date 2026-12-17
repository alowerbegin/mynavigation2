# mynavigation2

统一规控源码属于 nav2_demo，位于 `nav2_ws/src/navigation2/`，基于 ROS 2 Humble。默认入口同时提供后台遥控、外部固定路径和单次 Lattice 半自主导航，包含标准 Nav2、自定义底盘接口和仿真场景。

## 入口选择

| 用途 | 入口 | 所需环境 |
|---|---|---|
| 实车统一规控 | `ros2 launch nav2_regulated_modules regulated_modules.launch.py` | 外部定位、传感器、运动反馈和底盘驱动 |
| 综合 RViz | `ros2 launch nav2_regulated_modules unified_rviz.launch.py` | 与规控相同 ROS 域、DDS 和系统时间 |
| 当前场景仿真 | `ros2 launch myworld_bringup entry.launch.py` | Gazebo、桥接及统一规控，定位另行启动 |
| TurtleBot3 仿真 | [mytb3_bringup](mytb3_bringup/README.md) | 独立场景与时钟配置 |
| 另一套 myworld 仿真 | [myworld_bringup_sim](myworld_bringup_sim/README.md) | 兼容场景 |
| 键盘后台遥控 | [myagv_keyboard_control](../../myagv_keyboard_control/README.md) | 发送 ChassisControl，由导航器统一加减速与仲裁 |

两个入口均启动遥控、固定路径与半自主 Lattice。导航服务后台待命，收到对应 Action Goal 后开始执行。

## 当前源码契约（2026-11-24）

| 对外入口 | 类型 | 行为 |
|---|---|---|
| `/downstream/chassis_control` | `byd_custom_msgs/msg/ChassisControl` | 后台遥控，优先接管导航 |
| `/navigation_service` | `byd_custom_msgs/action/NavigationService` | 跟踪业务分段路径 |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | 一次 Lattice 规划，冻结后分段跟踪 |
| `/control_to_uart` | `byd_custom_msgs/msg/ControlRes` | 唯一底盘指令出口 |

- 两类导航共用任务管理器，每次执行一个任务。新的合法 Goal 可以请求抢占，交接等待旧下游终态和新鲜停稳反馈，交接期间的其他请求可能被拒绝。
- 有效遥控取消当前导航，等待下游结束和停稳后接管。遥控断流后减速停车、释放控制权，继续导航需重新发送 Goal。
- 固定路径和半自主单点导航分别通过各自的 Action 接收任务。
- 统一入口强制选择 SmacLattice，覆盖共享 YAML 的 `autonomous_fixed_profile.planner: hybrid`。暂停恢复继续使用原冻结路径。
- `use_collision_monitor` 控制状态检测链，`use_collision_velocity_gate` 控制最终速度门，两者默认 false。`enable_collision_state` 默认 true，控制下游消费状态。
- 统一入口使用独立进程承载双执行通道，当前 `use_composition` 对此分支不起作用。

实现见 [启动装配](nav2_regulated_modules/launch/regulated_modules.launch.py) 、[任务管理](nav2_regulated_modules/src/navigator_unified.cpp) 和 [底盘仲裁](nav2_regulated_modules/src/chassis_control_authority.cpp) 。

## 安装依赖

以下命令适用于 Ubuntu 22.04／ROS 2 Humble，执行前需已安装 ROS 2 Humble 并配置 ROS 2 官方 apt 软件源。

安装 Nav2 运行依赖：

```bash
sudo apt update
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup
```

本仓库的 TEB Local Planner 还依赖 g2o；全量构建包含该包时先安装：

```bash
sudo apt install ros-humble-libg2o
```

碰撞监视器的激光／点云半径离群点过滤还使用 PCL 的 `common`、`filters` 模块，依赖已在 [nav2_collision_monitor/package.xml](../../nav2_collision_monitor/package.xml) 和 [CMakeLists.txt](../../nav2_collision_monitor/CMakeLists.txt) 声明；按下节通过 rosdep 安装对应依赖。

源码其余依赖按下节的 `rosdep install` 命令安装，依赖声明见各包的 `package.xml`。仿真另需 Ignition Gazebo 与 ros_gz 组件，入口说明见 [myworld_bringup](../../myworld_bringup/README.md) 和 [TurtleBot3 仿真](../../navigation2_ignition_gazebo_turtlebot3/README.md) 。

## 目录与构建

在新终端进入 `nav2_ws`，避免叠加其他工作空间。首次构建或依赖变化时，先用已初始化的 rosdep 补齐依赖。

```bash
cd /mnt/nvme/codex/nav2_demo/nav2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/navigation2 --ignore-src -r -y --rosdistro humble
```

### 编译并安装 navigation2

在工作空间根目录执行。当前可发现 53 个包，`nav2_system_tests` 由 `COLCON_IGNORE` 排除。命令动态读取包名，最多同时编译 3 个包，使用 Release 模式，关闭测试和符号链接安装。重复执行会复用已有的 `build/`、`install/` 和 `log/` 目录。

```bash
cd /mnt/nvme/codex/nav2_demo/nav2_ws
source /opt/ros/humble/setup.bash
colcon build --base-paths src \
  --packages-select $(colcon list --base-paths src/navigation2 --names-only) \
  --executor parallel --parallel-workers 3 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  -DAMENT_CMAKE_SYMLINK_INSTALL=OFF
```

### 仅更新规控包

完整构建成功后，若仅修改了 `nav2_regulated_modules` 的源码、参数或启动文件，且依赖未变，可单独重新编译安装该包。

```bash
cd /mnt/nvme/codex/nav2_demo/nav2_ws
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-select nav2_regulated_modules \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  -DAMENT_CMAKE_SYMLINK_INSTALL=OFF
```

### 加载并核对安装路径

构建成功后，在每个运行终端执行以下命令。输出应为 `/mnt/nvme/codex/nav2_demo/nav2_ws/install/nav2_regulated_modules`。

```bash
source /mnt/nvme/codex/nav2_demo/nav2_ws/install/setup.bash
ros2 pkg prefix nav2_regulated_modules
```

## 默认实车启动与综合 RViz

各终端加载同一工作空间，使用相同 ROS 域、DDS 和系统时间。底盘驱动、激光与定位按实际部署独立启动。

```bash
source /opt/ros/humble/setup.bash
source /mnt/nvme/codex/nav2_demo/nav2_ws/install/local_setup.bash
ros2 pkg prefix nav2_regulated_modules
ros2 launch nav2_regulated_modules regulated_modules.launch.py
```

包前缀应指向 `nav2_ws/install/nav2_regulated_modules`。默认系统时间，地图 `/userdata/map/pbstream/out.yaml`，参数为包内 `params/regulated_modules.yaml`，内置 RViz 默认关闭。其他地图用 `map:=实际路径` 指定。

另一个同环境终端运行综合视图。

```bash
ros2 launch nav2_regulated_modules unified_rviz.launch.py
```

配置与配套入口见 [unified.rviz](nav2_regulated_modules/rviz/unified.rviz) 和 [unified_rviz.launch.py](nav2_regulated_modules/launch/unified_rviz.launch.py) 。直接导入配置可适配显示话题，面板还需配套启动文件提供生命周期服务重映射。

面板 Navigation 对应协调节点管理器，Localization 标签对应地图服务管理器。Pause／Reset 操作这两个组，两条执行通道有独立管理器。通用面板保留多点模式按钮，统一入口使用单点 Nav2 Goal Action。

### 输入与准入条件

| 输入或状态 | 默认要求 |
|---|---|
| `map → base_link` | 外部定位提供可查询的动态 TF，半自主执行阶段检查时效 |
| `/motion_state` | MotionState，`v_car/w_car` 为有限数值，接收年龄 ≤0.2 s |
| 首次任务停稳 | 线速度与角速度绝对值均 <0.001，收到交接开始后的新反馈 |
| `/control_to_uart` | 唯一发布者为当前导航器 |
| 所选执行通道 | 下游 Action 可用，受监控节点 Active，生命周期响应在最近 1 s 内 |
| 地图和激光 | 地图加载完成，成本地图接收 `/c200_lidar_node/scan` 与传感器 TF |
| `/collision_state` | 首次未收到按 4，收到后超时或非法值按停车处理 |

`map2base_tf/map2baseTF` 周期发布固定位置 TF，只提供坐标变换，运动反馈和传感器输入需要另外准备。成本地图初始化和面板 Active 各有自己的状态，Goal 还要通过底盘准入检查。

### 双执行通道与话题

```text
/navigation_service → /fixed_path_exec/follow_path
  → /fixed_path_exec/controller_server → cmd_vel_nav
  → /fixed_path_exec/velocity_smoother → /fixed_path_exec/cmd_vel
                                                               ↘
                                                   控制权仲裁 → /control_to_uart
                                                               ↗
/navigate_to_pose → /lattice_exec/compute_path_to_pose → 冻结并分段
  → /lattice_exec/follow_path → /lattice_exec/controller_server → cmd_vel_nav
  → /lattice_exec/velocity_smoother → /lattice_exec/cmd_vel
```

图中 cmd_vel_nav 分别位于对应执行通道命名空间。启用速度门后，每个通道的平滑输出先经过该通道 Collision Monitor，再进入仲裁。后台遥控接入仲裁。仿真由 `control_res_to_twist` 把统一出口转换为 Gazebo 使用的 `/cmd_vel`。

| 显示内容 | 统一模式话题 |
|---|---|
| 地图 | `/map` |
| 半自主全局成本地图 | `/lattice_exec/global_costmap/costmap` |
| 半自主局部成本地图 | `/lattice_exec/local_costmap/costmap` |
| 固定路径局部成本地图 | `/fixed_path_exec/local_costmap/costmap` |
| 足迹与增量 | 对应成本地图命名空间下的 `published_footprint`、`costmap_updates` |
| 固定路径 | `/fixed_path_plan` |
| 半自主冻结路径 | `/autonomous_fixed/plan` |

原根目录 `/controller_server`、`/global_costmap`、`/local_costmap` 的监控脚本需要适配上述执行通道前缀。

## Gazebo 仿真

加载工作空间后运行场景，默认启动 unified、Gazebo、桥接和规控。

```bash
ros2 launch myworld_bringup entry.launch.py
```

外部定位在其实际安装环境中独立启动，本机既有路径如下。

```bash
source /home/forlinx/lidar_slam/colcon_ws/install/setup.bash
ros2 launch cartographer_ros cartographer.launch.py
```

各终端使用相同 ROS 域、DDS 和时间设置，定位 pbstream 与导航地图保持对应。场景已包含规控，运行前检查现有后台。场景默认 `headless=true`、`use_rviz=true`。使用本页综合视图时，可用 `ros2 launch myworld_bringup entry.launch.py use_rviz:=false` 启动场景，再单独启动 `unified_rviz.launch.py`。

## 隔离本机虚拟定位验证

以下合成输入用于独立本机测试。所有测试终端先加载 nav2_ws 环境，再使用同一隔离域。

```bash
export ROS_DOMAIN_ID=219
export ROS_LOCALHOST_ONLY=1
```

启动固定虚拟定位。坐标来自本机测试地图的自由区域，换地图后重新检查位置与车辆足迹通行性。

```bash
ros2 run map2base_tf map2baseTF --ros-args -p x:=10.314983 -p y:=-3.075084 -p yaw:=0.0 -p publish_rate:=100.0
```

另一个同环境、同隔离域终端持续发布静止运动反馈。

```bash
ros2 topic pub -r 50 /motion_state byd_custom_msgs/msg/MotionState '{header: auto, v_car: 0.0, w_car: 0.0}'
```

模拟反馈持续更新 Header 时间戳，底盘准入按本机接收时刻校验新鲜度。完整初始化测试还需要激光输入，可以在同隔离域用下面的测试程序提供空激光和通行状态。

```bash
python3 - <<'FIXTURE'
import math
import rclpy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import UInt8

rclpy.init()
node = rclpy.create_node('local_sensor_inputs')
scan = node.create_publisher(LaserScan, '/c200_lidar_node/scan', 10)
collision = node.create_publisher(UInt8, '/collision_state', 10)

def publish():
    laser = LaserScan()
    laser.header.stamp = node.get_clock().now().to_msg()
    laser.header.frame_id = 'base_link'
    laser.angle_min = -math.pi
    laser.angle_max = math.pi
    laser.angle_increment = math.pi / 180
    laser.range_min = 0.1
    laser.range_max = 12.0
    laser.scan_time = 0.05
    laser.ranges = [float('inf')] * 361
    scan.publish(laser)
    collision.publish(UInt8(data=4))

timer = node.create_timer(0.05, publish)
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
FIXTURE
```

再分别运行默认规控和综合 RViz。等待执行节点 Active、三张成本地图收数后发送 Goal。虚拟位置保持固定，本步骤验证初始化、目标接入与取消，运动到点由 Gazebo 或实际底盘另行验证。退出模拟输入程序后再次测试，需要重新准备这些输入。

## 底盘 ChassisControl 命令行发布

话题为 `/downstream/chassis_control`，类型为 [`byd_custom_msgs/msg/ChassisControl`](byd_custom_msgs/msg/ChassisControl.msg) 。在新终端加载同一工作空间，并与接收端使用相同的 ROS_DOMAIN_ID／DDS 设置：

```bash
source /opt/ros/humble/setup.bash
cd /mnt/nvme/codex/nav2_demo/nav2_ws
source install/local_setup.bash
ros2 topic info /downstream/chassis_control --verbose
```

当前统一入口的 `regulated_navigator` 接收该话题，遥控优先接管正在执行的固定路径或半自主任务，等待旧下游终态与实测停稳后输出遥控目标。接收条件包括节点 active 和新鲜 `/motion_state`，`/control_to_uart` 应只有导航器一个发布者。

| `op` | 操作 | 使用的速度字段 |
|---|---|---|
| `0`（OP_FORWARD） | 前进 | `linear_velocity`，单位 m/s |
| `1`（OP_BACKWARD） | 后退 | `linear_velocity`，单位 m/s |
| `2`（OP_TURN_LEFT） | 原地左转 | `angular_velocity`，单位 rad/s |
| `3`（OP_TURN_RIGHT） | 原地右转 | `angular_velocity`，单位 rad/s |

速度和 `acceleration` 均填写有限、非负幅值，正负方向由 `op` 决定；前进／后退会将角速度置零，左转／右转会将线速度置零。`acceleration` 是对应线／角轴的加速度请求，填 0 使用接收端默认值，实际输出还受限速及 S 曲线约束。下面每次只运行一条运动命令，换方向前先 `Ctrl+C` 停止原发布进程。

```bash
# 前进：0.1 m/s，50 Hz 持续发送。
ros2 topic pub --rate 50 --qos-reliability reliable --qos-durability volatile \
  /downstream/chassis_control byd_custom_msgs/msg/ChassisControl \
  '{header: {frame_id: base_link}, op: 0, linear_velocity: 0.1, angular_velocity: 0.0, acceleration: 0.3}'
```

```bash
# 后退：幅值仍为正数，op=1 决定倒车。
ros2 topic pub --rate 50 --qos-reliability reliable --qos-durability volatile \
  /downstream/chassis_control byd_custom_msgs/msg/ChassisControl \
  '{header: {frame_id: base_link}, op: 1, linear_velocity: 0.1, angular_velocity: 0.0, acceleration: 0.3}'
```

```bash
# 原地左转：0.2 rad/s。
ros2 topic pub --rate 50 --qos-reliability reliable --qos-durability volatile \
  /downstream/chassis_control byd_custom_msgs/msg/ChassisControl \
  '{header: {frame_id: base_link}, op: 2, linear_velocity: 0.0, angular_velocity: 0.2, acceleration: 0.3}'
```

```bash
# 原地右转：幅值仍为正数，op=3 决定右转。
ros2 topic pub --rate 50 --qos-reliability reliable --qos-durability volatile \
  /downstream/chassis_control byd_custom_msgs/msg/ChassisControl \
  '{header: {frame_id: base_link}, op: 3, linear_velocity: 0.0, angular_velocity: 0.2, acceleration: 0.3}'
```

停止原运动发布进程后，用下面命令以 50 Hz 连续发送 20 帧零目标，然后观察 `/motion_state` 的 `v_car/w_car` 确认停稳；没有单独的 STOP 操作码：

```bash
ros2 topic pub --rate 50 --times 20 --qos-reliability reliable --qos-durability volatile \
  /downstream/chassis_control byd_custom_msgs/msg/ChassisControl \
  '{header: {frame_id: base_link}, op: 0, linear_velocity: 0.0, angular_velocity: 0.0, acceleration: 0.3}'
```

只需发送一帧零速消息以检查消息接收或触发速度诊断时，可用：

```bash
ros2 topic pub --once --qos-reliability reliable --qos-durability volatile \
  /downstream/chassis_control byd_custom_msgs/msg/ChassisControl \
  '{header: {frame_id: base_link}, op: 0, linear_velocity: 0.0, angular_velocity: 0.0, acceleration: 0.0}'
```

`ros2 topic pub` 默认只有 1 Hz，而导航器底盘支路默认 `chassis_command_timeout=0.15` s，持续运动应显式使用上面的 50 Hz。超时会触发接收端停车处理；`Ctrl+C` 只结束发布进程，不会自动补发零速。固定路径交还导航前须结束全部遥控发布者，再等遥控超时减速与实测停稳后下发新路径；单帧或持续零速也会触发接管，不能仅把它当成无副作用的诊断开关。示例 Header 仅设置 `frame_id`，时间戳使用消息默认零值；当前两个消费者按本地接收时间计算命令超时。底盘实际执行与停稳通过运动反馈核对。

### 遥控正常停止的连续性与限幅

遥控已持有控制权时，`STOPPING` 期间收到续发或零速请求，会更新当前目标并回到 REMOTE，保留已有规划速度与加速度；不重新进入 HANDOVER，也不重复硬置零。首次从导航转遥控仍等待旧任务终态及实测停稳，反馈失效和出口发布者冲突仍按原保护分支输出零速。150 ms 指令超时和 200 ms 反馈超时保持。

遥控 S 曲线保留每条消息的加速度请求，降低目标速度时连续减速，降低加速度上限时按 jerk 回收已有加速度。已有加速度不会瞬间跳到新上限，因此切换后的短暂过渡值可能仍高于新请求；实际硬速度上限仍由遥控出口约束。离散尾段在速度误差和加速度都足够小时收尾，避免直接截速导致停车尾段 jerk 超限。为保证松键时能连续回收加速度，正常加速也遵守线／角对应加速 jerk 与减速 jerk 中较小的一项。

当前遥控线轴正常停车参数为 `chassis_linear_decel_max=0.6` m/s²、`chassis_linear_decel_jerk_max=1.0` m/s³。正常停车距离和载荷响应需按当前配置核对；先前 0.3 m/s² 档的合成闭环结果不代表当前 0.6 m/s² 档已完成实车舒适性验收。建议先在 0.3 m/s 下核对实车停车距离与载荷响应，再验收更高速度。

上位机按住期间应稳定续发目标，松开时发合法 op 的零线速／零角速请求后停止续发；接收端超时停车作为断流处理。三路验收同步记录 `/downstream/chassis_control`、`/control_to_uart`、`/motion_state`，同时区分正常停车与反馈失效／出口冲突的保护置零。`ControlRes` 没有 Header，接收时间曲线含传输／调度抖动，不能直接把短间隔差分峰值当作机械 jerk；内部规划周期约束与实测反馈应分别报告。

## 键盘后台遥控

键盘与上面的命令行 Topic 遥控共用同一个入口。键盘只发送目标指令，最终控车话题由导航器发布：

```text
W／S／A／D 或方向键
  → myagv_keyboard_control
  → /downstream/chassis_control（byd_custom_msgs/msg/ChassisControl）
  → regulated_navigator：控制权交接、S 曲线加减速
  → /control_to_uart（byd_custom_msgs/msg/ControlRes）
```

当前统一入口不再通过 `operation_mode:=remote` 启动键盘。需要先启动规控，再在另一个交互终端单独启动键盘。键盘不是独立的底盘直控节点，不能只启动键盘就期待收到 `/control_to_uart`。

### 两个终端启动

先准备实际定位、传感器、底盘驱动和 `/motion_state` 反馈。在新的终端加载本次编译的 `nav2_ws`，避免沿用其他工作空间的环境。以下以 ROS 域 0 为例；若实车使用其他域，两个终端及定位、底盘节点都改为实际域，并保持 DDS 配置一致。

终端一启动统一规控，后台待命遥控、固定路径与半自主 Lattice：

```bash
source /opt/ros/humble/setup.bash
cd /mnt/nvme/codex/nav2_demo/nav2_ws
source install/local_setup.bash
export ROS_DOMAIN_ID=0
ros2 launch nav2_regulated_modules regulated_modules.launch.py
```

终端二启动键盘，在这个终端输入方向键：

```bash
source /opt/ros/humble/setup.bash
cd /mnt/nvme/codex/nav2_demo/nav2_ws
source install/local_setup.bash
export ROS_DOMAIN_ID=0
ros2 launch myagv_keyboard_control keyboard_control.launch.py
```

Launch 自动把当前 Shell 的终端设备传给节点，不要把键盘输入进程放到无法接收按键的后台。需要指定设备时使用当前用户自己的 `input_device:=/dev/pts/实际编号`。节点支持 `params_file:=/绝对路径/keyboard_control.yaml`，默认读取键盘包安装目录的配置；该参数只影响键盘，不会修改导航器配置。

### 按键、接管与停车

| 按键 | 消息 op | 行为 |
|---|---:|---|
| W／↑ | 0 | 前进，发送非负线速度幅值 |
| S／↓ | 1 | 后退，幅值仍为正，方向由 op 决定 |
| A／← | 2 | 左转，发送非负角速度幅值 |
| D／→ | 3 | 右转，幅值仍为正，方向由 op 决定 |
| X／空格 | 保留当前合法 op | 三帧零速度请求后停止发布 |
| Q | 保留当前合法 op | 三帧零速度请求后退出 |

- 键盘启动时保持静默；收到方向键后按 100 Hz 发送目标。有效遥控取消当前导航，等待旧下游任务结束和新鲜停稳反馈后接管，旧路径不会自动恢复。
- 终端不能直接识别松键。默认最后一次方向键输入后超过 0.5 秒，发送三帧零速并停止发布；需要持续运动时重复输入方向键。
- X／空格／Q 发的是下游平滑停车请求，不代表机械急停。Ctrl+C、进程异常或断流由下游默认 0.15 秒命令超时触发减速；超时时间不包含实际减速时间。
- 停车请求后键盘不再持续发零速；下游在命令过期且实测停稳后释放控制权。发送新的固定路径或 Lattice Action 前，先确认遥控已释放。不要同时运行键盘和前面的命令行遥控发布进程。

### 键盘配置和加减速度归属

键盘实际加载的源配置是 [keyboard_control.yaml](../../myagv_keyboard_control/config/keyboard_control.yaml) 。[regulated_modules.yaml](regulated_modules.yaml) 末尾也保留同值键盘参数块，但主入口不会因此自动启动键盘；修改该块不会替代键盘 Launch 默认加载的配置。

| 键盘参数 | 当前值 | 说明 |
|---|---|---|
| `output_topic` | `/downstream/chassis_control` | 输出类型为 ChassisControl，不能直接改为 ControlRes 底盘出口 |
| `publish_rate` | 100.0 Hz | 有效方向指令的发送频率 |
| `linear_speed`／`max_linear_speed` | 0.3／0.3 m/s | 目标线速度和键盘限幅，取较小值 |
| `angular_speed`／`max_angular_speed` | 0.3／0.3 rad/s | 目标角速度和键盘限幅，取较小值 |
| `command_timeout` | 0.5 s | 按键超时；0 表示关闭按键超时，下游仍保留断流保护 |
| `input_device` | `/dev/tty` | Launch 自动覆盖为当前交互终端 |

键盘消息始终设置 `acceleration=0`，使用下游默认加速度。本地旧 `*_accel_limit`、`*_decel_limit`、`*_accel_jerk_limit` 和 `*_decel_jerk_limit` 已移除，不再执行第二次平滑。

加减速度和 jerk 在 [regulated_modules.yaml](regulated_modules.yaml) 的 `regulated_navigator.ros__parameters` 下设置：

| 约束 | 线速度轴参数／当前值 | 角速度轴参数／当前值 |
|---|---|---|
| 默认加速度 | `chassis_default_linear_accel_max`／1.5 m/s² | `chassis_default_angular_accel_max`／1.0 rad/s² |
| 加速度硬上限 | `chassis_linear_accel_max`／2.0 m/s² | `chassis_angular_accel_max`／1.5 rad/s² |
| 减速度上限 | `chassis_linear_decel_max`／0.6 m/s² | `chassis_angular_decel_max`／1.5 rad/s² |
| 加速 jerk | `chassis_linear_accel_jerk_max`／3.0 m/s³ | `chassis_angular_accel_jerk_max`／3.0 rad/s³ |
| 减速 jerk | `chassis_linear_decel_jerk_max`／1.0 m/s³ | `chassis_angular_decel_jerk_max`／3.0 rad/s³ |

下游遥控速度硬上限由 `chassis_linear_speed_max=0.8 m/s`、`chassis_angular_speed_max=0.8 rad/s` 再次约束；当前键盘有效目标仍为 0.3。修改键盘配置后重新安装键盘包并重启键盘；修改导航器配置后重新安装规控包并重启规控入口。这里的参数按启动配置生效，不承诺运行期动态更新。

### 没有控车话题或一直零速时

在加载相同环境的观察终端运行，核对工作空间、ROS 域、生命周期、反馈和发布者：

```bash
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
ros2 pkg prefix nav2_regulated_modules
ros2 pkg prefix myagv_keyboard_control
ros2 lifecycle get /regulated_navigator
ros2 topic info /downstream/chassis_control --verbose
ros2 topic echo /downstream/chassis_control
```

观察到按键目标后，用 Ctrl+C 结束 echo，再分别检查：

```bash
ros2 topic info /control_to_uart --verbose
ros2 topic hz /motion_state
ros2 topic echo /control_to_uart
```

| 现象 | 核对方向 |
|---|---|
| 没有 `/downstream/chassis_control` 的键盘消息 | 键盘是否启动成功、是否在正确终端按键、域及 DDS 是否一致；空闲时无消息是正常行为 |
| 没有 `/control_to_uart` 发布者 | 导航器是否成功配置、工作空间是否正确、是否查询了错误的 ROS 域 |
| 有键盘目标，但输出全零 | 导航器是否 Active、MotionState 是否持续更新；默认 `chassis_motion_state_timeout=0.2 s`，还需完成交接停稳 |
| 出口出现多个发布者 | `/control_to_uart` 应只有导航器；旧键盘直控或 controlpub 并行会触发冲突保护 |
| 一次按键后很快停车 | 键盘 0.5 秒按键有效时间和下游 0.15 秒接收超时是两层独立条件 |

2026-11-25 使用新版两条 Launch 在隔离域完成消息链验证：缺 MotionState 时输出全零，注入隔离静止反馈后四方向输出符号正确，最终出口仅导航器发布，Q 正常退出。该结果仅证明接口与输出链路，不代表实车运动或定位已经验证。进一步说明见 [键盘包 README](../../myagv_keyboard_control/README.md) 。

## 固定路径 Action 示例

以下数字取自 2026-11-25 本机后台仿真的实际请求，坐标保留六位小数，使用 `map` 坐标系。先结束上面的遥控发布进程，等待控制权释放与 `/motion_state` 停稳，再发送 Action。固定路径示例对应车辆位于起点附近、车头朝向约 −2.04835 rad 的状态。

| 项目 | 实际数值 |
|---|---|
| 起点 | x＝9.004632 m，y＝−4.608506 m |
| 终点 | x＝8.751848 m，y＝−5.096974 m |
| 路段长度 | 约 0.55 m |
| 方向与速度 | `motion_direction=1`，前进 0.15 m/s |

```bash
ros2 action send_goal --feedback /navigation_service byd_custom_msgs/action/NavigationService \
'{
  task_id: fixed_line_demo,
  navi_segment: [{
    segment_type: 1,
    segment_id: line_01,
    motion_direction: 1,
    max_speed: 0.15,
    node1: {x: 9.004632, y: -4.608506, z: 0.0},
    node2: {x: 8.751848, y: -5.096974, z: 0.0}
  }]
}'
```

`segment_type=1` 表示直线，路径点的车头航向由路径切线与运动方向生成。收到 `SUCCEEDED` 且结果 `finish=true` 后，再通过运动反馈核对停稳。消息字段见 [NavigationService.action](byd_custom_msgs/action/NavigationService.action) 和 [NaviSegment.msg](byd_custom_msgs/msg/NaviSegment.msg) 。

## 固定路径 Action 日志与终态诊断

启动 `regulated_modules.launch.py` 后，固定路径 Action 的接收、分段参数、准入结论、路径准备、排队交接、FollowPath 响应和最终结果均以 INFO 或更高级别打印到启动终端及 `regulated_navigator.log`。逐个插值点仍为 DEBUG，执行进度最多每秒打印一次，避免逐控制周期刷屏。

以 `uuid` 关联一次外层 Action，以 `task_id` 关联业务任务；业务可以重复使用同一 task_id，因此不能只凭 task_id 判断是否同一次请求。进入执行后再分配 `generation`，每次下发 FollowPath 带 `follow_sequence`。排队或准备阶段结束的请求会打印 `started=false`、`execution_generation=0`，同时保留当时的 `current_generation`，避免误归到旧任务。

接收时打印所有 `navi_segment` 字段，包括段 ID、名称、类型、方向、速度、起终点和两个控制点。`max_load_speed` 与 `dwell_time` 仅记录请求值，当前固定路径链不按它们执行载重限速或停留调度。

典型日志前缀与用途：

| 前缀 | 含义 |
|---|---|
| 收到固定路径 Action | 请求刚进入 Goal 回调，尚未保证接受 |
| 固定路径 Action 拒绝 | `decision=REJECT` 和原因；未接受的 Goal 没有 finish 结果 |
| 固定路径 Action 准入通过 | 接受请求，后续仍可能在准备或交接阶段中止 |
| 固定路径 Action 已排队 | 等待旧任务终态、反馈停稳、导航输出静默与 TF |
| 固定路径等待启动确认 | `WAIT_STOP_CONFIRMATION`，已接收但收尾后的新反馈／静默窗口尚未满足，尚未下发 FollowPath |
| 固定路径排队条件满足，开始执行 | 启动前完整检查通过，打印本次 `queue_wait_s`，随后下发 FollowPath |
| 固定路径下游 Goal 响应 | 下游是否接受，以及该回调是否仍属于当前任务 |
| 固定路径下游终态 | 下游 SUCCEEDED／ABORTED／CANCELED／UNKNOWN 及数值结果码 |
| 固定路径执行进度 | 进度、剩余距离、控制器反馈速度及恢复次数 |
| 固定路径 Action 请求终止 | 取消／抢占／保护接管的触发原因，尚未保证收口或停稳 |
| 固定路径 Action 终态 | 上层 status、finish、身份、耗时及终止原因 |

`finish=false` 会明确区分 `CANCELED`（客户端取消）和 `ABORTED`（准备失败、内部中止、抢占、超时或执行失败）。准备阶段的几何失败直接携带段号与原因，例如 `COINCIDENT_ENDPOINTS`、`NONFINITE_COORDINATES`、`DISCONNECTED_SEGMENTS` 和 `UNSUPPORTED_SEGMENT_TYPE`；准入失败包括 `NODE_INACTIVE`、`CHASSIS_NOT_READY`、`EXECUTION_NOT_READY`、`HANDOVER_PENDING`、`NOT_DRAINED_OR_STOPPED` 和 `TF_UNAVAILABLE`。

原因附近的诊断快照包括底盘控制权、统一出口发布者数量、反馈接收年龄及线角速度、导航输出静默状态、各执行节点的生命周期响应年龄，以及地图到车体的 TF 和定位误差。`snapshot_busy=true` 表示底盘控制锁正被使用，本次日志不等待该锁，也不能据此认定为准入失败；其他快照并非严格同步采样。内部任务状态数值依次为 IDLE=0、PLANNING=1、SMOOTHING=2、CONTROLLING=3、REPLANNING=4、CLEARING_COSTMAP=5、LOCALIZATION_LOST=6、CANCELING=7、SUCCEEDED=8、FAILED=9。

当前 `nav2_msgs/action/FollowPath` 的 Result 仅包含 `std_msgs/Empty`，没有错误码或错误文本。日志会说明此限制，并记录 ROS Action 结果码；底层控制器为什么中止仍需按时间、代次及 FollowPath 轮次关联 `controller_server.log`，不能从空 Result 编造原因。日志中的定位误差、成功状态和零速请求不代替独立实车精度与机械停稳验收。Action 消息定义、准入阈值、运动控制和恢复策略保持不变。

### 固定路径避障状态下的纯旋转

正常旋转上限由 `controller_server.FixedPathController.rotate_to_heading_angular_vel` 设置，当前为 `0.5` rad/s，约 `28.65°/s`。统一入口将同一数值仅注入固定路径平滑器的 `collision_rotation_max_velocity`，无需在两处分别维护；该平滑器参数默认 `0`，表示沿用原旋转门控，Lattice 通道不注入。

曲线跟踪单独使用 `FixedPathController.tracking_angular_vel_limit=0.4` rad/s，保持本项目原跟踪角速度与曲率限速包络。其他通道或旧参数文件未设置此项时，默认沿用其原有 `rotate_to_heading_angular_vel`，保留原跟踪行为。

启用 collision 状态后，固定路径纯旋转（控制器线速度 x／y 均为零）按正常旋转上限的状态比例限制角速度目标：

| 状态 | 纯旋转目标上限，rad/s | 约合 °/s |
|---|---:|---:|
| 4，正常 | 0.500 | 28.65 |
| 3，一级减速 | 0.325 | 18.62 |
| 2，二级减速 | 0.175 | 10.03 |
| 0／1，停车 | 0 | 0 |

纯旋转使用 `clamp(控制器角速度, -本状态角速度上限, +本状态角速度上限)`，不再把每周期基于实测速度的小幅加速请求反复乘小。保留控制器的末端比例减速和角加速度约束，目标之后继续经过原 S 曲线；状态降低时不会瞬间截断已有输出，因此短时输出可能高于新目标上限。

有平移的直线／曲线速度仍走原任务线速度限幅及同步缩放，保持原曲率关系。任务速度基准清零、停车状态、非法状态及状态超时继续沿原零目标制动；碰撞检测区域与状态生成逻辑保持。新参数必须为有限非负数，配置后需经过生命周期清理／重新配置才能变更，避免运动中修改角速度可行域。实际旋转速度还受硬角速度上限、航向误差、反馈与制动约束；上述候选上限需结合车体旋转扫掠范围在实车验收。

### 连续发送固定路径 Action

前一个固定路径 Action 返回 `finish=true` 后，可以立即发送下一个合法固定路径 Goal。接收阶段仍检查节点激活、执行通道、旧子任务收口、底盘控制权、唯一出口、新鲜停稳反馈、TF 及分段参数；仅收尾之后的新反馈和导航静默窗口尚未满足时，允许接收并进入现有单个待执行槽。

接收与路径准备两处采用相同规则，避免已接受的 Goal 因同一静默窗口在准备阶段被中止。已接收表示任务进入准备／排队流程，尚不保证已经下发 FollowPath；排队中几何生成失败、客户端取消、遥控或底盘保护接管、节点停用及执行通道失效，会明确返回对应终态与原因。

实际启动继续要求旧请求计数归零、收尾后的新鲜停稳反馈、至少 200 ms 的导航零速静默、底盘许可、执行通道和 TF 全部通过。等待异步进行，不阻塞控制回调；监控周期为 200 ms，因此满足静默条件后可能还需等到下一监控周期。此衔接保留段间停车确认，不等同于跨 Action 不停车拼接。

已有待执行 Goal 时，新请求仍按原有规则拒绝，不覆盖待执行槽。等待超过现有 `server_timeout`（默认 5 s）返回 `ABORTED、finish=false`，并输出诊断快照；Lattice 的接收准入、遥控曲线及各模式速度／加减速／jerk 参数保持。

## 半自主 Lattice Action 示例

下面的目标取自同次仿真的半自主到点用例，可在上述固定路径完成并停稳后发送。实测请求时车辆约位于 `(8.754544, -5.091547)`，目标在该车头朝向的后方约 0.55 m。Lattice 根据地图搜索含倒车能力的路径，保留目标车头航向。

| 项目 | 实际数值 |
|---|---|
| 目标位置 | x＝9.007079 m，y＝−4.602951 m，z＝0 m |
| 目标航向 | yaw≈−2.04784 rad |
| 目标四元数 | x＝0，y＝0，z＝−0.854152901，w＝0.520021943 |
| Action | `/navigate_to_pose`，`nav2_msgs/action/NavigateToPose` |

```bash
ros2 action send_goal --feedback /navigate_to_pose nav2_msgs/action/NavigateToPose \
'{
  pose: {
    header: {frame_id: map},
    pose: {
      position: {x: 9.007079, y: -4.602951, z: 0.0},
      orientation: {x: 0.0, y: 0.0, z: -0.854152901, w: 0.520021943}
    }
  },
  behavior_tree: ""
}'
```

此 Goal 提供目标位姿，速度采用当前控制器与平滑器配置，`behavior_tree` 保持为空。协调器请求一次 Lattice 规划，冻结结果后按分段路径跟踪；完整路径可在 `/autonomous_fixed/plan` 观察。使用其他地图或其他车辆起点时，需要据实际定位和可通行区域调整这些坐标。

### 结果判断与取消任务

- `Goal accepted with ID: ...` 仅表示目标被接收，保存该 UUID 以便精确取消。`Goal finished with status: SUCCEEDED` 才表示任务成功；`ABORTED` 表示失败，`CANCELED` 表示取消。
- 反馈包括 `current_pose`、`distance_remaining`、`navigation_time` 和 `number_of_recoveries`。自主剩余距离取下游路径估计与当前请求目标直线距离的较大值，避免最近路径点已到末点时提前归零；这仍不是独立物理真值。规划或换路径后首次控制反馈尚未到达时，使用目标直线距离作为下界。
- `estimated_time_remaining` 包含平移、终点转向及默认 0.5 秒停稳的估计，原地转向或低速时不直接置零；估计值不参与成功判定。Duration 要同时看 `sec` 和 `nanosec`，`nanosec: 0` 也可以表示合法的整秒。
- 自主 `number_of_recoveries` 为控制恢复与定位丢失后恢复执行次数之和，受字段范围限制时饱和显示；控制恢复的次数上限仍单独生效。
- 默认场景的最终位置／航向／速度需满足配置阈值并连续稳定 0.5 秒；Action 成功与独立实车精度验收分开评价。失败原因可查看 `/tmp/nav2_logs/nav2_regulated_modules/regulated_navigator.log`，若设置了 `log_dir` 则使用对应目录。
- 本机已核对的 Humble `ros2 action send_goal` 在目标被接收后支持原终端 `Ctrl+C` 请求取消该目标。等待取消结果，并确认 `/motion_state` 的 `v_car/w_car` 停稳；关闭终端或客户端断开不能作为停车确认。

也可在另一终端按 UUID 取消单点任务。将 `GOAL_UUID` 替换成发送命令打印的 32 位目标 ID；转换成功后才发送取消请求，时间戳保持零，仅匹配该 UUID。

```bash
GOAL_UUID='替换为本轮目标的32位UUID'
GOAL_UUID_BYTES=$(python3 -c 'import sys, uuid; u = uuid.UUID(sys.argv[1]); assert u.int != 0, "目标 UUID 不能全为零"; print(list(u.bytes))' "$GOAL_UUID") && \
ros2 service call /navigate_to_pose/_action/cancel_goal \
  action_msgs/srv/CancelGoal \
  "{goal_info: {goal_id: {uuid: $GOAL_UUID_BYTES}, stamp: {sec: 0, nanosec: 0}}}"
```


## 固定路径、collision 与测试

NavigationService 支持直线／三次贝塞尔；各段同向，方向 1 前进、2 倒车，max_speed 始终为正。任务限速取各段最小值，再受 fixed_path_max_speed=1.5 限制。起步航向和速度保护可能先转向或低速跟踪；Action 成功与独立速度／定位验收分别记录。

固定路径直接使用业务分段生成的 Path，不调用全局规划或路径平滑 Action，也不自动搜索绕障路线。`motion_direction=2` 时按路径切线反向编码车头姿态，并以负线速度执行；`max_load_speed`、`dwell_time` 当前未在这条固定路径执行链中实现对应的限速／停留调度，不能仅凭消息字段存在就认为已生效。

当前直接规控参数的起步上限为 `start_offset_speed_limit=0.30 m/s`，仍受更低任务限速约束。保护距离按沿路径投影进度计算：至少从首次有效投影位置再前进 `start_speed_limit_distance=0.50 m`，并且横向／运动方向航向误差连续 10 个周期达标后才解除；这不是车辆到起点的直线距离。起步保护在同一路径解除后不重复开启。

终点参数与成功条件按当前源码分开理解：

- 直接规控默认 `goal_stop_entry_tolerance=0.008 m`；进入停车入口或满足末段越过终点平面条件后，控制器锁存零速并停止继续转向。位置精度仍按 `xy_goal_tolerance=0.01 m` 检查，实际轮速由下游执行链决定。
- `terminal_convergence_enabled=true` 时，优先要求当前位置精度、定位／速度反馈时效及停稳条件连续通过 1 秒复核；已锁停且新鲜反馈持续停稳 2 秒、定位仍新鲜时，也可经兜底返回成功并记录 WARN。因此必须同时检查误差、超限标志和复核日志。
- 直接规控默认终点减速度 `0.20 m/s²`、末段接近速度 `0.015 m/s`，动态制动裕量为低速 `0.010 m`／高速 `0.050 m`，过渡速度 `0.50 m/s`。仿真包装有独立参数与覆盖逻辑，不能把两套配置的调参结果直接混用。
- 直接入口 YAML 的终点基础前视为 `goal_terminal_lookahead_dist=0.30 m`，参考速度 `0.30 m/s`，速度增益 `0.20 s`，距离限制为 `0.20～0.40 m`。场景 YAML 与通用 C++ 回退仍分别为 `0.20 m`、`0.75 m/s`、`0.10 s`、`0.15～0.25 m`；不能用回退值替代直接入口配置。正常前视到末段前视的混合区间为距终点 `0.50～0.10 m`。
- 剩余距离已使用相邻有效线段的连续投影弧长，避免最近采样点切换时的计距台阶；实现见 [fixed_path_progress.hpp](nav2_regulated_modules/include/nav2_regulated_modules/detail/fixed_path_progress.hpp) 。`selectCarrot()` 仍从最近离散路径点累计长度选点，路径不足前视距离时沿终点切线外推虚拟跟踪点；该选点过程没有一并改为段内连续插值，不改变业务终点。

实现入口见 [固定路径控制器](nav2_regulated_modules/src/fixed_path_controller.cpp) 、[末端前视混合](nav2_regulated_modules/include/nav2_regulated_modules/detail/terminal_lookahead.hpp) 和 [Controller Server 到点复核](nav2_controller/src/controller_server.cpp) 。

固定路径和半自主通道默认消费外部 collision 状态。状态 4／3／2 分别为任务速度上限的 100%／65%／35%，1／0 停止；首次从未收到消息按 4，收到后非法值或断流达到 0.5 秒停车。恢复 4 只解除限制，不创建任务或恢复已取消任务。后台遥控使用独立的原遥控 S 曲线，不经过导航碰撞速度门；交接／反馈失效使用保护性零速，不能据正常导航的平滑限制承诺该保护阶段的制动舒适性。

直接规控和 myworld 入口的 `use_collision_monitor`（检测状态链）、`use_collision_velocity_gate`（速度门）均默认 false，二者独立；区域可视化本身不产生碰撞状态。启用检测链后，翻译器从雷达和动态区域生成 `/collision_state`，unified／fixed_path／autonomous_fixed 可按状态减速停车。Launch 的 enable_collision_state 默认 true 与独立 C++ 节点 collision_state_enabled 的回退 false 属于不同配置层。旧速度门命令须改用 `use_collision_velocity_gate:=true`；用法及雷达参数见[碰撞状态链说明](nav2_regulated_modules/README.md#collision-状态与-collision-monitor) 。

- [规控完整说明](nav2_regulated_modules/README.md) ：模式、反馈、默认配置与门控状态表。
- [50 Hz collision Action 例子](nav2_regulated_modules/tools/COLLISION_TEST.md) ：周期 4→3→2→1→0、1.5 m/s、往返倒车及结果分类。
- [测试工具](nav2_regulated_modules/tools/README.md) ：现有环境观察与隔离仿真实验的区别。
- [分开验收](nav2_regulated_modules/doc/action_only_acceptance.md) ：速度停稳、定位覆盖与精度独立评价。
- [固定路径架构](nav2_regulated_modules/doc/fixed_path_architecture.md) ：既有模块职责与流程；其中旧的 Collision Monitor 默认开启描述以本文当前配置为准。

`collision_action_test.py` 已区分实车与仿真：两者默认均使用 `/motion_state`／MotionState；`--runtime sim` 默认巡航触发、往返均前进并持续运行，`--runtime real` 默认周期调度、去程前进返程倒车、四程。实车必须显式提供 `--a X Y --b X Y`，工具不替现场选择路线。仿真显式选其他末级名称的反馈话题时保留 Odometry 兼容，`--odom-topic` 只供仿真使用且与 `--feedback-topic` 互斥。

`--schedule periodic` 选择独立周期调度，发布调用目标频率为 50 Hz；五态保持时间默认仿真为 4／3／3／3／3 秒，实车为 12／4／4／3／3 秒，可用 `--state-durations` 覆盖。实际时序、各方向／状态响应和同一 Action 停后恢复分别记录，未覆盖的观察项标为 UNAVAILABLE。

截至本次文档核对，隔离真实节点配合合成反馈的测试、当前地图仿真测试、实车验证是不同证据层级。周期仿真仅取得部分减速／停止有效证据；独立状态源启停验收因 5 秒起步窗内一直转向而 UNAVAILABLE，断流停车和同任务恢复的完整两程验收仍未完成。历史原始报告由外层项目维护，本文不替代报告。

## 日志与排查

运行日志默认在 `/tmp/nav2_logs`，可用 log_dir 指向数据盘，ROS Launch 日志由 ROS_LOG_DIR 管理。统一入口当前跳过独立 velocity_diagnostics 节点，导航器 TfDiagnostics 仅在显式 fixed_path 分支创建，因此 enable_velocity_diagnostics=true 仍需结合实际启动节点判断诊断覆盖。

```bash
ros2 lifecycle get /regulated_navigator
ros2 lifecycle get /map_server
ros2 lifecycle get /fixed_path_exec/controller_server
ros2 lifecycle get /fixed_path_exec/velocity_smoother
ros2 lifecycle get /lattice_exec/controller_server
ros2 lifecycle get /lattice_exec/velocity_smoother
ros2 lifecycle get /lattice_exec/planner_server
ros2 topic info /control_to_uart --verbose
ros2 topic info /motion_state --verbose
ros2 topic hz /motion_state
ros2 run tf2_ros tf2_echo map base_link
```
