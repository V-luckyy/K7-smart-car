# K7 常用命令

实验面板：[软件停车、ROS 图巡检、板端部署与控制器插件契约](K7_面板与算法接入.md)。


要在 Windows 上看三车编队，直接跳到[第 10 节：WSL2 仿真](#wsl2-sim)。以下实车命令在 K7 的 Bash 执行，假定工作区为 `~/Code/K7_ros2`，车辆 namespace 为 `car1`。2026-10-25 已验证全量构建、无感知单车架空运行、停车与记录；感知、落地循迹和编队待验收。完整定义见 [架构手册](K7_开发架构方案.md)。

## 1. 环境与构建

```bash
cd ~/Code/K7_ros2
source /opt/ros/jazzy/setup.bash
colcon list
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
```

新终端也要 source 系统与本工作区。`colcon list` 应只有架构手册列出的 8 个自有包（`k7_sim` 只用于 PC 端仿真）；旧算法包和节点已从源码删除。出现旧包/旧节点时，按[升级清理](K7_上手操作指南.md#3-k7-软件部署)替换旧 src、清理 build/install/log 并使用新终端，不要混用历史 overlay。任务统一用 launch，已删除旧 run/ 脚本。

断电后先保留日志、检查磁盘空间和源码，再尝试 `colcon build --symlink-install --cmake-clean-cache --parallel-workers 2`。仍有旧目标时，可在确认当前目录后将 `build`、`install`、`log` 重命名备份，在只 source 系统 ROS 的新终端重建；不要删除源码。日志中的 undefined reference 不能仅凭“曾断电”判为硬件故障。

## 2. 唯一启动入口

所有车辆都使用 `k7_bringup/launch/robot.launch.py` 启动。参数以 `参数名:=值` 传入；每辆车各启动一个 launch 实例，并用不同的 `namespace` 隔离节点和话题。launch 启动后任务状态为 IDLE，不会自动行驶。

| 参数 | 默认值 | 用途 |
|---|---|---|
| `profile` | `trajectory` | 车辆任务类型：`manual` 手动遥控、`trajectory` 单车路径、`formation` 跟随前车。 |
| `algorithm` | `apf_stanley` | 控制算法。当前只实现 `apf_stanley`；无感知测试时控制器自动走 Stanley-only 分支。 |
| `namespace` | `car1` | 本车 ROS 命名空间。多车必须各自使用唯一名称，例如 `car1`、`car2`。 |
| `config` | 安装目录中的 `robot.yaml` | 本车配置文件路径。多车可分别指定 YAML；使用自定义文件时传绝对路径。 |
| `test_mode` | `none` | `none` 为正常感知模式；`no_perception` 仅适用于 `trajectory` 和 `formation`，用于无相机低速功能验证。 |
| `publish_fleet` | `false` | 是否发布本车 `fleet/state`。需要其他车辆跟随的主车必须设为 `true`。 |
| `record` | `false` | 是否在 launch 后立即开始写实验数据。默认不写盘；运行中仍可通过记录服务开始或停止。 |

```bash
ros2 launch k7_bringup robot.launch.py profile:=trajectory namespace:=car1
# 手动模式，默认不记录
ros2 launch k7_bringup robot.launch.py profile:=manual namespace:=car1
# 自定义配置，启动即记录；仍不会自动行驶
ros2 launch k7_bringup robot.launch.py profile:=trajectory namespace:=car1 config:=$HOME/k7/car1.yaml record:=true
# 无感知低速单车路径测试；仅限封闭空旷场地
ros2 launch k7_bringup robot.launch.py profile:=trajectory namespace:=car1 test_mode:=no_perception
```

以上是不同启动示例，不是要同时执行的命令。单车给定路径用 `profile:=trajectory`；无感知验证可附加 `test_mode:=no_perception`。多车编队中主车通常用 `profile:=trajectory publish_fleet:=true`，跟随车用 `profile:=formation`；如需无感知验证，每辆车的启动命令都要分别附加 `test_mode:=no_perception`。编队坐标、启动顺序及完整命令见[编队说明](多机编队_LeaderFollower_说明.md)。

默认 `algorithm:=apf_stanley`，只有此算法已接入；未知算法和不支持的参数组合会拒绝启动。换 profile、算法或参数前，必须先停车确认，再退出并重启。

## 3. 启动前检查

```bash
ros2 node list
ros2 action list -t
ros2 service list -t
ros2 topic echo /car1/task/status --once
ros2 topic echo /car1/control/status --once
ros2 topic echo /car1/perception/scan --once
ros2 topic echo /car1/odom --once
ros2 topic info /car1/cmd_vel --verbose
```

`cmd_vel` 只能有 `command_guard` 一个发布者。正常模式下标定未确认、扇区未知/过近、反馈过期或底盘禁能时不授权。不能靠把 `calibration_confirmed` 改成 true 绕过实际标定。

`test_mode:=no_perception` 可用于 `trajectory` 单车路径或 `formation` 编队。它不启动相机/双目节点，控制器仅运行 Stanley，guard 不检查 scan，并对最终线速度限幅到 0.05 m/s。此模式没有避障和近障停车能力，只能在封闭空旷场地测试并安排现场急停；正常运行不要启用。每辆车都要单独带上此参数。

## 4. 单车路径 Action

仅在低速验收区域、起点和朝向与下例一致时执行。启动 `trajectory` 后，下面路径是 `car1/odom` 中从 (0,0) 沿 +x 到 (2,0)，目标速度 0.10 m/s：

```bash
ros2 action send_goal /car1/task/follow_path k7_msgs/action/FollowPath "{path: {header: {frame_id: car1/odom}, poses: [{pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}}, {pose: {position: {x: 2.0, y: 0.0}, orientation: {w: 1.0}}}]}, target_speed: 0.10, position_tolerance: 0.10, yaw_tolerance: 0.15}" --feedback
```

坐标按当前 odom 重设后的原点解释，不能直接复用上次运行的坐标。路径末点四元数表示期望终点航向；非直线路径应由任务客户端生成，不手工堆长命令。Action 客户端可调用标准取消；终端退出本身不作为可靠停车命令。

### 两圈向外螺线

以下客户端发送一条从 `car1/odom` 原点向外扩展的阿基米德螺线：两圈、外径 3 m、500 个路点、目标速度 0.05 m/s。车辆起步时应位于原点且车头朝 `+x`。先按前文启动 `trajectory`；首次验证建议加 `test_mode:=no_perception`，并只在封闭空旷场地进行，现场安排急停。另开终端发送：

```bash
ros2 run k7_tasks ref_path --ros-args -r __ns:=/car1
```

轨迹生成与 Action 发送统一放在 `k7_tasks/k7_tasks/ref_path.py`。生成函数返回 `(x, y, yaw)` 路点；后续新增轨迹在同一文件添加生成函数，复用发送入口。坐标系按 namespace 自动选择，此命令使用 `car1/odom`。

终点位于约 `(1.5, 0)`，末端航向沿螺线切线（约 `+85.5` 度）。全程约 9.65 m，按 0.05 m/s 匀速约需 193 秒，实际耗时取决于转向减速；任务超时位于统一配置 `robot.yaml` 的 `task_manager.max_task_time`，默认 300 秒。无感知模式没有避障能力；正常感知模式需完成双目标定后再运行。

当前螺线中心的曲率半径约 0.06 m；控制器按 `control_point / tan(max_steer)` 计算的最小半径约 0.24 m，双轮不倒转也限制转弯半径。因此默认路径的中心段尚不满足跟踪能力，任务成功返回不代表完整跟踪两圈。2026-10-25 架空运行已观察到内圈偏离和换圈；落地前先用直线、较大半径圆弧验收，再确认螺线几何与控制约束。

架空时 odom 的位姿与航向来自轮速积分，车身不必实际移动或旋转。架空只验证指令、差速执行、反馈和停车，不能用于判定落地误差、轮距标定或轮速 PID 效果。

## 5. 手动速度

启动 `manual`。先在另一终端持续发送带时间戳的零速，再授权，避免授权后 0.25 s 没有遥控输入而退出：

```bash
ros2 topic pub /car1/teleop/cmd_vel geometry_msgs/msg/TwistStamped "{header: {stamp: now, frame_id: car1/base_link}, twist: {linear: {x: 0.0}, angular: {z: 0.0}}}" -r 20
# 另一终端
ros2 service call /car1/task/set_manual std_srvs/srv/SetBool "{data: true}"
```

实际遥控客户端应持续 20 Hz 更新消息，松开使能时发零，不能只在按键变化时发。允许前进并同时转向；不支持倒车、原地旋转。手动模式不自动 APF 绕障，仍保留近障停车。不要向 `cmd_vel`、`control/candidate` 或内部授权服务直接注入命令。

## 6. 停车与恢复

```bash
ros2 service call /car1/task/stop std_srvs/srv/Trigger "{}"
ros2 topic echo /car1/task/status
# 软件锁定停车
ros2 service call /car1/control/hold std_srvs/srv/SetBool "{data: true}"
# 排除故障后解除锁定；不会恢复旧任务
ros2 service call /car1/control/hold std_srvs/srv/SetBool "{data: false}"
ros2 service call /car1/task/stop std_srvs/srv/Trigger "{}"
```

`task/stop` 返回 success 仅表示受理。必须看到新鲜 odom 连续静止、`control/status` 的 stopped=true，以及 `task/status` 回到 IDLE，才能重新发任务或换配置。FAULT 不能当作已停车。服务不可用时用现场硬件停机手段；软件 hold 不是硬件急停。

## 7. 实验记录

```bash
ros2 service call /car1/experiment/record std_srvs/srv/SetBool "{data: true}"
ros2 service call /car1/experiment/record std_srvs/srv/SetBool "{data: false}"
```

记录器节点始终启动，默认不写盘。用 `record:=true` 可在 launch 后立即开始记录；否则可通过上面的服务在运行中开始或停止。配置 `experiment_recorder.variables / topics / rate`，调参后先停车重启 launch 再记录。字段与目录见 [日志说明](../logs/README.md)。不要在车辆活动时回放控制话题，也不要默认录全量图像。

## 8. 频率、配置和排错

```bash
ros2 topic hz /car1/odom
ros2 topic hz /car1/perception/scan
ros2 topic hz /car1/cmd_vel
ros2 topic bw /car1/fleet/state
ros2 param get /car1/controller_node stanley_gain
ros2 param dump /car1/controller_node
ros2 interface show k7_msgs/action/FollowPath
ros2 interface show k7_msgs/action/FollowLeader
ros2 interface show k7_msgs/msg/FleetState
ros2 node info /car1/command_guard
```

自有节点参数只读，更改统一 YAML 后重启，不使用 `ros2 param set` 进行半生效调参。图像带宽检查和远程图像订阅本身会增加负载，测完退出。编队命令见 [编队说明](多机编队_LeaderFollower_说明.md)。

重启前先停车并退出旧 launch；同一底盘只能有一个串口桥，namespace 不隔离串口硬件。可用 `ros2 node list` 和 `fuser -v /dev/k7_controller` 检查残留进程。当前源码已修复 Jazzy diagnostic level 类型、记录变量 `y` 的参数序列化及退出时上下文关闭报错；仍遇到相同报错时先核对部署版本、重建并重新 source，保留完整日志再排查。

## 9. 停机采集与离线双目检查

实时查看深度图和点云时，请按 [k7_stereo_live 启动步骤](../ROS2_src/K7_ros2/src/k7_camera/k7_stereo_live/README.md#live) 准备左右目标定文件并配置 SSH 转发。

以下命令从 `~/Code/K7_ros2` 执行，先停止车辆 launch，避免占用相机。`--dev` 是核对后的 video 数字编号；左右图片与本车标定路径替换成实际位置。

```bash
python3 src/k7_camera/scripts/capture_calibration.py --help
python3 src/k7_camera/scripts/capture_calibration.py --dev 73 --out "$HOME/calibration_images"
mkdir -p "$HOME/stereo_check"
python3 src/k7_camera/scripts/stereo_match.py --left "$HOME/calibration_images/left/left_000.png" --right "$HOME/calibration_images/right/right_000.png" --config-dir src/k7_camera/config --out-dir "$HOME/stereo_check"
```

采集工具自带 8888 端口预览，启动后按终端提示采集；不完成标定求解。离线匹配使用 OpenCV contrib 的 WLS，不是运行节点；运行时通过统一配置 `stereo_obstacles.publish_depth` 开关深度输出，不另起旧 depth/splitter 节点。

## 10. Gazebo 仿真（PC 端，不接车）

<a id="wsl2-sim"></a>

### 10.1 首次准备：WSL2 或原生 Ubuntu 24.04

**Windows PowerShell**：已有 Ubuntu 24.04 的先运行 `wsl -l -v`，确认该发行版的 VERSION 为 2。首次安装可用管理员 PowerShell 执行 `wsl --install -d Ubuntu-24.04`，按提示重启并创建 Linux 用户。以后用下面的命令进入 Ubuntu：

```powershell
wsl -d Ubuntu-24.04
```

**从这里开始都在 Ubuntu 的 Bash 中执行。** 首次使用先按 [ROS 2 Jazzy 官方安装说明](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 配置 ROS 软件源并安装 Desktop 与开发工具。Gazebo 使用与 Jazzy 配套的 Harmonic；以下路径在 WSL2 和原生 Ubuntu 上通用。已有仓库可将后文的 `$HOME/K7-smart-car` 换成自己的克隆目录。

```bash
sudo apt update
sudo apt install -y git ros-dev-tools ros-jazzy-ros-gz python3-numpy python3-matplotlib
# 首次获取项目；已有克隆则跳过这一行
git clone https://github.com/V-luckyy/K7-smart-car.git "$HOME/K7-smart-car"

cd "$HOME/K7-smart-car/ROS2_src/K7_ros2"
source /opt/ros/jazzy/setup.bash
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
colcon build --symlink-install --packages-up-to k7_sim --parallel-workers 2
```

**每开一个仿真终端**，先执行：

```bash
K7_REPO="$HOME/K7-smart-car"
source /opt/ros/jazzy/setup.bash
source "$K7_REPO/ROS2_src/K7_ros2/install/setup.bash"
ros2 pkg prefix k7_sim
```

### 10.2 看三车编队

下面一条命令同时启动三辆车、Gazebo、RViz 和编队任务。从纵列起步，目标为三角队形，主车走八字。直接使用仓库的 launch 时要写 **`start_task:=true`**；默认值是 `false`，只启动车辆和节点。

```bash
ros2 launch k7_sim sim.launch.py layout:=triangle shape:=figure8 start_task:=true
```

换圆形路线用 `shape:=circle`，保持纵队用 `layout:=column`。每次只运行一个 launch，切换实验先按 Ctrl+C 退出。WSL2 用 WSLg 显示窗口；若窗口打不开，可在 Windows 运行 `wsl --update`，或在启动命令末尾加 `headless:=true rviz:=false`，照常运行任务并记录数据。参见 [WSLg 图形应用说明](https://learn.microsoft.com/windows/wsl/tutorials/gui-apps)。

### 10.3 复现 car3 限速对照并画图

以下在已加载工作区的同一个 Bash 中执行。用 `LIMIT=false` 关闭 car3 额外的起步追赶限速；第二轮改成 `LIMIT=true`，重新执行整段，其他参数保持一致。每轮自动生成独立目录。默认使用轮式里程计；如果能加载 Harmonic 的 Python 接口，命令还会记录 Gazebo 世界位姿用于画图。

```bash
LIMIT=false
mkdir -p "$K7_REPO/logs"
RUN=$(mktemp -d "$K7_REPO/logs/circle-limit-${LIMIT}-XXXXXX")
TRUTH=()
if python3 -c 'from gz.transport13 import Node; from gz.msgs10.pose_v_pb2 import Pose_V' 2>/dev/null; then
  TRUTH=(truth_topic:=/world/k7_empty/dynamic_pose/info)
fi
echo "本轮输出目录：$RUN"
ros2 launch k7_sim sim.launch.py layout:=triangle shape:=circle start_task:=true \
  car3_start_limit:="$LIMIT" cruise_speed:=0.50 car_speed_limits:=0.55,0.65,0.65 \
  sim_wheel_limit:=0.75 link_delay_ms:=60 random_seed:=42 contact_sensors:=true \
  csv_dir:="$RUN" "${TRUTH[@]}" headless:=true rviz:=false
```

要边跑边看，将最后一行改为 `headless:=false rviz:=true`。看到 `Leader path complete; stopping followers`、任务节点退出后，在 launch 终端按 Ctrl+C，再在**同一终端**画本轮的三车轨迹、位置误差和速度图：

```bash
if [ -s "$RUN/world.csv" ] && [ "$(wc -l < "$RUN/world.csv")" -gt 2 ]; then
  python3 "$K7_REPO/tools/analyze_formation.py" "$RUN" --world
else
  python3 "$K7_REPO/tools/analyze_formation.py" "$RUN"
fi
ls "$RUN"/*.png
# 仅 WSL2：用 Windows 文件资源管理器查看图片
explorer.exe "$(wslpath -w "$RUN")"
```

带 `world_` 前缀的是 Gazebo 世界位姿分析图；其余使用里程计，不能用里程计轨迹判断是否碰撞。`contact_sensors:=true` 会发布 Gazebo 接触话题，`csv_dir` 本身不保存接触消息。

### 10.4 启动参数与单车调试

| 启动参数 | 行为 |
|---|---|
| `layout:=column` | 起步即为纵队，两辆从车分别在主车后方 0.5 m、1.0 m |
| `layout:=ring ring_radius:=0.6` | 纵列起步，三辆车追踪同一编队外接圆上的三个等分位置；和主车路线半径 `circle_radius` 独立 |
| `layout:=triangle` | 纵列起步；从任务开始就追固定三角目标：主车后方 0.9 m、car2 向左 0.5 m、car3 向右 0.5 m |
| `shape:=line\|circle\|figure8\|spiral` | 主车轨迹：8 m 直线、半径 2 m 整圆、八字或螺旋；起始切线对齐车头 |
| `car3_start_limit:=false` | 三角编队对照实验：关掉 car3 在主车前 1 m 的额外追赶限速；保留三车共同的前 0.7 s 起步段、规划和轮速约束。默认 true。可加 `contact_sensors:=true` 观察车身、两驱动轮、万向轮及相机的 Gazebo 接触话题（`gz topic -l` 中以 `/contact` 结尾）。 |
| `cruise_speed:=0.28` | 三车自动仿真的请求巡航速度（m/s，默认 0.10）；主车按编队和轮速约束调速，终点前减速 |
| `car_speed_limits:=0.55,0.65,0.65` | 依次为主车、左从车、右从车轴心线速上限（m/s）；省略则都取 `test_speed_limit`（仿真默认 0.30） |
| `sim_wheel_limit:=0.75` | Gazebo 中每个驱动轮的轮缘线速上限（m/s）；省略沿用配置 0.35 |
| `lateral_accel:=0.14` | 各车规划及指令保护的向心加速度上限（m/s²），默认 0.14 |
| `plan_accel:=0.18 plan_brake:=0.18` | 主车时间表的沿程加速／制动上限（m/s²），默认均为 0.18 |
| `truth_topic:=/world/k7_empty/dynamic_pose/info` | 配合 `csv_dir` 记录 Gazebo 世界位姿；绘图方法见 logs/README.md |
| `start_task:=false` | 仅生成车辆并启动节点，保持 IDLE，供手动发送 Action |
| `headless:=true rviz:=false` | 关闭 Gazebo GUI 和 RViz |
| `link_delay_ms:=60 random_seed:=42 csv_dir:=绝对路径` | 三车自动任务加入状态传输延迟及域随机化，记录三车同步时间戳；目录须为新运行目录。[绘图说明](../logs/README.md#多车编队数据分析) |

半径 2 m 圆形路线的[起步限速对照图](formation-start-limit-comparison.png)：在请求巡航 0.50 m/s、三车速度上限 0.55/0.65/0.65 m/s、轮速上限 0.75 m/s、链路延迟 60 ms、种子 42 的两次仿真中，关闭 car3 起步限速后，其峰值位置误差由 110.05 cm 降为 53.48 cm，car2 与 car3 的最小车身外框间隙由 9.06 cm 缩至 2.04 cm。两次均未检测到车间接触。

Gazebo 的暂停键会同时冻结轨迹时间表、任务等待和运动指令的超时计时；点播放后从原进度继续。实车仍按单调时钟检查通信和里程计超时。

**有速度规划的参考轨迹。** 自动编队任务给三车下发同一个未来 ROS 时间戳。三车授权并开始发布零速参考后，协调节点在 `/sim/fleet_start` 广播同一个起步时刻；车端到点才放行。用约 20 Hz 的轮式里程计验收：三车首次越过起步速度阈值的时刻差须在 100 ms 内，提前或超差则停止整队；指定 `csv_dir` 时保存 `departure.json`。主车驱动轴的每个轨迹点写作 $(t,s,x,y,\psi,v)$：相对秒、累计米、平面米坐标、切向航向（rad）和沿程速度（m/s）。首尾速度为零。用已有形状或提供平滑且足够密的有序路径；至少三个连续不同的位置。此处几何路径是主车轴心的轨迹，而 Stanley 跟踪车前控制点的对应轨迹。

自动任务的纵列起点单独用于校验初始摆位。car3 起步时前方还有 car2，主车走过car3 到主车的初始纵距（1 m）之前，三车先按相同的时间基准起步；随后 car3 保持低速前进，按主车进度逐步放开追赶速度；固定目标坐标持续更新。三角任务为追赶预留速度：主车前 2 m 巡航上限为 0.15 m/s，随后按全队弯道限速和纵向加速度继续提速。

规划器沿整条路径按固定队形偏移计算三车轴心和驱动轮各自的速度需求，再取巡航、逐车速度、单轮速度、角速度、向心加速度约束中的最低值。几何约束预留 10% 反馈余量。按纵向加减速限制前后扫描，在相邻点间使用恒加速度；段时长为 $\Delta t=2\Delta s/(v_i+v_{i+1})$。在线速度由计划速度加进度误差修正。转弯半径越小、外侧槽位越远，可用的主车速度通常越低。横向加速度是可调运行预算，实车数值取决于轮胎、支撑三角形、载荷重心及实测抓地力。仿真轮速参数只作用于 Gazebo；实车固件限幅独立。

`FollowPath` 线协议：路径头 `stamp` 是起步时刻，每个 `PoseStamped` 是绝对到达时刻加轴心位姿，并行数组 `speeds` 给出各点速度（长度一致）；空数组保留旧几何路径模式。两端应同时重建 `k7_msgs`。从车可在 `FollowLeader.leader_route` 中预载 fleet 系几何，运行时将预览弯道对齐到最新主车位姿；ESP-NOW 仍仅广播状态，路线由任务发起方预先分发。

在已 source 工作区的另一终端可查看 `ros2 topic echo /car1/fleet/state --once`、`ros2 topic echo /car2/control/reference --once` 或 `ros2 topic echo /car3/odom --once`。RViz 使用共同的 `fleet` 坐标系。仿真使用无感知模式，验证里程计驱动的队形跟踪。

**单车仿真**使用默认 `layout:=single`。控制链路与实车相同，只把 `serial_bridge` 换成 Gazebo DiffDrive：

```bash
ros2 launch k7_sim sim.launch.py profile:=manual
ros2 launch k7_sim sim.launch.py profile:=trajectory headless:=true rviz:=false
ros2 topic echo /odom --once                    # frame_id=odom，child_frame_id=base_footprint
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 topic echo /control/status --once
```

单车模式没有 namespace，话题都在根级（`/odom`、`/cmd_vel`），不要按 `car1` 前缀查；`test_mode` 只接受 `no_perception`。手动授权同第 5 节，但时间戳必须走仿真时钟，否则 `stamp_fresh` 立刻判过期：

```bash
ros2 topic pub -s -r 20 /teleop/cmd_vel geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: base_link, stamp: now}, twist: {linear: {x: 0.2}}}"
ros2 service call /task/set_manual std_srvs/srv/SetBool "{data: true}"
```

遥测中断超过 0.25 s 转 FAULT；FAULT 不自动恢复，先 `ros2 service call /task/stop std_srvs/srv/Trigger "{}"` 回 IDLE 再重发。排错同第 6、8 节，去掉 `/car1/` 前缀即可。

<a id="k7-panel"></a>

### 10.5 本地浏览器实验面板（WSL2 / Ubuntu）

按 10.1 构建本版工作区，然后在 **WSL 的 Bash 或 Ubuntu 终端**运行：

```bash
cd "$HOME/K7-smart-car"
bash tools/panel/start.sh
```

用 Windows 或 Ubuntu 浏览器打开 **http://127.0.0.1:8768**，保持启动终端开启。Windows 也可以双击 `tools/panel/start.cmd`，它调用 Ubuntu-24.04 的 WSL2 环境。仓库放在其他位置时换成自己的路径。首次使用或更新本版后，先重新构建 `k7_sim`（含等待开始的任务节点）。面板用系统 OpenSSH 和 ROS 的 `cv_bridge`、OpenCV。Windows SSID 从 `netsh.exe` 读取，Ubuntu 使用 `nmcli`；读取失败时面板显示“未获取 SSID”。默认仿真使用 ROS 域 85，如已占用可设置 `K7_PANEL_DOMAIN` 为其他空闲域。

1. **仿真**：选择“多车编队 / 单车循迹”、队形和轨迹，依次按“连接仿真”“开始任务”。连接后可先看 Gazebo 俯视画面（相机目标 15 Hz），开启视觉可切到指定车的车载相机（仿真转发上限 10 Hz）。画面独立于状态刷新，实际帧率随渲染负载变化。单车自定义坐标从本车 odom 原点开始填写，每行 `x,y`，单位米。仿真使用现有单目模型和 Stanley；双目深度与 APF 在实车模式提供。
2. **实车**：将同一版源码部署、构建到各车 `~/Code/K7_ros2`，每车保留自己的 `~/k7/carN.yaml`。在运行面板的 WSL/Ubuntu 内先用 `ssh kickpi@车辆IP` 核对主机指纹，配置免密密钥（SSH 默认身份或 `~/.ssh/codex_kickpi_ed25519`）。退出旧的车辆 launch，再在页面“车辆连接地址”填 IP。面板只修改连接目标。单车用 car1；三车使用域 71/72/73，通过既有 ESP-NOW 一主两从交换主车状态。按编队手册确认时钟同步、角色、设备和每车实测的 fleet 坐标，三车同向纵列起步（默认间距 0.5 m）。连接后检查状态，再确认实车起步。
3. **视觉和算法**：实车 Stanley 可只预览彩色图，仍沿用无感知模式限速；选 APF＋Stanley 会同时启用视觉和避障，使用各车已确认的双目标定并输出深度图（暖近冷远，黑色为无效）。连接设置在本次实验内锁定，停车断开后可切换。图上虚线为主车参考，彩线为各车编码器里程计；编队时按各车 odom 到 fleet 的变换绘制。
4. **结束**：按“停止并断开”。实车端调用 `task/stop` 并观察 IDLE 和里程计静止；链路中断时，车端看门狗也会请求停车。面板显示“未收到停车确认”时在现场确认，保留硬件急停。关闭全部面板页面约 12 秒后服务端结束连接；不要依赖浏览器刷新控制停车。

**面板调参**：在“实验参数”中打开对应窗口，长表在窗口内滚动，按“完成”或 Esc 返回。连接前可编辑，本次实验期间只读。圆形半径是主车轴心参考路线的半径；三角队形可分别设置纵向后距和单侧横移，纵列可设置相邻两车的目标间距。选“环形队形（三车均布）”还可独立设队形半径：三车在编队中心周围相隔 120°，主车在前，整队随主车航向转动。仿真起步仍为间距 0.5 m 的纵列。Stanley 的横向增益、软化速度、等效转角限幅和前置控制点可分别调整，沿用当前实验的参数副本，不改车辆 YAML。界面中的巡航速度仍受车速、轮速等约束。

**仿真延迟与扰动**默认全关。编队可独立开启固定延迟和均匀抖动（单位 ms，负延迟按 0 处理，按发包顺序交付）、广播丢包（%）和广播位置噪声（x/y 独立高斯标准差，m）。两辆从车收到同一份受扰广播，主车里程计和仿真时钟保持原样。动力学扰动可单独开启，每车在创建时按填写的百分比均匀抽取质量和加速度上限，分别以 2.5 kg、1 m/s² 为基准。种子控制随机采样序列。提高延迟或丢包率可能触发现有的主车状态超时停车，这也是实验结果。

例如只测链路延迟：选“仿真 → 多车编队”，打开“传输延迟”，填 60 ms、抖动 0 ms，其余开关保持关闭。改一个参数后重新连接即可做对照。命令行支持同名参数，如 `circle_radius:=3.0 link_delay_ms:=60 link_jitter_ms:=10 loss_pct:=5 xy_noise_std_m:=0.001`；用 `mass_pct:=0 accel_pct:=0` 固定车辆动力学。

## 11. SSH 多终端（tmux）

SSH 调试需要多个终端时可用 `tmux new -s k7`；掉线重连用 `tmux attach -t k7`，列出会话用 `tmux ls`。会话内先按 `Ctrl+b`，再按 `c` 新建窗口、`%` 左右分屏、`d` 脱离；脱离后节点仍在运行，实验结束要逐车停车并检查残留进程。
