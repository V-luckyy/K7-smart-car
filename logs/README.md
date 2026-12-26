# 实验记录

浏览器面板的[底盘标定](../docs/K7_面板与算法接入.md#实车标定计划)在本机 `logs/panel-calibration/<车辆>-<IP>/<组号>/` 按轮保存 JSON。文件名为收车时刻的 Unix 纳秒时间戳。`poses` 每行依次记录里程计 x、y（m）、航向（rad）和 ROS 时间戳（s）。旧记录缺少第四列，仍可辨识，时长显示未记录。`xy` 为人工测量的轴心中点位移（m），可选的 `yaw_deg` 为实测车头转角（°）。该表独立于下方 ROS 记录服务。

记录器节点随车辆 launch 启动，但运行时数据默认关闭。配置入口为 `ROS2_src/K7_ros2/src/k7_bringup/config/robot.yaml`；`record:=true` 可令车辆启动后立即记录，否则通过 `/car1/experiment/record` 的 `std_srvs/srv/SetBool` 服务开始或停止记录。默认空闲时不写盘。

每次启用建立 `时间-车辆命名空间-随机ID/`：
- `manifest.json`：任务、算法、记录字段、配置摘要、结束原因。
- `config.yaml`：本次 launch 使用的配置原文，节点启动时缓存并核对 SHA-256；之后改文件不会冒充本次生效配置。
- `metrics.csv`：所选标量，过期量留空，不冒充新测量。
- `bag/`：仅记录选定话题；`rosbag.log` 保存 recorder 错误。

数据不进入 Git。默认 5 Hz、30 分钟上限、512 MB 剩余空间保护。
节点未记录时不订阅数据；禁用日志包启动可消除剩余计时器开销。
修改参数后先停车，再重启整个 launch 和记录，确保所有节点使用一致配置。`config.yaml` 不复制左右标定文件，也不自动记录固件哈希；验收时另行保存它们的版本。

`output_dir` 默认相对启动命令的工作目录，不一定是仓库根目录的 logs；推荐车辆配置使用绝对路径。`logs/` 是实验目录，colcon 的 `log/` 是构建目录，两者不同。

| 配置 | 含义 |
|---|---|
| variables | CSV 可选 x、y、v、w、v_cmd、w_cmd、cte、heading_error、w_stanley、w_apf、solve_ms |
| topics | rosbag 显式话题列表，相对名加本车 namespace，绝对名保持不变；空列表不录 bag |
| rate | CSV 采样频率，默认 5 Hz；不是 bag 消息节流器 |
| max_seconds / min_free_mb | 默认 1800 s / 512 MB，每秒检查，达到限制停止记录，不停止车辆任务 |

要记录控制误差，需同时设置 `controller_node.debug: true`、对应 `debug_fields` 和 recorder 的 `variables`；否则字段留空。未记录时移除数据订阅，开启后也只订阅所选标量对应的话题。默认不录图像、深度或点云。CSV 接收超过 0.5 s 未更新的量留空；接收时效不等于传感器采集时延，请结合 bag 原始时间戳分析。

关闭记录后检查 manifest 的 status/reason 和 rosbag.log。断电或强制终止可能留下未关闭的 manifest、CSV 尾部或不完整 bag，不当作完整实验。数据目录已被 Git 忽略，勿强制提交大包。启动和开关示例见 [命令速查](../docs/ROS2_命令速查.md)。

## 多车编队数据分析

仿真与板端复用 `tools/analyze_formation.py`。本机仿真例子（每次使用新的目录名）：

```bash
cd ~/code/workspace/K7-smart-car
out="$PWD/logs/sim_$(date +%Y%m%d_%H%M%S)"
~/robotics-sim/envs/k7/run layout:=triangle shape:=figure8 cruise_speed:=0.28 link_delay_ms:=60 random_seed:=42 \
  truth_topic:=/world/k7_empty/dynamic_pose/info csv_dir:="$out"
# 终端显示 Leader path complete、formation_mission 正常退出后，Ctrl+C 关闭 Gazebo
python3 tools/analyze_formation.py "$out" --world  # Gazebo 模型位姿；去掉 --world 分析轮式里程计
```

- `csv_dir` 随三车自动任务启用；即使关闭 RViz、无需 rosbag 也能采集。输出是同一时钟的 `odom_car1..3.csv`（消息采集时间 stamp、局部 x/y、yaw、线速度 v），以及出发前冻结的主车计划 `reference_car1.csv`（start_stamp,t,s,x,y,yaw,speed：共同起点、相对时间、弧长、轴心位置、切向航向及计划速度）。`mission.json` 保存队形、目标生成方式和本次随机参数。`departure.json` 保存共同起步时刻、测速阈值和三车首次越过阈值的时差；精度由里程计采样周期决定。三车实车采集须先对时；板端 SSH 脚本运行的是三条独立 FollowPath，仿真运行的是一个 FollowPath 和两个 FollowLeader。
- `link_delay_ms` 为传播延迟（0–200 ms），保留原消息时间戳，5 ms 仿真定时器交付。非负 `random_seed` 为每车抽取车体质量（2.25–2.75 kg）、加速度上限（0.8–1.2 m/s²），并给发送的主车 x/y 添加标准差 0.5 mm 的高斯噪声。默认延迟为 0、种子为 -1，保持基准模型。种子复现抽样参数，ROS 调度仍可有差异。
- 两图分别是 `formation_trajectory.png`（三车里程计统一到 fleet 系）、`formation_error.png`（同一时刻三车平面位置误差），另存逐点米制误差 `formation_errors.csv`。分析用 Python 3、NumPy 和 Matplotlib，无需 ROS。三车从纵列起步、odom 初始轴与 fleet 平行；只使用三车共同时间段，插值位置及展开后的航向角。
- **定时任务**只报告一种误差：同一时刻、同一 fleet 坐标系下，每车驱动轴中点实际位置到该车当前目标位置的平面距离。主车目标由时间表插值得到，当前任务（`target_policy: fixed_leader_offset`）的从车目标由同一时刻主车实测位姿与固定车体偏移生成。三角任务从纵列起步时，从车就追最终三角目标，理论初始误差分别为 64.0 和 51.0 cm。轨迹图叠加三车实际与目标，标出最大误差和六个队形快照；误差图只画三条距离曲线。逐点 CSV 包含每车的目标、实际 x/y 和距离（m）。汇总按全程（full）给出同一距离的 RMS、P95、峰值、峰值时刻和终值。旧定时日志按记录的 `transition_m` 重现当时的计划，保留 formed 汇总。另输出 `speed_plan.png` 对比速度。
- **旧几何路径日志**：主车先按 Stanley 的算法，将前方控制点投影到有序参考折线（三车自动仿真按进度选局部窗口）得到当前跟踪点。主曲线是里程计原点到该跟踪点的欧氏距离；沿直线完美对齐时约等于控制点前移量，而控制器的横向误差为零。CSV 另存跟踪点 x/y、控制点到跟踪点的欧氏距离及有符号横向误差。离线按采样位姿复算几何量（控制端按其刷新周期选窗），默认前移 0.25 m；若实验配置不同，用 `--control-point` 指定同一参数。两辆从车的目标始终用**同一时刻主车实测位姿 + 旋转到 fleet 系的最终队形偏移**，包括纵列向三角形展开的阶段。实际控制仍平滑过渡。轨迹图按共同时间段等间隔显示起点、四个中间时刻和终点，共六组三车的实测位置及航向。
- 可选的 `truth_topic` 需要 Gazebo Harmonic 的 Python 绑定（本机仿真环境已安装），记录约 20 Hz 的三车同步世界位姿到 `world.csv`，不参与控制。分析加 `--world` 时，输出以 `world_` 开头；模拟车的模型原点在驱动轴中点。默认世界的 fleet 系与 Gazebo 世界系重合。旧几何日志的汇总保留变队完成后的几何指标。
- 旧 `t,x,y,yaw` 日志中每车独立清零。若有三车首帧的同步时刻、主车参考启动时刻与原始路径方向，可用 `python3 tools/analyze_formation.py DIR figure8 --origins T1 T2 T3 --start-stamp T0`；这个回退使用原始未旋转的形状。纵列目标实验加 `--layout column`。缺失原点或启动记录时无法精确还原同时刻误差。
