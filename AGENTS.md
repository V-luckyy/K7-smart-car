# 项目指导文件

本项目的唯一事实来源为根目录下的 `CLAUDE.md`（K7 智能小车 — RK3576 项目文档）。

**每次开始工作前，必须先完整阅读 `CLAUDE.md`**，并严格遵循其中的约定。如需了解项目完整目录结构，也请查看 `CLAUDE.md` 第 6 节。

## 关键规则

1. 更新项目目录结构时，必须同步更新 `README.md`、`AGENTS.md`、`CLAUDE.md` 及 `docs/` 下所有 `.md` 文件中的目录路径
2. 大文件/第三方代码需通过 `.gitignore` 排除，添加新文件前确认不会被误提交
3. Commit 格式：`<类型>: <简述>`（docs / feat / fix / refactor / chore）

## 当前入口

- 双目标定与实时预览：[k7_stereo_live](ROS2_src/K7_ros2/src/k7_camera/k7_stereo_live/README.md)，运行前先释放相机。
- 活动 ROS 工作区：`ROS2_src/K7_ros2/`；统一启动 `src/k7_bringup/launch/robot.launch.py`，统一参数 `src/k7_bringup/config/robot.yaml`。仿真单独入口 `src/k7_sim/launch/sim.launch.py`，共用同一份参数，不替代车辆入口。 三车仿真沿用此入口，`layout:=column|triangle` 选择目标队形，三车统一纵列起步，`start_task:=true` 启动一主两从实时跟踪。
- `src/` 只保留当前 8 个自有包（`k7_sim` 只用于 PC 端 Gazebo 仿真，车上构建用 `--packages-skip k7_sim` 排除）；旧算法包、旧 launch 和兼容消息已删除，不在活动工作区归档副本。
- 固件：`STM32F407VET6_src/USER/WHEELTEC.uvprojx`，当前只验收 `Diff_Car` / ROS-only。
- ESP-NOW 示例：`ESP32_src/espnow_bridge/`；K7 桥在 `k7_tasks/k7_tasks/espnow_bridge.py`，说明见 `docs/K7_开发架构方案.md` 第 8 节。仍为 8 个活动包（含只用于仿真的 `k7_sim`）和一个统一车辆 launch。
- Windows 双板通信测试：`ESP32_src/windows_test/run.sh`（Git Bash）或 `run.cmd`（双击）；自动识别主从、注入模拟状态并验证收发，独立于 ROS。
- 本地实验面板：`tools/panel/start.sh`（Ubuntu / WSL2），Windows 也可用同目录 `start.cmd`；操作见命令速查第 10.5 节。 · [部署、巡检、全队停车与算法接入](docs/K7_面板与算法接入.md)
- 当前手册与架构图放 `docs/`；实验数据放 `logs/`，生成数据不提交；回归放 `tests/`。
- 交互架构图源头是 `docs/k7-architecture.json` 和 `docs/k7-architecture.template.html`，通过 `tools/build_architecture.py` 重新生成 `docs/k7-architecture.html`。Archify 候选和验收产物放被忽略的 `.archify/`。
- `CLAUDE.md` 只维护现状和索引，修改对应条目，不追加流水日志；历史资料不作为当前行为依据。
- 必须区分源码实现、本机检查、目标机编译、刷写和实车验收，未执行不得宣称完成。
