# Unitree G1 抓取搬运与场景演示

本工程基于 Isaac Lab。主线是让 G1 走向物品、抓取、搬运和放置，同时在网页显示三维激光雷达点云、相机与机器人状态，并可把仿真画面和网页分别录成 MP4。仓库还保留原有的 DDS 遥操作任务，以及五个参考仓库的原生机器人与场景入口。

请先在工程根目录运行命令，并使用已安装 Isaac Sim、Isaac Lab 的 Python 环境。本机示例：

```bash
cd /home/arts/unitree_sim_isaaclab
source /home/arts/anaconda3/etc/profile.d/conda.sh
conda activate unitree_sim_env
export UNITREE_PYTHON="$CONDA_PREFIX/bin/python"
```

## 当前优先级：先复现原场景与原机器人

按最新要求，先在各 GitHub 项目的原仿真器中加载原场景、原机器人、原布局和原材质，确认画面和步进，再设计机器人替换接口。已经生成的 G1 改编场景作为独立版本保留。

```bash
python3 tools/native_scene_cli.py --list-designs
python3 tools/native_scene_cli.py --design-info D004
python sim_main.py --native-design-id D001  # 原 HMG + 原 G1，MuJoCo
python sim_main.py --native-design-id D002  # 原 Lucky + 原 G1 Dex3，MuJoCo
python sim_main.py --native-design-id D003  # 原 Galileo + 原 G1 WBC Pink
python sim_main.py --native-design-id D004  # 完整原工厂 + 12 个 Biped S62
python sim_main.py --native-design-id D005  # 原排气管任务 + Fourier GR1-T2
python sim_main.py --native-design-id D005 --subscene nut  # 原螺母倾倒任务
```

无桌面的 SSH 验收可加 `--headless --duration 4`，默认生成原生相机视频、截图和状态记录，输出在 `outputs/native_baselines/`。这是原场景基线检查，完整原 Demo 动作单独验收，不将本地编排动作或保存状态回放等同于重新执行原策略。详见 [docs/NATIVE_REPRODUCTION.md](docs/NATIVE_REPRODUCTION.md)。

## 已生成的 G1 改编场景（D001–D005）

`sim_main.py --design-id` 按新的场景集成要求加载原场景几何、材质和本工程已有的 G1，预览时固定根节点保持站立。此入口用于场景检查；原有抓取搬运演示通过 `--legacy-design-id` 或其直接脚本运行。`--task` 保留原来的任务和 DDS 路径。

```bash
python sim_main.py --list-designs
python sim_main.py --design-info D004
python sim_main.py --design-id D001  # HMG 工业桌、货架、电钻
python sim_main.py --design-id D002  # Lucky 源桌、目标桌、圆柱
python sim_main.py --design-id D003  # Galileo 房间、箱子、分拣箱
python sim_main.py --design-id D004  # 单加工 Cell、两台机床、原料/成品架
python sim_main.py --design-id D005  # 排气管分拣台与螺母倾倒工作台
```

无窗口验收和截图命令见 [docs/SCENE_INTEGRATION.md](docs/SCENE_INTEGRATION.md)。资产来源、版本和许可见 [THIRD_PARTY_SCENES.md](THIRD_PARTY_SCENES.md)，实际测试见 [docs/SCENE_INTEGRATION_TESTS.md](docs/SCENE_INTEGRATION_TESTS.md)。旧录制脚本仍采用旧的 D001–D006 编号。

## 原生任务的传感器可视化

五个原生任务支持三路相机、雷达点云和关节状态：运行 `python3 tools/native_sensor_demo.py --source hmg`，然后打开 **http://127.0.0.1:8765**。`--source` 可选 `hmg`、`arena`、`eval_pipe`、`eval_nut`、`factory`。支持保存三路视频与传感器数据并离线回放，详见 [docs/NATIVE_SENSOR_DEMOS.md](docs/NATIVE_SENSOR_DEMOS.md)。

## 三相机与传感器网页

运行 `python sim_main.py --design-id D002 --sensor-dashboard --device cpu`，然后打开 **http://127.0.0.1:8765**，查看前方、左腕、右腕 RGB、三维点云、雷达俯视图和机器人传感器曲线。旧搬运示例使用 `--legacy-design-id D006 --sensor-dashboard`。启动、远程访问和数据范围见 [docs/SENSOR_DASHBOARD.md](docs/SENSOR_DASHBOARD.md)。

## 最常用的启动方式

| 想看什么 | 命令 | 结果 |
| --- | --- | --- |
| 原脚本的固定底座抓放 | `python scripted_pick_place_demo.py --device cpu --enable_cameras` | 保留原来的 G1 抓放演示 |
| G1 步行抓取并搬运 | `python scripted_pick_place_demo.py --transport --device cpu --enable_cameras` | G1 在两张 PackingTable 间搬运；网页看板自动启动 |
| 单次抓取的机床上料与双路录制 | `./record_transport.sh --design-id D006 --max-seconds 110` | 生成机器人画面和网页看板两份 MP4 |
| 录制任意场景入口 | `python3 record_scenario.py --design-id D006 --duration 110` | 统一创建带视频与遥测的目录；也支持 `--fixed-base`、`--task` 和 `--source` |
| 查看新集成场景列表 | `python sim_main.py --list-designs` | 列出新的 D001–D005 |
| 启动原改编场景 D006 | `python sim_main.py --legacy-design-id D006 --device cpu --enable_cameras` | G1 抓取一次，把工件运到机床 |
| 查看原生场景列表 | `python3 tools/upstream_demo_cli.py --list` | 列出 Lucky、Arena、HMG、EvalTasks、Factory |
| 启动 Arena 原生抓放回放 | `python3 tools/upstream_demo_cli.py --source arena` | 原版 Galileo 场景与 G1 WBC Pink 播放官方轨迹 |

网页看板默认在 **http://127.0.0.1:8765**，提供三维点云、相机、关节与任务状态。`record_transport.sh` 还需要 `ffmpeg`、`google-chrome` 和 Python 包 `websocket-client`。输出在 `outputs/recordings/<时间戳>/`，主要文件为 `robot.mp4`、`dashboard.mp4`、`telemetry.jsonl`。可用 `--headless` 隐藏 Isaac Sim 窗口；提前结束录制时按 Ctrl+C，等待视频写入完成。

`record_scenario.py` 把同样的目录格式用于原固定底座 demo、D001–D006、任意 `sim_main.py --task` 任务及六个上游原生入口。例如：

```bash
python3 record_scenario.py --fixed-base --headless
python3 record_scenario.py --design-id D003 --headless --duration 180
python3 record_scenario.py --source arena --headless
python3 record_scenario.py --source eval_pipe --headless --steps 500
python3 record_scenario.py --source lucky --duration 40
```

每份目录都有 `robot.mp4`、`dashboard.mp4`、`telemetry.jsonl` 和 `recording.json`。Isaac Lab 场景读取实际机器人关节、位姿和可用相机，并用物理碰撞体生成理想几何点云；Lucky、HMG 的 MuJoCo 场景与 Factory 原生预览没有本工程的三维雷达，网页会明确显示无雷达数据。`--source arena` 录制原版轨迹回放；`--source hmg` 录制上游保存状态的回放；`--source factory` 录制其关键帧预览。这些模式不会被标记为本工程 G1 自主搬运成功。完整录制说明见 [docs/RECORDING.md](docs/RECORDING.md)。

D006 默认只抓取一次；在启动命令后追加 `--full-cycle --max-seconds 220`，才会执行上料后再取出工件的两次抓取流程。D004/D005 的改编场景可加 `--preview-only` 仅查看场景。改编场景的具体完成度、碰撞代理和验证情况见 [docs/HUMANOID_DEMOS.md](docs/HUMANOID_DEMOS.md)；搬运、雷达、录制细节见 [TRANSPORT_DEMO.md](TRANSPORT_DEMO.md)。

五个参考仓库使用**各自的机器人和场景**，与 D002–D006 的 G1 改编场景是两套入口。`--source` 可选 `lucky`、`arena`、`hmg`、`eval_pipe`、`eval_nut`、`factory`，例如：

```bash
python3 tools/upstream_demo_cli.py --source hmg
python3 tools/upstream_demo_cli.py --source eval_pipe
python3 tools/upstream_demo_cli.py --source factory
```

Lucky 使用原版 ONNX 行走策略；Arena/HMG 播放原始演示数据；EvalTasks 的双臂动作仅供展示，不代表已自主完成任务；Factory 播放原版关键帧。原生环境、依赖和每个入口的说明见 [docs/UPSTREAM_NATIVE_DEMOS.md](docs/UPSTREAM_NATIVE_DEMOS.md)。

## 目录与文件

| 路径 | 作用 |
| --- | --- |
| `scripted_pick_place_demo.py` | 固定底座抓放和步行搬运的直接入口；`--transport` 切换搬运模式，`--design-id` 选择 D002–D006 |
| `sim_main.py` | 统一任务入口；保留原 `--task`/DDS 路径；`--design-id` 启动新场景，`--legacy-design-id` 启动原演示 |
| `configs/scene_registry.yaml`、`scenes/` | D001–D005 新场景元数据、轻量 CLI 与独立 Isaac Lab 预览加载器 |
| `usd/imported_scenes/` | 仅新场景必要 USD、网格、贴图、来源清单和许可证 |
| `record_transport.sh` | 启动搬运、网页看板及两路视频录制 |
| `record_scenario.py` | 为本工程任务与上游原生入口统一创建录制目录、选择解释器并转发参数 |
| `scenarios/demo_registry.yaml` | D001–D006 的任务 ID、名称、资源和入口映射 |
| `scenarios/registry.py`、`scenarios/launcher.py` | 校验 Design ID，并在 Isaac Sim 启动前选择任务入口 |
| `scenarios/transport/` | 搬运场景布置、桌子与工业道具、抓取搬运动作和上料阶段状态机 |
| `controllers/` | G1 步态策略、上肢及全身控制接口 |
| `sensors/lidar.py` | 三维激光雷达扫描与点云数据 |
| `visualization/` | 网页服务、点云页面，以及仿真和网页的双路视频录制 |
| `integrations/upstream/` | 五个参考仓库的原生场景、机器人、策略与回放适配 |
| `tools/upstream_demo_cli.py`、`tools/transport_dashboard.py` | 保留旧命令用的轻量入口；核心实现在上述模块中 |
| `tools/fetch_reference_assets.py`、`tools/build_reference_usd.py` | 下载 D002–D006 改编场景所需的参考资产，并转换 OBJ/STL |
| `tools/fetch_upstream_repos.py`、`tools/fetch_upstream_nucleus.py` | 下载原生演示代码、数据和公开 USD/材质 |
| `tasks/` | Isaac Lab 的 G1/H1-2 环境、场景、观测、事件和奖励；`tasks/g1_tasks/` 含新增的改编任务 |
| `action_provider/`、`dds/`、`layeredcontrol/`、`robots/` | 原项目的动作输入、DDS 通信、分层控制和机器人辅助代码 |
| `teleimager/` | 原项目图像服务子模块，供旧版 `sim_main.py --task` 路径使用 |
| `assets/robots/` | G1、H1-2 等机器人 USD 与附属模型 |
| `assets/environments/` | PackingTable、仓库、抽屉等环境与家具 USD |
| `assets/scenario_props/` | 从外部网格转换的机床、料箱、工件等场景道具 USD |
| `assets/policies/` | G1 行走策略 ONNX；与机器人几何资产分开 |
| `assets/external/` | 下载的上游原始文件、贴图、声明和来源清单 |
| `scripts/demo/` | D002–D006 的便捷启动脚本 |
| `tests/` | 注册表、资源路径、控制接口、雷达和录制的检查 |
| `docs/`、`doc/`、`img/` | 演示说明、原版安装指南及原任务图片 |
| `outputs/` | 录制视频、传感器数据、示例截图；运行时自动生成，已被 Git 忽略 |

根目录的 `send_commands_8bit.py`、`send_commands_keyboard.py` 服务于原有 DDS 手动控制；`reset_pose_test.py` 是原任务的姿态测试；`auto_setup_env.sh`、`Dockerfile` 和 `fetch_assets.sh` 用于环境或基础资产安装。资产来源与许可见 [THIRD_PARTY_ASSETS.md](THIRD_PARTY_ASSETS.md)。

## 资源准备与检查

当前机器的 `assets/` 已含运行所需资源。新环境先按 [doc/](doc/) 中相应 Isaac Sim 版本指南安装 Isaac Lab；基础 Unitree 资产缺失时，在**全新、尚无 `assets/` 的检出目录**运行 `bash fetch_assets.sh`。该脚本会按上表归类基础资产；已有旧版资产目录时可运行 `python3 tools/organize_assets.py`。具体布局和旧路径兼容规则见 [docs/PROJECT_STRUCTURE.md](docs/PROJECT_STRUCTURE.md)。D002–D006 的参考资产单独准备：

```bash
python tools/fetch_reference_assets.py
python tools/build_reference_usd.py
```

五个原生仓库与演示数据默认存放在仓库外的 `~/unitree_demo_upstreams/`，本机已下载。换机时可运行 `python3 tools/fetch_upstream_repos.py`，并用当前 Isaac Lab Python 执行 `python tools/fetch_upstream_nucleus.py`。MuJoCo 相关依赖与 HMG 策略安装见 [原生演示说明](docs/UPSTREAM_NATIVE_DEMOS.md)。`UNITREE_UPSTREAM_ROOT`、`UNITREE_PYTHON`、`MUJOCO_PYTHON` 可覆盖默认路径。

不启动 Isaac Sim，也能回放已保存的雷达/状态数据：

```bash
python -m visualization.dashboard --replay outputs/transport/lidar_tables.jsonl
```

检查注册和接口：

```bash
python -m unittest discover -s tests -p 'test_*.py' -v
python3 tools/fetch_upstream_repos.py --check
```

原生 Arena/HMG 回放只运行已下载的演示轨迹；D002–D006 的搬运使用本工程的 G1 控制与约束辅助抓取。两者的行为和完成度以各自说明页为准。
