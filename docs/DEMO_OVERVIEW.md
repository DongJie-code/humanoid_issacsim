# 工程示例总览

整理日期：2026-10-25。依据当前代码、场景注册表、历史验收文档和本地输出整理；本次未重新运行完整仿真。各示例按实现方式分别列出，避免将同一来源的不同版本重复理解为独立任务能力。

## 1. 本工程 G1 抓取与搬运

这一组展示本工程 G1 的抓放、步行与工业搬运流程。固定底座示例和浮动底座搬运共用抓取代码；搬运采用 ONNX 步态、上肢 IK 和脚本阶段编排。接触及夹持几何检查通过后，创建手与物体的固定约束辅助搬运。

| 示例 | 展示内容 | 历史验证与边界 |
| --- | --- | --- |
| 固定底座抓放 | 固定底座下的抓取、移动、交接与放置流程 | 保留直接运行入口；本次未重新验收完整动作 |
| 两桌步行搬运 / 旧 D002 | 走近源桌、抓取圆柱、搬运到目标桌并释放 | 历史 CPU 动力学完整运行约 56.6 秒；本地保留通用搬运遥测与验证摘要 |
| 下蹲抓箱搬运 / 旧 D003 | 加入下蹲、箱子外观与目标料箱 | 历史记录约 57.62 秒完成；箱体使用圆柱接触代理，旧演示未加载完整 Galileo 房间 |
| 电钻搬运 / 旧 D004 | 抓取电钻并步行运往目标桌 | 历史记录完整搬运与双路录制通过；电钻网格跟随圆柱碰撞代理 |
| 排气管分拣搬运 / 旧 D005 | 将排气管运往蓝色分拣箱目标区域 | 历史记录约 56.6 秒完成；属于单件搬运，使用碰撞代理和桌面支撑 |
| 机床上料 / 旧 D006 | 原料区取管、走到机床、插入并释放、等待加工阶段 | 默认一次抓取，历史记录约 72.73 秒成功 |
| 完整上下料 / 旧 D006 full-cycle | 在上料后再次取件，搬运到成品区 | 历史记录约 133.41 秒成功；加工用定时状态表达，未模拟金属加工 |

运行时使用 Isaac Lab 环境的 Python：

```bash
python scripted_pick_place_demo.py --device cpu --enable_cameras
python scripted_pick_place_demo.py --transport --device cpu --enable_cameras
python sim_main.py --legacy-design-id D004 --device cpu --enable_cameras
python sim_main.py --legacy-design-id D005 --device cpu --enable_cameras
python sim_main.py --legacy-design-id D006 --device cpu --enable_cameras
python sim_main.py --legacy-design-id D006 --full-cycle --device cpu --enable_cameras
```

旧 D001 是原有 Move Cylinder 全身 DDS 控制入口，不属于上述自动脚本搬运。详细历史记录见 [HUMANOID_DEMOS.md](HUMANOID_DEMOS.md)，其中旧的 `sim_main.py --design-id` 命令应按本总览改用 `--legacy-design-id`。

## 2. 外部场景与本工程 G1 的集成预览

这一组保留外部场景几何、布局和材质，放入本工程已有 G1。五个场景的历史验收均完成 200 个物理步并保存截图；固定机器人根节点，验收范围是场景加载、资产、渲染与步进。

| 新编号 | 来源 | 场景内容 |
| --- | --- | --- |
| D001 | HumanoidMimicGen | 工业桌、货架、电钻及支架 |
| D002 | Lucky Robots | 源桌、目标桌与圆柱 |
| D003 | IsaacLab Arena | Galileo 房间、箱子与分拣箱 |
| D004 | Loading Factory | 一个加工 Cell、两台机床、原料架与成品架 |
| D005 | IsaacLabEvalTasks | 排气管分拣工作台与相邻螺母倾倒工作台 |

```bash
python sim_main.py --list-designs
python sim_main.py --design-id D004
```

截图与报告位于 `outputs/scene_integration/`。这些预览未验收自由站立平衡、动态抓取或加工任务。详见 [SCENE_INTEGRATION_TESTS.md](SCENE_INTEGRATION_TESTS.md)。

## 3. 上游原机器人、原场景与任务运动

原生基线入口用于加载原场景并步进；任务运动录像是另一组流程，不能用基线启动命令代替完整示例录制命令。

| 来源 | 原机器人 / 仿真器 | 已有示例 | 当前保留主视频时长 | 执行方式 |
| --- | --- | --- | --- | --- |
| HumanoidMimicGen | 原 G1 / MuJoCo | 电钻抓放 | 15.75 秒 | 完整原始状态回放 |
| Lucky Robots | G1 Dex3 / MuJoCo | 原桌面场景、原步态策略站立基线 | 当前七份保留视频中没有 Lucky | 基线使用原 walker；不据此认定完成抓放 |
| IsaacLab Arena | G1 WBC Pink / Isaac Lab | Galileo 场景中的抓箱搬运 | 17.05 秒 | 原数据集动作回放，沿用已验收录像 |
| EvalTasks Pipe | Fourier GR1-T2 / Isaac Lab | 蓝色排气管放入分拣箱 | 16.20 秒 | 官方示范参考经平滑与插值驱动动力学，原任务终态判定通过 |
| EvalTasks Nut | Fourier GR1-T2 / Isaac Lab | 螺母倾倒、碗与烧杯归位 | 22.50 秒 | 官方示范参考驱动动力学，原任务终态判定通过 |
| Loading Factory | Biped S62 / Isaac Sim | 取料、两机加工、成品放置与复位 | 94.35 秒 | 原关键帧运动学预览，一轮双管流程 |

Eval 两个示例未加载 GR00T 推理策略。Factory 的完整原场景基线含 12 个机器人，任务录像使用单机器人预览流程。

当前实际保留 **5 个任务场景、7 个视频**，其中 HMG 和 Factory 各有一个辅助视角：

- [HMG 主视角](../outputs/native_recordings/20261003_motion_revision/hmg/native.mp4)
- [Arena 抓箱搬运](../outputs/native_recordings/20261003_motion_revision/arena/native.mp4)
- [排气管分拣](../outputs/native_recordings/20261003_motion_revision/eval_pipe/actions/native.mp4)
- [螺母倾倒](../outputs/native_recordings/20261003_motion_revision/eval_nut/actions/native.mp4)
- [工厂双管加工流程](../outputs/native_recordings/20261003_motion_revision/factory/native.mp4)
- [HMG 俯视](../outputs/native_recordings/20261003_motion_revision/hmg/birdview/native.mp4)
- [工厂全景](../outputs/native_recordings/20261003_motion_revision/factory/overview/native.mp4)

每个录像目录包含视频、首末帧、状态与验证报告；总索引为 `outputs/native_recordings/20261003_motion_revision/recordings.json`。本次确认文件存在并读取索引，未重新解码视频或执行策略。运动复现、兼容修正和再次录制命令见 [NATIVE_TASK_MOTION.md](NATIVE_TASK_MOTION.md)。

原生基线查看命令：

```bash
python3 tools/native_scene_cli.py --list-designs
python sim_main.py --native-design-id D001
python sim_main.py --native-design-id D002
python sim_main.py --native-design-id D003
python sim_main.py --native-design-id D004
python sim_main.py --native-design-id D005
python sim_main.py --native-design-id D005 --subscene nut
```

## 4. 配套观测与录制示例

| 能力 | 内容 |
| --- | --- |
| 网页看板 | 相机、关节、机器人/物体位姿、任务阶段与接触状态 |
| 三维点云 | PhysX 碰撞体射线扫描，16 线、180 方位点、5 Hz，距离 0.1–8 米 |
| 双路视频 | `robot.mp4` 与 `dashboard.mp4` |
| 数据记录 | `telemetry.jsonl`，包含状态、动作目标、任务语言及可用传感器数据 |
| 离线查看 | 使用已保存的 JSONL 在网页回放 |

```bash
python -m visualization.dashboard --replay outputs/transport/lidar_tables.jsonl
```

## 5. 编号使用规则与整理建议

| 入口 | 对应内容 | 编号范围 |
| --- | --- | --- |
| `sim_main.py --legacy-design-id` | 原 DDS 任务及 G1 脚本搬运 | D001–D006 |
| `sim_main.py --design-id` | 外部场景 + 本工程 G1 的预览 | D001–D005 |
| `sim_main.py --native-design-id` | 原机器人 + 原场景基线 | D001–D005，D005 含 pipe/nut |

展示材料建议使用“G1 电钻搬运”“GR1 螺母倾倒”“原工厂双管加工”等任务名称，并附实现方式。单独写 D004 容易混淆旧电钻搬运、新 G1 工厂预览与原生完整工厂。

已有 `scripts/demo/` 部分快捷脚本仍使用旧编号语义下的 `--design-id`，与当前统一入口不一致；本次仅新增总览，未改动脚本。运行上述旧搬运示例时优先采用本页显式的 `--legacy-design-id` 命令。

## 6. 原生任务传感器展示入口

上述 HMG、Arena、Eval Pipe、Eval Nut 和 Factory 五个任务现可通过 `python3 tools/native_sensor_demo.py --source <来源>` 启动三路相机、雷达点云和关节状态界面。来源依次为 `hmg`、`arena`、`eval_pipe`、`eval_nut`、`factory`。输出包括三路视频与传感器遥测，并支持离线回放，详见 [NATIVE_SENSOR_DEMOS.md](NATIVE_SENSOR_DEMOS.md)。
