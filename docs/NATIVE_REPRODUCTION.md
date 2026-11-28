# 先复现 GitHub 原场景，再做机器人替换

当前按用户最新要求推进三个阶段：先建立原场景、原机器人和原仿真器的可运行基线；基线确认后定义机器人替换接口；最后生成单独的新场景版本。本文记录第一阶段，机器人替换接口尚未实现。

此前按场景集成文档生成的 G1 改编场景继续保留，入口为 `sim_main.py --design-id D001..D005`。原版基线使用 `--native-design-id`，注册表在 `configs/native_scene_registry.yaml`。原有 `--task` 和 `--legacy-design-id` 入口继续可用。

## 原版基线

| 编号 | 原项目 | 原场景、原机器人 | 仿真器 | 本次检查使用的控制 |
| --- | --- | --- | --- | --- |
| D001 | HumanoidMimicGen `d82844d` | LMDrillPnP90；HMG 原 G1 | MuJoCo | 原 WBC 站立，保持初始上半身姿态，导航指令为零 |
| D002 | Lucky `0e9d1f9` | 原 scene.xml + g1.xml；原 G1 Dex3 | MuJoCo | 原 walker ONNX 站立，导航指令为零 |
| D003 | IsaacLab Arena `f479817` | 原 Galileo；原 G1 WBC Pink、棕箱和蓝箱 | Isaac Lab | 原动作接口与 WBC，保持初始双腕目标 |
| D004 | Loading Factory `2b79c7e` | 完整原工厂；12 个 Biped S62 | Isaac Sim | 原场景静态检查，不执行关键帧演示 |
| D005 / pipe | IsaacLabEvalTasks `460f287` | 原 ExhaustPipe；Fourier GR1-T2 | Isaac Lab | 原动作接口保持初始关节目标 |
| D005 / nut | IsaacLabEvalTasks `460f287` | 原 NutPour；Fourier GR1-T2 | Isaac Lab | 原动作接口保持初始关节目标 |

原仓库在 `/home/arts/unitree_demo_upstreams/`，依赖、WBC 和 ONNX 权重继续使用该目录中的原安装。没有把这些控制器、数据集或训练代码迁移到主工程。主工程新增的是启动、检查和录像适配代码。

Isaac 场景使用原环境配置和原 USD。公开资源通过 `nucleus/` 本地镜像加载，包括 GR1-T2 和 Arena 原 G1；保留其相对依赖树、原材质和布局。不会在原版入口中加载 `usd/imported_scenes/` 下的 G1 改编版本，也不会删掉原机器人。

EvalTasks 的原 Grid 地面及纹理也必须在镜像中；换机时用 `tools/fetch_upstream_nucleus.py --asset eval_ground --asset eval_gr1t2` 补齐这两类资源，其余任务资源见旧原生入口文档。

## 启动与录制

在远程主工程目录执行：

```bash
cd /home/arts/unitree_sim_isaaclab
python3 tools/native_scene_cli.py --list-designs
python3 tools/native_scene_cli.py --design-info D005 --subscene nut

python3 sim_main.py --native-design-id D001
python3 sim_main.py --native-design-id D002
python3 sim_main.py --native-design-id D003
python3 sim_main.py --native-design-id D004
python3 sim_main.py --native-design-id D005
python3 sim_main.py --native-design-id D005 --subscene nut
```

有桌面时默认持续运行；SSH 无桌面检查加 `--headless --duration 4`。`--steps` 与 `--duration` 二选一。指定 `--record-dir` 可选择输出目录，已有 `native.mp4` 的目录不会被覆盖。启动器自动选择本机的 MuJoCo 或 Isaac Python 环境；可用 `MUJOCO_PYTHON`、`UNITREE_PYTHON`、`UNITREE_UPSTREAM_ROOT` 覆盖路径。

```bash
python3 sim_main.py --native-design-id D004 --headless --duration 4
python3 sim_main.py --native-design-id D005 --subscene nut --headless --duration 4
```

每次输出包含 `native.mp4`、`first.png`、`last.png`、`state.jsonl`、`validation.json`。视频直接来自实际仿真相机，最终编码为浏览器可播放的 H.264 MP4；需要系统 `ffmpeg`。状态记录包含实际仿真时间和可用的机器人状态，不生成网页看板替代原画面。默认 20 FPS，采样基于固定的视频时间轴，避免 HMG 50 Hz 步进被量化为每 0.06 秒取一帧而缩短视频。

MuJoCo 使用上游已有的命名相机，`--camera` 可选择。Lucky 默认 `side_view`；HMG 默认原 `frontview`。Isaac Lab 添加一个录像观察相机，位置和朝向沿用上游 viewer 的 eye/lookat；工厂直接使用原 `/World/Camera`。GR1-T2 的原 viewer 取景会裁到头顶，本次保留其原视角。

### HMG 画面发虚的原因

上游 `SyncEnv` 默认 `translucent_robot=True`，原机器人会半透明显示；厂房玻璃也会影响部分视角。这不是模型缺失。基线默认保留该上游设置。需要清晰查看机器人时，可调用上游现有的显示选项：

```bash
python3 sim_main.py --native-design-id D001 --headless --duration 4 \
  --opaque-robot --camera frontview
```

该选项只对 HMG 有效，报告会记录 `upstream_visual_options.translucent_robot=false`。不修改上游 XML 文件。另有四个上游相机的检查截图，可比较 `frontview`、`sideview`、`birdview`、`agentview`。

### Lucky 兼容修正

原 MJCF 在左手指关节之后才排列右臂，原脚本按 `7+i`、`6+i` 连续索引会读写错误的关节。启动层按原关节名称查询 `jnt_qposadr/jnt_dofadr`，并把原 armature 数值施加到正确关节。模型、策略和上游文件保持原样；报告明确记录这个兼容修正。该修正仅用于新原版基线入口，不代表旧 `--source lucky` 的自动演示入口已修复。

### Galileo 材质依赖

USD 依赖检查不会枚举 MDL 文件内部的默认纹理。本次另加轻量下载器，按原 MDL 路径补齐纹理，不转换材质，也不改 USD/MDL：

```bash
python3 tools/fetch_native_mdl_textures.py
python3 tools/fetch_native_mdl_textures.py --check
```

本机枚举到 86 个纹理默认值，83 个已镜像。`Plastic_BaseColor.png`、`Plastic_ORM.png`、`Plastic_Normal.png` 的上游发布地址返回 404，未用其他纹理代替；`--check` 会明确列出这三项并返回非零。下载 URL、大小、SHA-256 和失败原因保存在仓库外的 `nucleus/native_mdl_texture_manifest.json`。当前 Galileo 运行和录像通过，材质资源审计仍保留这三项上游缺失记录。

## 本机实际验收

2026-10-03，在远程 RTX 4090、Isaac Sim 5.1 / Isaac Lab 环境中逐个运行原版场景。六个场景均完成 4 秒仿真步进，生成 80 帧、20 FPS、4 秒的可解码 MP4。HMG 另录制了启用上游不透明显示选项的检查视频。

| 场景 | 控制步数 | 物理步数 | 原版视频目录（相对主工程） |
| --- | ---: | ---: | --- |
| HMG | 200 | 800 | `outputs/native_baselines/checks/hmg_native/` |
| Lucky | 800 | 800 | `outputs/native_baselines/checks/lucky/` |
| Galileo | 200 | 800 | `outputs/native_baselines/checks/arena_v2/` |
| 完整工厂 | 240 | 240 | `outputs/native_baselines/checks/factory_v3/` |
| ExhaustPipe | 80 | 400 | `outputs/native_baselines/checks/eval_pipe_local_v2/` |
| NutPour | 80 | 400 | `outputs/native_baselines/checks/eval_nut_local_v2/` |

检查文件为 `outputs/native_baselines/acceptance.json`，包含实际视频解析结果和源文件哈希。可运行 `python3 tools/check_native_baselines.py` 重新检查各最新视频的完整解码、帧数、FPS、时长、状态时间轴、源文件和资源镜像哈希；三项上游纹理 404 以 `PASS_WITH_SOURCE_ASSET_WARNINGS` 单独报告。所监测的上游入口/XML/USD 文件运行前后哈希相同。工厂保留完整布局，实际计数为 12 个机器人、24 台机床、24 个料架、48 个料箱、1152 根原料管，没有裁成单 Cell。工厂原场景加载仍会产生部分原时间采样警告。

回归测试：主工程共 40 项，34 项通过、6 项 USD 检查因普通 Python 无 pxr 跳过；这 6 项已连同其余场景检查在独立 usd-core 环境中通过（14 项）。新增 7 项覆盖原机器人来源、原版启动分流、机器人资源镜像、MDL 内部纹理、录像时间轴、空帧失败和验收证据缺失。

这里的 PASS 表示原场景/原机器人加载、实际步进和视频检查通过。完整上游抓取、倾倒、搬运 Demo 动作均标记 `NOT RUN`，也没有用静态场景、状态回放或自行编排的双臂动作宣布任务成功。旧演示/回放入口仍见 [UPSTREAM_NATIVE_DEMOS.md](UPSTREAM_NATIVE_DEMOS.md)，不使用其历史完成度描述替代本次基线结果。

## 基线之后的接口方向

下一阶段基于已确认的原版配置提取三个独立边界：场景资产与初始布局、机器人资产与关节/末端映射、控制器输入输出。每种仿真器分别实现机器人加载和控制适配，再定义统一的能力描述；关节数量、顺序、手型、自由底座、末端坐标和动作模式都必须显式声明并校验。

保留原版作为对照，替换机器人生成新版本，比较物体布局、材质、相机、碰撞和初始状态，再验证替换后的控制能力。当前只记录此方向，尚未实现通用替换接口，也没有把 GR1-T2 或 Biped S62 的动作直接当作 G1 的动作。
