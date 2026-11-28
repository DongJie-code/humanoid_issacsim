# 各场景的双路录制

从仓库根目录运行 `python3 record_scenario.py`。脚本会新建 `outputs/recordings/<时间戳>/`，同时录制机器人/场景视角 `robot.mp4`、传感器看板 `dashboard.mp4`、逐帧 `telemetry.jsonl` 和帧数/时间信息 `recording.json`。看板默认是 `http://127.0.0.1:8765`，可用 `--dashboard-port` 修改；可用 `--output-dir` 指定目录。需要 `ffmpeg`、`google-chrome`，以及对应 Python 环境里的 `websocket-client`。

| 入口 | 示例 | 录制内容 |
| --- | --- | --- |
| 原固定底座双手抓放 | `python3 record_scenario.py --fixed-base --headless` | 原演示动作、双手抓放状态、关节、相机、理想几何点云 |
| D001 原 DDS 任务 | `python3 record_scenario.py --design-id D001 --duration 20` | 原任务机器人及场景、可用传感器；动作仍取决于原 DDS 控制输入 |
| D002–D006 改编场景 | `python3 record_scenario.py --design-id D006 --duration 110` | G1 搬运动作、相机、点云和任务阶段 |
| 任意现有 Isaac Lab 任务 | `python3 record_scenario.py --task Isaac-PickPlace-Cylinder-G129-Dex1-Joint --duration 20` | 原任务可读取的机器人/物体/相机状态 |
| Arena 原生回放 | `python3 record_scenario.py --source arena --headless` | 原版 Galileo G1 回放与实时状态、理想几何点云 |
| HMG 原生回放 | `python3 record_scenario.py --source hmg --headless` | 原版电钻演示的状态回放、渲染图与关节；没有雷达 |
| Lucky 原生 G1 | `python3 record_scenario.py --source lucky --duration 40` | 原版行走策略的 GUI 动作、MuJoCo 关节/位姿；没有雷达 |
| EvalTasks 原生任务 | `python3 record_scenario.py --source eval_pipe --headless --steps 500`，`--source eval_nut` 同理 | GR1-T2 原场景与可读取状态、理想几何点云；双臂展示动作不等于任务完成 |
| Factory 原生场景 | `python3 record_scenario.py --source factory --duration 96` | Biped S62 首个完整上料循环的平滑关键帧预览及关节/位姿；没有雷达 |

`--headless` 用于关闭 GUI；Lucky 的无窗口入口是原项目的场景检查，不运行行走策略。需要录制 Lucky 真正的行走演示时不加 `--headless`。HMG 使用保存的状态数据回放；另外生成 `source_replay.mp4` 作为上游原生视频。MuJoCo 解释器还需安装 `websocket-client`。Factory 不加 `--headless` 时平滑播放首个循环，录制机位跟随机器人；约 96 秒覆盖从原料架到成品箱的首循环。加 `--headless` 时快速检查两个料箱各一组关键帧；再加 `--full-factory` 可检查整批关键帧。`--duration` 对 D002–D006 是仿真超时，对 D001/Lucky/Factory 是停止录制的仿真时长；其他原生回放在轨迹末尾自动停止。中途可按 Ctrl+C，等待编码器写完视频。

Isaac Lab 场景的点云来自碰撞体的理想射线查询，不模拟真实雷达噪声。MuJoCo 与 Factory 场景没有接入该雷达，页面明确显示“当前记录无雷达数据”。网页中的位置、关节数据来自场景运行时；原生仓库的回放或关键帧只说明其轨迹展示，不表示当前策略自主完成抓取。

已有的 `./record_transport.sh --design-id D006 --max-seconds 110` 保持可用，输出格式相同。检查文件是否可播放可运行：

```bash
ffprobe -v error -show_entries format=duration -of default=nw=1 outputs/recordings/<目录>/robot.mp4
ffprobe -v error -show_entries format=duration -of default=nw=1 outputs/recordings/<目录>/dashboard.mp4
```
