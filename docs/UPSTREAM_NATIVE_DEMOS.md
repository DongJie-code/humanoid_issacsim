# 五个上游仓库的原生机器人与场景

当前优先建立原场景和原机器人的运行基线，使用 `sim_main.py --native-design-id D001..D005`，详见 [NATIVE_REPRODUCTION.md](NATIVE_REPRODUCTION.md)。其中 D001=HMG、D002=Lucky、D003=Arena、D004=完整工厂、D005=GR1-T2 的两个工业任务。`--design-id D001..D005` 是已生成的 G1 改编场景；旧 D001..D006 演示通过 `--legacy-design-id` 保留。

本页的 `tools/upstream_demo_cli.py` 是此前的演示/回放入口，采用旧编号。下面的历史检查不能作为最新原版基线的验收结果；HMG 默认播放保存状态，EvalTasks 双臂运动是展示动作，Lucky 旧自动演示仍有原脚本的关节索引问题。原仓库保存在 `/home/arts/unitree_demo_upstreams/`，没有复制进主工程，也没有改动 `scripted_pick_place_demo.py`。

本机已下载的版本：

换机时先运行 `python3 tools/fetch_upstream_repos.py`，在本机可用 `python3 tools/fetch_upstream_repos.py --check` 核对五个提交和两份回放数据。该脚本把原仓库放在主工程之外；MuJoCo/Isaac Python 依赖和 HMG WBC 策略仍需按各上游 README 安装。

本机已将 HMG 的站立/行走 WBC 策略下载到它自己的模型目录，并用 Factory 仓库脚本生成工厂 USD。换机安装相应 Python 环境后，可复现这两步：

```bash
(cd /home/arts/unitree_demo_upstreams/hmg && \
  /home/arts/unitree_demo_upstreams/.conda-mujoco/bin/python -m humanoidmimicgen.download_wbc_policies)
(cd /home/arts/unitree_demo_upstreams/factory && \
  /home/arts/anaconda3/envs/unitree_sim_env/bin/python scripts/create_factory_scene.py --headless)
```

| 入口 | 上游仓库、提交 | 实际机器人和场景 | 本机检查 |
| --- | --- | --- | --- |
| `lucky` / `D002` | [Lucky Robots](https://github.com/luckyrobots/g1-manipulation-challenge) `0e9d1f9` | MuJoCo G1 Dex3、原始桌面和红色圆柱；四个 ONNX 策略及外部权重 | 原策略自动行走时位置变化已验证 |
| `arena` / `D003` | [IsaacLab Arena 0.1.1](https://github.com/isaac-sim/IsaacLab-Arena/tree/release/0.1.1) `f479817` | Galileo 实验室、原始 G1 WBC Pink、棕箱和蓝箱 | 原生环境及官方第 0 条动作回放通过 |
| `hmg` / `D004` | [HumanoidMimicGen](https://github.com/NVlabs/humanoidmimicgen) `d82844d` | MuJoCo G1、`06_drill_pnp` 钻机任务；站立/行走 WBC ONNX | 原生 WBC 和约 45 秒的 GUI 成功回放通过 |
| `eval_pipe`, `eval_nut` / `D005` | [IsaacLabEvalTasks](https://github.com/isaac-sim/IsaacLabEvalTasks) `460f287` | **Fourier GR1-T2**；排气管分拣、螺母倾倒 | 两个任务均验证关节运动；排气管 GUI 通过 |
| `factory` / `D006` | [Humanoid Loading Factory Sim](https://github.com/Hazzzard-LYX/humanoid-loading-factory-sim) `2b79c7e` | **Biped S62**、原始 24 台车床和料架 | 原生工厂 USD 生成，关键帧检查通过 |

Isaac 场景所需的公开 USD 和其引用的纹理另存于 `/home/arts/unitree_demo_upstreams/nucleus/`，含 Arena 原版 G1、Galileo、箱子以及 EvalTasks 的 GR1-T2、桌子和工件；`upstream_manifest.json` 记录 URL、大小和 SHA-256。重拉这些公开资源可运行：

```bash
UNITREE_PYTHON=/home/arts/anaconda3/envs/unitree_sim_env/bin/python
$UNITREE_PYTHON tools/fetch_upstream_nucleus.py
```

本工程的原生场景入口会优先使用这些本地 USD，日志中的 `UPSTREAM_LOCAL_ASSET` 会列出实际加载的路径。Arena 原仓库的回放脚本自身仍按上游配置访问公开资源。

当前 Isaac 环境自带 OSQP 0.6，而 Arena 回放所用的 `qpsolvers` 需要 OSQP 1.x。此机器已在仓库外配置独立覆盖目录；换机时可执行下列命令，统一入口会自动使用它，不修改 Isaac 环境本身：

```bash
/home/arts/anaconda3/envs/unitree_sim_env/bin/python -m pip install --no-deps \
  --target /home/arts/unitree_demo_upstreams/python_overlays/arena 'osqp>=1,<2'
```

## 启动原生可视化

在主工程根目录执行，每次只启动一个 Isaac Sim 窗口。下列 GUI 默认入口都会展示运动：Lucky 使用原版 ONNX 行走策略自动给出行走/转向指令；Arena 播放官方抓放轨迹；HMG 在原版 MuJoCo 场景中播放成功的钻机抓放记录；EvalTasks 的 GR1-T2 在原任务场景中做平滑双臂动作；Factory 播放原版双臂上料关键帧。

```bash
python3 tools/upstream_demo_cli.py --list
python3 tools/upstream_demo_cli.py --source lucky
python3 tools/upstream_demo_cli.py --source arena
python3 tools/upstream_demo_cli.py --source hmg
python3 tools/upstream_demo_cli.py --source eval_pipe
python3 tools/upstream_demo_cli.py --source eval_nut
python3 tools/upstream_demo_cli.py --source factory
```

`arena` 场景的首次加载可能较久；`factory` 会先计算全周期双臂关键帧，窗口出现前可能等待数分钟。Arena 和 HMG 的回放到达轨迹末尾后会退出窗口。前两个 MuJoCo 入口使用 `/home/arts/unitree_demo_upstreams/.conda-mujoco/bin/python`；其余入口使用 `/home/arts/anaconda3/envs/unitree_sim_env/bin/python`。可分别通过 `MUJOCO_PYTHON`、`UNITREE_PYTHON` 和 `UNITREE_UPSTREAM_ROOT` 环境变量改路径。

如果只想观察不运动的原场景，可给 `arena`、`eval_pipe` 或 `eval_nut` 加 `--scene-only`。Lucky 要用原版键盘手动控制可加 `--manual`；HMG 要运行其随机动作 WBC 示例可加 `--random-action`。

若你已打开旧版的静止窗口，先关闭该窗口，再重新运行上面的命令；已经启动的进程不会自动切换到新动作入口。

Factory 的 URDF 导入会对部分无网格的链接打印 `Unresolved reference prim path` 警告；机器人实际采用 USD 实例化网格，按实例代理遍历可找到 34 个可见 Mesh，工厂场景和关键帧检查正常。

要看上游**实际的抓取动作**，运行这两个回放：

```bash
# Arena 官方 CPU 录制数据：Galileo 中 G1 抓取棕箱并放入蓝箱。
python3 tools/upstream_demo_cli.py --source arena --replay

# HMG 原始 06_drill_pnp 人类演示：使用原场景的俯视相机生成视频。
python3 tools/upstream_demo_cli.py --source hmg --replay --headless
```

HMG `--replay` 使用录制的 MuJoCo 状态复现画面，已报告任务成功；这验证的是画面和录制轨迹，**不是**重新用策略完成抓取。GUI 按演示数据的 20 Hz 帧率播放，约 45 秒。无窗口录制默认从上游 `birdview` 相机取景，可加 `--camera frontview` 或 `--camera sideview` 改角度。Arena `--replay` 调用仓库自己的 `replay_demos.py`，使用下载的 `arena_g1_loco_manipulation_dataset_generated_small.hdf5` 的第 0 条轨迹。`eval_pipe`/`eval_nut` 的默认双臂运动只是用原任务动作接口生成的展示动作，不会自动完成抓取或倾倒；完成其任务仍需相应 GR00T 策略权重。`factory` 执行仓库的确定性关键帧演示，原项目本身不是接触动力学抓取。

无窗口检查（`factory` 仍会计算全部关键帧）：

```bash
python3 tools/upstream_demo_cli.py --source lucky --headless
python3 tools/upstream_demo_cli.py --source arena --headless --device cpu --steps 0
python3 tools/upstream_demo_cli.py --source hmg --replay --headless
python3 tools/upstream_demo_cli.py --source eval_pipe --headless --device cpu --steps 2
python3 tools/upstream_demo_cli.py --source eval_nut --headless --device cpu --steps 2
python3 tools/upstream_demo_cli.py --source factory --headless
```

HMG 回放的视频位于 `outputs/upstream/hmg_drill_replay.mp4`；Lucky 原生场景的截图位于 `outputs/upstream/lucky_original.png`。如需展示本工程带网页仪表盘、三维激光雷达和双路 MP4 录制的**单次抓取运输**，继续使用 `./record_transport.sh --design-id D006 --max-seconds 110`；它和本页的原仓库启动入口用途不同。

各原生场景现在也可用 `python3 record_scenario.py --source arena --headless` 这类命令生成 `robot.mp4`、`dashboard.mp4` 和 `telemetry.jsonl`；其他来源只需替换 `--source`。Arena/HMG 使用原版回放，Lucky GUI 使用原版行走策略，EvalTasks 使用原版场景与双臂展示动作，Factory 使用原版关键帧。MuJoCo 和 Factory 没有本工程的雷达，看板会显示无雷达数据；详情见 [录制说明](RECORDING.md)。

若在 Factory 原生演示中看到两次取件，原因是上游脚本按双臂、双铝管和连续工位设计。若在本工程 D006 中看到第二次取件，请检查是否传入了 `--full-cycle`：该选项会在机床上料后再抓取成品进行下料；默认 D006 已只抓取一次。
