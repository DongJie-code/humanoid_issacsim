# 原始任务运动复现与录制修正

当前录制目录：`/home/arts/unitree_sim_isaaclab/outputs/native_recordings/20261003_motion_revision/`，主机 `arts@10.161.31.231`。各任务继续使用对应上游的原机器人、原场景资源。

## 验收范围

| 场景 | 主视频（相对上述目录） | 时长 | 执行与验收 |
| --- | --- | ---: | --- |
| HMG | `hmg/native.mp4` | 15.75 秒 | 完整回放 787 条原始状态，原任务最终成功；改为侧前方近水平视角 |
| Arena | `arena/native.mp4` | 17.05 秒 | 沿用用户已验收的上一轮录像；文件已迁入保留目录 |
| Eval Pipe | `eval_pipe/actions/native.mp4` | 16.20 秒 | 平滑执行全部 216 条官方示范参考，60 FPS；`task_done_exhaust_pipe` 最终通过 |
| Eval Nut | `eval_nut/actions/native.mp4` | 22.50 秒 | 平滑执行全部 300 条官方示范参考，60 FPS；`task_done_nut_pour` 最终通过 |
| Factory | `factory/native.mp4` | 94.35 秒 | 原版关键帧的一轮双管加工：取料、两台机器加工、成品架放置、返回及复位 |

辅助视角：`hmg/birdview/native.mp4`（15.75 秒）、`factory/overview/native.mp4`（94.35 秒）。

Factory 复现的是上游运动学预览，一轮双管加工，不是 48 轮整批生产。原预览脚本会在未保存的运行时场景中移除 11 个不参与演示的机器人，磁盘上的原工厂 USD 保留完整布局。HMG 是原始状态回放；Eval 用官方示范参考平滑驱动动力学，未加载 GR00T 推理策略。

每个录像目录含 `native.mp4`、`first.png`、`last.png`、`state.jsonl` 和 `validation.json`。总索引 `recordings.json` 记录 SHA-256、时长、帧数和验收范围；`audit_recordings.py` 对选定录像执行完整解码、时间轴和任务结果检查。旧录像、预览和中间测试已删除。当前保留 5 个场景、7 个视频，所有录像均位于本目录内，无需依赖旧目录。

## 原因与修正

### Eval Pipe / Nut

上游 [IsaacLabEvalTasks 数据指南](https://github.com/isaac-sim/IsaacLabEvalTasks/blob/main/doc/datasets.md) 指向 NVIDIA 官方示范。取 [PhysicalAI-GR00T-Tuned-Tasks](https://huggingface.co/datasets/nvidia/PhysicalAI-GR00T-Tuned-Tasks) 中两个 HDF5 的 `demo_0`，按原始初始化状态重置环境一次。机械臂以记录的关节位置为路径参考，手指使用 `processed_actions`。初始化后的机器人与物体均通过动力学演进，不逐帧注入源状态。原 GR1-T2、场景、物体与固定基座保留。

之前每 50 毫秒更新一次阶跃目标，加上腕部高增益回追，运动时有明显振动。修正默认启用 `--profile smooth`：机械臂目标以 1.5 个源采样点的高斯窗口平滑，手指为 0.5 个；PCHIP 连续插值并加入速度前馈，每个 240 Hz 物理子步更新目标。臂部阻尼由 100 调为 160，刚度保持 3000，位置/速度求解迭代为 32/8。`--time-scale 1.5` 在物理执行中放缓运动，录像为 60 FPS。因此 Pipe 为 16.2 秒、Nut 为 22.5 秒。所有源参考帧按时间顺序覆盖，原任务成功条件在末帧检查。

统一将新旧实际关节状态采样为 20 Hz，比对高于 5 Hz 的振动、位移二阶差分和最大帧间位移。Pipe 高频振动下降 60.5%，Nut 下降 60.7%。结果包含执行放缓与控制调整的共同效果，接触时仍可能有短暂调整。原始数值和各项降幅保存为录像目录中的 `motion_quality.json`。

Pipe 最终蓝色排气管在蓝色分拣箱中。Nut 最终螺母在碗中、碗在秤上、烧杯在原分拣箱中；三个条件由原任务函数共同判定。相机改为能看清机器人和台面的侧前方视角。

远程示范子集：

- `/home/arts/unitree_demo_upstreams/eval/exhaust_pipe_demo_0.hdf5`，SHA-256 `fe7f37cf31d783ec19e5402abd315cf6fb10cc95800479b34e0a74a25cea2b2b`
- `/home/arts/unitree_demo_upstreams/eval/nut_pouring_demo_0.hdf5`，SHA-256 `da07daeaab2b8f6ffad211accf26bec1de2cffda2d1583dedceb1e4705296f12`

### Factory

对照 [原工厂仓库](https://github.com/Hazzzard-LYX/humanoid-loading-factory-sim) 的 `scripts/create_factory_scene.py` 与 `scripts/preview_single_robot_loading.py`，定位并修正了三个运行兼容问题：

1. 当前场景长 29 米，而单机器人预览的轨迹坐标仍对应旧 25 米布局，第一工位相差 2 米。启动时从原布局函数计算差值，为所有原关键帧基座坐标施加相同平移 `[0, -2, 0]`，保留原关节解和相对运动。此前机器人和管件会在错误工位运动。
2. 上游关闭碰撞的遍历未到达 USD 实例内部。仅展开运行时活动机器人的实例，让上游预期的运动学演示关闭碰撞真正作用于 17 个形状。
3. 原脚本设置关节位置后，PhysX 驱动仍可追逐旧目标。每步同步驱动目标，最终整轮步进后的最大关节误差为 `0.0 rad`。

使用原脚本 `--once --fps 30` 的首轮 53 个关键帧；额外保持结尾 2 秒以看清复位状态。新主相机在过道侧方，完整覆盖两台机器和料架；另保留原全景相机。修正均在录制包装器及未保存的运行时场景中完成，上游脚本和原 USD 没有覆盖写入。

### HMG

[HMG 原仓库](https://github.com/NVlabs/humanoidmimicgen) 的完整钻机抓放示范继续使用相同原状态回放。主相机方位角 135°、俯仰角 -12°、距离 3.6 米，目标点 `[0, 0.25, 0.85]`；原俯视作为辅助视频。使用上游不透明机器人显示选项。

## 再次录制

在远程电脑执行，每次使用新目录，避免覆盖旧录像：

```bash
cd /home/arts/unitree_sim_isaaclab
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=4
MUJOCO_PY=/home/arts/unitree_demo_upstreams/.conda-mujoco/bin/python
ISAAC_PY=/home/arts/anaconda3/envs/unitree_sim_env/bin/python
RECORD_RUN="outputs/native_recordings/$(date +%Y%m%d_%H%M%S)_motion"

MUJOCO_GL=egl "$MUJOCO_PY" tools/record_native_demo.py \
  --source hmg --record-dir "$RECORD_RUN/hmg"

"$ISAAC_PY" tools/record_eval_trajectory.py --source eval_pipe \
  --dataset /home/arts/unitree_demo_upstreams/eval/exhaust_pipe_demo_0.hdf5 \
  --profile smooth --arm-target-source recorded --time-scale 1.5 \
  --record-dir "$RECORD_RUN/eval_pipe/actions"

"$ISAAC_PY" tools/record_eval_trajectory.py --source eval_nut \
  --dataset /home/arts/unitree_demo_upstreams/eval/nut_pouring_demo_0.hdf5 \
  --profile smooth --arm-target-source recorded --time-scale 1.5 \
  --record-dir "$RECORD_RUN/eval_nut/actions"

"$ISAAC_PY" tools/record_native_demo.py \
  --source factory --record-dir "$RECORD_RUN/factory"

```

当前示范文件已在远程就绪，无需再次下载。新增 `tools/fetch_eval_reference_demo.py` 可在能访问 Hugging Face 的机器上用 HTTP Range 导出 `demo_0`，避免下载两个总计约 23 GB 的完整 HDF5。下载端需要 `h5py` 和 `requests`；源文件若更新，需要核实新大小和示范内容。

```bash
python tools/fetch_eval_reference_demo.py \
  exhaust_pipe_sorting_task.hdf5 9921172074 exhaust_pipe_demo_0.hdf5
python tools/fetch_eval_reference_demo.py \
  nut_pouring_task.hdf5 12991124753 nut_pouring_demo_0.hdf5
```

## 来源版本

| 来源 | 当前使用的提交 |
| --- | --- |
| HMG | `d82844dcec242c82d6b82628ccc45933c3ad5cbd` |
| Eval | `460f2878bdcb4db2d21913db789174fb316b73e2` |
| Factory | `2b79c7e6cc93d7bddd396a9167bece7b2f4a5c99` |

旧 60 秒预览、旧 Factory 录像和中间测试已清理。当前仅保留 `20261003_motion_revision/recordings.json` 中的 7 个视频。
