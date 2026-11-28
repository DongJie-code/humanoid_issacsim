# 五个原生任务的三相机与传感器看板

本入口运行原有任务运动，并附加三路观察相机、理想几何雷达和机器人状态。不覆盖已保留的原生演示录像。

## 启动

在工程根目录执行。启动器自动选择本机 MuJoCo 或 Isaac Lab 的 Python 环境。

```bash
cd /home/arts/unitree_sim_isaaclab

# HMG 原 G1 电钻抓放：原始状态回放
python3 tools/native_sensor_demo.py --source hmg

# Arena 原 G1 抓箱搬运：原数据集动作回放
python3 tools/native_sensor_demo.py --source arena

# GR1 排气管分拣：平滑官方示范参考驱动动力学
python3 tools/native_sensor_demo.py --source eval_pipe

# GR1 螺母倾倒：平滑官方示范参考驱动动力学
python3 tools/native_sensor_demo.py --source eval_nut

# Factory：原关键帧单轮双管加工
python3 tools/native_sensor_demo.py --source factory
```

浏览器访问 **http://127.0.0.1:8765**。每次运行一个 Demo；同时运行时使用不同的 `--dashboard-port`。默认按实际时间节奏展示，渲染较慢时会低于实时速度；动作完成后保留最终传感器画面 30 秒。`--hold-seconds 120` 可延长，`--fast --hold-seconds 0` 用于批量检查。

无须桌面窗口：这些原生录制路径使用 headless 渲染。首次加载可能需要等待。远程浏览使用 SSH 隧道：

```bash
ssh -L 8765:127.0.0.1:8765 arts@<仿真电脑地址>
```

## 画面与数据

| 数据 | 实现 |
| --- | --- |
| 前方 RGB | 相机跟随机器人头部位置；无头部链接时使用根部上方的观察位置 |
| 左腕、右腕 RGB | 相机跟随原机器人真实手腕/掌部链接附近的位置，以机器人前方为观察方向；属于附加观察相机 |
| 三维点云与俯视图 | 16 × 180 射线，5 Hz，0.1–8 m；MuJoCo 使用 mj_ray，Isaac 使用 PhysX 碰撞查询 |
| 自身过滤 | 雷达排除当前机器人；MuJoCo 临时射线分组在查询后恢复，Isaac 按机器人路径过滤 |
| 机器人状态 | 实际关节位置、速度，根部位姿与角速度；线加速度由世界坐标速度差分估计 |
| 力矩 | Eval/Arena 使用仿真施加力矩；HMG 状态回放和 Factory 运动学预览留空 |
| 接触力 | 原生适配器未统一挂载额外接触传感器，相关数据留空 |

相机和雷达是附加虚拟观测，不表示上游模型原本装有这些硬件。相机视角会随真实机器人运动，手腕观察相机的朝向使用机器人前向参考，并非上游硬件相机标定。雷达只扫描实际查询到的几何表面，不模拟反射强度、噪声或扫描运动畸变。

Factory 通过直接设置位姿播放运动，仿真速度接口可能返回零，因此角速度和速度差分加速度不能当作真实 IMU 验证。HMG 仍是保存状态回放，Arena 仍是原动作数据回放，Eval 未启用 GR00T 推理策略，Factory 仍是单轮运动学示例。传感器功能不改变这些执行方式。

## 输出和离线回放

每次默认创建独立目录 `outputs/native_sensor_demos/<时间戳>_<source>/`，也可指定 `--output-dir`。目录包括原有 `native.mp4`、`state.jsonl`、`validation.json`，以及：

```text
sensors/
  front_camera.mp4
  left_wrist_camera.mp4
  right_wrist_camera.mp4
  front_camera_first.jpg
  left_wrist_camera_first.jpg
  right_wrist_camera_first.jpg
  telemetry.jsonl
  summary.json
```

三路传感器视频约 10 Hz；遥测每行对应三路视频的同一帧。雷达约每 0.2 秒更新，网页其余数据约每 0.1 秒更新。原视频与传感器流使用各自的采样频率。

无需重新启动仿真，可回放保存的三路画面和传感器：

```bash
/home/arts/anaconda3/envs/unitree_sim_env/bin/python tools/replay_native_sensors.py \
  --directory outputs/native_sensor_demos/<本次运行目录>
```

打开同一网页地址；播放结束保留最终画面，Ctrl+C 退出。旧的只有 `native.mp4` 的录像没有这些传感器数据，需要通过新入口重新运行生成。

## 环境兼容

复用 `~/unitree_demo_upstreams/` 中已有代码、权重和示范文件。环境变量 `UNITREE_PYTHON`、`MUJOCO_PYTHON`、`UNITREE_UPSTREAM_ROOT` 可覆盖本机默认路径。MuJoCo 默认使用 EGL。

Arena 的 Pink IK 需要可用的 OSQP 适配器。本机发现较新 qpsolvers 与 Isaac Sim 5.1 固定的 osqp 0.6.7 不兼容，已改用 `qpsolvers==4.3.3` 和 `osqp==0.6.7.post3`，保持 Isaac Sim 要求的 OSQP 版本。换机时可在 Isaac Lab 环境安装：

```bash
python -m pip install -r requirements-native-sensors.txt
```

## 本机验收与现成展示

2026-10-25，五个 Demo 均重新运行完整轨迹，三路传感器视频逐帧解码完成，分辨率均为 640×480，帧数与对应遥测行数一致，所有传感器时间严格递增。HMG、Arena、Pipe、Nut 的原任务最终成功条件均通过；Factory 完成 2830 步的一轮双管流程，最大步进后关节误差为 0.0 rad。

| 示例 | 已保存目录（相对工程根目录） | 每路传感器帧数 | 最大雷达有效点数 |
| --- | --- | ---: | ---: |
| HMG | `outputs/native_sensor_demos/verified_hmg/` | 158 | 2676 |
| Arena | `outputs/native_sensor_demos/verified_arena/` | 171 | 2880 |
| 排气管 | `outputs/native_sensor_demos/verified_eval_pipe/` | 162 | 1620 |
| 螺母 | `outputs/native_sensor_demos/verified_eval_nut/` | 225 | 1620 |
| 工厂 | `outputs/native_sensor_demos/verified_factory_v3/` | 944 | 2666 |

每个目录的 `sensors/dashboard.png` 是实际传感器首帧的网页截图。`outputs/native_sensor_demos/acceptance.json` 保存完整验收索引，可用同目录下的 `audit_sensor_recordings.py` 重查视频与遥测。HMG、Arena 等原示例视频仍保留在先前目录，本次输出单独保存。

例如直接查看已生成的螺母倾倒传感器展示：

```bash
/home/arts/anaconda3/envs/unitree_sim_env/bin/python tools/replay_native_sensors.py \
  --directory outputs/native_sensor_demos/verified_eval_nut
```

全套测试 43 项：37 项通过，6 项 USD 检查因普通 Python 无 pxr 跳过。新增检查覆盖三类机器人手腕链接识别、未知链接拒绝、工厂机器人自身雷达过滤、NumPy 状态序列化、三路 JPEG 接口、缺失力矩留空、输出文件与覆盖保护。离线回放入口已实际启动并验证三路图像与点云接口。
