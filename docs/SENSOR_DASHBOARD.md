# 三相机与传感器可视化

网页包含前方、左腕、右腕三路 RGB、可旋转缩放的三维点云、雷达俯视图、机身位置和姿态、三轴角速度与加速度曲线、关节位置/速度/力矩曲线，以及可用的手指接触力和足部力。未提供的数据保留为空，不生成替代数据。

## 启动

```bash
cd /home/arts/unitree_sim_isaaclab
source /home/arts/anaconda3/etc/profile.d/conda.sh
conda activate unitree_sim_env

# 新 G1 场景：D001–D005 均可
python sim_main.py --design-id D002 --sensor-dashboard --device cpu

# G1 动态搬运：旧 D002–D006
python sim_main.py --legacy-design-id D006 --sensor-dashboard --device cpu

# 固定底座抓放
python scripted_pick_place_demo.py --sensor-dashboard --device cpu

# 原有 DDS 任务
python sim_main.py --task Isaac-PickPlace-Cylinder-G129-Dex1-Joint --sensor-dashboard --device cpu
```

浏览器访问 **http://127.0.0.1:8765**。`--sensor-dashboard` 自动启用相机，无需录像工具、Chrome 或 FFmpeg。端口冲突时加 `--dashboard-port 8766`。搬运场景原有的自动看板仍保留。

无桌面追加 `--headless`。新场景预览在 headless 模式默认 300 步结束；需要持续查看时显式设置较大的 `--steps`，例如 `--headless --steps 100000`。程序结束后网页服务随之关闭。

网页服务仅绑定本机。远程电脑运行仿真时，在自己的电脑建立隧道：

```bash
ssh -L 8765:127.0.0.1:8765 arts@<仿真电脑地址>
```

然后在自己的浏览器打开相同地址。看板随仿真运行更新，速度受实际渲染帧率影响。

## 数据来源与范围

- 三路相机读取实际 Isaac Lab RGB 渲染结果。新场景使用 G1 Dex3 对应相机配置；旧任务沿用各自相机配置。
- 雷达使用实际 PhysX 碰撞体射线查询，16 × 180 射线、5 Hz、0.1–8 m，输出雷达局部坐标点云。未建碰撞体的视觉网格不会产生回波，不模拟反射强度和噪声。
- 通用场景角速度是世界坐标值，加速度是世界坐标根部速度差分；搬运控制器使用机身角速度和比力估计，页面显示对应说明。
- 新场景没有抓取或足部接触传感器时，对应区域没有测量值。关节力矩读取仿真施加力矩。
- 当前开关接入本工程 G1 新场景、旧任务和抓取演示。五个原生任务通过独立的 `tools/native_sensor_demo.py --source ...` 入口接入三相机与雷达，详见 [原生任务传感器说明](NATIVE_SENSOR_DEMOS.md)。`--native-design-id` 基线预览入口保持原有行为。

## 验证

2026-10-25：D002 使用真实 Isaac Sim headless CPU 物理与相机完成 100 步检查，退出 0。扩展浏览器测试覆盖三张 JPEG 解码、点云状态、数据缺失、切换无相机状态和完整网页录像；全套 40 项测试 34 通过、6 项因普通 Python 缺少 pxr 跳过。真实网页采样包含前方/左腕/右腕三路 RGB、43 个关节、1401 个有效雷达点，截图为 `outputs/sensor_dashboard/dashboard.png`，采样为 `live_snapshot.json`。
