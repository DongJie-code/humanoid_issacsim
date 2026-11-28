# 工程目录与模块边界

从工程根目录执行命令。主入口是 `sim_main.py`、`scripted_pick_place_demo.py` 和 `record_scenario.py`；它们负责参数解析和启动。场景、控制、传感器、可视化分别放在独立模块中。原版固定底座抓放模式仍由 `scripted_pick_place_demo.py` 处理，`--transport` 才进入步行搬运流程。

```text
unitree_sim_isaaclab/
├── assets/                    本机资源，不入 Git
│   ├── robots/               G1、H1-2 等机器人 USD
│   ├── environments/         工作台、仓库、抽屉等环境 USD
│   ├── scenario_props/       机床、料箱、工件等转换后的场景道具
│   ├── policies/             步态 ONNX 策略
│   └── external/             上游下载的原始资产、贴图和来源清单
├── scenarios/                 Design ID 注册、路由及场景/动作设计
│   ├── demo_registry.yaml    D001–D006 的元数据和资源依赖
│   └── transport/
│       ├── scene.py          搬运场景、工作台、道具和相机配置
│       ├── actions.py        行走、抓取、释放和遥测的执行流程
│       └── machine_loading.py D006 机床上料阶段与转换条件
├── controllers/               步态策略和机器人控制接口
├── sensors/                   三维雷达及其点云采集
├── visualization/             网页看板和双路视频录制
├── record_scenario.py          本工程和上游场景的统一录制入口
├── integrations/upstream/     外部仓库的原生演示适配代码
├── tasks/                     Isaac Lab 原有任务及新 G1 任务配置
├── robots/                    原工程的机器人配置代码，不放大型 USD
├── action_provider/、dds/、layeredcontrol/、teleimager/
│                              原工程的动作输入、通信、分层控制和图像服务
├── scripts/demo/              各 Design ID 的快捷启动脚本
├── tools/                     资产获取、格式转换及旧命令兼容入口
├── tests/                     注册表、路径、控制和可视化检查
├── docs/、doc/                演示文档与原版安装指南
└── outputs/                   视频和遥测输出，不入 Git
```

`assets/objects`、`assets/model`、`assets/external/converted` 是指向新目录的兼容软链接。新代码统一使用 `environments`、`policies`、`scenario_props`；保留旧路径是为了让已有用户脚本和旧 USD 引用继续解析。运行 `python3 tools/organize_assets.py` 可在下载基础资产后创建这些目录和链接；重复执行安全。`tools/build_reference_usd.py` 将下载的 OBJ/STL 从 `assets/external/` 转换到 `assets/scenario_props/`。

外部参考仓库的完整检出与演示数据默认放在 `~/unitree_demo_upstreams/`，不复制进主工程。`integrations/upstream/` 只放调用它们的适配代码。`tools/upstream_demo_cli.py` 和 `tools/transport_dashboard.py` 保留旧命令入口，分别转调 `integrations/upstream/cli.py` 和 `visualization/dashboard.py`。

| 功能 | 启动命令 |
| --- | --- |
| 查看场景 ID | `python sim_main.py --list-designs` |
| 原固定底座抓放 | `python scripted_pick_place_demo.py --device cpu --enable_cameras` |
| G1 行走搬运 | `python scripted_pick_place_demo.py --transport --device cpu --enable_cameras` |
| D006 单次抓取机床上料 | `python sim_main.py --design-id D006 --device cpu --enable_cameras` |
| 同步录制机器人窗口和网页 | `./record_transport.sh --design-id D006 --max-seconds 110` |
| 查看原生仓库场景 | `python3 tools/upstream_demo_cli.py --list` |
| 回放已保存的传感器数据 | `python -m visualization.dashboard --replay outputs/transport/lidar_tables.jsonl` |

其他任务参数与运行限制见 [README](../README.md)、[搬运演示](../TRANSPORT_DEMO.md) 和 [上游原生场景](UPSTREAM_NATIVE_DEMOS.md)。
