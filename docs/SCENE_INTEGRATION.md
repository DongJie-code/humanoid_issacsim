# D001–D005 场景集成

本次只集成场景与资产。新场景统一使用项目原有 `G129_CFG_WITH_DEX3_WHOLEBODY`：身体 29 个关节，加 Dex3 手部 14 个关节。预览加载器复制原配置并固定根节点，使 G1 在无平衡策略时保持站立；原机器人配置、控制器和任务文件未修改。道具在此阶段是静态碰撞场景，不执行自动抓取或上下料。

## 运行

在远程主机 `arts@10.161.31.231` 上：

```bash
cd /home/arts/unitree_sim_isaaclab
source /home/arts/anaconda3/etc/profile.d/conda.sh
conda activate unitree_sim_env
python sim_main.py --list-designs
python sim_main.py --design-info D002
python sim_main.py --design-info D004
python sim_main.py --design-id D001
python sim_main.py --design-id D002
python sim_main.py --design-id D003
python sim_main.py --design-id D004
python sim_main.py --design-id D005
```

有桌面时默认打开 Isaac Sim 窗口。普通 SSH 会话没有显示服务器，可用 headless 截图验收：

```bash
python sim_main.py --design-id D004 --headless --device cpu --steps 200 \
  --screenshot outputs/scene_integration/D004.png \
  --validation-report outputs/scene_integration/D004.json
```

`--steps` 必须为正；GUI 省略此参数时持续运行，headless 省略时默认 300 步后退出。`--device cpu` 使用 CPU 物理，但相机仍需要 GPU。预览加载器只在自己的 Kit 进程限制工作线程，不修改原任务的设置。`--list-designs` / `--design-info` 在 Isaac Sim、DDS 导入前处理，普通 Python 也可执行。

| ID | 实际场景内容 |
| --- | --- |
| D001 | HMG 工业桌两张、货架、电钻、工具支架，加本地箱子与障碍物；采用 LMDrillPnP90 的工作区布局 |
| D002 | Lucky XML 对应的源桌、目标桌和红色圆柱；圆柱放在源桌支撑面上 |
| D003 | Galileo 原房间、桌子、货架及背景物体，货架中层的任务箱子和桌面蓝色分拣箱；所有相对高度统一随地面调整，相机位于工作区前方 |
| D004 | 原工厂的一个 Cell，两台 L 形布置的机床、原料/成品架、四个料箱、96 根铝管；不含其他加工单元或 AGV |
| D005 | 原排气管分拣台和相邻螺母倾倒工作台；包含容器、秤、碗、量杯、螺母及排气管 |

## 保留原入口

原来的 `sim_main.py --task ...` 路径未重写。旧 D001–D006 演示仍使用原 `scenarios/demo_registry.yaml`，通过以下入口启动：

```bash
python sim_main.py --legacy-design-id D001 --device cpu
python sim_main.py --legacy-design-id D006 --device cpu --enable_cameras
python sim_main.py --task Isaac-PickPlace-Cylinder-G129-Dex1-Joint --device cpu
python3 record_scenario.py --design-id D006 --duration 110
```

`record_scenario.py`、`scripted_pick_place_demo.py` 的 `--design-id` 仍指旧演示编号；其中旧 D001 录制转交 `--legacy-design-id D001`，防止意外进入新场景预览。新 `--design-id` 不接受与 `--task` 同时选择。旧控制与录制功能的既有缺陷不属于本次场景资产阶段的修复范围。

## 文件组织与资产生成

`configs/scene_registry.yaml` 使用 JSON 兼容的 YAML，避免轻量 CLI 依赖第三方 YAML 库。`scenes/cli.py` 选择新场景或旧入口，`scenes/scene_loader.py` 独立启动 Isaac Lab。全部新场景在 `usd/imported_scenes/`，每个目录有 `scene.usda`、必要 USD/网格/贴图、`manifest.json` 和可取得的许可证文件。运行时不依赖外部参考检出目录或 Nucleus 网络服务。

本机参考仓库和源 USD 已在工程外的 `/home/arts/unitree_demo_upstreams/`，本次没有复制整个仓库。重新构建需要独立的 Python 环境内安装 `usd-core`、`numpy`、`Pillow`，并保持参考文件完整。本次临时工具环境位于 `/tmp/humanoid_scene_refs/usd-tools311/`，未向共享 Isaac 环境安装新包。

```bash
/tmp/humanoid_scene_refs/usd-tools311/bin/python tools/import_scene_assets.py \
  --reference-root /home/arts/unitree_demo_upstreams
```

该工具只解析 XML/USD，不导入上游 Python 包；重建会覆盖自己的生成场景。它记录 SHA-256 与改动标志，并将自身生成的过期哈希命名贴图移到工程外的临时备份。已有 Unitree 资产、任务、机器人和源仓库不参与清理。

MuJoCo 场景已转换为 USD；Isaac 场景优先复用原几何并展开依赖。源 MDL 材质转换为 PreviewSurface，按源贴图开关保留法线、ORM 与透明贴花，纹理全部指向项目内相对路径。可移植材质与原 MDL 渲染有近似差异。D003 排除源房间中异常远伸的网格，D005 调整桌高和道具姿态以适应 G1；这些修改已记入来源说明。

来源与许可见 [THIRD_PARTY_SCENES.md](../THIRD_PARTY_SCENES.md)。真实执行的验收结果见 [SCENE_INTEGRATION_TESTS.md](SCENE_INTEGRATION_TESTS.md)。
