# 场景集成实际验收

验收日期：2026-10-03。主机：`10.161.31.231`，工程：`/home/arts/unitree_sim_isaaclab`。实际环境：Isaac Sim 5.1、已安装的 Isaac Lab、`unitree_sim_env` Python 3.11、RTX 4090；采用 CPU 物理与 GPU 相机，单环境、固定根节点 G1。

所有下述 PASS 都来自真实执行。每个新场景在独立 Isaac Sim 进程完成 **200 个物理步**，输出 1280×720 的 RGB 截图与 JSON，并以退出码 0 结束。原始运行报告的 `visual_checks` 保持 `NOT RUN`，因为程序不会自行宣称人工检查通过；截图已另行逐张查看，结果记在 `outputs/scene_integration/acceptance.json`。

| Design | Scene Loading | G1 Spawn | Asset Path | Texture | Camera | Simulation Step | Ground / Scale / Object Pose | Lighting / Collision |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| D001 | PASS | PASS | PASS | PASS | PASS | PASS, 200 | PASS，截图核对 | PASS |
| D002 | PASS | PASS | PASS | PASS | PASS | PASS, 200 | PASS，截图及圆柱支撑高度核对 | PASS |
| D003 | PASS | PASS | PASS | PASS | PASS | PASS, 200 | PASS，截图及箱子/料箱的家具支撑高度核对 | PASS |
| D004 | PASS | PASS | PASS | PASS | PASS | PASS, 200 | PASS，截图及单 Cell 数量核对 | PASS |
| D005 | PASS | PASS | PASS | PASS | PASS | PASS, 200 | PASS，截图及工作台/道具包围盒核对 | PASS |

全部新场景的 `missing_assets` 为 `[]`，G1 为原项目 29 个身体关节加 14 个 Dex3 手部关节。场景单位为米、Z 轴朝上。G1 的根位置保持不变；本检查证明预览稳定站立，不证明自由站立平衡控制。静态道具不做动态抓取或加工行为验证。

## 实际命令与输出

```bash
python3 sim_main.py --list-designs
python3 sim_main.py --design-info D002
python3 sim_main.py --design-info D004
```

三项元数据 CLI 均执行成功；列表为新 D001–D005，D002 / D004 的 `assets_present` 为 true。记录分别为 `cli_list.txt`、`cli_D002.json`、`cli_D004.json`。

每个场景的实际运行形式如下（D001–D005 各运行一次最终版本）：

```bash
OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=4 PYTHONUNBUFFERED=1 \
  /home/arts/anaconda3/envs/unitree_sim_env/bin/python sim_main.py \
  --design-id D004 --headless --device cpu --steps 200 \
  --screenshot outputs/scene_integration/D004.png \
  --validation-report outputs/scene_integration/D004.json
```

`outputs/scene_integration/D001` 到 `D005` 各有 `.png`、`.json`、`.log`。数据与截图以最终文件为准；开发过程发现的材质开关、工厂层级、相机遮挡及物体高度问题均修正后再运行，未把失败尝试记为最终 PASS。

## 回归测试

```bash
/tmp/humanoid_scene_refs/usd-tools311/bin/python \
  -m unittest discover -s tests -p 'test_scene_integration.py' -v
```

**14 项全部 PASS，0 SKIP。** 包含新映射、原任务不被拦截、旧 D001 分流、CLI 冲突、轻量元数据入口、资产是否存在、路径范围、禁止引入上游机器人/策略管线、完整 USD 本地依赖、无场景机器人关节、D002 圆柱支撑、D003 家具支撑、D004 单 Cell 两机床/两料架，以及源贴花透明度和工作台材质开关。日志为 `unit_usd.log`。系统 Python 单独运行 8 项轻量测试通过，6 项 USD 检查因没有 pxr 跳过，日志为 `unit_cli.log`。

```bash
/home/arts/anaconda3/envs/unitree_sim_env/bin/python \
  -m unittest discover -s tests -p 'test_*.py' -v
```

全套发现 33 项，**27 PASS、6 SKIP、0 FAIL**；这里未启动 Kit，6 项 USD 检查按需跳过，已在上面的独立 usd-core 环境实际通过。原有的 19 项注册、任务、控制接口、雷达与录制回归检查均通过。`test_demo_registry.py` 的元数据测试改为调用原 `scenarios.launcher`，继续检查旧 D001–D006；新 `sim_main.py` 元数据由新测试覆盖。日志为 `regression.log`。

另做真实失败路径检查：D002 运行 2 步后尝试向 `/dev/null/unwritable.png` 保存截图，预期失败。程序实际打印错误、写入 `execution: FAIL` 的报告、释放资源并返回退出码 **1**；随后 D002 正常截图运行仍返回 0。对应日志为 `negative_screenshot.log`。此检查防止 Kit 退出掩盖 Python 异常，把失败运行错误地返回为成功。

## 原任务运行检查

临时检查脚本位于工程外 `/tmp/humanoid_scene_refs/legacy_task_smoke.py`：在原任务 `Isaac-PickPlace-Cylinder-G129-Dex1-Joint` 中使用真实原配置、相机渲染，执行 `gym.make`、`reset`、5 次 `env.step` 并检查关节数值有限。输出：

```text
LEGACY_TASK_PASS Isaac-PickPlace-Cylinder-G129-Dex1-Joint reset+5steps
```

日志为 `legacy_task.log`。此项检查原任务注册、加载、重置与步进；**未运行完整 DDS 遥操作会话**。GUI 窗口交互未验收，以上出图均为 headless 实际渲染。

## 工作区与限制

`git diff --check` 通过。最终 `git status --short`、`git diff --stat` 保存在 `git_status.txt` 和 `git_diff_stat.txt`；新增未跟踪文件不会出现在普通 diff stat 中。本次没有提交或暂存文件，原暂存 diff 与开始前备份逐字节一致。原 `tasks/`、`robots/`、`dds/`、`action_provider/`、`layeredcontrol/`、`controllers/` 的未暂存内容没有被修改；原工作区已有 `docs/RECORDING.md` 和 `integrations/upstream/factory_record.py` 改动仍保留。

没有 missing mesh / missing texture / invalid USD reference 错误。Kit 仍报告 headless 显示、已有 G1 actuator 参数弃用及 Fabric 碰撞路径提示；原任务检查还出现已有 DDS 对象未初始化与共享内存清理提示。这些现有平台/原任务提示与新场景本地资产闭包检查分开记录。材质转换是 PreviewSurface 近似，所有桌面、货架与道具位置已按实际截图和必要几何测量核对。

本次共保存 110 个场景 USD/网格/贴图文件，连同 5 个来源清单和 6 个许可/NOTICE 文件共 121 个资产目录文件。保留原始高分辨率纹理，当前场景资产约 1.4 GiB。未复制训练代码、策略、数据集、检查点、ONNX、外部机器人或完整物流系统。没有删除原工程文件；仅将已无引用的本次生成贴图移到工程外备份。
