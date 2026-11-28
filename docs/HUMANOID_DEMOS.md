# Unitree G1 Scenario / Design ID

`sim_main.py` now accepts a Design ID while retaining the original `--task` and DDS interface. Use the project's Isaac Lab Python environment.

```bash
python3 tools/fetch_reference_assets.py
python3 tools/build_reference_usd.py
python sim_main.py --list-designs
python sim_main.py --design-info D006
python sim_main.py --design-id D006 --device cpu --enable_cameras
```

The asset download is about 510 MiB and runs once per checkout. The fetched
files remain under Git-ignored `assets/external/`; the exact file list and
hashes are in `assets/external/download_manifest.json`.

Use `--headless` for a headless Isaac Sim application, or the original `--no_render` spelling when launching via `sim_main.py` (translated for the scenario runner). CPU physics with RTX cameras is the tested baseline. `--device cuda` may differ in physics behavior and must be verified separately. `--fast` removes wall-clock pacing for batch checks; `--hold-seconds` controls the ending pause. A failed autonomous run exits nonzero and records `FAILED` in its telemetry JSONL.

| ID | Scenario | Robot/hand | Scene | Control | Current scope |
|---|---|---|---|---|---|
| D001 | Native Move Cylinder Wholebody | G1 29DoF/Dex1 | existing warehouse | original DDS wholebody | existing task, native/manual control |
| D002 | Table Pick & Place | G1 29DoF/Dex1 | 2 PackingTables; cylinder color from Lucky Robots `scene.xml` | ONNX gait + dynamic-arm IK | autonomous transport |
| D003 | Loco Pick & Place | G1 29DoF/Dex1 | 2 PackingTables plus moving Arena box/bin USD | ONNX gait + dynamic-arm IK | squat plus autonomous box transport using a cylinder contact proxy; Galileo room not mounted |
| D004 | Industrial Drill | G1 29DoF/Dex1 | HumanoidMimicGen drill/holder meshes + 2 tables | ONNX gait + dynamic-arm IK | autonomous one-piece transport; moving source mesh follows a tested cylinder contact proxy |
| D005 | Industrial Part Sorting | G1 29DoF/Dex1 | Isaac Lab exhaust pipe/bin/table USD + 2 PackingTables | ONNX gait + dynamic-arm IK | autonomous one-piece transport to the blue-bin marker; source pipe mesh follows a tested cylinder contact proxy |
| D006 | Machine Loading | G1 29DoF/Dex1 | source lathe/bin/tube geometry around 3 stations | ONNX gait + dynamic-arm IK | one grasp and physical transfer into the machine by default; `--full-cycle` adds machine-to-finished-bin transfer |

The new task registrations are built on the existing `Isaac-Move-Cylinder-G129-Dex1-Wholebody` configuration. They reuse the G1 asset, camera presets, actuator setup, observation/event/reset code, and scene conventions. Their reward is a distance-to-goal term; termination checks a settled target or a lost workpiece. The direct Gym IDs are in `scenarios/demo_registry.yaml`. The scenario runner configures the same scene after loading and uses the same G1 articulation rather than a second robot framework. Its grasp is contact gated and assisted with a fixed hand/object joint during transport, as documented in `TRANSPORT_DEMO.md`.

D003–D006 attach original source geometry as moving or static visuals around the
tested cylinder contact collider. The visual bins and industrial machine meshes
do not supply new collision physics; the workpiece settles on the existing
PackingTable surface. These runs demonstrate adapted G1 transport with source
assets, not the upstream projects' original controllers or complete task
semantics (such as a moving lathe or multi-part classification). The 3-D lidar
uses PhysX collider raycasts, so it observes the tables, primitive press cell
and moving collider, not the visual-only imported mesh surfaces.

## Commands

```bash
python sim_main.py --design-id D001 --device cpu --enable_cameras --action_source dds_wholebody
python sim_main.py --design-id D002 --device cpu --enable_cameras
python sim_main.py --design-id D003 --device cpu --enable_cameras
python sim_main.py --design-id D004 --device cpu --enable_cameras
python sim_main.py --design-id D005 --device cpu --enable_cameras
python sim_main.py --design-id D006 --device cpu --enable_cameras
python sim_main.py --design-id D006 --full-cycle --device cpu --enable_cameras
```

Convenience scripts: `scripts/demo/run_d002_table_pick_place.sh`, `run_d003_loco_pick_place.sh`, `run_d004_drill.sh`, `run_d005_exhaust.sh`, `run_d006_machine_loading.sh`. The D004/D005 `*_preview.sh` variants add `--preview-only`. Each accepts extra CLI arguments and uses paths relative to the repository root. Set `UNITREE_PYTHON` to your Isaac Lab interpreter if `python` is not on `PATH`.

To record the one-grasp machine-loading demo with two synchronized MP4 outputs, run `./record_transport.sh --design-id D006 --max-seconds 110`. Add `--full-cycle --max-seconds 220` for the original load/process/unload sequence. This uses a wider scene camera aimed at the three stations. Full recorded D006 execution has not yet been timed separately; the physics workflow was validated without video capture.

The previous scripted demonstration is preserved:

```bash
python scripted_pick_place_demo.py --device cpu --enable_cameras
python scripted_pick_place_demo.py --transport --device cpu --enable_cameras
```

Its first command remains the original fixed-base pick and place, and its second remains the previously tested two-table walking transport. Original `sim_main.py --task Isaac-...` arguments continue into the legacy controller path. Using `--task` and `--design-id` together is rejected explicitly.

## D006 physical sequence and evidence

The default machine state sequence is defined by `scenarios/transport/machine_loading.py`: raw-bin approach/alignment/reach/grasp/lift, retreat, machine navigation/alignment/insertion/release, processing wait and success after the part settles at the machine. It creates one physical grasp joint. `--full-cycle` continues with a second pickup of the same part, removal, finished-bin navigation/place/release and success. The guard requires an attached part before lifting, a settled part in the machine before processing, and a released/settled part at the chosen destination before success. Every transition is published as `scenario_state` in the telemetry. Machine processing is a timed scene state; this version does not simulate metal deformation or a moving press die. Source lathe and bins are displayed alongside the tested primitive press collision and PackingTable supports; the source aluminum tube mesh is attached to the moving workpiece collider. It handles one workpiece, one robot and one cell.

The task-specific controller adapter lives under `controllers/`, with a base interface and a compatibility record. The bundled Unitree gait model is supported. Lucky Robots' walker and reacher have incompatible input/output dimensions and are **not** loaded; Arena WBC needs adaptation. Camera streams, joint/base/object state, action targets, reward and task language are exposed through the live dashboard/telemetry `vla` field for future data collection. There is no RL or VLA training dependency.

## References and licenses

D002: [Lucky Robots G1 Manipulation Challenge](https://github.com/luckyrobots/g1-manipulation-challenge). D003: [IsaacLab Arena](https://github.com/isaac-sim/IsaacLab-Arena). D004: [HumanoidMimicGen](https://github.com/NVlabs/humanoidmimicgen). D005: [IsaacLabEvalTasks](https://github.com/isaac-sim/IsaacLabEvalTasks). D006: [Humanoid Loading Factory Sim](https://github.com/Hazzzard-LYX/humanoid-loading-factory-sim). Selected assets are now downloaded locally; see `THIRD_PARTY_ASSETS.md` for file-level URLs, hashes and licensing limits. These are adapted G1 scenes, not launches of the five upstream codebases.

## Validation

`python -m unittest discover -s tests -p 'test_*.py' -v` covers registry/CLI resolution, static Gym task registrations, asset paths, state guards, gait interface, dashboard and recording. To test full physics, run a design with `--device cpu --headless --fast --no-dashboard --telemetry-file outputs/design_smoke/<name>.jsonl` and verify the terminal phase, object position and exit code. D004/D005 run their transport cycle by default; `--preview-only` produces `SCENE_READY` without movement. Full-screen GUI and RTX camera checks must be reported separately from headless CPU control checks.

Actual checks on 2026-10-01 and 2026-10-02:

| Check | Result | Evidence |
|---|---|---|
| D002 complete CPU physics, no camera | PASS | `DONE` at 56.60 s; workpiece `(0.631, -1.019, 0.895)` m, released |
| D003 complete CPU physics, no camera | PASS | `DONE` at 57.62 s after squat and carry |
| D006 `--full-cycle` CPU physics, no camera | PASS | `SUCCESS` at 133.41 s; output workpiece `(0.641, -2.206, 0.895)` m, released and settled; this was the original default before the one-grasp change |
| D006 default one-grasp CPU physics, no camera | PASS | one grasp joint created at 21.88 s, released at the machine at 64.92 s, `SUCCESS` at 72.73 s; workpiece `(0.607, -1.022, 0.895)` m, settled |
| D006 default one-grasp dual-video recording | PASS | one grasp joint creation and one release, `SUCCESS` at 72.73 s; both MP4s contain 737 frames / 73.7 s at 10 fps; sampled frames show the carried and placed workpiece |
| D004 source drill transport on CPU | PASS | moving upstream drill mesh + collider proxy; `DONE` at 56.60 s, exit 0 |
| D005 source exhaust-pipe transport on CPU | PASS | moving upstream pipe USD + collider proxy; `DONE` at 56.60 s, exit 0 |
| D006 source lathe/bin/tube transport on CPU | PASS | the two transfers again reached `SUCCESS` at 133.41 s with the source tube mesh attached |
| D006 CUDA scene/reset/step/RTX RGB | PASS | camera array `(1, 240, 320, 3)` and live G1/object states |
| D004/D005 CPU scene/reset/step/RTX RGB | PASS | both camera arrays `(1, 240, 320, 3)` |
| D004/D005 `sim_main.py --design-id --preview-only` | PASS | both reached `SCENE_READY`, exit code 0 |
| D002–D006 current source-asset camera smoke | PASS | every task created, reset, stepped five times, resolved its source prim, and returned RGB `(1, 240, 320, 3)`; D002 has no extra USD source prim because it reads `scene.xml` |
| D002–D006 front-camera screenshots | PASS | saved one RGB frame per scene under `outputs/ref_assets/screenshots/` and visually inspected D003–D006 |
| D004 dual-video preview recording | PASS | 2 s/20 frames each; `robot.mp4` 1280×720 and `dashboard.mp4` 1600×1800 |
| D004 full dual-video transport recording | PASS | `DONE` at 56.60 simulation seconds; both MP4s contain 576 frames / 57.6 s at 10 fps; sampled frames show the drill in the gripper during transport and live dashboard lidar |
| D002 current source-XML transport | PASS | `DONE` at 56.60 s after integrating its red cylinder material |
| D003 current moving Arena box transport | PASS | `DONE` at 57.62 s after attaching the scaled source box mesh |
| D006 CUDA visible-window startup | PASS startup | reached `APPROACH_RAW_BIN`; intentionally terminated with `--max-seconds 2` (exit code 1 expected) |
| D006 current source assets on CUDA visible window | PASS startup | loaded the lathe/bin/tube scene, reached `APPROACH_RAW_BIN`; intentional 2 s simulation timeout exits 1 |
| Unit/interface tests | PASS | 19 tests (rerun after repository cleanup) |
| Full autonomous D006 on CUDA | NOT RUN | complete physical run validated on CPU; CUDA only exercised for startup, reset, step and camera |

Scene test script: `python tests/smoke_designs.py --design-id D006 --device cuda --enable_cameras`. Full-physics checks can write telemetry under `outputs/design_smoke/`, which is ignored by Git. Older validation JSONL files were removed during repository cleanup; rerun a scenario to generate a new log and check for `scenario_state=SUCCESS` and `vla.success=true`.

To save a camera inspection frame for any adapted scenario, run `python tests/smoke_designs.py --design-id D004 --device cpu --enable_cameras --screenshot-dir outputs/ref_assets/screenshots`. The image is written as `D004_front.png` in that directory.

## D006 直接接近抓取（2026-10-25）

D006 现在保持初始收臂姿态走近原料区，到位后直接伸向物料侧面约 5 cm 的预抓取点，再接近物料并夹紧。取消启动时单独抬臂，以及抓取前先升至 1.16 m、再下降的两个高位路径点。伸手时同步调整到 Dex1 竖直圆柱的夹持方向；抓稳后的抬料、撤退与搬运继续保留。

```bash
python sim_main.py --legacy-design-id D006 --sensor-dashboard --device cpu
```

本次修改限于 D006。D002–D005 保留原有接近姿态与抓取路径。直接抓取的 CPU 动力学记录位于 `outputs/direct_grasp/d006_close_approach.jsonl`；启动至接近阶段指尖高度约 0.54–0.63 m，伸手阶段最高约 0.89 m，随后实际双指接触验证通过并创建抓取约束。

完整默认上料流程实测：`SUCCESS`，工件已释放并在机床工位稳定，退出码 0；最终摘要见 `outputs/direct_grasp/validation.json`。此次未重新录制相机视频，也未重新验收 `--full-cycle` 的第二次抓取。
