# 自适应航线实验（独立文件夹）

该目录是一次性的原型实验，不修改主项目动态飞控/工作台代码，不访问实时 8111 或 vJoy。完整结论、数据来源和不确定性见 [REPORT.md](REPORT.md)。

**最新需求核对稿：** [REQUIREMENTS.md](REQUIREMENTS.md)，将规划、UI、研究思路和待确认口径分开。历史试验的速度限制不代表最新要求。
**用户指定流程原型：** [USER_ROUTE_PROTOTYPE.md](USER_ROUTE_PROTOTYPE.md)，记录起点/轰炸/返场扫描、射线递归与导航线重写结果及阻塞点；不替换现有飞控。

**最新自适应全流程试验：** [out/adaptive_3d.html](out/adaptive_3d.html) · [汇总](out/adaptive_suite/summary.json)。共 28 个离线无武器导航用例（含 2 个旧版对照），不是投弹验证。当前测试方法和边界见需求稿第六节。运行 `python run_adaptive_suite.py --collect-only` 汇总已有结果，然后 `python build_suite_viewer.py` 重建报告。标准配置用 `python run_adaptive_suite.py --force`；替代配置用 `python run_adaptive_suite.py --alt --seed 2 --select vietnam_valley,sinai_high_mixed,afghan_mountain,tunisia_plains,denmark --force`；重规划用 `python run_adaptive_suite.py --select denmark --replan --seed 3`。命令在本实验目录执行。

## 直接看

双击或浏览器打开 **[out/route_viewer_3d.html](out/route_viewer_3d.html)**。它是自包含的 3D 视图，可下拉切换 **19 个实验**：最上方 5 个是真实飞行纪录的**新规划 + 新模拟**，其余 14 个是 5 个地形场景的种子实验（5 场景空中种子1、4 个地面种子1、5 场景空中种子2）；拖动旋转/滚轮缩放。

读图：青色 = 程序规划路线；橙色 = JS 飞行模型实际模拟轨迹；彩色网格 = 真实地形高度；蓝色粗线 = 机场跑道；红色/橙色菱形 = 当前/其他候选目标。左侧显示同用例的计划 vs 模拟误差、油门、最小巡航 AGL、阶段和来源。

也可以直接看截图 [out/viewer_screenshot.png](out/viewer_screenshot.png) 或报告 [REPORT.md](REPORT.md)。

从真实飞行日志中提取并重放轰炸任务的专项结果见 [RECORDED_MISSIONS.md](RECORDED_MISSIONS.md)：覆盖 `dynamic-*.csv` 中 8 个实际发弹架次（Afghan/Vietnam/Denmark），包含旧纪录值、新规划处置和 5 个可行架次的新模拟结果。

不同海拔/下滑角/下滑道速度的 180 次参数包线模拟见 [GLIDE_ENVELOPE.md](GLIDE_ENVELOPE.md) 和 `out/glide_matrix/envelope.png`。**后续追加测试已更正第一轮控制器限制**：按用户反馈采用全襟翼、油门关掉、允许更大低头和提前拉平后，6 机场 × 220–300 km/h 的 **10° 下滑 30/30 全部在跑道内停稳**， Afghan 约 1969/2220 m 也全部停稳；追加结果在 `out/glide_retest_idle/results.json`，详见 GLIDE_ENVELOPE.md 的“追加测试”一节。

20° 下滑的通用速度/油门公式（全襟翼、起落架放下、油门不限制，海拔 0–2500 m）见 [GLIDE20_FORMULA.md](GLIDE20_FORMULA.md)：JS 模型稳态解要求 IAS 约 ≥403 km/h，推荐 20% 油门余量公式 `V_ias ≈ 436.5 − 2.41·(h/1000) km/h`；速度验证结果在 `out/glide20_formula_u02/results.json`，其中 20° 几何航迹在当前 PathPilot/JS 模型里仍未飞准，报告已明确标出这部分未验证。

以 **10°为标准下滑道、接地点从跑道入口后300 m起可外移搜索** 重新规划的阿富汗记录任务（3条）见 [AFGHAN10_ROUTES.md](AFGHAN10_ROUTES.md) 和 `out/afghan10/`；已加入 [route_viewer_3d.html](out/route_viewer_3d.html) 最上方3项（仅规划，当前JS联仿未通过，卡片已明确标注）。`run_afghan10.py` 可重算；`lab/planner.py` 现已支持 `touchdown_offset_options` 接地点候选搜索。

**飞机视角全流程回放**：[flight_playback.html](out/flight_playback.html)（`build_playback.py` + `playback_template.html`，说明见 [FLIGHT_PLAYBACK.md](FLIGHT_PLAYBACK.md)）。含 **22 项**：19个完整停稳联仿架次（5记录+14实验）+3个阿富汗10°诊断回放（即使规划警告/联仿中途失败也渲染到终止时刻）。HUD显示IAS/高度/AGL/油门/起落架/襟翼/投弹状态，支持进度条拖动、快捷阶段跳转、0.5×–64×快放、舱外追踪与舱内第一视角、设计/模拟航迹叠加，实时显示地形网格、轰炸目标和机场跑道。

2026-12-24 修正并重建（最终版）：舱外模型改用原 `simulator/airframe.js` 的 IL-28 详细分面模型（`lab/airframe_il28.json`，372 面）并修正舱内/模型滚转符号；地面起飞沿跑道航向笔直爬升到 **跑道尽头 RWY-END 导航点（+300 m AGL）**，到点才接回从跑道尽头开始规划的航线（不会越过航点后再兜回）；横向改为横偏+横偏速率 PD 阻尼，不再左右持续震荡；`PathPilot` 下滑道反馈改用当前进度高度（五边平均高度误差约0.45m），并修复切回航线时忘记切换着陆跑道导致滑出中线的问题；高度LP加入二阶差分平滑，默认高净空450→250m、地形窗口1600→1000m。5个记录回放+14个地形实验全部用最终代码重跑并停稳（`out/recorded`、`out/sims`、`out/flight_playback.html` 已更新）。

机场在回放里“埋在地下”已查明是**粗显示网格误差**：原始地形在阿富汗跑道中心约1968 m vs 标高1969 m 正常；旧33×33网格插值出2139–2220 m盖住机场。回放网格现为65×65并在跑道周围把高于标高的地形平滑削平到跑道标高；`playback_afghan_start.png` 可见机场与飞机在地面。

最终补充（海面/地形细节/贴图）：`lab/terrain.py` 现在按 `tools/compass/terrain/catalog.json` 的 `water_level` 把海底裁到水面（`at/window` 用 surface，`raw_at` 才保留水深），sim/规划/AGL 全部走 surface；回放全局网格65×65，阿富汗诊断架次在失败点周围±9km另有65×65细地形patch，水面蓝色。仓库只有16位高程图，没有原始地图颜色/卫星贴图，因此不能直接贴原图，只能按高度着色（如提供贴图与bounds可以叠加）。回放器现22项（19正常+3阿富汗诊断到失败点）。

地形代价A*：`lab/terrain_astar.py` 在4096m网格上按“距离×(1+4·归一化高程²)”做A*找谷地，Chaikin平滑后用于阿富汗dep→bomb-entry；阿富汗设置速度上限600km/h、轰炸准备直线段5→8km、按炸弹航线地形惩罚选谷地攻击航向。阿富汗空中起点实验已改为A*路线（115.2km、0警告、停稳、最大IAS约622）；地面阿富汗记录任务仍失败，诊断回放保留。

## 重新运行

工作目录为项目根 `D:\program development\WTDriveAssistant`：

```powershell
# 1) 重新生成场景夹具（真实地形 + 实测/合成机场目标；约 1 分钟）
python -X utf8 experiments/adaptive_route_lab_20261223/build_scenarios.py

# 2) 跑实验（14 次完整 JS 飞行联仿约 1.5 分钟；结果写入 out/plans、out/sims）
python -X utf8 experiments/adaptive_route_lab_20261223/run_experiments.py --all --force

# 只跑某组
python -X utf8 experiments/adaptive_route_lab_20261223/run_experiments.py --air-s1
python -X utf8 experiments/adaptive_route_lab_20261223/run_experiments.py --ground-s1
python -X utf8 experiments/adaptive_route_lab_20261223/run_experiments.py --air-s2

# 3) 重新生成 3D HTML（读取 out/plans、out/sims）
python -X utf8 experiments/adaptive_route_lab_20261223/build_viewer.py

# 4) 快速规划/Dubins/API 测试
python -X utf8 -m unittest experiments.adaptive_route_lab_20261223.test_lab -v
```

依赖：项目已有 `numpy`、`scipy`、`Pillow`、`node`；JS 物理用项目自身的 `simulator/dynamic_bridge.js`，不需要安装新包。

## 目录

| 路径 | 说明 |
|---|---|
| `lab/dubins.py` | Dubins CSC 曲线（LSL/RSR/LSR/RSL），带样本弧长/曲率 |
| `lab/terrain.py` | 真实地形网格快速查询（与 `TerrainGrid` 同方向/比例） |
| `lab/planner.py` | 最近可行目标、起飞/空中起点规划、地形/高度、能量/油门、重规划/编辑 |
| `lab/path_pilot.py` | 用作项目 Autopilot 子类的路径跟随器（前馈坡度 + 侧偏修正 + 高度预瞄/速度闭环 + 五边拉平/刹车） |
| `lab/sim_harness.py` | JS 飞行模型桥 + 简化油门/襟翼/起落架/地面接触 |
| `lab/metrics.py` | 规划 vs 模拟误差、巡航 AGL、油门等指标 |
| `build_scenarios.py` | 从真实地形、`world.json`、`runway-heights.json` 及合成测试夹具生成 `data/scenarios.json` |
| `run_experiments.py` | 批量规划 + 联仿入口 |
| `build_viewer.py` / `viewer_template.html` | 生成离线 Canvas 2D 3D 视图 |
| `test_lab.py` | 6 项规划/Dubins/API 测试 |
| `out/plans` / `out/sims` | 每次实验的完整计划/模拟 JSON |
| `out/experiment_runs.json` | 14 次实验汇总指标 |
| `out/retarget_experiment.json` | 动态目标删除/人工指定重规划小实验 |
| `REPORT.md` | 设计、数据不确定性、结果、限制、待确认事项 |

## 代码里怎么用规划器

```python
from lab.planner import RoutePlanner, load_scenarios, scenario_config

sc = load_scenarios()['tunisia_plains']
p = RoutePlanner(sc, config=scenario_config('tunisia_plains', random_seed=3))
plan = p.plan_best(mode='ground')          # 地面或 'air'；自动选最近可行目标
print(plan['target']['name'], plan['path_length_m'], plan['energy_turns'], plan['warnings'])

# 从当前空中位姿重规划、增删目标
pose = dict(east=-25000, north=18000, altitude=1200, heading_deg=20, ias_kmh=420)
plan2 = p.plan(mode='air', active_targets=['TUNISIA-T1', 'TUNISIA-T2'],
               removed_targets=['TUNISIA-T1'], override_start=pose)

# 手工/API 调整（当前是 Python 层）
edited = p.plan_edit(plan, {'clearance_offset_m': 80.0})
target_changed = p.plan_edit(plan, {'target': 'TUNISIA-T2'})
```

## 必须知道的限制

- **哪些数据是真的**：地形网格全部是真实导出；Ladoga 的跑道端点和 4 个目标是真实快照；Tunisia/Sinai/Vietnam 的机场中心/海拔来自 `runway-heights.json` 实测，但朝向/长度是合成；这 3 图的目标是合成；Afghan 的机场/目标全部是真实地形上的合成测试夹具。详见报告第 2 节。**没有真实 Afghan 8111 机场/目标数据，不能把这些坐标当作真实世界坐标。**
- **仿真范围**：是 `simulator/flight.js` 离线联仿，无风、无真实武器/丢弹弹道、无地面效应，起落架/襟翼阻力用近似 `extraDrag`；不是实战结果。
- **尚未实现**：实时 8111 在线重规划（只做了 API/规划层重规划验证）、GUI 拖拽/HTTP 服务、自动从实飞学习气动/推力误差。14 次完整联仿都是静态计划＋随机种子切换；动态目标改选见 `test_lab.py` 和 `out/retarget_experiment.json`。
- **速度与全油门**：为让计划/模拟贴合和保证转弯跟踪，部分小地图/山地把巡航上限压到 680–800 km/h；因此按模拟“航线阶段油门≥85%”统计没有在所有场景占多数（仅约 13–63%）。提升到 900 km/h 可让 Ladoga 计划层接近 100% 高油门，但转弯跟踪变差且小地图会越界。这个问题需要你确认优先级。详见报告第 5、8 节。
