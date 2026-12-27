# IL-28 阿富汗全流程航路：模块化重建实验

> **命名更新**：自返航设计起采用 [NOMENCLATURE.md](NOMENCLATURE.md)。旧报告的A/B/C不变；返航提案中的D自新命名起为轰炸终点，返航高交接/减速点改叫F；原Q改叫G。历史文档保留旧名，新代码输出用新名。

本目录是固定阿富汗场景的离线实验归档。在线试飞入口见 [在线飞控说明](../../src/flight_v2/RECORDED_FLIGHT.md)：在线版复用本实验的绷紧绳求解器，但水平航段、进近与游戏内投放按实时数据处理，不直接复用本目录的固定任务。离线报告里的“无武器”只描述本目录的联仿。

## 基础目标

在 IL-28、阿富汗的离线 JS 飞行模型里，只围绕 [MISSION.md](MISSION.md) 定义的真实记录任务，完成一条无武器全流程航线：

> `AFGHAN-REC-DEP` 345.3° 起飞 → 飞向记录目标 `RECORDED-T1` → 返航 → 同一机场反向 165.3° 在跑道内停稳。

要求流程实际走完、保持必要的安全与阶段限速余量，并把同一份计划与模拟轨迹的偏差控制在明确范围内。无武器版本不执行投放，也不把“飞过任务点”算作实弹命中已验证。

## 九个流程

五块主体之间各有一次状态衔接，共九个流程：

```text
① 起飞 → ② 离场衔接 → ③ 赶路 → ④ 投弹进入衔接 → ⑤ 投弹
       → ⑥ 脱离返场衔接 → ⑦ 返航 → ⑧ 进近衔接 → ⑨ 降落
```

先逐块确定输入、输出、职责和硬条件，再讨论实现。模块拆开是为了独立验证和定位问题，不代表每一块各自贪心求最优。地形、能量与性能、轨迹跟踪、验收指标是贯穿各模块的基础能力。

## 目录

- [01_TAKEOFF.md](01_TAKEOFF.md)：起飞模块的用户方案、建议边界、控制含义和待定项。
- [MISSION.md](MISSION.md)：唯一有效任务、数据口径、明确剔除的旧路线与当前模块状态。
- [DEPARTURE_DIRECTION_PROBE.md](DEPARTURE_DIRECTION_PROBE.md)：不设边界惩罚的离场方向束搜索；比较西北山口与东北／东侧山墙的可行性、绕行代价。
- [CONE_ROUTE_CANDIDATE_V0.md](CONE_ROUTE_CANDIDATE_V0.md)：第一套双锥前半程候选路线；A、B锥覆盖证书、A→B拱形几何与低维能量筛查，明确未做JS验证的部分。
- [CONE_ROUTE_SIM_RESULT.md](CONE_ROUTE_SIM_RESULT.md)：**真实JS连续联仿结果**：地面→P→A→M→B→目标区，含实测偏差、最低AGL、失败修正与 [3D演示](out/cone_route_test/cone_route_3d.html)。
- [BOMB_RUN_AND_AUTO_AB.md](BOMB_RUN_AND_AUTO_AB.md)：先按地形规则独立生成005°轰炸平飞段，再由程序从可达状态自动筛A、B；近时间候选按拱顶余量和锥面余量稳健择优。新方案尚未JS联验。
- [out/auto_route_plan/auto_route_3d.html](out/auto_route_plan/auto_route_3d.html)：**新自动方案的3D规划演示**（尚未JS复飞），含预定005°轰炸平飞段、自动A/B、拱顶及预测时间轴。
- [TAUT_AUTO_PLAN_RESULT.md](TAUT_AUTO_PLAN_RESULT.md)：**全自动前半程规划原型**：自动遍历可达A、逐点解受限绷紧绳LP、能量筛查与稳健选择；含与双锥高拱的对比图、自动选中结果和未闭合项（水平末向、JS联仿）。
- [AUTO_PROGRAM_RUN_RESULT.md](AUTO_PROGRAM_RUN_RESULT.md)：**全程序真实JS联仿验证**：自动A在线重规划、绷紧绳、自动油门800/600与R2km弧。A→B跟得好且自动油门工作；R2km实际变约6km、末段偏西约310m，不判按计划通过。
- [PREROLL_SIM_RESULT.md](PREROLL_SIM_RESULT.md)：**提前压坡度／提前反向改出真实JS试验**。提前滚到近63°能更早到入口但会过冲；最佳实用折中提前650m入弯+剩6°提前改出，最高约50.8°，距目标约5.6m、IAS594，但不是65°或实际2km半径。
- [LOCAL_TURN_MATRIX_RESULT.md](LOCAL_TURN_MATRIX_RESULT.md)：**无地形局部验证：12个30°间隔目标航向的180°半圆**。12组真实JS均约38.1s捕获，稳态R≈2.0km；是同一条旋转对称控制律（指令79°、剩约11.2°时自然回舵），不是按方位分别调参。含标定拟合、速度/高度代价与“整程≠理想圆”的边界。
- [ALTITUDE_TURN_VALIDATION.md](ALTITUDE_TURN_VALIDATION.md)：**半圆经验式随海拔的适用性**。真实JS标定500–6000m九档；500–约4600m用含H的坡度/提前角二次式可保持R≈2km±2%；5000m起半径退化，6000m约2.26km。包含每档实测表、拟合式、速度/高度代价和最高可用范围。
- [RETURN_D_GEOMETRY_PROPOSAL.md](RETURN_D_GEOMETRY_PROPOSAL.md)：**返航几何提案**。记录数据下最近返航场为同一起降场反向165.3°；轰炸终点左转R2半圆朝机场回头，切线外15km可定义D交接点。含D候选坐标、左右转地形初查（右转穿山、左转余量大）、直线下降不安全和未闭合项。
- [RETURN_PLAN_V2.md](RETURN_PLAN_V2.md)：E→F首次自动LP（F沿E→G线取距G19km、8°可达面），几何可行；点质量自动油门目标800检查峰值808、到F仅600，不通过。全流程仍未完成。
- [TAKEOFF_RECORDED_F1800_H200.md](TAKEOFF_RECORDED_F1800_H200.md)：**当前采用版**：记录起飞机场 `AFGHAN-REC-DEP`，P往回移到末端前向1800 m、跑道标高以上200 m，离线联仿与位置扫描。
- [TAKEOFF_RECORDED_RESULT.md](TAKEOFF_RECORDED_RESULT.md)：上一版记录机场F3000/H300，已被回移修订取代，保留对照。
- [TAKEOFF_RESULT.md](TAKEOFF_RESULT.md)：已归档的 `AFGHAN-SYN-LOW` 合成机场方法验证，不是当前任务交付。
- [takeoff_lab.py](takeoff_lab.py)：独立的离线起飞联仿入口，只连接现有 JS 飞行模型，不连接游戏/vJoy。
- [out/recorded_takeoff/takeoff_3d.html](out/recorded_takeoff/takeoff_3d.html)：**当前任务机场**的起飞模块独立交互式 3D 视图（自包含 HTML，可旋转、缩放、拖动时间轴和播放）。
- [out/takeoff_3d.html](out/takeoff_3d.html)：旧合成机场的方法验证 3D，已归档，不用于当前任务。

旧的自适应航线实验仍在 `experiments/adaptive_route_lab_20261223/`。本目录只读取其中的地形、场景夹具和模型入口，不复用旧结论作为新方案已通过的证据。
