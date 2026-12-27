# dynamic_flight 后台（非前台）操控测试报告

日期：2026-12-24（Asia/Shanghai）
结论：**不能保持真正操控。** 测试副本可以脱离前台判定继续运行、读取遥测并持续向 vJoy 写指令，但 War Thunder 不在前台时不响应新的 vJoy 输入。飞机只会沿失焦前最后的操纵量继续惯性运动，飞控发出的新修正不生效。

## 测试副本

- `dynamic_flight_bg.py` 是从 `src/flight_v2/dynamic_flight.py` 原样复制后只改实验副作用的副本；生产文件与 `runtime.py` 的 SHA256 测试前后不变。
- 副本改动：
  - `runtime.client_area` 在实验进程内改为 `war_thunder_area()`：枚举 `DagorWClass` 窗口，不再要求它是 `GetForegroundWindow()`。
  - `game_in_foreground()` 仅用于控制浮层：游戏不在前台时隐藏浮层，继续跑 `runtime.App.tick` 的遥测/vJoy 循环。
  - 游戏在后台时忽略 F9 鼠标模式切换，且 `mouse_capture_enabled()` 要求前台，避免抢鼠标。
  - 用原 `src.flight_v2.__main__.main` 启动，仅在实验进程内把 `DynamicApp` 指向副本。
- 自动接管使用现有 `--start-now`，未改生产代码。

## 现场一：游戏在后台时从跑道启动（失败）

- 20:49:03 启动副本，游戏窗口在 DSH 后面（`game_in_foreground=False`），遥测与地图有效。
- 20:49:04 日志“已接管”，副本持续发送启动发动机/襟翼/油门指令人 vJoy，并写入 860 行日志。
- 到 20:49:49 副本报“启动超时，请检查发动机和襟翼”。期间 8111 实际状态始终：IAS 1、H 69 m、RPM 0、throttle 0%、flaps 0%。任务时钟正常前进，说明不是游戏暂停，而是 vJoy 新输入未生效。
- 证据：`out/live-20261224-204903.csv`、`out/live-fg-bg-stdout.log` 第一轮日志（已被第二轮覆盖，复现时可重跑）。

## 现场二：前台起飞后切走（对照 A/B）

前台阶段（20:50:48–20:51:47）一切正常：
- 20:50:48.229 游戏成为前台；监视器看到 `game_fg=True`，浮层恢复。
- 20:50:49 接管；RPM 0→11190，襟翼 0→33，20:50:57 油门 23→95；20:51:40左右离地，H 69→119 m、AGL 52 m，起落架从 100 收上中（82%），状态正常。

20:51:47.108 切回 DSH，游戏进入后台（`game_fg=False`）：
- 副本日志 20:51:46/47“后台测试：游戏不在前台，隐藏浮层；遥测与 vJoy 输出保持运行”，进程保持运行，日志 CSV 持续增长到 4299 行。
- 后台期间副本内部状态机继续运行：`爬升` → 20:51:57 `前往目标`，并记录“已发送开舱指令（推定）”“最近轰炸目标 2.3 km”。
- 后台期间副本写出的指令（`out/live-fg-bg-20261224-205048.csv`）：
  - 起飞后目标在左前方约 67°，航向误差迅速增大，副本 `heading_error_deg` 达 133–158°，`bank_cmd_deg=50°`，`roll_sent=1.0`（满偏转输出）。
  - 同时阶段为 `前往目标`，按逻辑持续发送收襟翼/开舱/转场等新指令。
- 但 8111 实际飞机遥测（`out/telemetry-fg-bg.csv`）：
  - `aileron_pct` 始终 `0.0`（副翼舵面没有动），`roll` 仅约 0.0–0.8°，`heading` 约 360°→356°，没有执行 50° 坡度转弯；引擎 `RPM` 固定 11190，`throttle` 95% 未变，`flaps` 一直 33%。
  - 飞机仍沿失焦前姿态向上爬：H 119→1416 m，IAS 260→262 km/h，AGL 52→1381 m，gear 从 82% 机械走完到 0%。这是失焦前油门/升降舵/惯性的延续，并非新指令起效。
- 因此，后台期间能“保持程序运行和输出”，**不能保持对飞机的实际操控**；至少在当前 vJoy + War Thunder 输入路径下，游戏失焦会忽略新的 vJoy 轴/按键。

## 清理

- 测试结束已终止实验进程并调用 `VJoyDevice(1).reset()` 将 vJoy 置中。
- 生产 `src/flight_v2/dynamic_flight.py` 与 `runtime.py` 均未改动（哈希与测试前一致）。

## 复现

前台→后台对照（先确保游戏在试飞跑道停稳）：
```powershell
python -X utf8 -u experiments\background_dynamic_20261224\watch_launch.py
# 点击游戏窗口等它自动起飞，再切走；另一个终端可同时记录：
python -X utf8 -u experiments\background_dynamic_20261224\monitor_telemetry.py 300
```
直接后台启动失败对照：
```powershell
python -X utf8 -u -m experiments.background_dynamic_20261224.dynamic_flight_bg --start-now --log experiments\background_dynamic_20261224\out\live-bg.csv
```
