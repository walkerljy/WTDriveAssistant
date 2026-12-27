# 战雷单机试飞航线工作台

下文启动脚本已移至 [archive/launchers](../../../archive/launchers/)，命令行方式仍从项目根目录执行。

启动「启动航线工作台.cmd」，或在项目目录运行 `python -m src.flight_v2.planner_server --open`。本地地址为 http://127.0.0.1:8765/ 。依赖 requests、Pillow、NumPy，游戏地图识别使用已有的 Windows 指南针模块。首次进入试飞、地图与姿态有效后启动。若自动识别失败，可传 `--level air_ladoga` 指定本地高程名称。换地图或飞机后可重启服务（见下方页头按钮），原参数（`--level`、`--offline`、端口）会保留，但不会重新打开浏览器；重启后的日志追加到 `flight_records/planner/server.log`。断开游戏可用 `--offline` 编辑上次缓存。

## 规划和执行

1. 左栏选择起飞节点及跑道方向。第一个编号圆点表示起飞段末端，蓝色线表示跑道。选择「＋ 航点」后点地图放置，也可直接点红色菱形。新点插在所选点后、进近点之前。拖动可更改位置，箭头可调整顺序。点击航段警告定位，沿底部剖面移动鼠标查看地表净空。
2. 每个节点的模式控制飞往这个节点的航段。随机偏移以种子和序号固定，修改种子重抽。水平偏移垂直于航段，垂直偏移沿高度，端点均为零。固定海拔和贴地模式从上一段高度渐变接入，过短时可能无法完全到达设定值。油门值表示游戏百分比，表速单位 km/h。起飞、航点和轰炸点默认固定 96% 油门，进近和降落默认固定表速。地面滑跑沿用起飞段固定油门，表速模式下滑跑使用 96% 油门，拉平收油和接地刹车优先于航段功率。
3. 点击「发布航线」。运行「启动航线飞控.cmd」或 `python -m src.flight_v2.autopilot --route`。对正已选蓝方跑道，在游戏前台按 F8。F9 / Esc 解除，F10 退出。不要同时启动 Combined 或五边程序。普通五边入口不使用网页路线。航线启动脚本把本次执行日志保存到 flight_records/route-*.csv。
4. 飞控每约 0.4 秒检查新版本。当前及已飞过的点、起飞机场和方向、种子、弹舱键锁定。开始进近后到达机场、方向、进近距离和下滑角也锁定。修改被拒时飞控沿用原版本，查看 /api/status 的 flight.note 及 flight.revision。切换窗口会退出接管，飞行中更新推荐由本机 Agent 通过 API 操作。页面有未发布草稿时不会被其他客户端写入覆盖。
5. IL-28 初始弹舱须关闭，C1-11 仅绑定开关弹舱、C1-3 绑定发动机、C1-1 绑定分批投弹。进入第一个轰炸航段时发送一次开舱指令，至少等待 2 秒。坐标表示游戏目标位置，按 HUD 预测落点距目标 40 m 以内触发该点的分批投弹设置。后续航段不再切换舱门，弹尽由游戏关舱。P-47 使用外挂。越过目标 110 m 后跳过。没有从本次 8111 响应中确认弹舱状态或投放结果。中断后请手动核对初始舱门。设 bayButton=0 时需手动开舱并确认。

## 本地 API

只监听 127.0.0.1。写入使用 application/json。浏览器请求限定本地同源。接口不提供接管或直接发送 vJoy 按键的能力。

| 方法 | 路径 | 内容 |
| --- | --- | --- |
| GET | /api/world | level、model、地图边界 bounds、跑道 strips、轰炸点 targets、高程范围 range 和缓存标记 |
| GET | /map.jpg 与 /relief.png | 原图及对应的彩色高程层 |

将含有 `plan` 的 JSON 保存为 `flight_records/planner/draft.json`，打开 `/?draft` 可预览同地图、同机型的草案。只有点击发布才会更新活动航线。
| GET | /api/plan | 轻量的 revision 和 plan，可直接改后回传 |
| POST | /api/check | 传 {"plan": ...} 预览计算结果，不写入 |
| GET | /api/route | 已发布计划，含航迹、距离、预计时间、耗油和风险 |
| PUT 或 POST | /api/route | 传 {"revision": 当前版本, "plan": 完整计划}。成功返回新版本及计算结果，版本过期返回 409，无效参数返回 400 |
| GET | /api/status | 网页版本、实时 player 和当前运行的 flight，index 从零开始 |
| POST | /api/confirm | 手动开舱后传 {"revision": 当前版本, "index": 当前节点序号}，仅等待确认时受理 |
| POST | /api/restart | 传 `{}`。先返回确认，再重启本地服务并重新抓取地图、飞机和地形；原进程退出后以原参数在后台启动新进程 |
| POST | /api/shutdown | 传 `{}`。先返回确认，再关闭本地服务；之后需重新运行启动脚本 |

页头的「重启服务」「关闭服务」分别调用上述两个接口。重启会丢弃页面上未发布的修改，若航线飞控正在运行，API 会短暂中断；关闭会终止服务并中断飞控的状态同步。两个操作都会先弹出确认框。

### Agent 示例

以下 Python 示例先读后改，只在检查没有警告时发布。执行期间会影响后续航段。

```python
import requests
api = "http://127.0.0.1:8765/api/"
doc = requests.get(api+"plan", timeout=3).json()
status = requests.get(api+"status", timeout=3).json()
first = (status["flight"] or {"index":0})["index"] + 1
point = next(p for p in doc["plan"]["points"][first:] if p["kind"]=="waypoint")
point.update(mode="agl", height=380, lateral=30, vertical=10, spacing=1000, power="throttle", value=96)
r = requests.post(api+"check", json=doc, timeout=5)
r.raise_for_status()
print(r.json()["issues"])
if not r.json()["issues"]:
    r = requests.put(api+"route", json=doc, timeout=5)
    r.raise_for_status()
    print(r.json()["revision"])
```

### 航迹与油门

- 航点或轰炸点的 `spacing` 控制飞向该点时的随机间距，范围 100–50000 m，缺省 1000 m。沿原航段每隔这段距离独立抽取一次横向和垂直偏移，以三次曲线平滑连接。末端不足半个间距时省略最后一个随机点，短航段在中点抽一次。两端偏移回零。间距过短时飞机可能跟不上曲线。
- 起飞及途中航段的固定油门是巡航目标。飞控从转弯和进近往前推算收油距离，速度接近限制时提前收油，解除限制后恢复设定。固定表速模式仍按用户表速控制。IL-28 在高于跑道 100 m 的途中航段按表速将最大坡度从 32° 提高到 52°。进近和 P-47 仍以 32° 为上限。接地进入刹车后逐档收襟翼。
- `segments[].exitLimit` 是预估转弯或衔接限速（km/h），`brakeLead` 是在节点前为转弯预留的距离（m）。减速估算暂按 0.78 m/s²，实际速度受高度、载荷、推力等影响。

### 投放与降落偏移

- 每个 bomb 节点可设整数 `multiplier`。默认 1 表示按一次 C1-1，2 表示快速按两次。每次按住约 100 ms，释放后至少间隔 60 ms。第二次若在 0.5 秒内未能触发则取消。实际每批数量取决于游戏设置，日志中的 drop_commands 只统计发出的按键次数。
- land 节点的 `lateral` 是左右随机幅度（0–12 m），`longitudinal` 是前后随机幅度（0–180 m）。新航线默认分别为 4 m 和 80 m，设为 0 关闭相应偏移。以进场方向为准，同一随机种子固定偏移，修改 seed 可重新抽取。进近后锁定该落点。
- 预览与发布响应中的 `landing.left` 为向左的偏移米数，负值表示向右。`landing.touchdown` 是相对入口的下滑线参考距离，实际触地点还会受拉平与速度影响。刹车阶段重新对准中线。

### 数据约定

- points 由 takeoff、零至多个 waypoint/bomb、approach、land 组成。途中点 x/y 在 0 到 1 之间，左上角为原点。起飞、进近和降落位置由 departure、arrival 跑道下标与 reverse、reverseArrival 自动计算。angle 是下滑角度数，approachDistance 是跑道入口前距离，单位米。接地参考点以入口后 280 m 为中心。
- mode 为 direct、msl 或 agl。height、lateral、vertical 单位米，后两项取非负上限。power 为 throttle 或 speed，value 对应油门百分比或表速。seed 为整数。fuel 为可用燃油 kg，burn 为假设满油门耗油率 kg/s，reserve 为预留百分比，clearance 为净空警戒米数。
- segments[].path 为 [东坐标 m, 北坐标 m, 计划海拔 m, 地表高程 m 或 null, 累计距离 m]。issues[].block 为 true 时禁止接管或更新。计划以本地网格机场中心高度为基准，同场实际起降会使用停机时机体海拔。其他机场的网格误差仍可能影响着陆。
- 检查约每 30 m 取样，按机型及当前气动模型估算转弯和推力余量。耗油、速度和到达时间为近似值，历史记录不能校准真实耗油率。实际转弯会切角。未覆盖风、动态障碍物、树木、建筑、载荷变化和复飞。不要把通过检查当成无风险保证。
