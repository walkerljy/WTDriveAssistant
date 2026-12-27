"""在线记录任务入口。

重要：实机入口不再读取 experiments 下的离线 JSON，不再把任何地图归一到
阿富汗固定坐标，也不再使用P→A开环动作表。每一轮均从当前8111遥测、
map_obj.json、map_info和实时地形网格在线选择目标/跑道并重建任务。

该模块复用生产 DynamicPilot/DynamicApp 的在线规划、起飞、目标刷新、返航、
进近、F9鼠标指挥、Esc释放、日志和重生循环。离线记录任务仍是测试夹具，
不是实机运行时输入。
"""
from .dynamic_flight import DynamicApp, DynamicPilot, DynamicOptions
from .console import log


class RecordedMissionOptions(DynamicOptions):
    """在线记录任务的默认选项；数值与上一代动态飞控一致，坐标全部实时获取。"""


class RecordedMissionPilot(DynamicPilot):
    """通用在线任务Pilot；每轮状态从实时地图和当前飞机状态重新规划。"""

    def begin_ground(self, joystick):
        super().begin_ground(joystick)
        self.note = '在线记录任务：从当前友方跑道起点重新规划'
        log(self.note)

    def begin_airborne(self, joystick, sample=None):
        ok = super().begin_airborne(joystick, sample)
        if ok:
            log('在线记录任务：空中状态已按当前地图/目标/机场重新规划')
        return ok

    def _announce(self):
        # 保留旧动态日志，但明确这是在线重算，不是离线记录点回放。
        log('在线记录任务：' + self.note)


class RecordedMissionApp(DynamicApp):
    """和启动动态飞控平行的入口，控制核心完全走实时动态规划器。"""
    quick_controller = RecordedMissionPilot

    def __init__(self, args, profiles):
        super().__init__(args, profiles)
        self.control.options = getattr(args, 'recorded_options', None) or DynamicOptions()

    def mode_status(self):
        c = self.control
        if not c.engaged:
            if c.awaiting_respawn:
                return '  · 在线记录任务：等待机场起点重生'
            return '  · 在线记录任务：地面停稳对正或空中按F8'
        if c.manual_mouse:
            return '  · 在线记录任务→鼠标指挥（vJoy保持、油门手动）'
        parts = [str(c.phase)]
        if c.bomb_target is not None and c.previous is not None:
            parts.append(f'目标{c.bomb_target.distance/1000:.1f}km')
        if c.arrival is not None and c.phase in ('返航', '程序转弯', '五边', '拉平', '复飞'):
            parts.append(f'跑道{c.arrival.strip_index + 1}{"反" if c.arrival.reverse else "正"}')
        if c.note:
            parts.append(c.note)
        return '  · 在线记录任务 ' + ' '.join(parts)


RecordedOptions = DynamicOptions


if __name__ == '__main__':
    from .__main__ import main
    raise SystemExit(main(combined=True, circuit=True, recorded=True))
