import argparse
import csv
import json
import sys
import time
from contextlib import nullcontext
from pathlib import Path

from .console import log
from .control import parse_profiles
from .preferences import DEFAULT_HOTKEYS, DEFAULT_SETTINGS_PATH, load_preferences


def build_parser(combined):
    description = '《战争雷霆》飞控和指南针' if combined else '《战争雷霆》试飞飞控 V2'
    parser = argparse.ArgumentParser(description=f'{description}（启动时不接管）')
    parser.add_argument('--observe', action='store_true', help='只读遥测，不移动鼠标，也不打开 vJoy')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--quick-turn', action='store_true', default=True, help='自动匹配中国 IL-28 / P-47D-30（默认，允许全舵量）')
    mode.add_argument('--legacy', dest='quick_turn', action='store_false', help='使用原版 V2 飞控')
    parser.add_argument('--device', type=int, choices=range(1, 17), metavar='1–16', default=1,
                        help='vJoy 设备编号（默认 1）')
    parser.add_argument('--profiles', type=Path, help='指定机型配置 JSON，覆盖设置窗口保存的飞控参数')
    parser.add_argument('--roll-sign', type=int, choices=(-1, 1), default=-1, help='滚转遥测方向（默认 -1）')
    parser.add_argument('--enable-integral', action='store_true', help='允许使用机型配置中非零的积分系数（默认关闭）')
    envelope = parser.add_mutually_exclusive_group() if combined else parser
    envelope.add_argument('--unrestricted', action='store_true', help='试飞时跳过空速、构型、离地高度、姿态和迎角的接管限制')
    if combined:
        envelope.add_argument('--restricted', dest='unrestricted', action='store_false', help='恢复配置中的接管包线')
        parser.set_defaults(unrestricted=True)
        parser.add_argument('--horizontal-fov', type=float, default=108, help='与指南针共用的水平视场角（默认 108°）')
        parser.add_argument('--game-dir', type=Path, help='手动指定游戏安装目录以查找地图日志')
        parser.add_argument('--configure', action='store_true', help='打开快捷键和飞控参数设置窗口')
        parser.add_argument('--settings', type=Path, default=DEFAULT_SETTINGS_PATH, help='联合版设置文件')
    parser.add_argument('--log', type=Path, help='记录接管时的遥测和输出到新的 CSV 文件，不覆盖已有文件')
    return parser


def main(argv=None, *, combined=False, circuit=False, dynamic=False, recorded=False, modular=False):
    parser = build_parser(combined)
    if modular:
        parser.set_defaults(route=False, start_now=False)
        parser.description = '《战争雷霆》模块航线试飞（实时地图与地形，默认自动投放）'
        parser.add_argument('--no-auto-drop', action='store_true', help='仅验证航线，不自动开舱或投放')
    elif circuit:
        parser.add_argument('--start-now', action='store_true', help='游戏已在前台时，收到就绪遥测后立即接管一次')
        if not dynamic:
            parser.add_argument('--route', action='store_true', help='按网页已发布的航线飞行')
    if dynamic or modular:
        parser.add_argument('--altitude-mode', choices=('agl', 'msl'), default='agl',
                            help='动态航线巡航高度：agl=雷达/离地高度（默认），msl=海拔高度')
        from .dynamic_flight import DynamicOptions
        parser.add_argument('--cruise-altitude', type=float,
                            help='手动指定巡航高度（米），默认按航段高差自动分档')
        parser.add_argument('--cruise-throttle', type=float, default=96,
                            help='常规阶段的固定油门百分比（默认 96）')
        parser.add_argument('--speed-limit', type=float, default=600,
                            help='动态航线限速（IAS km/h，默认 600；0 关闭）')
        parser.add_argument('--approach-distance', type=float, default=5000,
                            help='动态航线最后进近长度（入口到跑道入口），米（默认 5000）')
        parser.add_argument('--drop-count', type=int, default=DynamicOptions.drop_count,
                            help='每次投放连续点击批量投弹键的次数（默认 2）')
        parser.add_argument('--bomb-run-distance', type=float, default=5000,
                            help='轰炸目标前直线平飞段长度，米（默认 5000）')
        parser.add_argument('--glide-angle', type=float, default=5,
                            help='动态航线下滑角，度（默认 5）')
        parser.add_argument('--bay-button', type=int, default=11,
                            help='IL-28 自动开舱的 C1 按钮编号（默认 11；0 不自动开舱）')
    if recorded:
        # 记录任务入口使用同一套在线规划参数；不接受离线实验的固定圈/固定航点。
        parser.add_argument('--altitude-mode', choices=('agl', 'msl'), default='agl')
        parser.add_argument('--cruise-altitude', type=float)
        parser.add_argument('--cruise-throttle', type=float, default=96)
        parser.add_argument('--speed-limit', type=float, default=600)
        parser.add_argument('--approach-distance', type=float, default=5000)
        parser.add_argument('--bomb-run-distance', type=float, default=5000)
        parser.add_argument('--drop-count', type=int, default=2)
        parser.add_argument('--glide-angle', type=float, default=5)
        parser.add_argument('--bay-button', type=int, default=11)
    args = parser.parse_args(argv)
    if recorded:
        from .dynamic_flight import DynamicOptions
        try:
            args.recorded_options = DynamicOptions(
                cruise_altitude=1500 if args.altitude_mode == 'msl' and args.cruise_altitude is None else args.cruise_altitude,
                altitude_mode=args.altitude_mode, cruise_throttle=args.cruise_throttle,
                speed_limit=args.speed_limit, approach_distance=args.approach_distance,
                bomb_run_distance=args.bomb_run_distance, drop_count=args.drop_count,
                glide_angle=args.glide_angle, bay_button=args.bay_button)
        except ValueError as error:
            parser.error(str(error))
        args.route = False
    if dynamic or modular:
        try:
            args.dynamic_options = DynamicOptions(
                cruise_altitude=1500 if args.altitude_mode == 'msl' and args.cruise_altitude is None else args.cruise_altitude,
                altitude_mode=args.altitude_mode,
                cruise_throttle=args.cruise_throttle, speed_limit=args.speed_limit,
                approach_distance=args.approach_distance, bomb_run_distance=args.bomb_run_distance,
                drop_count=args.drop_count, glide_angle=args.glide_angle,
                bay_button=args.bay_button,
            )
        except ValueError as error:
            parser.error(str(error))
        args.route = False   # dynamic mode ignores the static workbench route
    if combined and not 0 < args.horizontal_fov < 180:
        parser.error('--horizontal-fov 必须在 0 到 180 度之间')
    try:
        args.hotkeys, saved_profiles = load_preferences(args.settings) if combined else (DEFAULT_HOTKEYS.copy(), None)
        if args.profiles is not None or saved_profiles is None:
            profile_name = 'profiles_combined_snapshot.json' if combined else 'profiles.json'
            profile_path = args.profiles or Path(__file__).with_name(profile_name)
            raw_profiles = json.loads(profile_path.read_text(encoding='utf-8'))
        else:
            raw_profiles = saved_profiles
        profiles = parse_profiles(raw_profiles)
    except (OSError, ValueError, TypeError, KeyError, AttributeError) as error:
        parser.error(f'无法读取飞控设置：{error}')
    if sys.platform != 'win32':
        parser.error('图形入口需要 Windows')

    import ctypes

    ctypes.windll.user32.SetProcessDpiAwarenessContext(ctypes.c_void_p(-4))
    if combined and args.configure:
        from .settings_ui import open_settings

        open_settings(args.settings, args.hotkeys, raw_profiles)
        return 0

    if circuit:
        if not args.quick_turn or not args.unrestricted:
            parser.error('自动五边和动态航线需要快速转向和全包线模式')
        if modular:
            from .modular_flight import ModularApp as App
        elif recorded:
            from .recorded_mission_flight import RecordedMissionApp as App
        elif dynamic:
            from .dynamic_flight import DynamicApp as App
        elif args.route:
            from .route_flight import RouteApp as App
        else:
            from .autopilot import CircuitApp as App
    elif combined:
        from .combined_runtime import CombinedApp as App
    else:
        from .runtime import App

    keys = args.hotkeys
    if modular:
        drop = '自动投放已关闭' if args.no_auto_drop else '自动投放已开启（需要地形与有效预测落点）'
        log(f'模块航线：{drop}。{keys["engage"]} 接管，{keys["release"]} 鼠标指挥/恢复，'
            f'Esc 完全释放，{keys["quit"]} 退出。请在单人试飞验证，勿同时运行旧飞控。')
    elif recorded:
        log(f'记录任务（在线动态基线）：{keys["engage"]} 接管，{keys["release"]} 鼠标指挥/恢复，Esc完全退出。'
            '每轮按实时地图/遥测重算，不复用离线航点；未在游戏实飞验证。')
    elif dynamic:
        log(f'飞控 V2：{keys["engage"]} 接管，{keys["release"]} 切换鼠标指挥/恢复自动（vJoy 保持），'
            f'Esc 完全退出接管，{keys["quit"]} 关闭程序。请勿同时运行旧版飞控。')
    else:
        log(f'飞控 V2：{keys["engage"]} 接管，{keys["release"]} / Esc 退出接管，{keys["quit"]} 关闭程序。'
            '请勿同时运行旧版飞控。')
    if circuit:
        if recorded or modular:
            pass  # 已记录专门提示；不输出动态航线投弹/目标文字以免误导。
        else:
            label = '动态航线' if dynamic else ('网页航线' if args.route else '自动五边')
            if dynamic:
                log(f'{label}：地面停稳对正后按 {keys["engage"]} 起飞并动态寻找目标。空中按 {keys["engage"]} 选择机头 ±10° 内最近的轰炸点，无目标直接返场。'
                    f'按 {keys["release"]} 切换鼠标指挥/恢复自动（vJoy 保持，油门手动），Esc 完全退出接管。')
                o = args.dynamic_options
                height = '按航段高差分档' if o.cruise_altitude is None else f'{o.cruise_altitude:g} m'
                log(f'动态参数：{"雷达高度" if o.altitude_mode == "agl" else "海拔高度"} {height}，'
                    f'常规阶段固定油门 {o.cruise_throttle:g}%（限速、进近、降落时自动调节），'
                    f'限速 {o.speed_limit:g} km/h，最后进近 {o.approach_distance:g} m，'
                    f'轰炸平飞段 {o.bomb_run_distance:g} m，批量投弹 {o.drop_count} 次，下滑角 {o.glide_angle:g}°，弹舱键 C1-{o.bay_button}，'
                    f'目标检查 {o.target_check_interval:g} s，重生检查 {o.respawn_check_interval:g} s。')
            else:
                log(f'{label}：在跑道上停稳并对正，按 {keys["engage"]} 自动启动、起飞及着陆。停稳后保持刹车，退出接管松开。')
            if args.start_now:
                log('本次已指定就绪后立即接管。')
    elif combined:
        log(f'联合模式：{keys["track"]} 开关自动跟踪。')
    if args.unrestricted and not circuit:
        log(f'飞控 V2：全包线试飞已启用。先手动滑跑，浮层显示就绪后按 {keys["engage"]} 接管，油门由你控制。')
    try:
        with (args.log.open('x', encoding='utf-8', newline='') if args.log else nullcontext()) as stream:
            args.on_sample = None
            if stream is not None:
                writer = csv.writer(stream)
                extra = ('target_n', 'target_e', 'target_down', 'yaw_rad', 'pitch_rad', 'roll_rad',
                         'flaps_pct', 'gear_pct', 'agl_m', 'ny_g', 'state_receive_s') if args.quick_turn else ()
                if circuit:
                    extra += ('phase', 'along_m', 'left_m', 'height_m', 'throttle_pct', 'vy_m_s')
                    if recorded:
                        extra += ('east_m', 'north_m', 'strip_east_m', 'strip_north_m', 'strip_heading_rad', 'recorded_note')
                    if args.route:
                        extra += ('node', 'east_m', 'north_m', 'route_revision', 'drop_commands')
                    elif dynamic or modular:
                        extra += ('east_m', 'north_m', 'bomb_east_m', 'bomb_north_m', 'bomb_run',
                                  'impact_error_m', 'drop_commands', 'note')
                        if modular:
                            extra += ('profile_status', 'expected_altitude_m')
                writer.writerow(('receive_s', 'age_s', 'model', 'ias_kmh', 'tas_kmh', 'altitude_m', 'aoa_deg', 'aos_deg',
                                 'p_cmd_rad_s', 'q_cmd_rad_s', 'r_cmd_rad_s', 'p_rad_s', 'q_rad_s', 'r_rad_s',
                                 'roll_sent', 'pitch_sent', 'yaw_sent', 'aileron_pct', 'elevator_pct', 'rudder_pct',
                                 'trim_i_roll', 'trim_i_pitch', 'trim_i_yaw',
                                 'heading_error_deg', 'heading_rate_deg_s', 'yaw_assist_cmd', 'heading_rate_cmd_deg_s',
                                 'bank_cmd_deg', 'pitch_error_deg', 'heading_hold', 'pitch_hold', *extra))

                def record(controller, output):
                    s = controller.previous
                    target = (*controller.target, s.yaw, s.pitch, s.roll, s.flaps, s.gear, s.agl,
                              s.ny_g, s.state_at) if args.quick_turn else ()
                    if circuit:
                        target += (controller.phase, *controller.strip.position(s), controller.throttle, s.vy)
                        if args.route:
                            target += (controller.index+1,s.east,s.north,controller.mission['revision'],controller.drops)
                        elif recorded:
                            strip = getattr(controller, 'strip', None)
                            target += (s.east, s.north, strip.east if strip else None, strip.north if strip else None,
                                       strip.heading if strip else None, controller.note)
                        elif dynamic or modular:
                            bomb = controller.bomb_target
                            target += (s.east, s.north, bomb and bomb.east, bomb and bomb.north,
                                       controller.bomb_run, controller.impact_error if controller.bomb_run else None,
                                        controller.drops, controller.note)
                            if modular:
                                target += (controller.profile_status, controller.expected_altitude)
                    writer.writerow((s.at, time.monotonic() - s.at, s.model, s.ias, s.tas, s.height, s.aoa, s.aos,
                                     *controller.reference, *controller.rates, *output, *s.surfaces, *controller.integral,
                                      controller.heading_error_deg, controller.heading_rate_deg_s, controller.yaw_assist_command,
                                      controller.heading_rate_cmd_deg_s, controller.bank_cmd_deg, controller.pitch_error_deg,
                                      int(controller.heading_hold), int(controller.pitch_hold), *target))
                    if circuit:
                        stream.flush()

                args.on_sample = record
            App(args, profiles).run()
    except KeyboardInterrupt:
        return 0
    except Exception as error:
        log(f'飞控 V2 已停止：{error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
