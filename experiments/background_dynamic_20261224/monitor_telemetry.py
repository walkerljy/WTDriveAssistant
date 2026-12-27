"""Record foreground changes and 8111 flight telemetry independently of the app."""
import csv
import sys
import time
from datetime import datetime
from pathlib import Path

import requests
import win32gui

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import experiments.background_dynamic_20261224.dynamic_flight_bg as bg

OUT = Path(__file__).resolve().parent / 'out'
OUT.mkdir(exist_ok=True)
DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 300.0
path = OUT / 'telemetry-fg-bg.csv'
session = requests.Session()
session.trust_env = False
started = time.monotonic()
last_game_fg = None
fields = ['t', 'wall_time', 'game_fg', 'game_iconic', 'foreground_title',
          'ias', 'tas', 'height', 'agl', 'yaw', 'pitch', 'roll', 'gear', 'flaps',
          'throttle', 'rpm1', 'rpm2', 'vy', 'aoa', 'map_valid', 'objects']
with path.open('w', encoding='utf-8', newline='') as stream:
    writer = csv.writer(stream)
    writer.writerow(fields)
    while time.monotonic() - started < DURATION:
        now = time.monotonic()
        hwnd = win32gui.GetForegroundWindow()
        title = win32gui.GetWindowText(hwnd)
        game = bg.war_thunder_window()
        game_fg = bool(game) and hwnd == game
        if game_fg != last_game_fg:
            print(f'{datetime.now():%H:%M:%S.%f} game_fg={game_fg} foreground={title!r}', flush=True)
            last_game_fg = game_fg
        try:
            state = session.get('http://127.0.0.1:8111/state', timeout=.3).json()
            ind = session.get('http://127.0.0.1:8111/indicators', timeout=.3).json()
            info = session.get('http://127.0.0.1:8111/map_info.json', timeout=.3).json()
            objs = session.get('http://127.0.0.1:8111/map_obj.json', timeout=.3).json()
            ok = True
        except Exception:
            state, ind, info, objs, ok = {}, {}, {}, [], False
        writer.writerow([
            round(now - started, 3), datetime.now().strftime('%H:%M:%S.%f')[:-3],
            int(game_fg), int(bool(game) and win32gui.IsIconic(game)), title[:60],
            state.get('IAS, km/h'), state.get('TAS, km/h'), state.get('H, m'),
            ind.get('radio_altitude'), ind.get('compass'), ind.get('aviahorizon_pitch'),
            ind.get('aviahorizon_roll'), state.get('gear, %'), state.get('flaps, %'),
            state.get('throttle 1, %'), state.get('RPM 1'), state.get('RPM 2'),
            state.get('Vy, m/s'), state.get('AoA, deg'),
            int(bool(ok and info.get('valid') is True)), len(objs) if isinstance(objs, list) else -1,
        ])
        stream.flush()
        time.sleep(max(0, .1 - (time.monotonic() - now)))
print('monitor finished', flush=True)
