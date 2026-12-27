"""Wait for War Thunder to become foreground, then start the experiment app once.

Used for the live A/B test: the experiment takes off while the game is
foreground, then the user switches away and telemetry shows whether control
and motion continue in the background.
"""
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import experiments.background_dynamic_20261224.dynamic_flight_bg as bg

OUT = Path(__file__).resolve().parent / 'out'
OUT.mkdir(exist_ok=True)
deadline = time.monotonic() + 240
while time.monotonic() < deadline:
    if bg.game_in_foreground():
        break
    time.sleep(.1)
else:
    print('timeout waiting for War Thunder foreground', flush=True)
    raise SystemExit(2)

stamp = datetime.now().strftime('%Y%m%d-%H%M%S')
log = OUT / f'live-fg-bg-{stamp}.csv'
stdout_path = OUT / 'live-fg-bg-stdout.log'
print(f'game foreground detected at {datetime.now():%H:%M:%S.%f}; launching app, log={log}', flush=True)
command = [sys.executable, '-X', 'utf8', '-u', '-m',
           'experiments.background_dynamic_20261224.dynamic_flight_bg',
           '--start-now', '--log', str(log)]
with stdout_path.open('w', encoding='utf-8') as stream:
    process = subprocess.run(command, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT)
print(f'experiment exited with {process.returncode} at {datetime.now():%H:%M:%S}', flush=True)
raise SystemExit(process.returncode)
