"""Embed all five current-version views into a single offline HTML file."""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE / 'out' / 'current_recorded'
views = [json.loads((OUT / f'{i}-view.json').read_text(encoding='utf8')) for i in range(1, 6)]
assert len({v['label'] for v in views}) == 5 and all(len(v['points']) > 1 for v in views)
template = (HERE / 'recorded_replay_view.html').read_text(encoding='utf8')
encoded = json.dumps(views, ensure_ascii=False, separators=(',', ':'), allow_nan=False).replace('<', '\\u003c')
path = OUT / '越南丹麦-模块航线3D回放.html'
path.write_text(template.replace('__REPLAY_DATA__', encoded), encoding='utf8')
for v in views:
    print(v['label'], v['reason'], v['duration'], v['drops'], v['impact'])
print(path)
