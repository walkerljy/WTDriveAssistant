"""Build the offline adaptive navigation suite viewer from per-run snapshots."""
import json
import math
from pathlib import Path
import sys

sys.dont_write_bytecode = True
from build_viewer import trial_mesh

HERE = Path(__file__).resolve().parent
SOURCE = HERE / 'out' / 'adaptive_suite'
TARGET = HERE / 'out' / 'adaptive_3d.html'


def stages_of(rec):
    stages = rec.get('stages') or {}
    rows = []
    for key, item in (stages.items() if isinstance(stages, dict) else enumerate(stages)):
        for s in (item if isinstance(item, list) else [item]):
            name = s.get('stage') or s.get('name') or s.get('phase') or str(key)
            for span in s.get('segments') or [s]:
                if isinstance(span, list):
                    span = dict(start=span[0], end=span[1])
                row = {**s, **span, 'name': name}
                row.pop('segments', None)
                row.setdefault('duration', round(row['end'] - row['start'], 3))
                rows.append(row)
    return sorted(rows, key=lambda s: s['start'])


def trace_points(trace, stages):
    # Time windows supply the finer route phases in older simulations. Keep
    # transition pairs and true extrema so short stages and IAS peaks survive.
    names = []
    keep = set(range(0, len(trace), max(1, math.ceil(len(trace) / 2000))))
    for i, row in enumerate(trace):
        name = row.get('stage') or next((s['name'] for s in stages
                                        if s['start'] <= row['t'] <= s['end']), row['phase'])
        if names and name != names[-1]:
            keep.update((i - 1, i))
        names.append(name)
    if trace:
        keep.add(len(trace) - 1)
    for s in stages:
        indices = [i for i, row in enumerate(trace) if s['start'] <= row['t'] <= s['end']
                   and names[i] == s['name']]
        if indices:
            keep.update((indices[0], indices[-1], max(indices, key=lambda i: trace[i]['ias']),
                         min(indices, key=lambda i: trace[i]['agl'])))
    return [[round(r['east'], 1), round(r['north'], 1), round(r['height'], 1),
             names[i], round(r['ias'], 1), round(r['agl'], 1), r['t']]
            for i in sorted(keep) for r in [trace[i]]]


def route(plan):
    return [[round(p['east'], 1), round(p['north'], 1), round(p['altitude'], 1)]
            for p in plan.get('points', [])]


def runway(af):
    angle = math.radians(af['heading_deg'])
    e, n = af['center']
    ends = [[e + d * math.sin(angle), n + d * math.cos(angle)]
            for d in (-af['length'] / 2, af['length'] / 2)]
    return {**af, 'endpoints': ends}


def load_case(file):
    prefix = file.name.removesuffix('_result.json')
    rec = json.loads(file.read_text(encoding='utf8'))
    # Baseline snapshots can retain the original run ID inside the result.
    rec['id'] = prefix

    def companion(kind):
        path = file.with_name(f'{prefix}_{kind}.json')
        return json.loads(path.read_text(encoding='utf8')) if path.exists() else {}

    # A failed retry can leave old companion files behind; never replay those.
    if rec.get('planning_error'):
        return dict(rec=rec, stages=[], trace=[], plan=[], old=[], fields=[], mesh=None)
    plan, sc, sim = map(companion, ('plan', 'scenario', 'sim'))
    old = companion('old') if rec.get('replan') else {}
    stages = stages_of(rec)
    trace = trace_points(sim.get('trace', []), stages)
    fields = [runway(a) for a in sc.get('airfields', [])]
    points, previous = route(plan), route(old)
    mesh = None
    if sc and (points or previous or trace):
        frame = {'plan': {'points': points + previous}, 'sim': {'points': trace}}
        mesh = trial_mesh({**sc, 'airfields': fields}, [frame], size=65)
    return dict(rec=rec, trace=trace, stages=stages, fields=fields, mesh=mesh,
                plan=points, old=previous, gate=plan.get('target'), oldGate=old.get('target'),
                landing=plan.get('landing', {}).get('airfield'), warnings=plan.get('warnings', []))


def build_data(source=SOURCE):
    summary = json.loads((source/'summary.json').read_text(encoding='utf8'))
    cases = []
    for rec in summary:
        case = load_case(source / (rec['id'] + '_result.json'))
        case['rec'] = rec
        cases.append(case)
    user_source = source.parent / 'user_route'
    if (user_source / 'summary.json').exists():
        user_summary=json.loads((user_source/'summary.json').read_text(encoding='utf8'))
        for rec in user_summary:
            file=user_source/(rec['id']+'_result.json')
            if file.exists():
                case=load_case(file);case['rec']=rec;cases.append(case)
    cases.sort(key=lambda c:(not c['trace'],not c['rec'].get('qualified',False),
                             c['rec'].get('duration_s',math.inf),c['rec']['id']))
    if not cases:
        raise SystemExit(f'No *_result.json found under {source}')
    return cases


def make_html(cases):
    payload = json.dumps(cases, ensure_ascii=False, separators=(',', ':'), allow_nan=False)
    template = (HERE / 'suite_template.html').read_text(encoding='utf8')
    return template.replace('__SUITE_DATA__', payload.replace('<', r'\u003c'))


if __name__ == '__main__':
    data = build_data()
    TARGET.write_text(make_html(data), encoding='utf8')
    print(f'{TARGET}: {len(data)} cases, {sum(bool(c["trace"]) for c in data)} traces, '
          f'{TARGET.stat().st_size:,} bytes')
