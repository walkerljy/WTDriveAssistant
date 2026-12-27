"""Export the terrain grids used by the compass from a local installation."""

import argparse
import json
import math
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from PIL import Image


def map_coverage(data, bounds):
    """Fraction of the main map inside the raster footprint, excluding no-data counts."""
    if not bounds:
        return None
    (min_x, min_z), (max_x, max_z) = bounds[0]
    x, z, step = data['origin_x'], data['origin_z'], data['cell_size']
    width = max(0, min(max_x, x + data['width'] * step) - max(min_x, x))
    height = max(0, min(max_z, z + data['height'] * step) - max(min_z, z))
    return width * height / ((max_x - min_x) * (max_z - min_z))


def grid_metadata(grid):
    data = json.loads(grid.with_suffix('.json').read_text(encoding='utf-8'))
    for key in ('origin_x', 'origin_z', 'cell_size', 'height_min', 'height_max', 'covered_fraction'):
        if not math.isfinite(data[key]):
            raise ValueError(f'invalid {key}')
    if not 0 < data['covered_fraction'] <= 1 or data['cell_size'] <= 0 or data['height_min'] > data['height_max']:
        raise ValueError('invalid grid range, coverage or sample spacing')
    with Image.open(grid) as image:
        if image.mode != 'I;16' or image.size != (data['width'], data['height']):
            raise ValueError('invalid height grid')
        image.verify()
    return data


def export_level(tool, source, destination, bounds=(), force=False):
    grid = destination / f'{source.stem}.png'
    existing = None
    if grid.is_file() and grid.with_suffix('.json').is_file():
        try:
            existing = grid_metadata(grid)
        except (OSError, ValueError, KeyError, TypeError, SyntaxError):
            pass

    def quality(data):
        return (map_coverage(data, bounds) or 0, data['covered_fraction'])

    def report(status, data, attempts):
        return {'status': status, 'source': data['source'], 'map_coverage': map_coverage(data, bounds),
                'grid_coverage': data['covered_fraction'], 'attempts': attempts}

    if existing is not None and not force and (not bounds or quality(existing)[0] >= .999999):
        return report('existing', existing, [])

    with tempfile.TemporaryDirectory(dir=destination) as directory:
        best = None
        attempts = []
        for terrain in ('landmesh', 'hm2'):
            output = Path(directory) / f'{terrain}.png'
            result = subprocess.run(
                [str(tool), 'level', str(source), '--terrain', terrain, '--heightmap', str(output)],
                capture_output=True, text=True, encoding='utf-8', errors='replace',
                timeout=180, check=False,
            )
            if result.returncode or not output.is_file():
                detail = result.stderr.strip().splitlines()
                attempts.append({'terrain': terrain, 'error': detail[-1] if detail else 'no height grid written'})
                continue
            try:
                data = grid_metadata(output)
            except (OSError, ValueError, KeyError, TypeError, SyntaxError) as error:
                attempts.append({'terrain': terrain, 'error': str(error)})
                continue
            attempts.append({'terrain': terrain, 'map_coverage': map_coverage(data, bounds)})
            if best is None or quality(data) > quality(best[1]):
                best = output, data
            if not bounds or quality(data) == (1.0, 1.0):
                break

        if existing is not None and (best is None or quality(existing) > quality(best[1])
                                     or not force and quality(existing) == quality(best[1])):
            return report('existing', existing, attempts)
        if best is None:
            return {'status': 'unavailable', 'attempts': attempts}
        output, data = best
        output.with_suffix('.json').replace(grid.with_suffix('.json'))
        output.replace(grid)
        return report('exported', data, attempts)


def coordinate_pair(value):
    if isinstance(value, list) and value and isinstance(value[-1], list):
        value = value[-1]
    if isinstance(value, list) and len(value) == 2 and all(isinstance(x, (int, float)) and math.isfinite(x) for x in value):
        return value
    return None


def build_catalog(tool, game_dir, level_names):
    with tempfile.TemporaryDirectory() as directory:
        subprocess.run(
            [str(tool), 'extract', str(game_dir / 'aces.vromfs.bin'),
             '-o', directory, '--blk', 'json', '--filter', 'levels/'],
            timeout=120, check=True,
        )
        catalog = {}
        for name in level_names:
            config_path = Path(directory) / 'levels' / f'{name}.blk.json'
            if not config_path.is_file():
                catalog[name] = {'bounds': [], 'water_level': None}
                continue
            config = json.loads(config_path.read_text(encoding='utf-8'))
            bounds = []
            for prefix in ('mapCoord', 'tankMapCoord', 'aiMapCoord', 'aiTanksMapCoord'):
                low = coordinate_pair(config.get(prefix + '0'))
                high = coordinate_pair(config.get(prefix + '1'))
                if low and high and all(a < b for a, b in zip(low, high)) and [low, high] not in bounds:
                    bounds.append([low, high])
            water_level = config.get('water_level')
            if isinstance(water_level, list):
                water_level = water_level[-1] if water_level else None
            if not isinstance(water_level, (int, float)) or not math.isfinite(water_level):
                water_level = None
            catalog[name] = {'bounds': bounds, 'water_level': water_level}
        return catalog


def air_level_names(tool, game_dir, installed):
    names = {name for name in installed if name.startswith(('air_', 'arcade_'))}
    with tempfile.TemporaryDirectory() as directory:
        subprocess.run([str(tool), 'extract', str(game_dir / 'mis.vromfs.bin'), '-o', directory,
                        '--blk', 'json', '--filter', 'gamedata/missions/'], timeout=120, check=True)
        missions = Path(directory) / 'gamedata' / 'missions'
        for path in missions.rglob('*.blk.json'):
            parts = path.relative_to(missions).parts[:-1]
            if parts[:1] == ('templates',):
                continue
            data = json.loads(path.read_text(encoding='utf-8'))
            settings = data.get('mission_settings') if isinstance(data, dict) else None
            mission = settings.get('mission') if isinstance(settings, dict) else None
            if not isinstance(mission, dict) or not isinstance(mission.get('level'), str):
                continue
            name = Path(mission['level'].replace('\\', '/')).stem.casefold()
            if name not in installed:
                continue
            unit_types = mission.get('allowedUnitTypes')
            air_only = isinstance(unit_types, dict) and unit_types.get('isAirplanesAllowed') is True and not any(
                value is True for key, value in unit_types.items() if key != 'isAirplanesAllowed' and key.endswith('Allowed'))
            if (parts[:2] in {('cta', 'planes'), ('pve_missions', 'air_pve')}
                    or parts[:1] == ('dynamic_campaign',) or air_only
                    or parts[:2] == ('training', 'testflight') and not {'tank', 'ship', 'helicopter'} & set(parts)):
                names.add(name)
    return names


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('game_dir', type=Path)
    parser.add_argument('--wt-unpack', type=Path, required=True)
    parser.add_argument('--output', type=Path, default=Path(__file__).with_name('terrain'))
    parser.add_argument('--workers', type=int, default=2)
    parser.add_argument('--force', action='store_true', help='重新导出已有高程文件')
    parser.add_argument('--air-only', action='store_true', help='只检查空战任务、试飞和空战关卡的高程')
    args = parser.parse_args()
    sources = sorted((args.game_dir / 'levels').glob('*.bin'))
    if not sources or not args.wt_unpack.is_file() or args.workers < 1:
        parser.error('需要有效的游戏目录、wt-unpack 可执行文件和正整数并发数')
    args.output.mkdir(parents=True, exist_ok=True)
    tool, game, output = args.wt_unpack.resolve(), args.game_dir.resolve(), args.output.resolve()
    installed = {source.stem for source in sources}
    catalog = build_catalog(tool, game, sorted(installed))
    if args.air_only:
        names = air_level_names(tool, game, installed)
        sources = [source for source in sources if source.stem in names]
        if not sources:
            parser.error('没有找到本机安装的空战关卡')

    def run(source):
        try:
            result = export_level(tool, source, output, catalog[source.stem]['bounds'], args.force)
        except (OSError, ValueError, KeyError, subprocess.TimeoutExpired) as error:
            result = {'status': 'error', 'detail': str(error)}
        coverage = result.get('map_coverage')
        note = f' · map {coverage:.2%}' if coverage is not None else ''
        print(f'{source.stem}: {result["status"]} {result.get("source", result.get("detail", ""))}{note}', flush=True)
        return source.stem, result

    with ThreadPoolExecutor(max_workers=args.workers) as executor:
        report = dict(executor.map(run, sources))
    report_path = output / ('air-export-report.json' if args.air_only else 'export-report.json')
    report_path.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    successful = {name for name, entry in report.items() if entry['status'] in {'existing', 'exported'}}
    if args.air_only:
        # Keep the index entries for installed maps outside this run.
        successful_for_catalog = successful | {name for name in installed - report.keys()
                                               if (output / f'{name}.png').is_file()
                                               and (output / f'{name}.json').is_file()}
    else:
        successful_for_catalog = successful
    catalog = {name: entry for name, entry in catalog.items() if name in successful_for_catalog}
    temporary_catalog = args.output / 'catalog.json.tmp'
    temporary_catalog.write_text(json.dumps(catalog, indent=2) + '\n', encoding='utf-8')
    temporary_catalog.replace(args.output / 'catalog.json')
    partial = [name for name, entry in report.items() if (entry.get('map_coverage') or 0) < .999999]
    print(f'{len(successful)}/{len(sources)} grids available; {len(partial)} without full verified map coverage. '
          f'Report: {report_path}', flush=True)
    return int(len(successful) != len(sources))


if __name__ == '__main__':
    raise SystemExit(main())
