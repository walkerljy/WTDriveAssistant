import json
from pathlib import Path
from string import ascii_uppercase, digits
from tempfile import TemporaryDirectory

from .control import parse_profiles


DEFAULT_HOTKEYS = {'engage': 'F8', 'release': 'F9', 'quit': 'F10', 'track': 'F11'}
KEY_CODES = {f'F{index}': 0x6F + index for index in range(1, 25)}
KEY_CODES.update({key: ord(key) for key in ascii_uppercase + digits if key != 'M'})
DEFAULT_SETTINGS_PATH = Path(__file__).resolve().parents[2] / 'flight-v2-settings.json'


def validate_hotkeys(values):
    if not isinstance(values, dict) or set(values) - DEFAULT_HOTKEYS.keys():
        raise ValueError('快捷键配置格式无效')
    keys = DEFAULT_HOTKEYS | values
    if any(not isinstance(key, str) or key not in KEY_CODES for key in keys.values()):
        raise ValueError('快捷键请选择 F1–F24、字母或数字。M、Tab 和 Esc 保留。')
    if len(set(keys.values())) != len(keys):
        raise ValueError('每项操作需要不同的快捷键')
    return keys


def load_preferences(path):
    try:
        data = json.loads(path.read_text(encoding='utf-8'))
    except FileNotFoundError:
        return DEFAULT_HOTKEYS.copy(), None
    if not isinstance(data, dict):
        raise ValueError('联合设置必须是 JSON 对象')
    return validate_hotkeys(data.get('hotkeys', {})), data.get('profiles')


def save_preferences(path, hotkeys, profiles):
    data = {'hotkeys': validate_hotkeys(hotkeys), 'profiles': profiles}
    parse_profiles(profiles)
    path.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=path.parent) as directory:
        staging = Path(directory) / 'settings.json'
        staging.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + '\n', encoding='utf-8')
        staging.replace(path)
