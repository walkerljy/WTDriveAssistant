import re
from pathlib import Path

import pywintypes
import win32api
import win32process


# Published War Thunder .clog format used by cyberofficial/clog-decrypter.
LOG_KEY = bytes.fromhex(
    '828797408d8b460bbb739403e5b38353 696b83da95af4a2387e597ac2458af36 '
    '4ee15af9f1014bb1adb64c4cfa742869 c28b1117d5b647ceb3b7cd55fef9c124 '
    'ffae902e496c4e0992814e67bc6b9cde b10f68ba8b804405875ef34efe099732 '
    'c0ad9fe9bbfd4d069150896ee0e8ee99 53003ca6b8224132b1bdf52850e072ae'
)
LOAD_LEVEL = re.compile(rb"\[BIN\] load_binary_dump originalName='levels[/\\]([a-z0-9_-]+)\.bin'", re.I)
CHUNK_SIZE = 256 * 1024
RECORD_OVERLAP = 256


def decode_chunk(data, offset):
    start = offset % len(LOG_KEY)
    key = (LOG_KEY * ((start + len(data) + len(LOG_KEY) - 1) // len(LOG_KEY)))[start:start + len(data)]
    decoded = int.from_bytes(data, 'little') ^ int.from_bytes(key, 'little')
    return decoded.to_bytes(len(data), 'little')


def last_level(data):
    found = None
    for match in LOAD_LEVEL.finditer(data):
        found = match[1].decode('ascii').lower()
    return found


class GameLevelLog:
    def __init__(self, game_dir=None):
        self.game_dir = game_dir
        self.pid = None
        self.log_dir = None
        self.started_at = None
        self.path = None
        self.offset = 0
        self.tail = b''
        self.level_name = None
        self.load_offset = None

    def accept_level(self,data,start):
        for match in LOAD_LEVEL.finditer(data):
            self.level_name=match[1].decode('ascii').lower()
            self.load_offset=start+match.start()

    def select_process(self, pid):
        self.load_offset=None
        self.log_dir = None
        self.started_at = None
        self.pid = pid
        self.path = None
        self.level_name = None
        if not pid:
            return
        try:
            handle = win32api.OpenProcess(0x1000, False, pid)
            try:
                self.started_at = win32process.GetProcessTimes(handle)['CreationTime'].timestamp()
                if self.game_dir is None:
                    exe = Path(win32process.GetModuleFileNameEx(handle, 0))
                    if exe.name.casefold() != 'aces.exe':
                        return
                    root = exe.parent.parent if exe.parent.name.casefold() in {'win32', 'win64'} else exe.parent
                    self.log_dir = root / '.game_logs'
            finally:
                handle.Close()
        except (OSError, pywintypes.error):
            pass
        if self.game_dir is not None:
            self.log_dir = self.game_dir / '.game_logs'

    def current_level(self, pid):
        if pid != self.pid:
            self.select_process(pid)
        if self.log_dir is None:
            return None
        try:
            path = self.path
            if path is None or not path.is_file():
                candidates = self.log_dir.glob(f'*__{pid}.clog')
                if self.started_at is not None:
                    candidates = (p for p in candidates if p.stat().st_mtime >= self.started_at)
                path = max(candidates, default=None)
            if path is None:
                return None
            with path.open('rb') as stream:
                size = stream.seek(0, 2)
                if path != self.path or size < self.offset:
                    self.level_name = None
                    self.path = path
                    end = size
                    while end and self.level_name is None:
                        start = max(0, end - CHUNK_SIZE)
                        stream.seek(start)
                        data = decode_chunk(stream.read(min(size, end + RECORD_OVERLAP) - start), start)
                        self.accept_level(data,start)
                        end = start
                    tail_start = stream.seek(max(0, size - RECORD_OVERLAP))
                    self.tail = decode_chunk(stream.read(size - tail_start), tail_start)
                    self.offset = size
                else:
                    stream.seek(self.offset)
                    while data := stream.read(CHUNK_SIZE):
                        decoded = self.tail + decode_chunk(data, self.offset)
                        self.accept_level(decoded,self.offset-len(self.tail))
                        self.tail = decoded[-RECORD_OVERLAP:]
                        self.offset += len(data)
        except OSError:
            self.path = None
            self.level_name = None
        return self.level_name
