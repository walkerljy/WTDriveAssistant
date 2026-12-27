"""Local wall-clock timestamps for flight console messages."""
import time


def log(message, *, file=None):
    print(f'[{time.strftime("%H:%M:%S")}] {message}', file=file, flush=True)
