import logging
import os
import sys
import tempfile
import time
from logging.handlers import RotatingFileHandler

import adsk.core

NAME = 'PrintPrepTools'
PREFIX = '[Print Prep] '
_log = logging.getLogger(NAME)


def log_dir():
    if sys.platform == 'darwin':
        return os.path.expanduser('~/Library/Logs/' + NAME)
    return os.path.join(os.environ.get('LOCALAPPDATA') or tempfile.gettempdir(), NAME, 'logs')


def log_path():
    return os.path.join(log_dir(), 'print_prep_tools.log')


def setup():
    # The logger outlives importlib.reload, so only attach the file handler once.
    _log.setLevel(logging.INFO)
    _log.propagate = False
    if any(isinstance(h, RotatingFileHandler) for h in _log.handlers):
        return
    try:
        os.makedirs(log_dir(), exist_ok=True)
        h = RotatingFileHandler(log_path(), maxBytes=1000000, backupCount=3, encoding='utf-8')
    except OSError:
        return
    h.setFormatter(logging.Formatter('%(asctime)s %(levelname)s %(message)s'))
    _log.addHandler(h)


def shutdown():
    for h in list(_log.handlers):
        h.close()
        _log.removeHandler(h)


def info(msg):
    _log.info(msg)


def warning(msg):
    _log.warning(msg)


def error(msg):
    _log.error(msg)


def palette(lines, show=False, write_log=True):
    """Text Commands palette. Writes without popping the palette open unless show=True."""
    if write_log:
        for line in lines:
            _log.info(line)
    try:
        ui = adsk.core.Application.get().userInterface
        p = adsk.core.TextCommandPalette.cast(ui.palettes.itemById('TextCommands'))
        if p and show:
            p.isVisible = True
            for line in lines:
                p.writeText(PREFIX + line)
        else:
            for line in lines:
                adsk.core.Application.log(PREFIX + line)
    except Exception:
        pass


class Timer:
    """Named phase timings for one command, e.g. 'scan 0.15 s, write 0.42 s'."""

    def __init__(self, name):
        self.name = name
        self.t0 = self.last = time.perf_counter()
        self.phases = []

    def lap(self, phase):
        now = time.perf_counter()
        self.phases.append((phase, now - self.last))
        self.last = now

    def total(self):
        return time.perf_counter() - self.t0

    def summary(self):
        parts = ['{} {:.2f} s'.format(p, s) for p, s in self.phases]
        return '{}: {} (total {:.2f} s)'.format(self.name, ', '.join(parts) or '-', self.total())
