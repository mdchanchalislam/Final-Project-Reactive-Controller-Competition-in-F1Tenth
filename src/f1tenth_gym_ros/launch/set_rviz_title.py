#!/usr/bin/env python3
"""Set the RViz2 X11 window title cleanly to the requested label."""
import os
import re
import shutil
import signal
import subprocess
import sys
import time


def _running_windows():
    out = subprocess.check_output(
        ['xprop', '-root', '_NET_CLIENT_LIST'],
        stderr=subprocess.DEVNULL,
        text=True,
    )
    return re.findall(r'0x[0-9a-fA-F]+', out)


def _get_title(wid):
    out = subprocess.check_output(
        ['xprop', '-id', wid, '_NET_WM_NAME', 'WM_NAME'],
        stderr=subprocess.DEVNULL,
        text=True,
    )
    return out


def _set_title(wid, title):
    subprocess.run(
        ['xprop', '-id', wid, '-f', '_NET_WM_NAME', '8u', '-set', '_NET_WM_NAME', title],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    subprocess.run(
        ['xprop', '-id', wid, '-f', 'WM_NAME', '8s', '-set', 'WM_NAME', title],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )


def main():
    title = sys.argv[1] if len(sys.argv) > 1 else 'chanchal'
    if not os.environ.get('DISPLAY') or not shutil.which('xprop'):
        return

    stop = False

    def _handle(_sig, _frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _handle)
    signal.signal(signal.SIGTERM, _handle)

    renamed = set()
    while not stop:
        try:
            for wid in _running_windows():
                info = _get_title(wid)
                if 'RViz' in info or wid in renamed:
                    if f'"{title}"' not in info:
                        _set_title(wid, title)
                    renamed.add(wid)
        except Exception:
            pass
        time.sleep(0.5)


if __name__ == '__main__':
    main()
