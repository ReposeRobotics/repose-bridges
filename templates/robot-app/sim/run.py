"""Cargo runner for the simulated SO-ARM100.

`cargo run` calls this script with the built binary. It prepares MuJoCo in
`.venv` on first use, starts `sim/sidecar.py`, runs the app, and stops the
simulator when the app exits. Other binaries (e.g. `to_rrd`) run directly.
"""
import os
from pathlib import Path
import subprocess
import sys
import threading
import venv

READY = 'MuJoCo ready on '


def ensure_venv():
    python = Path('.venv/bin/python')
    marker = Path('.venv/.repose-ready')
    if not (python.exists() and marker.exists()):
        print('Setting up MuJoCo in .venv (first run only)...', flush=True)
        venv.create('.venv', with_pip=True)
        subprocess.run([python, '-m', 'pip', 'install', '--quiet', 'mujoco', 'numpy'], check=True)
        marker.touch()
    return python


def forward(stream):
    for line in stream:
        print(f'[sim] {line}', end='', flush=True)


def main():
    name, binary, *args = sys.argv[1:]
    if Path(binary).name != name:
        os.execv(binary, [binary, *args])

    python = ensure_venv()
    viewer = '--viewer' in args
    if viewer:
        args.remove('--viewer')
        # On macOS, MuJoCo's viewer must run under mjpython (shipped with the wheel).
        if sys.platform == 'darwin':
            python = python.with_name('mjpython')
    command = [python, 'sim/sidecar.py'] + (['--viewer'] if viewer else [])
    with subprocess.Popen(command, stdout=subprocess.PIPE, text=True) as sim:
        try:
            line = sim.stdout.readline()
            if not line.startswith(READY):
                sys.exit('MuJoCo failed to start. Check the error above and whether port 55091 is free.')
            print(line, end='', flush=True)
            # Keep draining sidecar output so it can never block on a full pipe.
            threading.Thread(target=forward, args=(sim.stdout,), daemon=True).start()
            code = subprocess.call([binary, *args])
            if viewer and sys.stdin.isatty():
                # Keep the window open so the final pose can be inspected.
                try:
                    input('Program finished. Press Enter to close the MuJoCo viewer.')
                except EOFError:
                    pass
            return code
        finally:
            sim.terminate()


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
