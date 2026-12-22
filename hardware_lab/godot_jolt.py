#!/usr/bin/env python3
"""Launch this project in an isolated Jolt overlay; project.godot is not changed.

Pass ordinary Godot options and user arguments. Requires a Godot build with Jolt.
The project overlay is temporary; experiment output paths should be absolute.
"""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def main():
    source = (ROOT / 'project.godot').read_text()
    if '[physics]\n' not in source or '3d/physics_engine=' in source:
        raise SystemExit('unexpected project physics settings; refusing to alter the overlay')
    source = source.replace('[physics]\n', '[physics]\n3d/physics_engine="Jolt Physics"\n', 1)
    with tempfile.TemporaryDirectory(prefix='cdr-jolt-') as name:
        overlay = Path(name)
        for entry in ROOT.iterdir():
            if entry.name == 'project.godot' or (entry.name.startswith('.') and entry.name != '.godot'):
                continue
            (overlay / entry.name).symlink_to(entry.resolve(), target_is_directory=entry.is_dir())
        (overlay / 'project.godot').write_text(source)
        args = sys.argv[1:]
        if '--path' in args:
            index = args.index('--path')
            if index + 1 >= len(args):
                raise SystemExit('--path requires a value')
            args[index + 1] = str(overlay)
        else:
            args = ['--path', str(overlay), *args]
        if '--log-file' not in args:
            args = ['--log-file', str(overlay / 'godot.log'), *args]
        # A supervisor terminates the whole process group after a match. Convert
        # SIGTERM to an exception so the child is reaped and the overlay removed.
        def terminate(signum, _frame):
            raise SystemExit(128 + signum)
        previous = signal.signal(signal.SIGTERM, terminate)
        try:
            return subprocess.call([os.environ.get('GODOT_BINARY', 'godot'), *args], cwd=ROOT)
        finally:
            signal.signal(signal.SIGTERM, previous)


if __name__ == '__main__':
    sys.exit(main())
