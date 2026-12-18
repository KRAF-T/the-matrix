"""Launch and monitor one isolated simulator process and its controllers.

Controller commands are JSON arrays of arguments; no shell is used. Each child
gets MATRIX_TEAM, MATRIX_COMMAND_PORT and MATRIX_CAMERA_PORT in its environment.
Only trusted local programs are supported: simulator ports are unauthenticated.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import secrets
import socket
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parent


def _command(value):
    if not isinstance(value, list) or not value or any(not isinstance(item, str) or not item for item in value):
        raise ValueError('controller command must be a nonempty JSON array of nonempty strings')
    return value


def _positive(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(name + ' must be a positive finite number')
    return float(value)


def _port(value, name, maximum):
    if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= maximum:
        raise ValueError(name + ' is invalid')
    return value


def _stop(process):
    if process is None:
        return
    try:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=3)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait(timeout=3)


def run(config):
    mode = config.get('mode', 'dual')
    if mode not in ('dual', 'idle', 'scripted'):
        raise ValueError('mode must be dual, idle or scripted')
    yellow = _command(config.get('yellow'))
    blue = _command(config.get('blue')) if mode == 'dual' else None
    command_port = _port(config.get('command_port', 8766), 'command_port', 65534)
    camera_port = _port(config.get('camera_port', 8765), 'camera_port', 65532)
    supervisor_port = _port(config.get('supervisor_port', 8770), 'supervisor_port', 65535)
    used = [command_port, camera_port, supervisor_port]
    if mode == 'dual':
        used += [command_port + 1, camera_port + 3]
    if len(used) != len(set(used)):
        raise ValueError('configured endpoints overlap')
    startup_timeout = _positive(config.get('startup_timeout_wall_s', 30), 'startup timeout')
    match_timeout = _positive(config.get('match_timeout_wall_s', 300), 'match timeout')
    godot = config.get('godot', 'godot')
    if not isinstance(godot, str) or not godot:
        raise ValueError('invalid Godot executable')
    sensor_config = config.get('sensor_config')
    if sensor_config is not None and (not isinstance(sensor_config, str) or not sensor_config):
        raise ValueError('invalid sensor configuration path')
    nonce = secrets.token_hex(16)
    fixed_fps = config.get('fixed_fps')
    if fixed_fps is not None:
        _port(fixed_fps, 'fixed_fps', 1000)
    args = [godot]
    if fixed_fps is not None:
        args.extend(['--fixed-fps', str(fixed_fps)])
    if config.get('headless', True):
        args.append('--headless')
    args.extend(['--path', str(ROOT), '--', '--sensor-foundations', '--clean',
                 f'--command-port={command_port}', f'--stream-port={camera_port}',
                 f'--supervisor-port={supervisor_port}', f'--supervisor-nonce={nonce}'])
    if sensor_config:
        args.append('--sensor-config=' + sensor_config)
    if mode == 'dual':
        args.append('--dual-robot')
    elif mode == 'idle':
        args.append('--dual-idle')
    processes = []
    sock = None
    stream = None
    try:
        simulator = subprocess.Popen(args, cwd=ROOT, start_new_session=True)
        processes.append(simulator)
        deadline = time.monotonic() + startup_timeout
        while True:
            if simulator.poll() is not None:
                raise RuntimeError(f'simulator exited during startup ({simulator.returncode})')
            try:
                sock = socket.create_connection(('127.0.0.1', supervisor_port), timeout=.5)
                sock.settimeout(2)
                break
            except OSError:
                if time.monotonic() >= deadline:
                    raise TimeoutError('simulator did not open supervisor endpoint')
                time.sleep(.05)
        stream = sock.makefile('rb')

        def read_status():
            sock.sendall((json.dumps({'action': 'status', 'nonce': nonce}) + '\n').encode())
            line = stream.readline(4097)
            if not line or len(line) > 4096 or not line.endswith(b'\n'):
                raise ConnectionError('invalid supervisor response')
            state = json.loads(line)
            if not state.get('ok') or state.get('lifecycle') not in ('waiting', 'running', 'ended'):
                raise ValueError('invalid supervisor status')
            return state

        # Confirm the listening endpoint belongs to the process just spawned
        # before starting any controller. Ports are otherwise unauthenticated.
        read_status()
        controllers = {}
        for team, command in [('yellow', yellow), ('blue', blue)]:
            if command is None:
                continue
            env = os.environ.copy()
            env.update(MATRIX_TEAM=team,
                       MATRIX_COMMAND_PORT=str(command_port + (team == 'blue')),
                       MATRIX_CAMERA_PORT=str(camera_port + (3 if team == 'blue' else 0)))
            controllers[team] = subprocess.Popen(command, cwd=ROOT, env=env, start_new_session=True)
            processes.append(controllers[team])
        started_at = None
        last_state = None
        while True:
            if simulator.poll() is not None:
                raise RuntimeError(f'simulator exited unexpectedly ({simulator.returncode})')
            for team, process in controllers.items():
                code = process.poll()
                if code is not None and code != 0:
                    raise RuntimeError(f'{team} controller exited with status {code}')
            state = read_status()
            if state['lifecycle'] != last_state:
                print(json.dumps({'event': 'lifecycle', **state}), flush=True)
                last_state = state['lifecycle']
            now = time.monotonic()
            if state['lifecycle'] == 'ended':
                if state['end_reason'] != 'duration_elapsed':
                    raise RuntimeError('match ended: ' + state['end_reason'])
                return state
            if state['lifecycle'] == 'running' and started_at is None:
                started_at = now
            if started_at is None and now >= deadline:
                raise TimeoutError('controllers did not become ready before startup deadline')
            if started_at is not None and now - started_at >= match_timeout:
                raise TimeoutError('match exceeded wall-clock deadline')
            time.sleep(.05)
    finally:
        if stream is not None:
            stream.close()
        if sock is not None:
            sock.close()
        for process in reversed(processes):
            _stop(process)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config', type=Path, help='JSON launch configuration')
    args = parser.parse_args()
    try:
        run(json.loads(args.config.read_text()))
    except (ValueError, OSError, RuntimeError, TimeoutError, json.JSONDecodeError) as exc:
        print(f'supervisor: {type(exc).__name__}: {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
