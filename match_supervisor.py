"""Launch and monitor one isolated simulator process and its controllers.

Controller commands are JSON arrays of arguments; no shell is used. Each child
gets MATRIX_TEAM, MATRIX_COMMAND_PORT and MATRIX_CAMERA_PORT in its environment.
With a "beacons" section (beacons/supervised.py) the supervisor also starts the
beacon computers of each team and gives that team's programs, and only them,
MATRIX_BEACON_PORT / MATRIX_BEACON_KEY / MATRIX_BEACON_REPORTS (robot) and
MATRIX_STATION_BEACON_PORT / MATRIX_STATION_BEACON_KEY (team station).
Only trusted local programs are supported; team tokens do not provide OS isolation.
"""
import argparse
import json
import math
import os
from pathlib import Path
from sensor_foundations.contracts import CameraCalibration, CameraFrame, ImuSample, LidarScan, WheelEncoderSample, from_json
from sensor_foundations.match_recording import MatchSessionRecorder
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


def _program(value, team):
    """Optional ``<team>_program``: ``{"name", "version", "author"}`` given to the controller as MATRIX_PROGRAM_*
    (the SDKs send it to the simulator, which shows it on the dashboard)."""
    if value is None:
        return {}
    if not isinstance(value, dict) or set(value) - {'name', 'version', 'author'} \
            or any(not isinstance(v, str) for v in value.values()):
        raise ValueError(f'{team}_program must be an object with string fields name, version, author')
    return {'MATRIX_PROGRAM_' + key.upper(): v for key, v in value.items()}


def _positive(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(name + ' must be a positive finite number')
    return float(value)


def _port(value, name, maximum):
    if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= maximum:
        raise ValueError(name + ' is invalid')
    return value


def _stop(process):
    if process is None or process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=3)
    except PermissionError:
        # Some managed macOS environments reject process-group signals while
        # permitting a signal to the child itself. Do not silently leave it alive.
        process.terminate()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=3)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait(timeout=3)


def compute_final_score(final_state):
    """Partial official-rule score of both teams from the simulator's final table state.

    Uses the evaluation-only scoring of ``autonomy.scoring`` (stones, walls, throne-room arrival). Graal, PAMI,
    bombardment and vertical constructions are not modelled and count 0, so the result is flagged partial.
    This runs in the supervisor only: no controller ever receives the final state.
    """
    from autonomy.evaluation import world_truth
    from autonomy.scoring import score_both, score_pamis
    detail = score_both(world_truth(final_state))
    pamis = final_state.get('pamis', [])
    if pamis:
        for team in ('yellow', 'blue'):
            detail[team]['pami'] = score_pamis(pamis, team)
            detail[team]['total'] += detail[team]['pami']['points']
    return {'yellow': detail['yellow']['total'], 'blue': detail['blue']['total'], 'partial': True}, detail


def _pami_programs(config, sensor_config):
    """PAMI and team-station processes (docs/pami-integration.md).  Ports come from simulation.pami."""
    pamis, station = config.get('pamis', {}), config.get('station')
    if not pamis and station is None:
        return []
    if not isinstance(pamis, dict) or not sensor_config:
        raise ValueError('pamis must map PAMI ids to commands and requires sensor_config with simulation.pami')
    with open(ROOT / sensor_config if not os.path.isabs(sensor_config) else sensor_config, encoding='utf-8') as f:
        settings = json.load(f)['simulation'].get('pami', {})
    if not settings.get('enabled'):
        raise ValueError('pamis/station require simulation.pami.enabled in the sensor configuration')
    ids = [unit['id'] for unit in settings['units']]
    base = int(settings.get('base_port', 8780))
    out = []
    for pami_id, command in pamis.items():
        if pami_id not in ids:
            raise ValueError(f'unknown PAMI id {pami_id}')
        out.append((pami_id, _command(command), {'MATRIX_PAMI_ID': pami_id,
                                                 'MATRIX_PAMI_PORT': str(base + ids.index(pami_id))}))
    if station is not None:
        out.append(('station', _command(station), {
            'MATRIX_STATION_PORT': str(int(settings.get('station_command_port', 8790))),
            'MATRIX_STATION_CAMERA_PORT': str(int(settings.get('station_camera_port', 8791)))}))
    return out


def run(config):
    mode = config.get('mode', 'dual')
    if mode not in ('dual', 'idle', 'scripted'):
        raise ValueError('mode must be dual, idle or scripted')
    yellow = _command(config.get('yellow'))
    blue = _command(config.get('blue')) if mode == 'dual' else None
    programs = {team: _program(config.get(team + '_program'), team) for team in ('yellow', 'blue')}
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
    observation_path = config.get('observation_path')
    lossless_nonvisual = config.get('lossless_nonvisual', False)
    if not isinstance(lossless_nonvisual, bool) or (lossless_nonvisual and observation_path is None):
        raise ValueError('lossless_nonvisual requires an observation path')
    lossless_cameras = config.get('lossless_cameras', False)
    if not isinstance(lossless_cameras, bool) or (lossless_cameras and (observation_path is None or lossless_nonvisual)):
        raise ValueError('lossless_cameras requires an observation path and excludes lossless_nonvisual')
    if observation_path is not None and (not isinstance(observation_path, str) or not observation_path or mode != 'dual'):
        raise ValueError('observation_path requires dual mode and a new directory')
    hold_after_match = config.get('hold_after_match', False)
    if not isinstance(hold_after_match, bool) or (hold_after_match and not (config.get('dashboard', False) and mode == 'dual')):
        raise ValueError('hold_after_match must be a boolean and requires a dual-mode dashboard')
    final_score = config.get('final_score', bool(config.get('dashboard', False)) and mode == 'dual')
    if not isinstance(final_score, bool) or (final_score and mode not in ('dual', 'idle')):
        raise ValueError('final_score must be a boolean and requires dual or idle mode')
    sensor_config = config.get('sensor_config')
    if sensor_config is not None and (not isinstance(sensor_config, str) or not sensor_config):
        raise ValueError('invalid sensor configuration path')
    beacons = None
    if config.get('beacons'):
        from beacons.supervised import SupervisedBeacons
        beacons = SupervisedBeacons(config['beacons'], sensor_config, ROOT)
        if 'blue' in beacons.teams and mode != 'dual':
            raise ValueError('blue beacons require dual mode (the blue camera streams)')
        if config.get('headless', True):
            raise ValueError('beacons require headless=false: a headless simulator renders no camera image')
        sensor_config = str(beacons.sensor_config)
    pami_programs = _pami_programs(config, sensor_config)
    intent_env = {}
    intent_team = 'yellow'
    if pami_programs and sensor_config:
        with open(ROOT / sensor_config if not os.path.isabs(sensor_config) else sensor_config, encoding='utf-8') as f:
            intent_team = json.load(f)['simulation'].get('pami', {}).get('team', 'yellow')
    if config.get('intent'):
        # robot -> station intent link (MATCH-COORDINATION-001): one key, one UDP port, for the PAMI team only
        intent_key = secrets.token_hex(32)
        intent_port = _port(config.get('intent_port', 8795), 'intent_port', 65535)
        intent_env = {'MATRIX_INTENT_PORT': str(intent_port), 'MATRIX_INTENT_KEY': intent_key}
    nonce = secrets.token_hex(16)
    use_auth = config.get('controller_auth', True)
    if not isinstance(use_auth, bool):
        raise ValueError('controller_auth must be true or false')
    tokens = {team: secrets.token_hex(32) for team in ('yellow', 'blue')} if use_auth else {}
    fixed_fps = config.get('fixed_fps')
    if fixed_fps is not None:
        _port(fixed_fps, 'fixed_fps', 1000)
    # SIMULATION-BATCH-SCALE-001: lockstep virtual clock (batch/vclock.py) and extra child environment.
    vclock_config = config.get('virtual_clock')
    if vclock_config is not None:
        if not isinstance(vclock_config, dict) or set(vclock_config) - {'max_step_s', 'step_timeout_wall_s',
                                                                         'command_latency_s', 'trace', 'ordered', 'strict'}:
            raise ValueError('virtual_clock must be an object (max_step_s, step_timeout_wall_s, '
                             'command_latency_s, trace, ordered, strict)')
        if config.get('observation_path') is not None or config.get('dashboard'):
            raise ValueError('virtual_clock cannot be combined with observation recording or the dashboard')
        if fixed_fps is None:
            physics_hz = 120
            if config.get('sensor_config'):
                path = config['sensor_config']
                with open(ROOT / path if not os.path.isabs(path) else path, encoding='utf-8') as f:
                    physics_hz = int(json.load(f)['simulation'].get('physics_hz', 120))
            fixed_fps = physics_hz       # one physics tick per frame: the simulation runs as fast as the CPU allows
        tick_hz = fixed_fps
    godot_env = config.get('godot_env', {})
    if not isinstance(godot_env, dict) or any(not isinstance(k, str) or not isinstance(v, str) for k, v in godot_env.items()):
        raise ValueError('godot_env must map names to strings')
    config_env = config.get('env', {})
    if not isinstance(config_env, dict) or any(not isinstance(k, str) or not isinstance(v, str) for k, v in config_env.items()):
        raise ValueError('env must map names to strings')
    engine_args = config.get('engine_args', [])
    if not isinstance(engine_args, list) or any(not isinstance(item, str) or not item.startswith('--') for item in engine_args):
        raise ValueError('engine_args must be a list of Godot engine options (e.g. ["--disable-vsync"])')
    args = [godot, *engine_args]
    if fixed_fps is not None:
        args.extend(['--fixed-fps', str(fixed_fps)])
    dashboard = config.get('dashboard', False)
    if not isinstance(dashboard, bool) or (dashboard and config.get('headless', True)):
        raise ValueError('dashboard must be a boolean and requires headless=false')
    if config.get('headless', True):
        args.append('--headless')
    if vclock_config is not None:
        godot_flags = ['--virtual-clock']
        if vclock_config.get('command_latency_s'):
            godot_flags.append('--vclock-command-latency=' + repr(float(vclock_config['command_latency_s'])))
    args.extend(['--path', str(ROOT), '--', *(godot_flags if vclock_config is not None else []),
                 '--sensor-foundations', '--clean',
                 f'--command-port={command_port}', f'--stream-port={camera_port}',
                 f'--supervisor-port={supervisor_port}', f'--supervisor-nonce={nonce}'])
    extra_args = config.get('godot_args', [])
    if not isinstance(extra_args, list) or any(not isinstance(item, str) for item in extra_args):
        raise ValueError('godot_args must be a list of strings')
    evaluation_trace = config.get('evaluation_trace')
    if evaluation_trace is not None and (not isinstance(evaluation_trace, str) or not evaluation_trace or mode != 'dual' or '--evaluation' not in extra_args):
        raise ValueError('evaluation_trace requires dual mode and --evaluation')
    args.extend(extra_args)
    if dashboard:
        args.append('--dashboard')
        if config.get('dashboard_capture'):
            args.append('--dashboard-capture=' + str(config['dashboard_capture']))
    if use_auth:
        args.append('--controller-auth')
    if observation_path is not None:
        args.append('--lossless-cameras' if lossless_cameras else ('--lossless-observe' if lossless_nonvisual else '--observe-dual'))
    if sensor_config:
        args.append('--sensor-config=' + sensor_config)
    if mode == 'dual':
        args.append('--dual-robot')
    elif mode == 'idle':
        args.append('--dual-idle')
    processes = []
    sock = None
    stream = None
    observer = None
    truth_stream = None
    observer_drops = 0
    clock = None
    driver = None
    if vclock_config is not None:
        from batch.vclock import ClockServer, SITE_DIR
        clock = ClockServer()

    def child_env(env, name):
        env.update(config_env)
        if clock is not None:
            env['MATRIX_VCLOCK_ADDR'] = clock.address
            env['MATRIX_VCLOCK_NAME'] = name
            env['PYTHONPATH'] = SITE_DIR + (os.pathsep + env['PYTHONPATH'] if env.get('PYTHONPATH') else '')
        return env
    try:
        if evaluation_trace:
            truth_stream = open(evaluation_trace, 'x', encoding='utf-8')
        simulator_env = os.environ.copy()
        simulator_env.pop('MATRIX_ROBOT_TOKEN', None)
        simulator_env.pop('MATRIX_YELLOW_TOKEN', None)
        simulator_env.pop('MATRIX_BLUE_TOKEN', None)
        simulator_env.update(godot_env)
        if use_auth:
            simulator_env.update(MATRIX_YELLOW_TOKEN=tokens['yellow'], MATRIX_BLUE_TOKEN=tokens['blue'])
        simulator = subprocess.Popen(args, cwd=ROOT, env=simulator_env, start_new_session=True)
        processes.append(simulator)
        deadline = time.monotonic() + startup_timeout
        while True:
            if simulator.poll() is not None:
                raise RuntimeError(f'simulator exited during startup ({simulator.returncode})')
            try:
                sock = socket.create_connection(('127.0.0.1', supervisor_port), timeout=.5)
                if vclock_config is not None:      # a grant replies once its images are rendered: slow on a software GPU
                    sock.settimeout(float(vclock_config.get('step_timeout_wall_s', 20.0)) + 10.0)
                else:
                    sock.settimeout(35 if lossless_nonvisual or lossless_cameras else 2)
                break
            except OSError:
                if time.monotonic() >= deadline:
                    raise TimeoutError('simulator did not open supervisor endpoint')
                time.sleep(.05)
        stream = sock.makefile('rb')

        def request(action, **extra):
            sock.sendall((json.dumps({'action': action, 'nonce': nonce, **extra}) + '\n').encode())
            line = stream.readline(16_000_001)
            if not line or len(line) > 16_000_000 or not line.endswith(b'\n'):
                raise ConnectionError('invalid supervisor response')
            state = json.loads(line)
            if not state.get('ok'):
                raise ValueError('supervisor rejected ' + action)
            return state

        def read_status():
            state = request('status')
            if state.get('lifecycle') not in ('waiting', 'running', 'ended'):
                raise ValueError('invalid supervisor status')
            return state

        # Confirm the listening endpoint belongs to the process just spawned
        # before starting any controller. This nonce is not an OS isolation boundary.
        read_status()
        if observation_path is not None:
            info = request('observation_info')
            calibrations = {owner: {sensor: from_json(CameraCalibration, json.dumps(calibration))
                                    for sensor, calibration in cameras.items()}
                            for owner, cameras in info.get('calibrations', {}).items()}
            observer = MatchSessionRecorder(observation_path, match_session_id=info['session_id'],
                                            source_sessions=info['source_sessions'],
                                            configuration=info['configuration'], calibrations=calibrations)

        def drain_observations(*, drain_all=False):
            nonlocal observer_drops
            if observer is None:
                return
            types = {'imu': ImuSample, 'lidar': LidarScan, 'wheel_encoders': WheelEncoderSample}
            batches = 0
            while True:
                batch = request('observations')
                batches += 1
                observer_drops = max(observer_drops, batch['drops'])
                if batch.get('observation_error'):
                    raise RuntimeError('observation failed: ' + batch['observation_error'])
                for item in batch['items']:
                    if item['kind'] == 'measurement':
                        sensor = item['value']['metadata']['sensor_id']
                        kind = CameraFrame if 'camera_id' in item['value'] else types.get(sensor)
                        if kind is None:
                            raise ValueError('unsupported observed sensor')
                        observer.write(item['owner'], from_json(kind, json.dumps(item['value'])))
                    else:
                        observer.event(item['owner'], item['kind'], item['time'], item['value'])
                if not batch['remaining'] or (not drain_all and batches >= 4):
                    return

        def publish_score():
            # Scoring is informative: a failure is reported but never turns a finished match into an error.
            try:
                final = request('final_state')['final_state']
                score, detail = compute_final_score(final)
                request('show_result', score=score, detail=detail)
            except (ValueError, KeyError, ImportError, ConnectionError, OSError) as exc:
                print(f'supervisor: final score unavailable ({type(exc).__name__}: {exc})', file=sys.stderr, flush=True)
                return None
            print(json.dumps({'event': 'score', **score, 'detail': detail,
                              'collision_ticks': final.get('collision_ticks')}), flush=True)
            return {**score, 'detail': detail}

        if beacons is not None:
            beacons.start(tokens, station_team=beacons.pami_team, env_hook=child_env)
            print(json.dumps({'event': 'beacons', 'teams': beacons.teams, 'out': str(beacons.out)}), flush=True)
        controllers = {}
        for team, command in [('yellow', yellow), ('blue', blue)]:
            if command is None:
                continue
            env = os.environ.copy()
            for key in ('MATRIX_YELLOW_TOKEN', 'MATRIX_BLUE_TOKEN', 'MATRIX_ROBOT_TOKEN',
                        'MATRIX_PROGRAM_NAME', 'MATRIX_PROGRAM_VERSION', 'MATRIX_PROGRAM_AUTHOR'):
                env.pop(key, None)
            env.update(programs[team])
            if use_auth:
                env['MATRIX_ROBOT_TOKEN'] = tokens[team]
            env.update(MATRIX_TEAM=team,
                       MATRIX_COMMAND_PORT=str(command_port + (team == 'blue')),
                       MATRIX_CAMERA_PORT=str(camera_port + (3 if team == 'blue' else 0)))
            if beacons is not None:
                env.update(beacons.robot_env(team))
            env.pop('MATRIX_PAMI_TEAM', None)
            if pami_programs:
                # which team actually fields PAMIs (the robot's strategy values PAMI points only then)
                env['MATRIX_PAMI_TEAM'] = '1' if team == intent_team else '0'
            if intent_env and team == intent_team:
                env.update(intent_env)
            child_env(env, team)
            controllers[team] = subprocess.Popen(command, cwd=ROOT, env=env, start_new_session=True)
            processes.append(controllers[team])
        for name, command, extra_env in pami_programs:
            env = os.environ.copy()
            for key in ('MATRIX_YELLOW_TOKEN', 'MATRIX_BLUE_TOKEN', 'MATRIX_ROBOT_TOKEN'):
                env.pop(key, None)
            env.update(extra_env)
            if beacons is not None and name == 'station':
                env.update(beacons.station_env(beacons.pami_team))
            if intent_env and name == 'station':
                env.update(MATRIX_STATION_INTENT_PORT=intent_env['MATRIX_INTENT_PORT'],
                           MATRIX_STATION_INTENT_KEY=intent_env['MATRIX_INTENT_KEY'])
            child_env(env, name)
            controllers[name] = subprocess.Popen(command, cwd=ROOT, env=env, start_new_session=True)
            processes.append(controllers[name])
        if clock is not None:
            from batch.vclock import ClockDriver
            driver = ClockDriver(clock, lambda action, **kw: request(action, **kw), tick_hz,
                                 max_step_s=vclock_config.get('max_step_s', 0.1),
                                 step_timeout_wall_s=vclock_config.get('step_timeout_wall_s', 20.0),
                                 trace_path=vclock_config.get('trace'),
                                 # Several beacons feed one emulated radio: its seeded draws need a fixed arrival order.
                                 ordered=bool(vclock_config.get('ordered', beacons is not None)),
                                 strict=bool(vclock_config.get('strict', False)))
            clock.wait_for(list(controllers) + (beacons.process_names() if beacons is not None else []),
                           startup_timeout)
            driver.initial_barrier()
        started_at = None
        last_state = None
        next_truth_wall = 0.0
        while True:
            if simulator.poll() is not None:
                raise RuntimeError(f'simulator exited unexpectedly ({simulator.returncode})')
            for team, process in controllers.items():
                code = process.poll()
                if code is not None and code != 0:
                    raise RuntimeError(f'{team} controller exited with status {code}')
            state = driver.step() if driver is not None else read_status()
            if driver is not None and driver.violation():
                # Stop at once and publish no score: the rest of the match could not be used.
                print(json.dumps({'event': 'virtual_clock', **driver.summary()}), flush=True)
                raise RuntimeError(driver.violation())
            drain_observations(drain_all=state['lifecycle'] == 'ended')
            if state['lifecycle'] != last_state:
                print(json.dumps({'event': 'lifecycle', **state}), flush=True)
                last_state = state['lifecycle']
            now = time.monotonic()
            if truth_stream is not None and state['lifecycle'] == 'running' and now >= next_truth_wall:
                truth = request('evaluation_pose')
                truth_stream.write(json.dumps(truth, separators=(',', ':')) + '\n')
                truth_stream.flush()
                next_truth_wall = now + 0.1
            if state['lifecycle'] == 'ended':
                if state['end_reason'] != 'duration_elapsed':
                    raise RuntimeError('match ended: ' + state['end_reason'])
                if lossless_nonvisual or lossless_cameras:
                    barrier = request('observation_barrier')['barrier']
                    expected = {(row['owner'], row['sensor']): row['count'] for row in barrier['expected']}
                    expected_events = {(row['owner'], row['sensor']): row['count'] for row in barrier['expected_events']}
                    complete = observer.close(expected=expected, expected_events=expected_events,
                                              barrier_match_session_id=barrier['match_session_id'],
                                              source_dropped=max(observer_drops, barrier['drops']))
                    if not complete:
                        raise RuntimeError('recording failed completion accounting')
                if final_score:
                    state['score'] = publish_score()
                if driver is not None:
                    state['virtual_clock'] = driver.summary()
                    print(json.dumps({'event': 'virtual_clock', **state['virtual_clock']}), flush=True)
                if hold_after_match:
                    print('supervisor: match over, window kept open (Enter in the window or close it to quit)',
                          file=sys.stderr, flush=True)
                    while simulator.poll() is None:
                        time.sleep(.2)
                return state
            if state['lifecycle'] == 'running' and started_at is None:
                started_at = now
            if started_at is None and now >= deadline:
                raise TimeoutError('controllers did not become ready before startup deadline')
            if started_at is not None and now - started_at >= match_timeout:
                raise TimeoutError('match exceeded wall-clock deadline')
            if driver is None:
                time.sleep(.05)
    finally:
        if driver is not None:
            driver.close()
        if clock is not None:
            clock.close()
        try:
            if truth_stream is not None:
                truth_stream.close()
            if observer is not None:
                # No camera data or completion barrier: never mark complete.
                observer.close(source_dropped=observer_drops)
        finally:
            if stream is not None:
                stream.close()
            if sock is not None:
                sock.close()
            for process in reversed(processes):
                _stop(process)
            if beacons is not None:
                try:
                    print(json.dumps({'event': 'beacons_summary', 'teams': beacons.close()}), flush=True)
                except Exception as exc:  # reported, never hides the match result
                    print(f'supervisor: beacon summary unavailable ({type(exc).__name__}: {exc})', file=sys.stderr, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config', type=Path, help='JSON launch configuration')
    args = parser.parse_args()
    # A batch runner stops a match with SIGTERM: unwind through run()'s finally so that every child is terminated.
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    try:
        run(json.loads(args.config.read_text()))
    except (ValueError, OSError, RuntimeError, TimeoutError, json.JSONDecodeError) as exc:
        print(f'supervisor: {type(exc).__name__}: {exc}', file=sys.stderr)
        return 1
    finally:
        # CPU used by the simulator and the controllers (children waited for by _stop), for resource accounting.
        # Only on request (the batch runner): otherwise the last line of stdout stays the final match state.
        if os.environ.get('MATRIX_REPORT_RUSAGE') == '1':
            import resource
            usage = resource.getrusage(resource.RUSAGE_CHILDREN)
            print(json.dumps({'event': 'rusage', 'user_s': usage.ru_utime, 'sys_s': usage.ru_stime}), flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
