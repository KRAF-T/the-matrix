"""Campaign description: expansion into tasks and construction of one isolated match configuration.

A campaign file (JSON) lists what to run; nothing in it changes a match strategy. Strategies are launched exactly as
the supervisor launches them today (argument arrays), with a few placeholders for per-match paths.

    {
      "name": "scale-validation",
      "godot": "godot",
      "sensor_config": "examples/configs/stack-fast-mirror-nominal.json",     # default for every scenario
      "strategies": {"stack": {"yellow": [".venv/bin/python", "-m", "autonomy.program", "--config", "...", "--log",
                                          "{log_dir}/yellow.jsonl"], "blue": [...]}},
      "scenarios": {"nominal": {}, "stress": {"simulation": {"dynamics_profile": "stress"}}},
      "profiles": {"reference": {"clock": "realtime", "headless": false}, "fast": {"clock": "virtual", ...}},
      "seeds": [1, 2, 3], "repeats": 10,
      "matrix": [...]                      # optional: explicit rows instead of the full product
      "limits": {"match_timeout_wall_s": 400, "max_rss_mb": 8000}
    }

A campaign may instead name a ``builder`` ("module:function"), called as ``function(strategy, scenario, seed, out)`` and
returning the path of a supervisor configuration, as the match benches of the repository do
(``examples.match_coordination.matrix:build``). The scenarios and strategies are then only names passed to it; the
runner keeps the clock, rendering and isolation: it moves every port, output directory and log into the match directory.

Placeholders in strategy commands and in profile ``supervisor`` / ``godot_args`` values: ``{run_dir}``, ``{log_dir}``,
``{seed}``, ``{team}`` (strategy commands only), ``{python}``.
"""
from __future__ import annotations

import copy
import importlib
import itertools
import json
import os
import socket
import sys
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PORT_STRIDE = 64          # ports reserved per worker slot: command(2), camera(2+3), supervisor, PAMI, station, beacons

PROFILE_KEYS = {'clock', 'headless', 'render_main', 'cameras', 'display', 'engine_args', 'godot_args', 'godot_env', 'env',
                'sensor_overlay', 'virtual_clock', 'supervisor', 'fidelity', 'description', 'evaluation', 'trace_every', 'tick_log', 'perf_log', 'controller_threads', 'hashseed'}
LIMIT_KEYS = {'match_timeout_wall_s', 'startup_timeout_wall_s', 'task_timeout_wall_s', 'max_rss_mb', 'cpus_per_match',
              'nice', 'sample_interval_s'}


def deep_merge(base, overlay):
    out = copy.deepcopy(base)
    for key, value in overlay.items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = deep_merge(out[key], value)
        else:
            out[key] = copy.deepcopy(value)
    return out


@dataclass(frozen=True)
class Task:
    scenario: str
    strategy: str
    profile: str
    seed: int
    repeat: int

    @property
    def id(self):
        return f'{self.scenario}__{self.strategy}__{self.profile}__s{self.seed}__r{self.repeat}'


def validate(campaign):
    for key in ('strategies', 'scenarios', 'profiles'):
        if not isinstance(campaign.get(key), dict) or not campaign[key]:
            raise ValueError(f'campaign needs a non-empty "{key}" object')
    built = 'builder' in campaign
    for name, strategy in ({} if built else campaign['strategies']).items():
        for team in ('yellow', 'blue'):
            command = strategy.get(team)
            if team == 'blue' and strategy.get('mode', 'dual') != 'dual':
                continue
            if not isinstance(command, list) or not command or any(not isinstance(c, str) for c in command):
                raise ValueError(f'strategy {name}: "{team}" must be an argument array')
    for name, profile in campaign['profiles'].items():
        unknown = set(profile) - PROFILE_KEYS
        if unknown:
            raise ValueError(f'profile {name}: unknown keys {sorted(unknown)}')
        if profile.get('clock', 'realtime') not in ('realtime', 'virtual'):
            raise ValueError(f'profile {name}: clock must be realtime or virtual')
    unknown = set(campaign.get('limits', {})) - LIMIT_KEYS
    if unknown:
        raise ValueError(f'unknown limits {sorted(unknown)}')
    for name, strategy in campaign['strategies'].items():
        for profile_name, profile in campaign['profiles'].items():
            if profile.get('clock') == 'virtual' and any(
                    not (os.path.basename(c[0]).startswith('python') or c[0].endswith('/python') or c[0].endswith('python3'))
                    for c in (strategy.get('yellow'), strategy.get('blue')) if c and not built):
                raise ValueError(f'profile {profile_name} uses the virtual clock, which only supports Python programs '
                                 f'(strategy {name} launches a different executable)')


def expand(campaign):
    validate(campaign)
    seeds = campaign.get('seeds', [0])
    repeats = int(campaign.get('repeats', 1))
    rows = campaign.get('matrix')
    if rows is None:
        rows = [{'scenario': s, 'strategy': t, 'profile': p}
                for s, t, p in itertools.product(campaign['scenarios'], campaign['strategies'], campaign['profiles'])]
    tasks = []
    for row in rows:
        for key, section in (('scenario', 'scenarios'), ('strategy', 'strategies'), ('profile', 'profiles')):
            if row[key] not in campaign[section]:
                raise ValueError(f'matrix row refers to unknown {key} {row[key]!r}')
        for seed in row.get('seeds', seeds):
            for repeat in range(int(row.get('repeats', repeats))):
                tasks.append(Task(row['scenario'], row['strategy'], row['profile'], int(seed), repeat))
    ids = [t.id for t in tasks]
    if len(ids) != len(set(ids)):
        raise ValueError('the matrix produces duplicate tasks')
    return tasks


def port_is_free(port):
    with socket.socket() as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind(('127.0.0.1', port))
        except OSError:
            return False
    return True


def ports_for_slot(base, slot, used_blocks=()):
    """First free block for this slot. Blocks are disjoint per slot; a busy port moves the slot to the next block."""
    block = slot
    while True:
        first = base + block * PORT_STRIDE
        if first + PORT_STRIDE > 65000:
            raise RuntimeError('no free port block')
        ports = {'command': first, 'camera': first + 8, 'supervisor': first + 16, 'pami_base': first + 20,
                 'station_command': first + 24, 'station_camera': first + 25,
                 'beacon_cameras': first + 32, 'beacon_udp': first + 46}       # TCP +32..+45, UDP +46..+63
        wanted = [first, first + 1, first + 8, first + 11, first + 16, first + 20, first + 21, first + 24, first + 25,
                  *(first + 32 + i for i in (0, 1, 2, 3, 10, 11, 12, 13))]
        if block not in used_blocks and all(port_is_free(p) for p in wanted):
            return block, ports
        block += 1


def _fill(value, fields):
    if isinstance(value, str):
        return value.format(**fields)
    if isinstance(value, list):
        return [_fill(v, fields) for v in value]
    if isinstance(value, dict):
        return {k: _fill(v, fields) for k, v in value.items()}
    return value


THREAD_VARIABLES = ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS',
                    'NUMEXPR_NUM_THREADS', 'OPENCV_FOR_THREADS_NUM')


def scenario_beacons(campaign, strategy, scenario):
    """The ``beacons`` section of a match: the strategy's (or the campaign's), overlaid by the scenario's."""
    base = strategy.get('beacons', campaign.get('beacons'))
    return None if not base else deep_merge(base, scenario.get('beacons', {}))


def _seeded_radio(beacons, seed):
    """Each task seed draws its own radio losses and jitter; the configured ``seed`` stays the base of the stream."""
    out = copy.deepcopy(beacons)
    sections = [out, *out.get('teams_override', {}).values()]
    for section in sections:
        for key in ('network', 'network_reverse'):
            if key in section:
                section[key]['seed'] = int(section[key].get('seed', 0)) + 1000 * seed
    return out


def controller_env(profile, clock, fields, task):
    """Environment of every program of a match (robots, PAMIs, station): never of the simulator.

    With the virtual clock the interpreter's string hashing is pinned (PYTHONHASHSEED=0): a set of strings otherwise
    iterates in a different order in each process, which is a decision-order difference the clock cannot remove.
    ``controller_threads`` caps BLAS/OpenMP/OpenCV worker threads: it removes thread-count dependent floating-point
    summation order and the CPU oversubscription of many programs on one host."""
    env = {'MATRIX_RUN_ID': task.id}
    if clock == 'virtual':
        env['PYTHONHASHSEED'] = '0'
    if 'hashseed' in profile:
        env['PYTHONHASHSEED'] = str(profile['hashseed'])
    if profile.get('controller_threads'):
        env.update({name: str(int(profile['controller_threads'])) for name in THREAD_VARIABLES})
    env.update(_fill(profile.get('env', {}), fields))
    return env


def _build_external(task, campaign, run_dir, ports, fields):
    """A bench's own configuration, isolated: its ports, output paths and seeds of the radio replaced."""
    module, _, function = campaign['builder'].partition(':')
    bench = run_dir / 'bench'
    path = getattr(importlib.import_module(module), function)(task.strategy, task.scenario, task.seed, bench)
    config = json.loads(Path(path).read_text(encoding='utf-8'))
    profile = campaign['profiles'][task.profile]
    sensor_file = Path(config['sensor_config'])
    sensors = json.loads(sensor_file.read_text(encoding='utf-8'))
    if isinstance(sensors['simulation'].get('pami'), dict):
        sensors['simulation']['pami'].update(base_port=ports['pami_base'], station_command_port=ports['station_command'],
                                             station_camera_port=ports['station_camera'])
    sensor_file.write_text(json.dumps(sensors, indent=1), encoding='utf-8')
    config.update(command_port=ports['command'], camera_port=ports['camera'], supervisor_port=ports['supervisor'])
    if config.get('beacons'):
        config['beacons'].update(base_port=ports['beacon_cameras'], udp_base_port=ports['beacon_udp'],
                                 out_dir=str(run_dir / 'beacons'))
    if config.get('intent'):
        config['intent_port'] = ports['beacon_udp'] + 17
    return _finish(config, task, campaign, profile, run_dir, fields)


def _finish(config, task, campaign, profile, run_dir, fields):
    """Profile settings that apply to every configuration: clock, rendering, traces, environment."""
    limits = campaign.get('limits', {})
    clock = profile.get('clock', 'realtime')
    godot_args = ['--physics-trace={}:every={}'.format(run_dir / 'physics_trace.jsonl', int(profile.get('trace_every', 6)))]
    if profile.get('tick_log'):
        godot_args.append('--tick-log={}'.format(run_dir / 'tick_log.jsonl'))
    if profile.get('perf_log'):
        godot_args.append('--perf-log=' + str(run_dir / 'perf.jsonl'))
    if profile.get('render_main') is False:
        godot_args.append('--render-main=0')
    if profile.get('evaluation', config.get('mode', 'dual') == 'dual'):
        godot_args.append('--evaluation')
    config['godot_args'] = godot_args + _fill(profile.get('godot_args', []), fields)
    config['godot'] = campaign.get('godot', 'godot')
    config['env'] = {**config.get('env', {}), **controller_env(profile, clock, fields, task)}
    config['headless'] = bool(profile.get('headless', False))
    config['startup_timeout_wall_s'] = limits.get('startup_timeout_wall_s', 90)
    config['match_timeout_wall_s'] = limits.get('match_timeout_wall_s', 400)
    if profile.get('engine_args'):
        config['engine_args'] = profile['engine_args']
    elif not config['headless']:
        config['engine_args'] = ['--disable-vsync']
    if profile.get('godot_env'):
        config['godot_env'] = _fill(profile['godot_env'], fields)
    if clock == 'virtual':
        # Campaigns are strict unless the profile says otherwise: a forced barrier invalidates the match.
        config['virtual_clock'] = {'trace': str(run_dir / 'clock_trace.jsonl'), 'strict': True,
                                   **profile.get('virtual_clock', {})}
    config.update(_fill(profile.get('supervisor', {}), fields))
    return config


def build(task, campaign, run_dir: Path, ports):
    """Write the sensor configuration of this match and return its supervisor configuration (a dict)."""
    profile = campaign['profiles'][task.profile]
    strategy = campaign['strategies'][task.strategy]
    scenario = campaign['scenarios'][task.scenario]
    limits = campaign.get('limits', {})
    log_dir = run_dir / 'logs'
    log_dir.mkdir(parents=True, exist_ok=True)
    fields = {'run_dir': str(run_dir), 'log_dir': str(log_dir), 'seed': task.seed, 'python': sys.executable}

    if 'builder' in campaign:
        return _build_external(task, campaign, run_dir, ports, fields)

    sensor_path = scenario.get('sensor_config', strategy.get('sensor_config', campaign.get('sensor_config')))
    if sensor_path is None:
        raise ValueError('no sensor_config for ' + task.id)
    sensor_path = sensor_path.removeprefix('res://')
    sensors = json.loads((ROOT / sensor_path).read_text(encoding='utf-8'))
    sim = sensors['simulation']
    sim['random_seed'] = task.seed
    if isinstance(sim.get('pami'), dict):
        sim['pami']['random_seed'] = task.seed
        sim['pami'].update(base_port=ports['pami_base'], station_command_port=ports['station_command'],
                           station_camera_port=ports['station_camera'])
    sensors = deep_merge(sensors, {k: v for k, v in scenario.items() if k not in ('sensor_config', 'beacons')})
    cameras = profile.get('cameras')
    if cameras == 'off':
        sensors = deep_merge(sensors, {'simulation': {
            'cameras': {k: {'enabled': False} for k in ('central', 'lateral', 'robot', 'central_blue')},
            'blue_cameras': {k: {'enabled': False} for k in ('central', 'lateral', 'robot')},
            'central_camera_owner': 'none'}})
    elif cameras not in (None, 'on'):
        raise ValueError('profile cameras must be "on" or "off"')
    sensors = deep_merge(sensors, profile.get('sensor_overlay', {}))
    sensors['simulation']['random_seed'] = task.seed
    sensor_file = run_dir / 'sensors.json'
    sensor_file.write_text(json.dumps(sensors, indent=1), encoding='utf-8')

    clock = profile.get('clock', 'realtime')
    headless = bool(profile.get('headless', False))
    godot_args = ['--physics-trace={}:every={}'.format(run_dir / 'physics_trace.jsonl', int(profile.get('trace_every', 6)))]
    if profile.get('tick_log'):
        godot_args.append('--tick-log={}'.format(run_dir / 'tick_log.jsonl'))
    if profile.get('perf_log'):
        godot_args.append('--perf-log=' + str(run_dir / 'perf.jsonl'))
    if profile.get('render_main') is False:
        godot_args.append('--render-main=0')
    if profile.get('evaluation', strategy.get('mode', 'dual') == 'dual'):
        godot_args.append('--evaluation')
    godot_args += _fill(profile.get('godot_args', []), fields)
    config = {
        'mode': strategy.get('mode', 'dual'),
        'yellow': _fill(strategy['yellow'], {**fields, 'team': 'yellow'}),
        'sensor_config': str(sensor_file),
        'command_port': ports['command'], 'camera_port': ports['camera'], 'supervisor_port': ports['supervisor'],
        'headless': headless,
        'final_score': True,
        'startup_timeout_wall_s': limits.get('startup_timeout_wall_s', 90),
        'match_timeout_wall_s': limits.get('match_timeout_wall_s', 400),
        'godot': campaign.get('godot', 'godot'),
        'godot_args': godot_args,
        'env': controller_env(profile, clock, fields, task),
    }
    if strategy.get('mode', 'dual') == 'dual':
        config['blue'] = _fill(strategy['blue'], {**fields, 'team': 'blue'})
    if 'pamis' in strategy:
        config['pamis'] = _fill(strategy['pamis'], fields)
    if 'station' in strategy:
        config['station'] = _fill(strategy['station'], fields)
    if strategy.get('intent'):            # robot -> station link (MATCH-COORDINATION-001): one UDP port per match
        config['intent'] = True
        config['intent_port'] = ports['beacon_udp'] + 17
    beacons = scenario_beacons(campaign, strategy, scenario)
    if beacons:
        if headless:
            raise ValueError(f'profile {task.profile}: beacons need headless=false (they read camera images)')
        if cameras == 'off':
            raise ValueError(f'profile {task.profile}: beacons need cameras')
        beacons = _seeded_radio(beacons, task.seed)
        beacons.update(base_port=ports['beacon_cameras'], udp_base_port=ports['beacon_udp'],
                       out_dir=str(run_dir / 'beacons'))
        config['beacons'] = beacons
    if not headless:
        config['engine_args'] = profile.get('engine_args', ['--disable-vsync'])
    elif profile.get('engine_args'):
        config['engine_args'] = profile['engine_args']
    if profile.get('godot_env'):
        config['godot_env'] = _fill(profile['godot_env'], fields)
    if clock == 'virtual':
        # Campaigns are strict unless the profile says otherwise: a forced barrier invalidates the match.
        config['virtual_clock'] = {'trace': str(run_dir / 'clock_trace.jsonl'), 'strict': True,
                                   **profile.get('virtual_clock', {})}
    config.update(_fill(profile.get('supervisor', {}), fields))
    return config
