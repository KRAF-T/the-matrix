"""Run one autonomous match against the integrated simulator.

    python -m autonomy.run --config autonomy/configs/stage_a.json --out runs/stage_a_s0 --launch-godot --seed 0

The runner is the only place where the raw simulator connection exists.  It
hands the controller a restricted ``RobotInterface`` and gives the evaluation
probe (if ``--evaluation``) its own thread and output directory.
"""
from __future__ import annotations

import argparse
import copy
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import time
from dataclasses import fields
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from match_sdk import MatchRobot  # noqa: E402

from .acquisition import FaultConfig, FaultInjector  # noqa: E402
from .config import _dataclass_from, apply_bridge_limits, load_run_config, strategy_factory_from  # noqa: E402
from .controller import AutonomousController, ControllerConfig  # noqa: E402
from .estimator import EstimatorConfig  # noqa: E402
from .interface import RobotInterface  # noqa: E402
from .lidar import LidarConfig  # noqa: E402
from .recording import AsyncSessionRecorder, JsonlLog  # noqa: E402
from .strategy import StrategyConfig  # noqa: E402


def build_sim_config(run_cfg, seed):
    sim = run_cfg["simulator"]
    base = json.loads((REPO / sim["base_sensor_config"]).read_text())
    cfg = copy.deepcopy(base)
    for section, values in sim.get("overrides", {}).items():
        target = cfg.setdefault(section, {})
        for k, v in values.items():
            if isinstance(v, dict) and isinstance(target.get(k), dict):
                target[k] = {**target[k], **v}
            else:
                target[k] = v
    cfg["simulation"]["random_seed"] = int(seed)
    return cfg


def wait_port(port, timeout=60.0, process=None):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process is not None and process.poll() is not None:
            raise RuntimeError(f"simulator exited before opening port {port} (exit {process.returncode})")
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.5):
                return True
        except OSError:
            time.sleep(0.3)
    return False


def launch_godot(sim_config_path, command_port, stream_port, log_path, evaluation=True, headless=False, extra=(), engine_args=()):
    # Do not mistake an unrelated listener for the simulator we are about to launch.
    try:
        with socket.create_connection(("127.0.0.1", command_port), timeout=0.3):
            raise RuntimeError(f"command port {command_port} is already in use")
    except OSError:
        pass
    godot = shutil.which("godot") or "godot"
    args = [godot] + (["--headless"] if headless else []) + list(engine_args) + ["--path", str(REPO), "--", "--sensor-foundations", "--clean",
            f"--sensor-config={sim_config_path}", f"--command-port={command_port}", f"--stream-port={stream_port}"]
    if evaluation:
        args.append("--evaluation")
    args.extend(extra)
    log = open(log_path, "w")
    proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    # Probe the command port (a short connection before the match is harmless).
    if not wait_port(command_port, process=proc):
        proc.kill()
        raise RuntimeError(f"simulator did not open port {command_port}; see {log_path}")
    time.sleep(0.5)
    return proc, log


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--team", choices=("yellow", "blue"), default="yellow")
    ap.add_argument("--dual-robot", action="store_true", help="two-robot match: blue uses command port+1 and stream port+3 (run the blue program separately); ground truth is collected from the yellow connection")
    ap.add_argument("--launch-godot", action="store_true", help="start a private simulator instance for this run")
    ap.add_argument("--command-port", type=int, default=9766)
    ap.add_argument("--stream-port", type=int, default=9765)
    ap.add_argument("--no-evaluation", action="store_true", help="do not collect ground truth")
    ap.add_argument("--no-record", action="store_true", help="do not record the sensor session")
    ap.add_argument("--godot-arg", action="append", default=[], help="extra simulator argument, e.g. --godot-arg=--dashboard (repeatable)")
    ap.add_argument("--engine-arg", action="append", default=[], help="Godot engine argument placed before the project args, e.g. --engine-arg=--write-movie --engine-arg=out.avi (repeatable)")
    ap.add_argument("--max-wall-s", type=float, default=240.0)
    args = ap.parse_args(argv)

    run_cfg = load_run_config(args.config)
    apply_bridge_limits(run_cfg)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=False)
    sim_cfg = build_sim_config(run_cfg, args.seed)
    from beacons import deploy as beacon_deploy
    dp = beacon_deploy.section(run_cfg)
    if dp:
        beacon_deploy.apply_sim_config(sim_cfg, dp, args.stream_port)
    sim_cfg_path = out / "sim_config.json"
    sim_cfg_path.write_text(json.dumps(sim_cfg, indent=2))
    (out / "run_config.json").write_text(json.dumps({**run_cfg, "seed": args.seed}, indent=2))

    proc = log_file = None
    if args.launch_godot:
        proc, log_file = launch_godot(sim_cfg_path.resolve(), args.command_port, args.stream_port, out / "godot.log",
                                      evaluation=not args.no_evaluation, extra=list(run_cfg["simulator"].get("extra_args", [])) + (["--dual-robot"] if args.dual_robot else []) + list(args.godot_arg), engine_args=list(args.engine_arg))
    log = JsonlLog(out / "controller.jsonl")
    probe = recorder = controller = beacons = None
    status = "error"
    try:
        blue = args.team == "blue"
        sdk_robot = MatchRobot(args.team, command_port=args.command_port + (1 if blue else 0),
                               camera_port=args.stream_port + (3 if blue else 0), timeout=10.0)
        connection = sdk_robot.connection   # evaluation tooling only (probe); the controller gets the SDK
        try:
            source = sdk_robot.sensor_stream()
            log("calibrations", t=0.0, session_id=sdk_robot.session_id,
                calibrations={k: {"id": v.calibration_id, "parent": v.parent_frame, "w": v.width, "h": v.height}
                              for k, v in sdk_robot.camera_calibrations.items()})
            if not args.no_record:
                recorder = AsyncSessionRecorder(out / "session", sdk_robot.configuration, sdk_robot.camera_calibrations,
                                                {"session_id": sdk_robot.session_id, "run": out.name, "seed": args.seed},
                                                sensors=run_cfg.get("record_sensors"))
            if not args.no_evaluation:
                from .evaluation import GroundTruthProbe   # evaluation-only; never given to the controller
                probe = GroundTruthProbe(connection, out / "evaluation" / "ground_truth.jsonl")
            robot = RobotInterface(sdk_robot)
            if dp and dp["mode"] == "distributed":
                beacons = beacon_deploy.BeaconDeployment(dp, args.team, sdk_robot.camera_calibrations,
                                                         connection.auth_token, args.stream_port, out / "beacons")
            faults = FaultInjector(FaultConfig.from_dict(run_cfg.get("faults"))) if run_cfg.get("faults") else None
            controller = AutonomousController(
                robot, source, sdk_robot.camera_calibrations, sdk_robot.configuration, log, recorder=recorder,
                strategy_config=_dataclass_from(StrategyConfig, run_cfg.get("strategy")),
                estimator_config=_dataclass_from(EstimatorConfig, run_cfg.get("estimator")),
                lidar_config=_dataclass_from(LidarConfig, run_cfg.get("lidar")),
                controller_config=_dataclass_from(ControllerConfig, {**(run_cfg.get("controller") or {}),
                                                                     **(beacon_deploy.controller_overrides(dp) if dp else {}),
                                                                     "team": args.team, "robot_tag_id": sdk_robot.marker_id}),
                faults=faults, imu_mount=sdk_robot.imu_mount, gravity=sdk_robot.gravity_m_s2 or 9.8,
                strategy_factory=strategy_factory_from(run_cfg),
                observation_source=beacons.receiver if beacons else None)
            if probe:
                probe.start()
            controller.run(max_wall_s=args.max_wall_s)
            status = "completed"
            if probe:
                time.sleep(0.2)
        finally:
            if probe:
                probe.close()
            if beacons:
                beacons.close()
            sdk_robot.close()
    except KeyboardInterrupt:
        status = "interrupted"
    except Exception as exc:  # recorded, not hidden
        log("runner_error", error=repr(exc))
        status = f"error: {exc!r}"
        raise
    finally:
        summary = controller.summary() if controller else {}
        summary["runner_status"] = status
        if beacons:
            summary["distributed_perception"] = beacons.summary()
        if recorder:
            recorder.close()
            summary["recording"] = {"written": recorder.written, "dropped": recorder.dropped,
                                    "error": repr(recorder.error) if recorder.error else None}
        if probe:
            summary["ground_truth_probe"] = {"samples": probe.samples, "errors": probe.errors}
        (out / "summary.json").write_text(json.dumps(summary, indent=2, default=str))
        log.close()
        if proc:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
                proc.wait(timeout=10)
            except Exception:
                proc.kill()
            log_file.close()
    if not args.no_evaluation:
        from .evaluation import compute_metrics
        metrics = compute_metrics(out)
        (out / "metrics.json").write_text(json.dumps(metrics, indent=2, default=str))
        print(json.dumps({k: metrics.get(k) for k in ("classification", "success", "grasp_success", "placement_success",
                                                      "arrival", "position_error_m", "alignment_before_grasp",
                                                      "completion_time_s", "first_failure", "score")}, indent=1, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
