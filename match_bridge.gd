extends Node

const MAX_LINE := 4096
var server := TCPServer.new()
var client: StreamPeerTCP
var buffer := PackedByteArray()
var arena: Node
var second_robot := false
var auth_token := ""
var authenticated := false
var auth_deadline_us := 0
## What the connected program says about itself ("identify" action): name, language, version, author. Shown by the
## dashboard; empty when not given, forgotten on disconnect.
const PROGRAM_FIELDS := ["name", "language", "version", "author"]
const PROGRAM_FIELD_MAX := 48
var program_info := {}
## Virtual clock, two robots: the reply to "start" is held until both programs are ready, so that both learn of the
## start at the same virtual instant whichever request arrived first. Without this the first one sleeps one polling
## period and begins 50 ms after the other, or not, depending on the machine's load.
const START_HOLD_MS := 8000   # below the SDK's socket timeout; expiring is reported and invalidates a strict run
var held_start := {}
var held_start_since_ms := 0
# Instrumentation (perf_probe.gd, active with --perf-log=): poll gap, service time, reception-to-application latency.
var last_poll_us := 0
var pending_apply_us := 0
var pending_apply_sim := 0.0
## Motion commands waiting for the next physics tick (used when arena.bridge_physics_poll is on). Bounded: a
## controller cannot queue more than MOTION_QUEUE_LIMIT commands between two ticks; the oldest are dropped (only
## the latest matters, each one replaces the previous). Each entry keeps its reception stamps.
const MOTION_QUEUE_LIMIT := 8
var motion_queue: Array[Dictionary] = []
var motion_dropped := 0
var motion_superseded := 0


func start(scene: Node, port: int, second := false, token := "") -> Error:
	arena = scene
	second_robot = second
	auth_token = token
	return server.listen(port, "127.0.0.1")


func team() -> String:
	return "blue" if second_robot else "yellow"


## Called by the arena right after the physics tick that used this robot's latest motion command.
func note_applied() -> void:
	if pending_apply_us == 0:
		return
	arena.perf.add("cmd_apply_ms." + team(), (Time.get_ticks_usec() - pending_apply_us) / 1000.0)
	arena.perf.add("cmd_apply_sim_ms." + team(), (arena.simulation_time - pending_apply_sim) * 1000.0)
	pending_apply_us = 0


func _ready() -> void:
	# Serve requests before the arena's physics step of the same tick, so that a command received during this
	# tick is applied by it (see apply_motion).
	process_physics_priority = -10


func _physics_process(_delta: float) -> void:
	if arena != null and arena.bridge_physics_poll:
		poll()


func _process(_delta: float) -> void:
	poll()


## Both programs are ready and the table has settled: a program answered during the settle ticks would send its
## first commands at a tick that depends on how fast it started.
func start_is_due() -> bool:
	return arena.match_started and arena.physics_tick >= arena.vclock_settle_ticks


## Zero this robot's motion and forget queued commands (disconnect, oversized input).
func clear_motion() -> void:
	motion_queue.clear()
	if second_robot:
		arena.other_drive = Vector3.ZERO
		arena.other_wheels = PackedFloat32Array()
	else:
		arena.remote_drive = Vector3.ZERO
		arena.remote_wheels = PackedFloat32Array()


## Store a validated motion command: queued for the next physics tick, or applied at once (legacy behaviour).
func submit_motion(kind: String, drive: Vector3, wheels: PackedFloat32Array) -> void:
	var entry := {"kind": kind, "drive": drive, "wheels": wheels, "rx_us": Time.get_ticks_usec(),
		"rx_sim": arena.simulation_time, "rx_tick": arena.physics_tick}
	if not arena.bridge_physics_poll:
		write_motion(entry)
		return
	motion_queue.append(entry)
	while motion_queue.size() > MOTION_QUEUE_LIMIT:
		motion_queue.pop_front()
		motion_dropped += 1
		arena.perf.count("motion_dropped." + team())


## Called by the arena at the start of every physics tick, for both robots before either moves: the latest
## queued command takes effect at this tick; older ones received during the same interval are superseded.
func apply_motion() -> void:
	if motion_queue.is_empty():
		return
	if not arena.match_started or arena.match_ended or arena.recording_state in ["aborted", "finalizing"]:
		motion_queue.clear()
		return
	if arena.vclock_command_latency_s > 0.0:
		# Modelled command latency, in simulated seconds: a command only takes effect once it is old enough.
		var due: Array[Dictionary] = []
		var later: Array[Dictionary] = []
		for queued in motion_queue:
			if float(queued.rx_sim) + arena.vclock_command_latency_s <= arena.simulation_time + 1e-9:
				due.append(queued)
			else:
				later.append(queued)
		motion_queue = later
		if due.is_empty():
			return
		motion_superseded += due.size() - 1
		write_motion(due.back())
		return
	motion_superseded += motion_queue.size() - 1
	if motion_queue.size() > 1:
		arena.perf.count("motion_superseded." + team(), motion_queue.size() - 1)
	var entry: Dictionary = motion_queue.back()
	motion_queue.clear()
	write_motion(entry)
	if arena.perf.enabled:
		arena.perf.add("cmd_queue_ms." + team(), (Time.get_ticks_usec() - int(entry.rx_us)) / 1000.0)
		arena.perf.add("cmd_queue_ticks." + team(), float(arena.physics_tick - int(entry.rx_tick)))


func write_motion(entry: Dictionary) -> void:
	var kind: String = entry.kind
	var drive: Vector3 = entry.drive
	var wheels: PackedFloat32Array = entry.wheels
	if second_robot:
		arena.other_drive = drive
		arena.other_wheels = wheels
		arena.other_deadline = 0.0 if kind == "stop" else arena.simulation_time + 0.5
	else:
		arena.remote_drive = drive
		arena.remote_wheels = wheels
		arena.remote_deadline = 0.0 if kind == "stop" else (arena.simulation_time if arena.sensor_mode else Time.get_ticks_msec() / 1000.0) + 0.5
	if arena.perf.enabled:
		pending_apply_us = int(entry.rx_us)
		pending_apply_sim = float(entry.rx_sim)


func poll() -> void:
	if arena != null and arena.perf.enabled:
		var now := Time.get_ticks_usec()
		if last_poll_us > 0 and client != null:
			arena.perf.add("bridge_poll_gap_ms." + team(), (now - last_poll_us) / 1000.0)
		last_poll_us = now
	if client == null:
		if server.is_connection_available():
			client = server.take_connection()
			client.set_no_delay(true)
			authenticated = auth_token.is_empty()
			auth_deadline_us = Time.get_ticks_usec() + 5000000
			held_start = {}
			buffer.clear()
			program_info = {}
		return
	if client.poll() != OK or client.get_status() != StreamPeerTCP.STATUS_CONNECTED:
		if authenticated:
			arena.observe("match", "lifecycle", {"state": "controller_disconnected", "owner": "blue" if second_robot else "yellow"})
		clear_motion()
		if arena.dual_robot and not arena.match_started and not (second_robot and arena.dual_idle_opponent):
			arena.controller_ready[1 if second_robot else 0] = false
		if arena.recording_state == "active":
			arena.abort_recording("command client disconnected")
		client = null
		buffer.clear()
		program_info = {}
		return
	if not authenticated and Time.get_ticks_usec() >= auth_deadline_us:
		client.disconnect_from_host()
		return
	if not held_start.is_empty():
		var expired := Time.get_ticks_msec() - held_start_since_ms >= START_HOLD_MS
		if not (start_is_due() or arena.match_ended or expired):
			return
		if expired and not start_is_due():
			arena.vclock_start_hold_expired = true
		var release := {"action": "status", "sensor_only": held_start.get("sensor_only", false)}
		held_start = {}
		handle(JSON.stringify(release))
		return
	var available := client.get_available_bytes()
	if available > MAX_LINE - buffer.size():
		client.disconnect_from_host()
		clear_motion()
		return
	if available > 0:
		var result := client.get_data(available)
		if result[0] != OK:
			client.disconnect_from_host()
			return
		buffer.append_array(result[1])
		if buffer.size() > MAX_LINE:
			client.disconnect_from_host()
			clear_motion()
			return
		while true:
			var newline := buffer.find(10)
			if newline < 0:
				break
			var line := buffer.slice(0, newline).get_string_from_utf8()
			buffer = buffer.slice(newline + 1)
			handle(line)
			if not held_start.is_empty():
				return
			if client.get_status() != StreamPeerTCP.STATUS_CONNECTED:
				return


func handle(line: String) -> void:
	var service_start := Time.get_ticks_usec()
	handle_line(line)
	if arena.perf.enabled:
		arena.perf.add("bridge_service_ms." + team(), (Time.get_ticks_usec() - service_start) / 1000.0)
		arena.perf.count("bridge_requests." + team())


func handle_line(line: String) -> void:
	arena.check_ready_timeout()
	var parsed: Variant = JSON.parse_string(line)
	if not authenticated:
		if parsed is Dictionary and parsed.get("action") == "authenticate" and parsed.get("token") == auth_token:
			authenticated = true
			client.put_data("{\"ok\":true}\n".to_utf8_buffer())
		else:
			client.put_data("{\"ok\":false,\"error\":\"authentication failed\"}\n".to_utf8_buffer())
			client.disconnect_from_host()
		return
	if arena.tick_log != null and parsed is Dictionary:
		arena.tick_log.command(team(), parsed)
	var error := ""
	if not parsed is Dictionary:
		error = "commande JSON invalide"
	else:
		var command: Dictionary = parsed
		var action := str(command.get("action", ""))
		if second_robot and arena.dual_idle_opponent and action in ["start", "drive", "wheels", "gripper"]:
			action = "idle_opponent_read_only"
		# Ground-truth evaluation (dev tooling, never given to a controller) stays available for the yellow
		# probe in every dual mode (it is read-only and reports both robots); the blue connection never gets it.
		var idle_evaluation: bool = action == "evaluation" and not second_robot
		if arena.dual_robot and not idle_evaluation and action in ["evaluation", "camera_truth", "recording_mode", "recording_barrier"]:
			action = "unsupported_second_sensor"
		if second_robot and action not in ["idle_opponent_read_only", "start", "drive", "wheels", "gripper", "stop", "status", "clock_sync", "identify", "calibrations", "sensor_samples", "encoder_samples", "hardware_samples"]:
			action = "unsupported_second_sensor"
		match action:
			"idle_opponent_read_only":
				error = "idle opponent does not accept commands"
			"start":
				if not arena.match_started and not arena.match_ended and arena.recording_state != "aborted" and arena.recording_state != "finalizing":
					if arena.dual_robot:
						if arena.ready_deadline_us == 0 and arena.ready_timeout_s > 0.0:
							arena.ready_deadline_us = Time.get_ticks_usec() + ceili(arena.ready_timeout_s * 1000000.0)
						arena.controller_ready[1 if second_robot else 0] = true
						arena.match_started = arena.controller_ready[0] and arena.controller_ready[1]
					else:
						arena.match_started = true
					if arena.match_started:
						arena.observe("match", "lifecycle", {"state": "started"})
					if arena.match_started and arena.evaluation_enabled:
						arena.evaluation_events.append({"type": "match_started", "time_s": arena.simulation_time})
				else:
					error = "match déjà démarré"
			"drive":
				var forward: Variant = command.get("forward")
				var right: Variant = command.get("right")
				var turn: Variant = command.get("turn")
				if not is_number(forward) or not is_number(right) or not is_number(turn):
					error = "vitesses invalides"
				elif not arena.match_started or arena.match_ended or arena.recording_state in ["aborted", "finalizing"]:
					error = "match inactif"
				else:
					var drive := Vector3(clampf(float(right), -1, 1), clampf(float(forward), -1, 1), clampf(float(turn), -1, 1))
					submit_motion("drive", drive, PackedFloat32Array())
			"wheels":
				var names := ["fl", "rl", "fr", "rr"]
				var values := PackedFloat32Array()
				for wheel_name in names:
					var v: Variant = command.get(wheel_name)
					if not is_number(v) or not is_finite(float(v)):
						error = "vitesses de roues invalides"
						break
					values.append(clampf(float(v), -1, 1))
				if error.is_empty() and (not arena.match_started or arena.match_ended or arena.recording_state in ["aborted", "finalizing"]):
					error = "match inactif"
				if error.is_empty():
					submit_motion("wheels", Vector3.ZERO, values)
			"gripper":
				if not arena.match_started or arena.match_ended or arena.recording_state in ["aborted", "finalizing"]:
					error = "match inactif"
				else:
					var actuator: Node = arena.other_gripper if second_robot else arena.gripper
					match str(command.get("command", "")):
						"open": actuator.open()
						"close": actuator.close()
						"lift": actuator.lift_clearance()
						"lift_stack":
							if not actuator.has_method("lift_stack"):
								error = "levage de pile non configuré"
							elif not is_instance_valid(actuator.held) or absf(actuator.height - 0.055) > 0.008:
								error = "levage de pile exige une pierre tenue au niveau 1"
							else:
								actuator.lift_stack()
						"level1": actuator.set_level(0)
						"level2": actuator.set_level(1)
						"level3": actuator.set_level(2)
						_: error = "commande pince inconnue"
			"stop":
				submit_motion("stop", Vector3.ZERO, PackedFloat32Array())
			"recording_mode":
				if not arena.sensor_mode or arena.stream == null or arena.stream.peer != null or arena.match_started or arena.recording_state != "inactive":
					error = "recording mode unavailable"
				else:
					arena.enable_lossless_recording()
			"recording_barrier":
				if not arena.sensor_mode or not arena.match_started or arena.recording_state != "active":
					error = "recording barrier unavailable"
			"status", "clock_sync":
				pass
			"identify":
				var info := {}
				for field in PROGRAM_FIELDS:
					var value: Variant = command.get(field, "")
					if not value is String:
						error = "identification invalide"
						break
					var text: String = value.strip_edges().replace("\n", " ").substr(0, PROGRAM_FIELD_MAX)
					if not text.is_empty():
						info[field] = text
				if error.is_empty():
					program_info = info
			"evaluation":
				if not arena.evaluation_enabled:
					error = "evaluation disabled"
			"camera_truth":
				if not arena.camera_evaluation_enabled:
					error = "camera evaluation disabled"
			"calibrations":
				if not arena.sensor_mode:
					error = "sensor mode disabled"
			"sensor_samples", "encoder_samples":
				if not arena.sensor_mode:
					error = "sensor mode disabled"
			"hardware_samples":
				var bank = arena.other_experimental_hardware if second_robot else arena.experimental_hardware
				if bank == null:
					error = "experimental hardware sensors disabled"
			_: error = "action inconnue"
	if error.is_empty() and parsed is Dictionary:
		var recorded_action := str(parsed.get("action", ""))
		if recorded_action in ["drive", "wheels", "stop"]:
			arena.perf.count("motion_commands." + team())
		if recorded_action in ["drive", "wheels", "stop", "gripper"]:
			var recorded := {"action": recorded_action}
			if recorded_action == "drive":
				recorded["forward"] = clampf(float(parsed.forward), -1, 1)
				recorded["right"] = clampf(float(parsed.right), -1, 1)
				recorded["turn"] = clampf(float(parsed.turn), -1, 1)
			elif recorded_action == "wheels":
				for wheel_name in ["fl", "rl", "fr", "rr"]:
					recorded[wheel_name] = clampf(float(parsed[wheel_name]), -1, 1)
			elif recorded_action == "gripper":
				recorded["command"] = str(parsed.command)
			arena.observe("blue" if second_robot else "yellow", "command", recorded)
	if error.is_empty() and arena.vclock_enabled and arena.dual_robot and not start_is_due() \
			and parsed is Dictionary and parsed.get("action", "") == "start":
		held_start = parsed
		held_start_since_ms = Time.get_ticks_msec()
		return
	if second_robot and parsed is Dictionary and str(parsed.get("action", "")) in ["evaluation", "camera_truth", "recording_mode", "recording_barrier"]:
		error = "second robot sensors not implemented"
	var actuator: Node = arena.other_gripper if second_robot else arena.gripper
	var response := {
		"ok": error.is_empty(),
		"error": error,
		"time": arena.simulation_time,
		"started": arena.match_started,
		"ended": arena.match_ended,
		"end_reason": arena.match_end_reason,
		"lifecycle": "ended" if arena.match_ended else ("running" if arena.match_started else "waiting"),
		"ready": arena.controller_ready[1 if second_robot else 0] if arena.dual_robot else arena.match_started,
		"recording_state": arena.recording_state,
		"recording_error": arena.recording_error,
		"observation_paused": arena.observation_paused,
		"observation_error": arena.observation_error,
		"shared_camera_overwrites": arena.other_stream.shared_overwrites if second_robot and arena.other_stream != null else 0,
		"odometry": {
			"x": arena.robot.global_position.x,
			"z": arena.robot.global_position.z,
			"yaw": arena.robot.global_rotation.y
		},
		"gripper": {
			"height": actuator.height,
			"target_height": actuator.target_height,
			"status": actuator.status,
			"holding": is_instance_valid(actuator.held)
		}
	}
	if parsed is Dictionary and parsed.get("action", "") == "clock_sync":
		response["monotonic_us"] = arena.sensor_ticks_usec()
	if second_robot or arena.sensor_mode or (parsed is Dictionary and parsed.get("sensor_only", false) == true):
		response.erase("odometry")
	if parsed is Dictionary and parsed.get("action", "") == "evaluation" and error.is_empty():
		response["evaluation"] = arena.evaluation_state()
	if parsed is Dictionary and parsed.get("action", "") == "recording_barrier" and error.is_empty():
		response["barrier"] = arena.recording_barrier()
	if parsed is Dictionary and parsed.get("action", "") == "camera_truth" and error.is_empty():
		response["camera_truth"] = arena.camera_truth_queue.duplicate(true)
		response["camera_truth_drops"] = arena.camera_truth_drops
		arena.camera_truth_queue.clear()
	if parsed is Dictionary and parsed.get("action", "") == "calibrations" and error.is_empty():
		response["configuration"] = arena.sensor_configuration.duplicate(true)
		# Do not disclose the other team's experimental sensor overrides.
		response.configuration.simulation.erase("experimental_hardware")
		var hardware_bank = arena.other_experimental_hardware if second_robot else arena.experimental_hardware
		# Only when the opt-in bank is active: the standard configuration must stay identical to --sensor-config
		# (recording sessions compare it byte for byte).
		if hardware_bank != null:
			response.configuration["experimental_hardware_sensors"] = hardware_bank.configuration()
		if second_robot:
			response.configuration.simulation["encoders_enabled"] = arena.other_encoder_enabled
			response.configuration.simulation["encoder_hz"] = arena.other_encoder_hz
			response.configuration.simulation["imu_enabled"] = arena.other_imu_enabled
			response.configuration.simulation["imu_hz"] = arena.other_imu_hz
			response.configuration.simulation["lidar_enabled"] = arena.other_lidar_enabled
			response.configuration.simulation["lidar_hz"] = arena.other_lidar_hz
			response.configuration.simulation["lidar"] = arena.other_lidar_parameters.duplicate(true)
			response.configuration.simulation["cameras"] = arena.other_camera_settings.duplicate(true)
		if arena.dual_robot:
			var calibrations: Dictionary = arena.sensor_calibrations(second_robot)
			var camera_settings: Dictionary = arena.other_camera_settings if second_robot else arena.camera_settings_by_id
			response["calibrations"] = {}
			var permitted := ["robot", "lateral"]
			if arena.central_camera_owner in ["both", "per_team"] or arena.central_camera_owner == ("blue" if second_robot else "yellow"):
				permitted.append("central")
			permitted.append_array(arena.enabled_support_ids(second_robot))
			for id in permitted:
				if bool(camera_settings[id].get("enabled", true)):
					response.calibrations[id] = calibrations[id]
		else:
			response["calibrations"] = arena.sensor_calibrations()
		response["session_id"] = arena.sensor_session_id + "-blue" if second_robot else arena.sensor_session_id
		if arena.dual_robot:
			response["match_session_id"] = arena.sensor_session_id
			response["owner_id"] = "blue" if second_robot else "yellow"
		response["lidar_hz"] = arena.other_lidar_hz if second_robot else arena.lidar_hz
		response["imu_mount"] = arena.imu_mount_config
		response["gravity_m_s2"] = arena.imu_gravity
	if parsed is Dictionary and parsed.get("action", "") == "sensor_samples" and error.is_empty():
		if second_robot:
			response["lidar_samples"] = arena.other_lidar_samples.duplicate(true)
			arena.other_lidar_samples.clear()
			response["imu_samples"] = arena.other_imu_samples.duplicate(true)
			arena.other_imu_samples.clear()
			response["encoder_samples"] = arena.other_encoder_samples.duplicate(true)
			arena.other_encoder_samples.clear()
		else:
			response["lidar_samples"] = arena.lidar_samples.duplicate(true)
			arena.lidar_samples.clear()
			response["imu_samples"] = arena.imu_samples.duplicate(true)
			arena.imu_samples.clear()
			response["encoder_samples"] = arena.encoder_samples.duplicate(true)
			arena.encoder_samples.clear()
	if parsed is Dictionary and parsed.get("action", "") == "hardware_samples" and error.is_empty():
		var hardware_bank = arena.other_experimental_hardware if second_robot else arena.experimental_hardware
		response["hardware_samples"] = hardware_bank.consume()
		response["hardware_owner_id"] = "blue" if second_robot else "yellow"
		response["hardware_session_id"] = arena.sensor_session_id + "-blue" if second_robot else arena.sensor_session_id
		response["hardware_match_session_id"] = arena.sensor_session_id if arena.dual_robot else ""
	if parsed is Dictionary and parsed.get("action", "") == "encoder_samples" and error.is_empty():
		# Snapshot and consume: bounded queue drops oldest samples when the client lags.
		if second_robot:
			response["encoder_samples"] = arena.other_encoder_samples.duplicate(true)
			arena.other_encoder_samples.clear()
		else:
			response["encoder_samples"] = arena.encoder_samples.duplicate(true)
			arena.encoder_samples.clear()
	if arena.dual_robot:
		for key in ["lidar_samples", "imu_samples", "encoder_samples"]:
			for sample in response.get(key, []):
				sample.metadata["match_session_id"] = arena.sensor_session_id
				sample.metadata["owner_id"] = "blue" if second_robot else "yellow"
	client.put_data((JSON.stringify(response) + "\n").to_utf8_buffer())


func is_number(value: Variant) -> bool:
	return (value is int or value is float) and is_finite(float(value))
