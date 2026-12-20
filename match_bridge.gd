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


func start(scene: Node, port: int, second := false, token := "") -> Error:
	arena = scene
	second_robot = second
	auth_token = token
	return server.listen(port, "127.0.0.1")


func _process(_delta: float) -> void:
	if client == null:
		if server.is_connection_available():
			client = server.take_connection()
			client.set_no_delay(true)
			authenticated = auth_token.is_empty()
			auth_deadline_us = Time.get_ticks_usec() + 5000000
			buffer.clear()
		return
	if client.poll() != OK or client.get_status() != StreamPeerTCP.STATUS_CONNECTED:
		if authenticated:
			arena.observe("match", "lifecycle", {"state": "controller_disconnected", "owner": "blue" if second_robot else "yellow"})
		if second_robot:
			arena.other_drive = Vector3.ZERO
			arena.other_wheels = PackedFloat32Array()
		else:
			arena.remote_drive = Vector3.ZERO
			arena.remote_wheels = PackedFloat32Array()
		if arena.dual_robot and not arena.match_started and not (second_robot and arena.dual_idle_opponent):
			arena.controller_ready[1 if second_robot else 0] = false
		if arena.recording_state == "active":
			arena.abort_recording("command client disconnected")
		client = null
		buffer.clear()
		return
	if not authenticated and Time.get_ticks_usec() >= auth_deadline_us:
		client.disconnect_from_host()
		return
	var available := client.get_available_bytes()
	if available > MAX_LINE - buffer.size():
		client.disconnect_from_host()
		if second_robot:
			arena.other_drive = Vector3.ZERO
			arena.other_wheels = PackedFloat32Array()
		else:
			arena.remote_drive = Vector3.ZERO
			arena.remote_wheels = PackedFloat32Array()
		return
	if available > 0:
		var result := client.get_data(available)
		if result[0] != OK:
			client.disconnect_from_host()
			return
		buffer.append_array(result[1])
		if buffer.size() > MAX_LINE:
			client.disconnect_from_host()
			if second_robot:
				arena.other_drive = Vector3.ZERO
				arena.other_wheels = PackedFloat32Array()
			else:
				arena.remote_drive = Vector3.ZERO
				arena.remote_wheels = PackedFloat32Array()
			return
		while true:
			var newline := buffer.find(10)
			if newline < 0:
				break
			var line := buffer.slice(0, newline).get_string_from_utf8()
			buffer = buffer.slice(newline + 1)
			handle(line)
			if client.get_status() != StreamPeerTCP.STATUS_CONNECTED:
				return


func handle(line: String) -> void:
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
		if second_robot and action not in ["idle_opponent_read_only", "start", "drive", "wheels", "gripper", "stop", "status", "clock_sync", "calibrations", "sensor_samples", "encoder_samples", "hardware_samples"]:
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
					if second_robot:
						arena.other_drive = drive
						arena.other_wheels = PackedFloat32Array()
						arena.other_deadline = arena.simulation_time + 0.5
					else:
						arena.remote_drive = drive
						arena.remote_wheels = PackedFloat32Array()
						arena.remote_deadline = (arena.simulation_time if arena.sensor_mode else Time.get_ticks_msec() / 1000.0) + 0.5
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
					if second_robot:
						arena.other_wheels = values
						arena.other_drive = Vector3.ZERO
						arena.other_deadline = arena.simulation_time + 0.5
					else:
						arena.remote_wheels = values
						arena.remote_drive = Vector3.ZERO
						arena.remote_deadline = (arena.simulation_time if arena.sensor_mode else Time.get_ticks_msec() / 1000.0) + 0.5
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
				if second_robot:
					arena.other_drive = Vector3.ZERO
					arena.other_wheels = PackedFloat32Array()
					arena.other_deadline = 0.0
				else:
					arena.remote_drive = Vector3.ZERO
					arena.remote_wheels = PackedFloat32Array()
					arena.remote_deadline = 0.0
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
		response["monotonic_us"] = Time.get_ticks_usec()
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
		response.configuration["experimental_hardware_sensors"] = hardware_bank.configuration() if hardware_bank != null else []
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
