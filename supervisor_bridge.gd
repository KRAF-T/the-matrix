extends Node

# Optional local lifecycle/diagnostic endpoint for a trusted launcher.
# A request line, including show_result and its per-zone score detail (about 1 kB once a team has built several
# walls); a longer line disconnects the launcher.
const MAX_LINE := 16384
const SEND_TIMEOUT_US := 30000000
var server := TCPServer.new()
var client: StreamPeerTCP
var buffer := PackedByteArray()
var arena: Node
var nonce := ""
var outgoing := PackedByteArray()
var outgoing_sent := 0
var outgoing_remove := 0
var outgoing_barrier := false
var outgoing_diagnostic_count := 0
var outgoing_deadline_us := 0
var observer_attached := false
var barrier_delivered := false
## Virtual clock (--virtual-clock): a "grant" request is answered once the simulation has reached the granted
## instant (or the match ended), so the launcher can run the simulation in lockstep with the controllers.
var pending_grant := false
var pending_grant_since_ms := 0
var grant_target_s := 0.0
var grant_apply_frame := 0
var grant_applied := true
const GRANT_SETTLE_FRAMES := 3   # frames the bridges get to read commands sent before the grant, before time moves on
const GRANT_CAMERA_FLUSH_MS := 10000   # safety net only (reported as a forced step), not part of the protocol
var grant_camera_ports: Array = []
var grant_flush_timed_out := false

func start(scene: Node, port: int, expected_nonce: String) -> Error:
	arena = scene
	nonce = expected_nonce
	return server.listen(port, "127.0.0.1")

func disconnect_client() -> void:
	if outgoing_diagnostic_count > 0:
		arena.observation_drops += outgoing_diagnostic_count
	if observer_attached and arena.observe_lossless and not barrier_delivered:
		arena.abort_observation("observer disconnected")
	if client != null:
		client.disconnect_from_host()
	client = null
	buffer.clear()
	outgoing.clear()
	outgoing_sent = 0
	outgoing_remove = 0
	outgoing_barrier = false
	outgoing_diagnostic_count = 0

func queue_reply(value: Dictionary, remove_count := 0, is_barrier := false) -> void:
	outgoing = (JSON.stringify(value) + "\n").to_utf8_buffer()
	outgoing_sent = 0
	outgoing_remove = remove_count
	outgoing_barrier = is_barrier
	outgoing_deadline_us = Time.get_ticks_usec() + SEND_TIMEOUT_US

func _process(_delta: float) -> void:
	arena.check_observation_timeout()
	if client == null:
		if server.is_connection_available():
			client = server.take_connection()
			client.set_no_delay(true)
			buffer.clear()
		return
	if client.poll() != OK or client.get_status() != StreamPeerTCP.STATUS_CONNECTED:
		disconnect_client()
		return
	if not outgoing.is_empty():
		if Time.get_ticks_usec() >= outgoing_deadline_us:
			if observer_attached:
				arena.abort_observation("observer delivery timed out")
			disconnect_client()
			return
		var write_result := client.put_partial_data(outgoing.slice(outgoing_sent))
		if write_result[0] != OK:
			disconnect_client()
			return
		var written := int(write_result[1])
		if written > 0:
			outgoing_sent += written
			outgoing_deadline_us = Time.get_ticks_usec() + SEND_TIMEOUT_US
		if outgoing_sent == outgoing.size():
			if outgoing_remove > 0:
				arena.remove_observations(outgoing_remove)
				arena.resume_observation()
			if outgoing_barrier:
				barrier_delivered = true
			outgoing.clear()
			outgoing_sent = 0
			outgoing_remove = 0
			outgoing_barrier = false
			outgoing_diagnostic_count = 0
		return
	if pending_grant:
		if not grant_applied:
			# Controller commands were sent before this grant, but the match bridges may not have read them yet:
			# let a few frames pass so that they take effect at the same tick whatever the wall-clock timing.
			if Engine.get_process_frames() >= grant_apply_frame:
				arena.vclock_grant_s = maxf(arena.vclock_grant_s, grant_target_s)
				arena.vclock_waiting = false
				grant_applied = true
				pending_grant_since_ms = Time.get_ticks_msec()
			return
		if arena.vclock_waiting and not arena.camera_output_idle(grant_camera_ports):
			if Time.get_ticks_msec() - pending_grant_since_ms < GRANT_CAMERA_FLUSH_MS:
				return       # camera frames of this instant are still being captured or written
			grant_flush_timed_out = true
		if arena.vclock_waiting or arena.match_ended or not arena.match_started:
			pending_grant = false
			queue_reply(status_reply())
		return
	var available := client.get_available_bytes()
	if available > MAX_LINE - buffer.size():
		disconnect_client()
		return
	if available > 0:
		var data := client.get_data(available)
		if data[0] != OK:
			disconnect_client()
			return
		buffer.append_array(data[1])
	var end := buffer.find(10)
	if end < 0:
		return
	var command: Variant = JSON.parse_string(buffer.slice(0, end).get_string_from_utf8())
	buffer = buffer.slice(end + 1)
	arena.check_ready_timeout()
	var valid: bool = command is Dictionary and command.get("action") in ["status", "observations", "observation_info", "observation_barrier", "final_state", "show_result", "evaluation_pose", "grant"] and command.get("nonce", "") == nonce
	if not valid:
		queue_reply({"ok": false, "error": "invalid status request"})
		return
	var action := str(command.get("action"))
	if arena.vclock_enabled and command.has("now_s"):
		# Sensor timestamps follow the programs' clock: virtual instant = start instant + simulated time.
		arena.vclock_now_s = float(command.now_s)
		if command.has("until_s"):
			arena.vclock_t0_s = float(command.now_s) - float(command.until_s)
	if action == "evaluation_pose":
		# Evaluation only, supervisor nonce protected; never available to a robot endpoint.
		if not arena.evaluation_enabled or not arena.dual_robot:
			queue_reply({"ok": false, "error": "dual evaluation disabled"})
		else:
			var evaluation := {"ok": true, "time_s": arena.simulation_time,
				"yellow_godot": [arena.robot.global_position.x, arena.robot.global_position.z, arena.robot.global_rotation.y],
				"blue_godot": [arena.other_robot.global_position.x, arena.other_robot.global_position.z, arena.other_robot.global_rotation.y]}
			# Opt-in supervisor-only ground truth for physical stack experiments.
			# It is never exposed through the robot controller endpoints.
			if "--evaluation-carton-trace" in OS.get_cmdline_user_args():
				var pieces := []
				for stone in arena.stones:
					var p: Vector3 = stone.global_position
					pieces.append({"position_m": [p.x, p.y, p.z], "frozen": stone.freeze,
						"held_yellow": arena.gripper.held == stone, "held_blue": arena.other_gripper.held == stone})
				evaluation["stones"] = pieces
			queue_reply(evaluation)
		return
	if action == "grant":
		var until: Variant = command.get("until_s")
		if not arena.vclock_enabled or not (until is float or until is int) or not is_finite(float(until)):
			queue_reply({"ok": false, "error": "grant requires --virtual-clock and a finite until_s"})
			return
		if arena.match_started and not arena.match_ended:
			grant_target_s = float(until)
			grant_camera_ports = []
			for port in command.get("camera_ports", []):
				grant_camera_ports.append(int(port))
			grant_apply_frame = Engine.get_process_frames() + GRANT_SETTLE_FRAMES
			grant_applied = false
			pending_grant = true
		else:
			arena.vclock_grant_s = maxf(arena.vclock_grant_s, float(until))
			queue_reply(status_reply())
		return
	if action == "final_state":
		# Supervisor-only (nonce): the final table state, so the supervisor can score the match. It is never
		# reachable from a controller endpoint and does not need --evaluation.
		if not arena.match_ended or not arena.dual_robot:
			queue_reply({"ok": false, "error": "final state available after a two-robot match"})
		else:
			queue_reply({"ok": true, "final_state": arena.evaluation_state()})
		return
	if action == "show_result":
		var score: Variant = command.get("score")
		var detail: Variant = command.get("detail", {})
		if not arena.match_ended or not score is Dictionary or not detail is Dictionary \
				or not (score.get("yellow") is float or score.get("yellow") is int) or not (score.get("blue") is float or score.get("blue") is int):
			queue_reply({"ok": false, "error": "invalid result"})
		else:
			arena.match_score = {"yellow": int(score.yellow), "blue": int(score.blue), "partial": bool(score.get("partial", true))}
			arena.match_score_detail = detail
			queue_reply({"ok": true})
		return
	if action in ["observations", "observation_info", "observation_barrier"]:
		if not arena.observe_dual:
			queue_reply({"ok": false, "error": "observation disabled"})
			return
		var reply := {"ok": true, "session_id": arena.sensor_session_id, "drops": arena.observation_drops,
			"observation_error": arena.observation_error}
		if action == "observation_info":
			observer_attached = true
			reply["source_sessions"] = {"yellow": arena.sensor_session_id, "blue": arena.sensor_session_id + "-blue"}
			reply["configuration"] = arena.sensor_configuration.duplicate(true)
			if arena.observe_lossless_cameras:
				var yellow_cal: Dictionary = arena.sensor_calibrations(false)
				var blue_cal: Dictionary = arena.sensor_calibrations(true)
				var calibrations := {"yellow": {}, "blue": {}}
				for id in ["lateral", "robot"]:
					if arena.sensor_scheduler.sensors["camera_" + id].enabled:
						calibrations.yellow[id] = yellow_cal[id]
					if arena.other_sensor_scheduler.sensors["camera_" + id].enabled:
						calibrations.blue[id] = blue_cal[id]
				for id in arena.enabled_support_ids():
					calibrations.yellow[id] = yellow_cal[id]
				for id in arena.enabled_support_ids(true):
					calibrations.blue[id] = blue_cal[id]
				if arena.central_camera_owner == "per_team":
					# Une caméra "central" privée par équipe ; le bleu est rendu par la caméra du mât central_blue.
					if arena.sensor_scheduler.sensors.camera_central.enabled:
						calibrations.yellow["central"] = yellow_cal.central
					if arena.other_sensor_scheduler.sensors.camera_central.enabled:
						calibrations.blue["central"] = blue_cal.central
				elif arena.central_camera_owner != "none":
					var central_scheduler = arena.other_sensor_scheduler if arena.central_camera_owner == "blue" else arena.sensor_scheduler
					if central_scheduler.sensors.camera_central.enabled:
						if arena.central_camera_owner == "both":
							reply.source_sessions["shared"] = arena.sensor_session_id
							calibrations["shared"] = {"central": yellow_cal.central}
						elif arena.central_camera_owner == "yellow":
							calibrations.yellow["central"] = yellow_cal.central
						else:
							calibrations.blue["central"] = blue_cal.central
				reply["calibrations"] = calibrations
			queue_reply(reply)
		elif action == "observation_barrier":
			var barrier: Dictionary = arena.observation_barrier()
			if barrier.is_empty():
				queue_reply({"ok": false, "error": "observation barrier unavailable"})
			else:
				reply["barrier"] = barrier
				queue_reply(reply, 0, true)
		else:
			var count: int = 0
			# At most one JPEG per response; the recorder accepts up to 8 MiB
			# encoded images and the bounded response stays below its 16 MB limit.
			for item in arena.observation_queue:
				if count >= 128:
					break
				var is_camera: bool = item.kind == "measurement" and item.value.has("camera_id")
				if is_camera and count > 0:
					break
				count += 1
				if is_camera:
					break
			reply["items"] = arena.observation_queue.slice(0, count)
			reply["remaining"] = arena.observation_queue.size() - count
			reply["lifecycle"] = "ended" if arena.match_ended else ("running" if arena.match_started else "waiting")
			if arena.observe_lossless:
				queue_reply(reply, count)
			else:
				# Detach the snapshot before encoding so ring overwrites cannot
				# make a later acknowledgement remove unrelated entries.
				arena.remove_observations(count)
				queue_reply(reply)
				outgoing_diagnostic_count = count
		return
	queue_reply(status_reply())


func status_reply() -> Dictionary:
	var reply := {"ok": true, "error": "",
		"lifecycle": "ended" if arena.match_ended else ("running" if arena.match_started else "waiting"),
		"time": arena.simulation_time, "end_reason": arena.match_end_reason,
		"ready": arena.controller_ready.duplicate(), "session_id": arena.sensor_session_id,
		"recording_state": arena.recording_state, "observation_error": arena.observation_error,
		"physics_tick": arena.physics_tick}
	if arena.vclock_enabled:
		reply["camera_sent"] = arena.camera_sent()
		reply["camera_flush_timeout"] = grant_flush_timed_out
		reply["start_hold_timeout"] = arena.vclock_start_hold_expired
		arena.vclock_start_hold_expired = false
		grant_flush_timed_out = false
	return reply
