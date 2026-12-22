extends Node
## PAMI fleet of one team (PAMI douve V1, see docs/pami-integration.md).
##
## * Differential-drive bodies (two wheels, no lateral motion) with wheel speed ramps and per-wheel radius error.
## * Motor-shaft encoders: integer x4 counts of the motor shaft; the gear ratio (51.45) is given as a calibration,
##   so the fractional 617.4 counts per wheel revolution is never rounded.
## * TF-Luna: one forward return from a narrow horizontal fan of rays at 46 mm, with distinct states
##   "valid", "no_return", "below_min_range" and "invalid", noise, quantization, rate and latency.
## * Rules: a PAMI that leaves its écurie before the attack phase (85 s) is removed from the table; motors stop at
##   the end of the match.
## * Radio: messages between the team station and each PAMI, delivered after a simulated latency plus jitter (so
##   they may be reordered), with independent loss, duplication and total outages (time windows).
## * One loopback newline-JSON endpoint per PAMI and one for the team station. No ground truth is served on them;
##   the final poses go only to the supervisor through Arena.evaluation_state().

const MAX_LINE := 8192
const QUEUE_LIMIT := 256
const RADIO_PAYLOAD_LIMIT := 1024

var arena: Node
var team := "yellow"
var profile: Dictionary = {}
var units: Array[Dictionary] = []
var station: Dictionary = {}
var rng := RandomNumberGenerator.new()
var radio_latency := 0.02
var radio_loss := 0.0
var radio_jitter := 0.0
var radio_duplicate := 0.0
var radio_outages: Array = []
var radio_stats := {"sent": 0, "lost": 0, "outage_dropped": 0, "duplicated": 0, "delivered": 0}
var radio_queue: Array[Dictionary] = []
## Virtual clock only: sends are applied at the next tick in (time, sender) order, so that the shared random generator is
## consumed in the same order whichever of the two programs' requests reached the simulator first.
var radio_outbox: Array[Dictionary] = []
var attack_start := 85.0
var ecuries: Dictionary = {}
var station_camera_ids: Array = []
var wheel_radius := 0.016
var track := 0.096
var sensor_local := Vector3.ZERO
var ray_yaws: Array[float] = []


## Returns an error text, or "" when the fleet is ready.
func setup(scene: Node, config: Dictionary, profiles: Dictionary) -> String:
	arena = scene
	process_physics_priority = -10
	team = str(config.get("team", "yellow"))
	if team != "yellow":
		return "PAMI fleet: only the yellow team is supported in this first version"
	var profile_name := str(config.get("profile", "douve_v1"))
	if not profiles.has(profile_name):
		return "PAMI fleet: unknown profile " + profile_name
	profile = profiles[profile_name].duplicate(true)
	var overrides: Dictionary = config.get("profile_overrides", {})
	for section in overrides:
		if not profile.has(section) or not overrides[section] is Dictionary:
			return "PAMI fleet: unknown profile section " + str(section)
		profile[section].merge(overrides[section], true)
	rng.seed = int(config.get("random_seed", 0)) + 7919
	var radio: Dictionary = config.get("radio", {})
	radio_latency = float(radio.get("latency_s", 0.02))
	radio_loss = float(radio.get("loss_probability", 0.0))
	radio_jitter = maxf(0.0, float(radio.get("jitter_s", 0.0)))
	radio_duplicate = clampf(float(radio.get("duplicate_probability", 0.0)), 0.0, 1.0)
	radio_outages = []
	for window in radio.get("outages", []):
		if not window is Array or window.size() != 2 or float(window[1]) <= float(window[0]):
			return "PAMI fleet: radio outages must be [start_s, end_s] pairs"
		radio_outages.append([float(window[0]), float(window[1])])
	attack_start = float(config.get("attack_phase_start_s", 85.0))
	ecuries = config.get("ecuries_world", {})
	station_camera_ids = config.get("station_cameras", ["central", "lateral", "support_a", "support_b"])
	var geometry: Dictionary = profile.geometry
	wheel_radius = float(geometry.wheel_diameter_m) / 2.0
	track = float(geometry.wheel_track_m)
	var sensor_robot: Array = profile.range_sensor.position_robot_m
	# robot frame (x forward, y left, z up) -> Godot body-local (x right, y up, -z forward)
	sensor_local = Vector3(-float(sensor_robot[1]), float(sensor_robot[2]), -float(sensor_robot[0]))
	var rays := maxi(1, int(profile.range_sensor.get("horizontal_rays", 3)))
	var half := deg_to_rad(float(profile.range_sensor.field_of_view_full_angle_deg)) / 2.0
	for i in range(rays):
		ray_yaws.append(0.0 if rays == 1 else lerpf(-half, half, float(i) / float(rays - 1)))
	var base_port := int(config.get("base_port", 8780))
	var entries: Array = config.get("units", [])
	if entries.is_empty():
		return "PAMI fleet: no units"
	for index in range(entries.size()):
		var entry: Dictionary = entries[index]
		var ecurie := str(entry.get("ecurie", ""))
		if not ecuries.has(ecurie):
			return "PAMI fleet: unknown écurie " + ecurie
		var start: Array = entry.get("start_world", [])
		if start.size() != 3:
			return "PAMI fleet: start_world must be [x, y, yaw]"
		var endpoint := make_endpoint()
		var error: Error = endpoint.server.listen(base_port + index, "127.0.0.1")
		if error != OK:
			return "PAMI fleet: port %d unavailable" % (base_port + index)
		var sigma := float(profile.drive.get("wheel_radius_error_fraction_std", 0.0))
		var unit := {"id": str(entry.get("id", "pami_%d" % (index + 1))), "ecurie": ecurie, "endpoint": endpoint,
			"port": base_port + index,
			"cmd": [0.0, 0.0], "deadline": 0.0, "speed": [0.0, 0.0], "wheel_angle": [0.0, 0.0],
			"radius_true": [wheel_radius * (1.0 + rng.randfn(0.0, sigma)), wheel_radius * (1.0 + rng.randfn(0.0, sigma))],
			"encoder_seq": 0, "range_seq": 0, "next_encoder": 0.0, "next_range": 0.0,
			"encoders": [], "ranges": [], "pending_ranges": [], "removed": false, "removed_time_s": -1.0,
			"removed_reason": ""}
		unit["body"] = build_body(unit.id, Vector3(float(start[0]), float(start[1]), float(start[2])))
		units.append(unit)
	station = make_endpoint()
	var station_error: Error = station.server.listen(int(config.get("station_command_port", 8790)), "127.0.0.1")
	if station_error != OK:
		return "PAMI fleet: station port unavailable"
	print("PAMI : %d unités (ports %d+), station %d" % [units.size(), base_port, int(config.get("station_command_port", 8790))])
	return ""


func make_endpoint() -> Dictionary:
	return {"server": TCPServer.new(), "client": null, "buffer": PackedByteArray(), "radio": []}


func build_body(id: String, world_pose: Vector3) -> CharacterBody3D:
	var geometry: Dictionary = profile.geometry
	var body := CharacterBody3D.new()
	body.name = "PAMI_" + id
	body.safe_margin = 0.001
	arena.add_child(body)
	var size := Vector3(float(geometry.collision_box_width_m), float(geometry.height_m), float(geometry.collision_box_length_m))
	var center := Vector3(0, size.y / 2.0, -float(geometry.collision_box_center_x_m))
	arena.add_box_shape(body, size, center)
	var colour: Material = arena.material(Color("#ffb832") if team == "yellow" else Color("#3688ca"))
	var dark: Material = arena.material(Color("#263746"))
	arena.box(body, Vector3(size.x, 0.050, size.z), Vector3(0, 0.035, center.z), colour)
	arena.box(body, Vector3(size.x * 0.8, size.y - 0.060, size.z * 0.8), Vector3(0, 0.060 + (size.y - 0.060) / 2.0, center.z), dark)
	arena.box(body, Vector3(0.035, 0.020, 0.012), sensor_local, arena.material(Color("#de5b46")))
	var tire := CylinderMesh.new()
	tire.top_radius = wheel_radius
	tire.bottom_radius = wheel_radius
	tire.height = 0.010
	for side in [-1.0, 1.0]:
		var wheel: MeshInstance3D = arena.mesh_at(body, tire, Vector3(side * track / 2.0, wheel_radius, 0), arena.material(Color("#20242b")))
		wheel.rotation.z = PI / 2.0
	# world (x, y, yaw) -> Godot: x = -y_world, z = -x_world, rotation.y = yaw_world
	body.position = Vector3(-world_pose.y, 0.0, -world_pose.x)
	body.rotation.y = world_pose.z
	return body


# ------------------------------------------------------------------------------------------------ simulation

func world_pose(body: Node3D) -> Vector3:
	return Vector3(-body.global_position.z, -body.global_position.x, body.global_rotation.y)


## Footprint corners in the world frame.
func footprint(body: Node3D) -> Array[Vector2]:
	var g: Dictionary = profile.geometry
	var cx := float(g.collision_box_center_x_m)
	var hl := float(g.collision_box_length_m) / 2.0
	var hw := float(g.collision_box_width_m) / 2.0
	var pose := world_pose(body)
	var c := cos(pose.z)
	var s := sin(pose.z)
	var out: Array[Vector2] = []
	for corner in [Vector2(cx + hl, hw), Vector2(cx - hl, hw), Vector2(cx - hl, -hw), Vector2(cx + hl, -hw)]:
		out.append(Vector2(pose.x + c * corner.x - s * corner.y, pose.y + s * corner.x + c * corner.y))
	return out


func inside_ecurie(unit: Dictionary) -> bool:
	var rect: Array = ecuries[unit.ecurie]
	for p in footprint(unit.body):
		if p.x < float(rect[0]) - 0.000001 or p.x > float(rect[1]) + 0.000001 or p.y < float(rect[2]) - 0.000001 or p.y > float(rect[3]) + 0.000001:
			return false
	return true


func remove_unit(unit: Dictionary, time_s: float, reason: String) -> void:
	if unit.removed:
		return
	unit.removed = true
	unit.removed_time_s = time_s
	unit.removed_reason = reason
	unit.cmd = [0.0, 0.0]
	unit.speed = [0.0, 0.0]
	var body: CharacterBody3D = unit.body
	body.visible = false
	for child in body.get_children():
		if child is CollisionShape3D:
			child.set_deferred("disabled", true)
	print("PAMI %s retiré à %.2f s (%s)" % [unit.id, time_s, reason])


## Called by the arena once per physics tick while the match runs, after both robots moved.
func physics_step(delta: float, time_s: float) -> void:
	flush_radio_outbox()
	deliver_radio(time_s)
	var drive: Dictionary = profile.drive
	var vmax := float(drive.wheel_target_speed_limit_m_s)
	for unit in units:
		if unit.removed:
			continue
		var body: CharacterBody3D = unit.body
		var active: bool = time_s < float(unit.deadline) and not arena.match_ended
		for i in range(2):
			var target: float = clampf(float(unit.cmd[i]), -vmax, vmax) if active else 0.0
			var v: float = unit.speed[i]
			var accelerating := absf(target) > absf(v) and (v == 0.0 or signf(target) == signf(v))
			var limit := float(drive.wheel_acceleration_limit_m_s2) if accelerating else float(drive.wheel_braking_limit_m_s2)
			unit.speed[i] = move_toward(v, target, limit * delta)
			unit.wheel_angle[i] = float(unit.wheel_angle[i]) + float(unit.speed[i]) / wheel_radius * delta
		var ground_left: float = float(unit.speed[0]) / wheel_radius * float(unit.radius_true[0])
		var ground_right: float = float(unit.speed[1]) / wheel_radius * float(unit.radius_true[1])
		move_body(body, (ground_left + ground_right) / 2.0, (ground_right - ground_left) / track, delta)
		if time_s < attack_start and not inside_ecurie(unit):
			remove_unit(unit, time_s, "sortie de l'écurie avant la phase d'attaque")
			continue
		sample_sensors(unit, time_s)


func move_body(body: CharacterBody3D, forward: float, yaw_rate: float, delta: float) -> void:
	if yaw_rate != 0.0:
		var candidate := body.global_transform.rotated_local(Vector3.UP, yaw_rate * delta)
		var query := PhysicsShapeQueryParameters3D.new()
		query.exclude = [body.get_rid()]
		query.collision_mask = body.collision_mask
		var clear := true
		for child in body.get_children():
			if child is CollisionShape3D and not child.disabled:
				query.shape = child.shape
				query.transform = candidate * child.transform
				if not body.get_world_3d().direct_space_state.intersect_shape(query, 1).is_empty():
					clear = false
					break
		if clear:
			body.global_transform = candidate
	var motion := -body.global_basis.z * forward * delta
	motion.y = 0.0
	if motion.length_squared() < 1e-12:
		return
	var collision := body.move_and_collide(motion, true)
	if collision == null:
		body.position += motion
	else:
		var travel := collision.get_travel()
		travel.y = 0.0
		body.position += travel.limit_length(motion.length())
		var stone := collision.get_collider() as RigidBody3D
		if stone:
			var push := -collision.get_normal()
			push.y = 0.0
			if push.length_squared() > 0.01:
				stone.apply_central_impulse(push.normalized() * minf(float(profile.drive.get("push_force_n", 0.0)) * delta, stone.mass * absf(forward)))
		var normal := collision.get_normal()
		normal.y = 0.0
		if normal.length_squared() > 0.01:
			var slide := collision.get_remainder().slide(normal.normalized())
			slide.y = 0.0
			var slide_collision := body.move_and_collide(slide, true)
			body.position += slide if slide_collision == null else slide_collision.get_travel().limit_length(slide.length())
	body.position.y = 0.0


func sample_sensors(unit: Dictionary, time_s: float) -> void:
	var encoder: Dictionary = profile.encoder
	if time_s + 1e-9 >= float(unit.next_encoder):
		while float(unit.next_encoder) <= time_s + 1e-9:
			unit.next_encoder = float(unit.next_encoder) + 1.0 / float(encoder.hz)
		var counts := []
		for i in range(2):
			counts.append(int(floor(float(unit.wheel_angle[i]) * float(encoder.gear_ratio) / TAU * float(encoder.motor_counts_per_revolution_x4))))
		unit.encoder_seq = int(unit.encoder_seq) + 1
		push_bounded(unit.encoders, {"metadata": metadata(unit, "motor_encoders", int(unit.encoder_seq), time_s, true, "pami_base"),
			"wheel_ids": ["left", "right"], "motor_counts": counts})
	var sensor: Dictionary = profile.range_sensor
	if time_s + 1e-9 >= float(unit.next_range):
		while float(unit.next_range) <= time_s + 1e-9:
			unit.next_range = float(unit.next_range) + 1.0 / float(sensor.hz)
		unit.range_seq = int(unit.range_seq) + 1
		var sample := measure_range(unit, time_s)
		sample["_deliver_at"] = time_s + float(sensor.latency_s)
		unit.pending_ranges.append(sample)
	while not unit.pending_ranges.is_empty() and float(unit.pending_ranges[0]._deliver_at) <= time_s + 1e-9:
		var delivered: Dictionary = unit.pending_ranges.pop_front()
		delivered.erase("_deliver_at")
		push_bounded(unit.ranges, delivered)


func measure_range(unit: Dictionary, time_s: float) -> Dictionary:
	var sensor: Dictionary = profile.range_sensor
	var body: CharacterBody3D = unit.body
	var origin := body.global_transform * sensor_local
	var max_range := float(sensor.max_range_m)
	var best := INF
	for yaw in ray_yaws:
		var direction := body.global_basis * (Basis(Vector3.UP, yaw) * Vector3(0, 0, -1))
		var query := PhysicsRayQueryParameters3D.create(origin, origin + direction * max_range)
		query.exclude = [body.get_rid()]
		var hit := body.get_world_3d().direct_space_state.intersect_ray(query)
		if not hit.is_empty():
			best = minf(best, origin.distance_to(hit.position))
	var status := "valid"
	var distance: Variant = null
	if rng.randf() < float(sensor.invalid_probability):
		status = "invalid"
	elif best == INF:
		status = "no_return"
	elif best < float(sensor.min_range_m):
		status = "below_min_range"
	else:
		var noisy := best + rng.randfn(0.0, float(sensor.noise_sigma_m))
		var resolution := float(sensor.resolution_m)
		distance = clampf(roundf(noisy / resolution) * resolution, float(sensor.min_range_m), max_range)
	var sample := {"metadata": metadata(unit, "range_front", int(unit.range_seq), time_s, status == "valid", "range_front"),
		"status": status, "distance_m": distance}
	return sample


func metadata(unit: Dictionary, sensor_id: String, sequence: int, time_s: float, valid: bool, frame_id: String) -> Dictionary:
	return {"sensor_id": sensor_id, "sequence": sequence, "acquisition_time_s": time_s, "frame_id": frame_id,
		"valid": valid, "schema_version": 1, "session_id": arena.sensor_session_id, "owner_id": "%s/%s" % [team, unit.id],
		"acquisition_monotonic_us": Time.get_ticks_usec()}


func push_bounded(queue: Array, item: Dictionary) -> void:
	queue.append(item)
	while queue.size() > QUEUE_LIMIT:
		queue.pop_front()


func stop_all() -> void:
	for unit in units:
		unit.cmd = [0.0, 0.0]
		unit.deadline = 0.0
	# Medium statistics for the run log (not served on any PAMI or station link: a real radio would not tell).
	print("PAMI radio : " + JSON.stringify(radio_stats))


# ------------------------------------------------------------------------------------------------ radio

func send_radio(sender: String, recipient: String, payload: Variant) -> String:
	if JSON.stringify(payload).length() > RADIO_PAYLOAD_LIMIT:
		return "radio payload too large"
	var targets: Array = []
	if recipient == "station":
		targets = ["station"]
	elif recipient == "all":
		for unit in units:
			targets.append(unit.id)
	else:
		for unit in units:
			if unit.id == recipient:
				targets.append(recipient)
		if targets.is_empty():
			return "unknown radio recipient"
	var now := float(arena.simulation_time)
	if arena.vclock_enabled:
		radio_outbox.append({"sender": sender, "recipient": recipient, "payload": payload, "now": now, "seq": radio_outbox.size(),
			"targets": targets})
		return ""
	apply_radio(sender, payload, now, targets)
	return ""


func flush_radio_outbox() -> void:
	if radio_outbox.is_empty():
		return
	var batch := radio_outbox
	radio_outbox = []
	batch.sort_custom(func(a, b):
		if a.now != b.now:
			return a.now < b.now
		if a.sender != b.sender:
			return a.sender < b.sender
		return a.seq < b.seq)
	for item in batch:
		apply_radio(item.sender, item.payload, item.now, item.targets)


func apply_radio(sender: String, payload: Variant, now: float, targets: Array) -> void:
	for target in targets:
		radio_stats.sent += 1
		if radio_outage(now):
			radio_stats.outage_dropped += 1
			continue
		if rng.randf() < radio_loss:
			radio_stats.lost += 1
			continue
		var copies := 2 if rng.randf() < radio_duplicate else 1
		if copies == 2:
			radio_stats.duplicated += 1
		for copy in range(copies):
			radio_queue.append({"deliver_at": now + radio_latency + rng.randf() * radio_jitter, "to": target,
				"message": {"from": sender, "sent_time_s": now, "payload": payload}})


## A radio outage drops what is sent during the window, and what would be delivered during it.
func radio_outage(time_s: float) -> bool:
	for window in radio_outages:
		if time_s >= float(window[0]) and time_s < float(window[1]):
			return true
	return false


func deliver_radio(time_s: float) -> void:
	var remaining: Array[Dictionary] = []
	for item in radio_queue:
		if float(item.deliver_at) > time_s + 1e-9:
			remaining.append(item)
			continue
		if radio_outage(time_s):
			radio_stats.outage_dropped += 1
			continue
		radio_stats.delivered += 1
		var message: Dictionary = item.message.duplicate(true)
		message["received_time_s"] = time_s
		if item.to == "station":
			push_bounded(station.radio, message)
		else:
			for unit in units:
				if unit.id == item.to and not unit.removed:
					push_bounded(unit.endpoint.radio, message)
	radio_queue = remaining


# ------------------------------------------------------------------------------------------------ endpoints

func _physics_process(_delta: float) -> void:
	poll_all()


func _process(_delta: float) -> void:
	poll_all()


func poll_all() -> void:
	for unit in units:
		poll(unit.endpoint, unit)
	if not station.is_empty():
		poll(station, {})


func poll(endpoint: Dictionary, unit: Dictionary) -> void:
	var server: TCPServer = endpoint.server
	if endpoint.client == null:
		if not server.is_connection_available():
			return
		endpoint.client = server.take_connection()
		(endpoint.client as StreamPeerTCP).set_no_delay(true)
		endpoint.buffer = PackedByteArray()
	var client: StreamPeerTCP = endpoint.client
	if client.poll() != OK or client.get_status() != StreamPeerTCP.STATUS_CONNECTED:
		drop_client(endpoint, unit)
		return
	# Packed arrays are values: work on a local copy and store it back.
	var buffer: PackedByteArray = endpoint.buffer
	var available := client.get_available_bytes()
	if available > 0:
		var data := client.get_data(available)
		if data[0] != OK:
			drop_client(endpoint, unit)
			return
		buffer.append_array(data[1])
	if buffer.size() > MAX_LINE:
		drop_client(endpoint, unit)
		return
	while true:
		var end: int = buffer.find(10)
		if end < 0:
			endpoint.buffer = buffer
			return
		var line: PackedByteArray = buffer.slice(0, end)
		buffer = buffer.slice(end + 1)
		endpoint.buffer = buffer
		var request: Variant = JSON.parse_string(line.get_string_from_utf8())
		var reply: Dictionary = {"ok": false, "error": "invalid request"}
		if request is Dictionary:
			reply = handle_unit(unit, request) if not unit.is_empty() else handle_station(request)
		client.put_data((JSON.stringify(reply) + "\n").to_utf8_buffer())


func drop_client(endpoint: Dictionary, unit: Dictionary) -> void:
	if endpoint.client != null:
		(endpoint.client as StreamPeerTCP).disconnect_from_host()
	endpoint.client = null
	endpoint.buffer = PackedByteArray()
	if not unit.is_empty():
		unit.cmd = [0.0, 0.0]
		unit.deadline = 0.0


func match_status() -> Dictionary:
	var lifecycle := "ended" if arena.match_ended else ("running" if arena.match_started else "waiting")
	return {"ok": true, "time_s": float(arena.simulation_time), "started": bool(arena.match_started),
		"ended": bool(arena.match_ended), "lifecycle": lifecycle, "attack_phase_start_s": attack_start,
		"match_duration_s": 100.0}


func public_profile() -> Dictionary:
	# Nominal values only: per-episode wheel radius errors and noise draws are not disclosed.
	var out := profile.duplicate(true)
	out.drive.erase("wheel_radius_error_fraction_std")
	return out


func handle_unit(unit: Dictionary, request: Dictionary) -> Dictionary:
	var action := str(request.get("action", ""))
	match action:
		"hello":
			return {"ok": true, "pami_id": unit.id, "team": team, "ecurie": unit.ecurie, "profile": public_profile(),
				"session_id": arena.sensor_session_id}
		"status":
			return match_status()
		"wheels", "stop":
			if not arena.match_started or arena.match_ended:
				return {"ok": false, "error": "match inactif"}
			if action == "stop":
				unit.cmd = [0.0, 0.0]
				unit.deadline = 0.0
				return match_status()
			var left: Variant = request.get("left")
			var right: Variant = request.get("right")
			if not (left is float or left is int) or not (right is float or right is int) or not is_finite(float(left)) or not is_finite(float(right)):
				return {"ok": false, "error": "left and right wheel speeds (m/s) required"}
			unit.cmd = [float(left), float(right)]
			unit.deadline = float(arena.simulation_time) + float(profile.drive.command_watchdog_s)
			return match_status()
		"samples":
			var reply := match_status()
			reply["encoders"] = unit.encoders.duplicate()
			reply["ranges"] = unit.ranges.duplicate()
			reply["radio"] = unit.endpoint.radio.duplicate()
			unit.encoders.clear()
			unit.ranges.clear()
			unit.endpoint.radio.clear()
			return reply
		"radio_send":
			var error := send_radio(unit.id, "station", request.get("payload"))
			return {"ok": error.is_empty(), "error": error} if not error.is_empty() else match_status()
	return {"ok": false, "error": "unknown action"}


func handle_station(request: Dictionary) -> Dictionary:
	var action := str(request.get("action", ""))
	match action:
		"hello":
			var ids := []
			for unit in units:
				ids.append({"id": unit.id, "ecurie": unit.ecurie})
			return {"ok": true, "team": team, "pamis": ids, "cameras": station_camera_ids,
				"session_id": arena.sensor_session_id + "-station"}
		"status":
			return match_status()
		"calibrations":
			var all: Dictionary = arena.sensor_calibrations(false)
			var out := {}
			for id in station_camera_ids:
				if all.has(id):
					out[id] = all[id]
			return {"ok": true, "session_id": arena.sensor_session_id + "-station", "calibrations": out}
		"radio_send":
			var error := send_radio("station", str(request.get("to", "")), request.get("payload"))
			return {"ok": error.is_empty(), "error": error} if not error.is_empty() else match_status()
		"samples":
			var reply := match_status()
			reply["radio"] = station.radio.duplicate()
			station.radio.clear()
			return reply
	return {"ok": false, "error": "unknown action"}


# ------------------------------------------------------------------------------------------------ evaluation

## Ground truth for the supervisor (final score) only.
func truth() -> Array:
	var out := []
	for unit in units:
		var pose := world_pose(unit.body)
		out.append({"id": unit.id, "team": team, "ecurie": unit.ecurie, "pose_world": [pose.x, pose.y, pose.z],
			"removed": unit.removed, "removed_time_s": unit.removed_time_s, "removed_reason": unit.removed_reason})
	return out
