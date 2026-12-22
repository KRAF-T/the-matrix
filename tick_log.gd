extends RefCounted
## --tick-log=<file>: everything that enters or leaves the simulation, stamped with its physics tick, to locate the
## first difference between two runs of the same match (python3 -m batch.divergence A B). Floats are written as their
## exact bits. Diagnostics only: nothing here is read back by the simulation.

# Wall-clock identifiers, different in every run by construction.
const VOLATILE := ["session_id", "match_session_id"]
# Ticks are counted from the start of the simulator (settle ticks included), which the lockstep makes reproducible.
var file: FileAccess
var arena: Node


func open(path: String, scene: Node) -> bool:
	arena = scene
	file = FileAccess.open(path, FileAccess.WRITE)
	return file != null


func digest(bytes: PackedByteArray) -> String:
	var context := HashingContext.new()
	context.start(HashingContext.HASH_MD5)
	context.update(bytes)
	return context.finish().hex_encode()


func write(channel: String, value: Variant) -> void:
	file.store_line(JSON.stringify({"tick": arena.physics_tick, "sim": arena.simulation_time, "channel": channel, "value": value}))


## A command received from a program. Read-only requests (status, sample polls) are left out: their number depends on
## the programs' own polling, not on what they decide.
func command(team: String, request: Dictionary) -> void:
	if str(request.get("action", "")) in ["start", "drive", "wheels", "stop", "gripper"]:
		write("command." + team, request)


func sample(team: String, value: Dictionary) -> void:
	var metadata: Dictionary = value.get("metadata", {}).duplicate()
	for key in VOLATILE:
		metadata.erase(key)
	var body := value.duplicate()
	body.erase("metadata")
	body.erase("_deliver_at")
	var sensor := str(metadata.get("sensor_id", "?"))
	write("sensor.%s.%s" % [team, sensor], {"sequence": metadata.get("sequence"), "data": digest(var_to_bytes(body)),
		"monotonic_us": metadata.get("acquisition_monotonic_us")})


func camera(stream: Node, descriptor: Dictionary, jpeg: PackedByteArray) -> void:
	# Streams are named by their rank, not their port: ports differ between match slots.
	write("camera.%d.%s" % [arena.camera_streams().find(stream), descriptor.sensor_id], {"sequence": descriptor.sequence, "data": digest(jpeg),
		"monotonic_us": descriptor.acquisition_monotonic_us})


func state() -> void:
	var stones := []
	for stone in arena.stones:
		stones.append([stone.global_transform, stone.linear_velocity, stone.angular_velocity, stone.sleeping])
	for robot in [["yellow", arena.robot, arena.drivetrain], ["blue", arena.other_robot, arena.other_drivetrain]]:
		var body: Node3D = robot[1]
		write("pose." + str(robot[0]), var_to_bytes(body.global_transform).hex_encode())
		if robot[2] != null:
			write("wheels." + str(robot[0]), var_to_bytes(robot[2].actual).hex_encode())
	write("stones", digest(var_to_bytes(stones)))
