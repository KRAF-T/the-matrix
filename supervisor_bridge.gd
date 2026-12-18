extends Node

# Optional local read-only lifecycle endpoint for a trusted launcher.
const MAX_LINE := 1024
var server := TCPServer.new()
var client: StreamPeerTCP
var buffer := PackedByteArray()
var arena: Node
var nonce := ""

func start(scene: Node, port: int, expected_nonce: String) -> Error:
	arena = scene
	nonce = expected_nonce
	return server.listen(port, "127.0.0.1")

func _process(_delta: float) -> void:
	if client == null:
		if server.is_connection_available():
			client = server.take_connection()
			client.set_no_delay(true)
			buffer.clear()
		return
	if client.poll() != OK or client.get_status() != StreamPeerTCP.STATUS_CONNECTED:
		client = null
		buffer.clear()
		return
	var available := client.get_available_bytes()
	if available == 0:
		return
	var data := client.get_data(available)
	if data[0] != OK:
		client.disconnect_from_host()
		return
	buffer.append_array(data[1])
	if buffer.size() > MAX_LINE:
		client.disconnect_from_host()
		return
	while true:
		var end := buffer.find(10)
		if end < 0:
			break
		var command: Variant = JSON.parse_string(buffer.slice(0, end).get_string_from_utf8())
		buffer = buffer.slice(end + 1)
		arena.check_ready_timeout()
		var valid: bool = command is Dictionary and command.get("action") in ["status", "observations", "observation_info"] and command.get("nonce", "") == nonce
		if not valid:
			client.put_data((JSON.stringify({"ok": false, "error": "invalid status request"}) + "\n").to_utf8_buffer())
			continue
		var action := str(command.get("action"))
		if action in ["observations", "observation_info"]:
			if not arena.observe_dual:
				client.put_data("{\"ok\":false,\"error\":\"observation disabled\"}\n".to_utf8_buffer())
				continue
			var reply := {"ok": true, "session_id": arena.sensor_session_id, "drops": arena.observation_drops}
			if action == "observation_info":
				reply["source_sessions"] = {"yellow": arena.sensor_session_id, "blue": arena.sensor_session_id + "-blue"}
				reply["configuration"] = arena.sensor_configuration.duplicate(true)
				client.put_data((JSON.stringify(reply) + "\n").to_utf8_buffer())
			else:
				var count: int = mini(128, arena.observation_queue.size())
				reply["items"] = arena.observation_queue.slice(0, count)
				reply["remaining"] = arena.observation_queue.size() - count
				reply["lifecycle"] = "ended" if arena.match_ended else ("running" if arena.match_started else "waiting")
				var send_error := client.put_data((JSON.stringify(reply) + "\n").to_utf8_buffer())
				if send_error == OK:
					arena.observation_queue = arena.observation_queue.slice(count)
				else:
					client.disconnect_from_host()
			continue
		var result := {"ok": true, "error": "",
			"lifecycle": "ended" if arena.match_ended else ("running" if arena.match_started else "waiting"),
			"time": arena.simulation_time, "end_reason": arena.match_end_reason,
			"ready": arena.controller_ready.duplicate(), "session_id": arena.sensor_session_id,
			"recording_state": arena.recording_state}
		client.put_data((JSON.stringify(result) + "\n").to_utf8_buffer())
