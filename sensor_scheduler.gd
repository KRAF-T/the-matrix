extends RefCounted
## Tick-based scheduler foundation. One call to advance represents one completed
## physics step; an enabled sensor can acquire at most once per step.

var tick_rate: int
var tick: int = 0
var sensors := {}

func _init(physics_hz: int) -> void:
	assert(physics_hz > 0)
	tick_rate = physics_hz

func configure(sensor_id: String, frequency_hz: int, enabled := true) -> void:
	assert(not sensor_id.is_empty() and frequency_hz > 0 and frequency_hz <= tick_rate)
	sensors[sensor_id] = {"frequency": frequency_hz, "enabled": enabled, "phase": 0, "sequence": 0}

func reset() -> void:
	tick = 0
	for sensor in sensors.values():
		sensor.phase = 0
		sensor.sequence = 0

func advance() -> Array[Dictionary]:
	tick += 1
	var due: Array[Dictionary] = []
	for id in sensors:
		var sensor: Dictionary = sensors[id]
		if not sensor.enabled:
			continue
		sensor.phase += sensor.frequency
		if sensor.phase >= tick_rate:
			sensor.phase -= tick_rate
			due.append({"sensor_id": id, "sequence": sensor.sequence, "acquisition_time_s": float(tick) / tick_rate})
			sensor.sequence += 1
	return due
