extends SceneTree

func _initialize() -> void:
	var scheduler = load("res://sensor_scheduler.gd").new(120)
	scheduler.configure("camera", 30)
	scheduler.configure("encoder", 100)
	scheduler.configure("lidar", 10)
	scheduler.configure("disabled", 30, false)
	var counts := {"camera": 0, "encoder": 0, "lidar": 0}
	var last := {"camera": -1.0, "encoder": -1.0, "lidar": -1.0}
	for i in range(120):
		for sample in scheduler.advance():
			assert(sample.sequence == counts[sample.sensor_id])
			assert(sample.acquisition_time_s > last[sample.sensor_id])
			counts[sample.sensor_id] += 1
			last[sample.sensor_id] = sample.acquisition_time_s
	assert(counts == {"camera": 30, "encoder": 100, "lidar": 10})
	scheduler.reset()
	assert(scheduler.tick == 0)
	assert(scheduler.sensors.encoder.sequence == 0)
	print("Sensor scheduler: rates, timestamps, disabled sensor and reset verified.")
	quit()
