extends SceneTree
## Geometry-only ray and zone coverage sweep; no optical failures or stopping controller.
const Directional = preload("res://hardware_lab/directional_sensor.gd")
const Multi = preload("res://hardware_lab/multizone_sensor.gd")
const Lidar = preload("res://lidar.gd")

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var world := Node3D.new()
	root.add_child(world)
	var rows := []
	var mount := Transform3D(Basis.IDENTITY, Vector3(0, .075, 0))
	for height in [.03, .10, .109, .22, .40]:
		for distance in [.5, 1.0]:
			for degrees in range(-60, 61, 15):
				var angle := deg_to_rad(float(degrees))
				var body := StaticBody3D.new()
				var shape := BoxShape3D.new()
				shape.size = Vector3(.10, height, .10)
				var collider := CollisionShape3D.new()
				collider.shape = shape
				body.add_child(collider)
				body.position = Vector3(sin(angle)*distance, height/2.0, -cos(angle)*distance)
				world.add_child(body)
				var proxy := Node3D.new()
				proxy.position = body.position
				proxy.set_meta("lidar_size", shape.size)
				world.add_child(proxy)
				await physics_frame
				await physics_frame
				var space := world.get_world_3d().direct_space_state
				var directional = Directional.new({"mount":mount,"min_range_m":.2,"max_range_m":8.0,"frequency_hz":100.0})
				directional.update(space, Transform3D.IDENTITY, 0.0)
				var range_sample: Dictionary = directional.poll(0.0)[0]
				var frame_hits := []
				for resolution in [4,8]:
					var tof = Multi.new({"id":"tof","team":"yellow","mount":mount,"rows":resolution,"columns":resolution,
						"horizontal_fov_deg":45.0,"vertical_fov_deg":45.0,"min_range_m":.02,"max_range_m":4.0})
					tof.update(space, Transform3D.IDENTITY, 0.0)
					var frame: Dictionary = tof.poll(0.0)[0]
					frame_hits.append(frame.statuses.count("valid"))
				var lidar_detect := false
				for bearing in range(-180,180):
					if Lidar.cast_ray(Transform3D.IDENTITY, [proxy], deg_to_rad(float(bearing)), .39) > 0:
						lidar_detect = true
						break
				rows.append({"height_m":height,"width_m":.10,"depth_m":.10,"distance_m":distance,
					"bearing_deg":degrees,"tf_luna_ideal_ray":range_sample.status == "valid",
					"tof_4x4_hit_zones":frame_hits[0],"tof_8x8_hit_zones":frame_hits[1],"lidar_proxy_detected":lidar_detect})
				body.queue_free()
				proxy.queue_free()
				await process_frame
	print("RESULTS ", JSON.stringify(rows))
	quit()
