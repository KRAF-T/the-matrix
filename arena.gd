extends Node3D

const MAT_TEXTURE = preload("res://assets/tapis-eurobot-2027.png")
const STONE_TAG = preload("res://assets/tag-pierre.png")
const ROBOT_TAG_BLUE = preload("res://assets/tag-robot-1.png")
const ROBOT_TAG_YELLOW = preload("res://assets/tag-robot-6.png")
const CameraStream = preload("res://camera_stream.gd")
const Lidar = preload("res://lidar.gd")
const LidarView = preload("res://lidar_view.gd")
const Mecanum = preload("res://mecanum.gd")
const Gripper = preload("res://gripper.gd")

const TABLE_WIDTH := 3.0
const TABLE_DEPTH := 2.0
const RIM_HEIGHT := 0.070
const RIM_THICKNESS := 0.022
const CANONICAL_WHEELS := ["front_left", "rear_left", "front_right", "rear_right"]
var wheel_order: Array = CANONICAL_WHEELS.duplicate()
var chassis_dimensions := Vector3(0.280, 0.22, 0.300)
var gripper_config: Dictionary = {}
var camera_resolution := Vector2i(640, 360)
var camera_settings_by_id: Dictionary = {}
var other_camera_settings: Dictionary = {}
var central_camera_owner := "none"
var wheel_radius := 0.042
var wheel_half_track := 0.1215
var wheel_half_wheelbase := 0.092
var lidar_height := 0.390
var lidar_hz := 10
var sensor_lidar_enabled := true
var camera_mount_config: Dictionary = {}
var camera_target_config: Dictionary = {}
const STONE_MASS := 0.09
const ROBOT_PUSH_FORCE := 12.0 # provisional traction limit, N
var robot_mass_kg := 6.0 # provisional; replace with a measured mass
var other_robot_mass_kg := 6.0
var robot_push_force_n := ROBOT_PUSH_FORCE
const ROBOT_SPEED := 0.35

const ROBOT_TURN_RATE := 1.6
## Speed limits of the controlled robots (normalized bridge commands are scaled by these). Defaults keep the
## historical 0.35 m/s and 1.6 rad/s; `simulation.robot_max_speed_m_s` / `robot_max_turn_rad_s` override them.
## The scripted opponent keeps ROBOT_SPEED. Wheel speeds remain capped by the dynamics profile (max_wheel_rad_s).
var robot_speed := ROBOT_SPEED
var robot_turn_rate := ROBOT_TURN_RATE
const LOOP_DURATION := 18.0
## Fixed beacon supports (general rules G.3, figure 2): each end edge carries three, two of the owning team's colour
## in the corners and one of the other colour in the middle; a team's three sites are therefore its two corners on its
## own end edge and the centre of the opponent's end edge. The `lateral` camera sits on the own-end corner at world
## x = +0.93 m; `support_a` (own-end corner at x = -0.93 m) and `support_b` (centre of the opponent's end edge) are
## optional cameras, disabled by default: a disabled site is not built, not rendered, not streamed and has no SDK ID.
## Blue's sites are the yellow ones rotated by 180 degrees about the vertical. Only with central_camera_owner = "per_team".
const SUPPORT_IDS := ["support_a", "support_b"]
const SUPPORT_WORLD_XY := {"support_a": [-0.93, 1.594], "support_b": [0.0, -1.594]}   # yellow frame; 1.594 = 1.5 + 0.044 + 0.05
const LATERAL_WORLD_XY := [0.93, 1.594]
const CAMERA_IDS := ["overview", "central", "lateral", "robot", "central_blue", "support_a", "support_b"]
const SENSOR_CAMERA_IDS := ["central", "lateral", "robot", "central_blue", "support_a", "support_b"]
const CAMERA_LABELS := ["Vue générale", "Balise centrale", "Balise latérale", "Caméra embarquée", "Balise centrale bleue"]

var robot: Node3D
var wheels: Array[Node3D] = []
var cameras: Array[Camera3D] = []
var camera_mounts: Array[Node3D] = []
var indicator: Label
var selected_camera := 0
var simulation_time := 0.0
var paused := false
var shake := false
var wheel_distance := 0.0
var stream: CameraStream
var stream_port := 0
var command_port := 8766
var sensor_effects := false
var venue_enabled := false
var people: Array[Node3D] = []
var venue_lights: Array[SpotLight3D] = []
var physics_mode := false
var stones: Array[RigidBody3D] = []
var other_robot: Node3D
var dual_robot := false
var dual_idle_opponent := false
var controller_auth := false
var yellow_controller_token := ""
var blue_controller_token := ""
var other_gripper: Gripper
var other_drive := Vector3.ZERO
var other_deadline := 0.0
## Independent wheel commands, normalized to +/-1 of max wheel speed; empty when chassis drive is used.
## Order: FL, RL, FR, RR (same as drivetrain).
var other_wheels := PackedFloat32Array()
var remote_wheels := PackedFloat32Array()
var other_encoder_angles := PackedFloat64Array([0.0, 0.0, 0.0, 0.0])
var other_encoder_samples: Array[Dictionary] = []
var other_imu_samples: Array[Dictionary] = []
var other_lidar_samples: Array[Dictionary] = []
var other_imu_model
var other_imu_current := {}
var other_camera: Camera3D
var other_lateral_camera: Camera3D
var other_support_cameras := {}
var other_stream: CameraStream
## Optional live dashboard (--dashboard). Read-only consumers of delivered samples.
var dashboard: CanvasLayer
var telemetry_tap := Callable()
## Authoritative score by team, e.g. {"yellow": 12, "blue": 8, "partial": true}. Empty until a scoring
## system exists; the dashboard then shows the score as not evaluated. See docs/dashboard.md.
var match_score: Dictionary = {}
## Per-team breakdown shown on the end-of-match screen (filled by the supervisor, see supervisor_bridge.gd).
var match_score_detail: Dictionary = {}
var other_rolling_distances := PackedFloat32Array()
var other_rolling_times: Array[float] = []
var other_rolling_start := 0.0
var other_lidar_sequence := 0
var other_lidar_rng := RandomNumberGenerator.new()
var other_rolling_period := 0.1
var other_rolling_count := Lidar.POINTS
var other_pending_lidar: Array[Dictionary] = []
var lidar_obstacles: Array[Node3D] = []
var lidar_display: Control
var lidar_scan := PackedFloat32Array()
var last_lidar_time := -1.0
var last_lidar_monotonic_us := 0
var last_lidar_turn := -1
var lidar_enabled := false
var gripper: Gripper
var match_mode := false
var match_bridge: Node
## PAMI fleet and team-station camera feed (simulation.pami, docs/pami-integration.md).
var pami_fleet: Node
var station_stream: CameraStream
var other_bridge: Node
var supervisor_bridge: Node
var observe_dual := false
var observe_lossless := false
var observe_lossless_cameras := false
var observation_camera_pending := 0
var observation_camera_bytes := 0
const OBSERVATION_CAMERA_RESUME_BYTES := 16 * 1024 * 1024
const OBSERVATION_CAMERA_LIMIT_BYTES := 96 * 1024 * 1024
var observation_terminal := false
var observation_finalizing := false
var observation_error := ""
var observation_paused := false
var observation_deadline_us := 0
var observation_event_counts := {}
const OBSERVATION_STALL_TIMEOUT_US := 30000000
const OBSERVATION_PAUSE_AT := 896
var observation_queue: Array[Dictionary] = []
var observation_drops := 0
const OBSERVATION_QUEUE_LIMIT := 1024
var next_feedback_time := 0.0
var match_started := false
var controller_ready := [false, false]
var match_ended := false
var match_end_reason := ""
var ready_timeout_s := 0.0
var ready_deadline_us := 0
var recording_state := "inactive"
var recording_error := ""
var remote_drive := Vector3.ZERO
var remote_deadline := 0.0
# Optional sensor foundation mode uses an explicit 120 Hz physics timeline.
var sensor_mode := false
var evaluation_enabled := false
var camera_evaluation_enabled := false
var camera_truth_queue: Array[Dictionary] = []
var camera_truth_drops := 0
var evaluation_markers: Array[Dictionary] = []
var experimental_hardware = null
var other_experimental_hardware = null
var evaluation_events: Array[Dictionary] = []
# Evaluation-only counts of motion-query collision ticks, not distinct contacts.
var evaluation_collision_ticks := {"yellow": {"stone": 0, "other": 0}, "blue": {"stone": 0, "other": 0}}
var evaluation_robot_velocity := Vector3.ZERO
var evaluation_opponent_velocity := Vector3.ZERO
var evaluation_robot_yaw_rate := 0.0
var evaluation_last_gripper_status := ""
var sensor_scheduler
var other_sensor_scheduler
var other_encoder_hz := 100
var other_imu_hz := 100
var other_encoder_enabled := true
var other_imu_enabled := true
var sensor_configuration: Dictionary = {}
var encoder_angles := PackedFloat64Array([0.0, 0.0, 0.0, 0.0])
var encoder_samples: Array[Dictionary] = []
var drivetrain = preload("res://drivetrain.gd").new()
var other_drivetrain = preload("res://drivetrain.gd").new()
var dynamics_profile: Dictionary = {}
var other_dynamics_profile: Dictionary = {}
var encoder_settings: Dictionary = {}
var other_encoder_settings: Dictionary = {}
var encoder_rng := RandomNumberGenerator.new()
var other_encoder_rng := RandomNumberGenerator.new()
var other_pending_encoders: Array[Dictionary] = []
var other_pending_imu: Array[Dictionary] = []
var pending_encoders: Array[Dictionary] = []
var pending_imu: Array[Dictionary] = []
var imu_samples: Array[Dictionary] = []
var lidar_samples: Array[Dictionary] = []
var rolling_distances := PackedFloat32Array()
var rolling_times: Array[float] = []
var rolling_start := 0.0
var rolling_sequence := 0
var lidar_parameters: Dictionary = {}
var other_lidar_parameters: Dictionary = {}
var other_lidar_hz := 10
var other_lidar_enabled := true
var lidar_rng := RandomNumberGenerator.new()
var rolling_period := 0.1
var rolling_count := Lidar.POINTS
var pending_lidar: Array[Dictionary] = []
const LIDAR_QUEUE_LIMIT := 64
var imu_model
var imu_mount_config: Dictionary = {}
var imu_gravity := 9.8
var imu_current := {}
var sensor_session_id := ""
var encoder_ticks_per_revolution := 1024
const ENCODER_QUEUE_LIMIT := 512


## Loop timing (CONTROL-LOOP-STABILITY-001, docs/control-loop-stability.md). Configured by
## simulation.loop_timing in the sensor configuration, overridden by --bridge-physics-poll=0|1,
## --isolate-camera-draws=0|1 and --dashboard-hz=N.
## * bridge_physics_poll: the command bridges are also served at every physics tick, and motion commands go through
##   a bounded, timestamped queue applied at the start of the next tick (both robots before either moves).
## * isolate_camera_draws: the camera captures of a physics tick (both teams) are rendered by a single forced draw
##   that leaves out the main window (3D view and dashboard).
## * dashboard_hz: the main window is drawn at this rate (0: every frame, the Godot default). Between two window
##   frames the main loop runs physics, bridges and camera delivery without waiting for a render.
var bridge_physics_poll := true
var isolate_camera_draws := true
var dashboard_hz := 0.0
var physics_tick := 0
var camera_draw_requested := false
var next_window_draw_us := 0


## SIMULATION-BATCH-SCALE-001 -- server modes.
## Virtual clock (--virtual-clock): in a running match, physics only advances up to the instant granted by the
## supervisor ("grant" action), so the simulated time no longer depends on the wall clock. The command latency
## model (--vclock-command-latency=S) delays the application of a motion command by S *simulated* seconds.
var vclock_enabled := false
var vclock_grant_s := 0.0
var vclock_waiting := false
var vclock_start_hold_expired := false


func camera_streams() -> Array:
	var streams: Array = []
	for team_stream in [stream, other_stream]:
		if team_stream != null:
			streams.append(team_stream)
			streams.append_array(team_stream.beacon_targets.values())
	if station_stream != null:
		streams.append(station_stream)
	return streams


## True when no camera capture is in flight, every camera socket has been written out and every port of ``wanted`` has
## its reader authenticated. The lockstep grant is only acknowledged then.
func camera_output_idle(wanted: Array) -> bool:
	for camera_stream in camera_streams():
		if not camera_stream.delivery_idle(wanted.has(camera_stream.listen_port)):
			return false
	return true


## Packets written per camera port: what each reader must have consumed before it moves on to the next instant.
func camera_sent() -> Dictionary:
	var counts := {}
	for camera_stream in camera_streams():
		if camera_stream.peer != null:
			counts[str(camera_stream.listen_port)] = camera_stream.sent_packets
	return counts
var vclock_command_latency_s := 0.0
var vclock_now_s := 0.0        # virtual instant of the last supervisor request
var vclock_t0_s := -1.0        # virtual instant of simulated time 0


## Acquisition timestamp of sensors and "clock_sync": the same clock as the programs' time.monotonic().
func sensor_ticks_usec() -> int:
	if not vclock_enabled:
		return Time.get_ticks_usec()
	if match_started and vclock_t0_s >= 0.0:
		return int((vclock_t0_s + simulation_time) * 1e6)
	return int(vclock_now_s * 1e6)
## Physics ticks run before the match logic may start, so that the table is at rest at a tick count that does not depend
## on how long the controllers took to start (--vclock-settle-ticks=N).
var vclock_settle_ticks := 480
var trace_origin := -1
## render_main=false: the main window (3D view and dashboard) is never drawn; the camera SubViewports are still
## rendered, by forced draws at the scheduled acquisition instants only.
var render_main := true
## --physics-trace=<file>[:every=N]: one JSON line every N physics ticks of a running match (default 6, i.e. 20 Hz):
## [tick since start, sim_s, yellow x/z/yaw, blue x/z/yaw, stones hash (rounded), stones hash (exact bits), collisions, PAMI poses]. Floats are written with 9 decimals, so two
## runs agree line for line exactly when their physics agrees to that precision.
var trace_file: FileAccess = null
var trace_every := 6
const TickLog := preload("res://tick_log.gd")
var tick_log: TickLog = null


func configure_loop_timing(settings: Dictionary) -> bool:
	var loop_timing: Variant = settings.get("loop_timing", {})
	if not loop_timing is Dictionary:
		push_error("Invalid loop_timing configuration")
		return false
	bridge_physics_poll = bool(loop_timing.get("bridge_physics_poll", bridge_physics_poll))
	isolate_camera_draws = bool(loop_timing.get("isolate_camera_draws", isolate_camera_draws))
	var hz: Variant = loop_timing.get("dashboard_hz", dashboard_hz)
	render_main = bool(loop_timing.get("render_main", render_main))
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--render-main="):
			render_main = arg.trim_prefix("--render-main=") == "1"
		elif arg == "--virtual-clock":
			vclock_enabled = true
		elif arg.begins_with("--physics-trace="):
			var spec := arg.trim_prefix("--physics-trace=").split(":every=")
			trace_file = FileAccess.open(spec[0], FileAccess.WRITE)
			if trace_file == null:
				push_error("Cannot open the physics trace file")
				return false
			trace_every = maxi(1, int(spec[1])) if spec.size() > 1 else 6
		elif arg.begins_with("--tick-log="):
			tick_log = TickLog.new()
			if not tick_log.open(arg.trim_prefix("--tick-log="), self):
				push_error("Cannot open the tick log file")
				return false
		elif arg.begins_with("--vclock-settle-ticks="):
			vclock_settle_ticks = maxi(0, int(arg.trim_prefix("--vclock-settle-ticks=")))
		elif arg.begins_with("--vclock-command-latency="):
			vclock_command_latency_s = float(arg.trim_prefix("--vclock-command-latency="))
		if arg.begins_with("--bridge-physics-poll="):
			bridge_physics_poll = arg.trim_prefix("--bridge-physics-poll=") == "1"
		elif arg.begins_with("--isolate-camera-draws="):
			isolate_camera_draws = arg.trim_prefix("--isolate-camera-draws=") == "1"
		elif arg.begins_with("--dashboard-hz="):
			hz = float(arg.trim_prefix("--dashboard-hz="))
	if not (hz is int or hz is float) or not is_finite(float(hz)) or float(hz) < 0.0 or float(hz) > 1000.0:
		push_error("Invalid dashboard_hz")
		return false
	dashboard_hz = float(hz)
	if dashboard_hz > 0.0 and DisplayServer.get_name() != "headless":
		# The window is paced by dashboard_hz: waiting for the screen refresh would stall the bridges again, and
		# an uncapped loop would spin a core between draws.
		DisplayServer.window_set_vsync_mode(DisplayServer.VSYNC_DISABLED)
		if Engine.max_fps == 0:
			Engine.max_fps = 500
	if not is_finite(vclock_command_latency_s) or vclock_command_latency_s < 0.0 or vclock_command_latency_s > 1.0:
		push_error("Invalid --vclock-command-latency (0 to 1 simulated second)")
		return false
	if not render_main and "--dashboard" not in OS.get_cmdline_user_args():
		RenderingServer.render_loop_enabled = false
	return true


func _ready() -> void:
	observe_lossless_cameras = "--lossless-cameras" in OS.get_cmdline_user_args()
	observe_lossless = observe_lossless_cameras or "--lossless-observe" in OS.get_cmdline_user_args()
	observe_dual = observe_lossless or "--observe-dual" in OS.get_cmdline_user_args()
	controller_auth = "--controller-auth" in OS.get_cmdline_user_args()
	if controller_auth:
		yellow_controller_token = OS.get_environment("MATRIX_YELLOW_TOKEN")
		blue_controller_token = OS.get_environment("MATRIX_BLUE_TOKEN")
		if yellow_controller_token.length() < 32 or yellow_controller_token.length() > 256 or blue_controller_token.length() < 32 or blue_controller_token.length() > 256 or yellow_controller_token == blue_controller_token:
			push_error("Controller authentication requires two distinct tokens of 32 to 256 characters")
			get_tree().quit(1)
			return
	dual_idle_opponent = "--dual-idle" in OS.get_cmdline_user_args()
	dual_robot = dual_idle_opponent or "--dual-robot" in OS.get_cmdline_user_args()
	sensor_mode = "--sensor-foundations" in OS.get_cmdline_user_args()
	if not sensor_mode and not configure_loop_timing({}):
		get_tree().quit(1)
		return
	evaluation_enabled = sensor_mode and "--evaluation" in OS.get_cmdline_user_args()
	camera_evaluation_enabled = evaluation_enabled and "--camera-evaluation" in OS.get_cmdline_user_args()
	if sensor_mode:
		var config_path := "res://sensor_config.json"
		for arg in OS.get_cmdline_user_args():
			if arg.begins_with("--sensor-config="):
				config_path = arg.trim_prefix("--sensor-config=")
		var config: Variant = JSON.parse_string(FileAccess.get_file_as_string(config_path))
		if not config is Dictionary or not config.get("simulation") is Dictionary:
			push_error("Invalid sensor configuration")
			get_tree().quit(1)
			return
		sensor_configuration = config.duplicate(true)
		var settings: Dictionary = config.simulation
		var timeout_value: Variant = settings.get("controller_ready_timeout_wall_s", 0.0)
		if not (timeout_value is int or timeout_value is float) or not is_finite(float(timeout_value)) or float(timeout_value) < 0.0:
			push_error("Invalid controller readiness timeout")
			get_tree().quit(1)
			return
		ready_timeout_s = float(timeout_value)
		if not configure_loop_timing(settings):
			get_tree().quit(1)
			return
		robot_speed = float(settings.get("robot_max_speed_m_s", ROBOT_SPEED))
		robot_turn_rate = float(settings.get("robot_max_turn_rad_s", ROBOT_TURN_RATE))
		if not is_finite(robot_speed) or robot_speed <= 0.0 or not is_finite(robot_turn_rate) or robot_turn_rate <= 0.0:
			push_error("Invalid robot speed limits")
			get_tree().quit(1)
			return
		var profiles: Dictionary = JSON.parse_string(FileAccess.get_file_as_string("res://dynamics_profiles.json"))
		var profile_name := str(settings.get("dynamics_profile", "ideal"))
		for arg in OS.get_cmdline_user_args():
			if arg.begins_with("--dynamics-profile="):
				profile_name = arg.trim_prefix("--dynamics-profile=")
		if not profiles.has(profile_name) or not profiles[profile_name] is Dictionary:
			push_error("Unknown dynamics profile: " + profile_name)
			get_tree().quit(1)
			return
		dynamics_profile = profiles[profile_name].duplicate(true)
		for section in ["drivetrain", "encoder", "imu"]:
			var overrides: Dictionary = settings.get("dynamics_overrides", {}).get(section, {})
			if not dynamics_profile.has(section): dynamics_profile[section] = {}
			dynamics_profile[section].merge(overrides, true)
		other_dynamics_profile = dynamics_profile.duplicate(true)
		for section in ["drivetrain", "encoder", "imu"]:
			other_dynamics_profile[section].merge(settings.get("blue_dynamics_overrides", {}).get(section, {}), true)
		# "model": "revd" choisit le modèle d'efforts du châssis Rev D (revd_drivetrain.gd).
		if str(dynamics_profile.drivetrain.get("model", "")) == "revd":
			drivetrain = preload("res://revd_drivetrain.gd").new()
		if str(other_dynamics_profile.drivetrain.get("model", "")) == "revd":
			other_drivetrain = preload("res://revd_drivetrain.gd").new()
		encoder_settings = dynamics_profile.encoder
		other_encoder_settings = other_dynamics_profile.encoder
		encoder_rng.seed = int(encoder_settings.get("random_seed", int(settings.get("random_seed", 0)) + 1))
		other_encoder_rng.seed = int(settings.get("blue_encoder_random_seed", encoder_rng.seed + 100003))
		var physical: Dictionary = config.get("physical_provisional", {})
		robot_mass_kg = float(physical.get("robot_mass_kg", dynamics_profile.drivetrain.get("mass_kg", 6.0)))
		other_robot_mass_kg = float(physical.get("other_robot_mass_kg", other_dynamics_profile.drivetrain.get("mass_kg", robot_mass_kg)))
		robot_push_force_n = float(physical.get("robot_push_force_n", ROBOT_PUSH_FORCE))
		if not is_finite(robot_mass_kg) or robot_mass_kg <= 0.0 or not is_finite(other_robot_mass_kg) or other_robot_mass_kg <= 0.0 or not is_finite(robot_push_force_n) or robot_push_force_n <= 0.0:
			push_error("Robot contact masses and force must be finite and positive")
			get_tree().quit(1)
			return
		if str(dynamics_profile.drivetrain.get("model", "")) == "revd":
			dynamics_profile.drivetrain["mass_kg"] = robot_mass_kg
		if str(other_dynamics_profile.drivetrain.get("model", "")) == "revd":
			other_dynamics_profile.drivetrain["mass_kg"] = other_robot_mass_kg
		drivetrain.configure(dynamics_profile.drivetrain)
		other_drivetrain.configure(other_dynamics_profile.drivetrain)
		wheel_order = physical.get("wheel_order", CANONICAL_WHEELS)
		var sorted_order := wheel_order.duplicate()
		sorted_order.sort()
		var sorted_expected := CANONICAL_WHEELS.duplicate()
		sorted_expected.sort()
		if sorted_order != sorted_expected:
			push_error("wheel_order must be a permutation of the four wheel IDs")
			get_tree().quit(1)
			return
		chassis_dimensions = configured_camera_vector(physical, "chassis_dimensions_godot_m", chassis_dimensions)
		gripper_config = physical.get("gripper", {})
		if chassis_dimensions.x <= 0 or chassis_dimensions.y <= 0 or chassis_dimensions.z <= 0:
			push_error("Invalid chassis dimensions")
			get_tree().quit(1)
			return
		wheel_radius = float(physical.get("wheel_radius_m", 0.042))
		wheel_half_track = float(physical.get("wheel_half_track_m", 0.1215))
		wheel_half_wheelbase = float(physical.get("wheel_half_wheelbase_m", 0.092))
		lidar_height = float(physical.get("lidar_height_m", 0.390))
		camera_mount_config = physical.get("camera_mounts_godot_m", {})
		camera_target_config = physical.get("camera_targets_godot_m", {})
		if wheel_radius <= 0 or wheel_half_track <= 0 or wheel_half_wheelbase <= 0 or lidar_height <= 0:
			push_error("Invalid physical sensor configuration")
			get_tree().quit(1)
			return
		seed(int(settings.get("random_seed", 0)))
		var resolution: Variant = settings.get("camera_resolution_px", [])
		if not resolution is Array or resolution.size() != 2 or int(resolution[0]) < 16 or int(resolution[1]) < 16 or int(resolution[0]) > 4096 or int(resolution[1]) > 4096:
			push_error("Invalid camera resolution")
			get_tree().quit(1)
			return
		camera_resolution = Vector2i(int(resolution[0]), int(resolution[1]))
		var tick_hz := int(settings.get("physics_hz", 0))
		var encoder_hz := int(settings.get("encoder_hz", 0))
		var imu_hz := int(settings.get("imu_hz", 0))
		lidar_hz = int(settings.get("lidar_hz", 0))
		sensor_lidar_enabled = bool(settings.get("lidar_enabled", true))
		var lidar_config: Dictionary = settings.get("lidar", {})
		var lidar_profiles: Variant = JSON.parse_string(FileAccess.get_file_as_string("res://lidar_profiles.json"))
		var profile := str(lidar_config.get("profile", "ideal"))
		if not lidar_profiles is Dictionary or not lidar_profiles.has(profile):
			push_error("Unknown LiDAR profile")
			get_tree().quit(1)
			return
		lidar_parameters = lidar_profiles[profile].duplicate(true)
		for key in ["measurement_hz", "min_range_m", "max_range_m", "mount_position_godot_m", "mount_rotation_godot_rad", "blind_sectors_rad"]:
			if lidar_config.has(key):
				lidar_parameters[key] = lidar_config[key]
		lidar_parameters.merge(lidar_config.get("overrides", {}), true)
		if not valid_lidar_parameters(lidar_parameters) or lidar_hz <= 0 or float(lidar_parameters.get("measurement_hz", 4500.0)) / (lidar_hz * (1.0 - float(lidar_parameters.get("rotation_variation", 0.0)))) > 2048.0:
			push_error("Invalid LiDAR configuration")
			get_tree().quit(1)
			return
		var blue_lidar: Dictionary = settings.get("blue_lidar", {})
		other_lidar_parameters = lidar_parameters.duplicate(true)
		other_lidar_parameters.merge(blue_lidar.get("overrides", {}), true)
		other_lidar_hz = int(blue_lidar.get("hz", lidar_hz))
		other_lidar_enabled = bool(blue_lidar.get("enabled", sensor_lidar_enabled))
		if not valid_lidar_parameters(other_lidar_parameters) or other_lidar_hz <= 0 or other_lidar_hz > tick_hz or float(other_lidar_parameters.get("measurement_hz", 4500.0)) / (other_lidar_hz * (1.0 - float(other_lidar_parameters.get("rotation_variation", 0.0)))) > 2048.0:
			push_error("Invalid blue LiDAR configuration")
			get_tree().quit(1)
			return
		lidar_rng.seed = int(settings.get("random_seed", 0))
		other_lidar_rng.seed = int(blue_lidar.get("random_seed", lidar_rng.seed + 100003))
		rolling_period = 1.0 / lidar_hz if lidar_hz > 0 else 0.1
		rolling_count = maxi(1, roundi(float(lidar_parameters.get("measurement_hz", 4500.0)) * rolling_period))
		other_rolling_period = 1.0 / other_lidar_hz
		other_rolling_count = maxi(1, roundi(float(other_lidar_parameters.get("measurement_hz", 4500.0)) * other_rolling_period))

		encoder_ticks_per_revolution = int(settings.get("encoder_ticks_per_revolution", 0))
		if tick_hz <= 0 or imu_hz <= 0 or imu_hz > tick_hz or encoder_hz <= 0 or encoder_hz > tick_hz or encoder_ticks_per_revolution <= 0 or lidar_hz <= 0 or lidar_hz > tick_hz:
			push_error("Unsupported sensor configuration")
			get_tree().quit(1)
			return
		Engine.physics_ticks_per_second = tick_hz
		sensor_scheduler = preload("res://sensor_scheduler.gd").new(tick_hz)
		sensor_scheduler.configure("wheel_encoders", encoder_hz, bool(settings.get("encoders_enabled", true)))
		sensor_scheduler.configure("imu", imu_hz, bool(settings.get("imu_enabled", true)))
		var blue_sensors: Dictionary = settings.get("blue_sensors", {})
		other_encoder_hz = int(blue_sensors.get("encoder_hz", encoder_hz))
		other_imu_hz = int(blue_sensors.get("imu_hz", imu_hz))
		other_encoder_enabled = bool(blue_sensors.get("encoders_enabled", settings.get("encoders_enabled", true)))
		other_imu_enabled = bool(blue_sensors.get("imu_enabled", settings.get("imu_enabled", true)))
		if other_encoder_hz <= 0 or other_encoder_hz > tick_hz or other_imu_hz <= 0 or other_imu_hz > tick_hz:
			push_error("Invalid blue sensor schedule")
			get_tree().quit(1)
			return
		other_sensor_scheduler = preload("res://sensor_scheduler.gd").new(tick_hz)
		other_sensor_scheduler.configure("wheel_encoders", other_encoder_hz, other_encoder_enabled)
		other_sensor_scheduler.configure("imu", other_imu_hz, other_imu_enabled)
		var mount: Dictionary = physical.get("imu_mount", {})
		var position := configured_camera_vector(mount, "position_robot_base_m", Vector3.ZERO)
		var rpy := configured_camera_vector(mount, "rpy_robot_base_rad", Vector3.ZERO)
		imu_mount_config = {"parent_frame": "robot_base", "frame_id": "imu",
			"position_m": [position.x, position.y, position.z], "rpy_rad": [rpy.x, rpy.y, rpy.z]}
		var gravity := float(ProjectSettings.get_setting("physics/3d/default_gravity", 9.8))
		imu_gravity = gravity
		if gravity <= 0:
			push_error("Invalid IMU gravity")
			get_tree().quit(1)
			return
		imu_model = preload("res://imu.gd").new()
		imu_model.configure(position, rpy, gravity)
		imu_model.configure_effects(dynamics_profile.imu, int(dynamics_profile.imu.get("random_seed", int(settings.get("random_seed", 0)) + 2)))
		sensor_scheduler.configure("lidar_delivery", lidar_hz, sensor_lidar_enabled)
		var camera_settings: Dictionary = settings.get("cameras", {})
		var mast_id: Variant = settings.get("mast_camera_id")
		if mast_id != null and not mast_id in SENSOR_CAMERA_IDS:
			push_error("Invalid mast_camera_id")
			get_tree().quit(1)
			return
		for camera_id in SENSOR_CAMERA_IDS:
			# La caméra bleue est optionnelle : absente de la configuration, elle reste désactivée.
			var overrides: Dictionary = camera_settings.get(camera_id, {"hz": 30, "enabled": false} if camera_id == "central_blue" or camera_id in SUPPORT_IDS else {})
			var camera_profiles: Dictionary = settings.get("camera_profiles", {})
			var camera_profile_name := str(overrides.get("profile", "hawkeye_reference" if camera_id == mast_id else ""))
			if not camera_profile_name.is_empty() and not camera_profiles.has(camera_profile_name):
				push_error("Unknown camera profile for " + camera_id)
				get_tree().quit(1)
				return
			var entry: Dictionary = camera_profiles.get(camera_profile_name, {}).duplicate(true)
			entry.merge(overrides, true)
			var dimensions: Variant = entry.get("resolution_px", [camera_resolution.x, camera_resolution.y])
			var default_fov: float = [76.0, 73.0, 66.0, 76.0, 73.0, 73.0][SENSOR_CAMERA_IDS.find(camera_id)]
			var fov := float(entry.get("fov_deg", default_fov))
			var quality := float(entry.get("jpeg_quality", 0.85))
			if not dimensions is Array or dimensions.size() != 2 or int(dimensions[0]) < 16 or int(dimensions[1]) < 16 or int(dimensions[0]) > 8192 or int(dimensions[1]) > 8192 or fov <= 1.0 or fov >= 179.0 or quality < 0.0 or quality > 1.0:
				push_error("Invalid camera configuration for " + camera_id)
				get_tree().quit(1)
				return
			var effect_profiles: Dictionary = settings.get("camera_effect_profiles", {})
			var effect_profile := str(entry.get("effects_profile", ""))
			if not effect_profile.is_empty() and not effect_profiles.has(effect_profile):
				push_error("Unknown camera effects profile for " + camera_id)
				get_tree().quit(1)
				return
			var effects: Variant = entry.get("effects", {})
			if not effects is Dictionary:
				push_error("Invalid camera effects for " + camera_id)
				get_tree().quit(1)
				return
			if not effect_profile.is_empty():
				var merged_effects: Dictionary = effect_profiles[effect_profile].duplicate(true)
				merged_effects.merge(effects, true)
				effects = merged_effects
			entry["effects"] = effects
			var distortion: Variant = effects.get("distortion", [0.0, 0.0, 0.0, 0.0, 0.0])
			if not distortion is Array or distortion.size() != 5:
				push_error("Invalid distortion coefficients for " + camera_id)
				get_tree().quit(1)
				return
			for coefficient in distortion:
				if not (coefficient is int or coefficient is float) or not is_finite(float(coefficient)) or absf(float(coefficient)) > 1.0:
					push_error("Invalid distortion coefficient for " + camera_id)
					get_tree().quit(1)
					return
			for key in ["readout_s", "exposure_s", "noise_std", "focus_radius_px", "exposure_gain", "exposure_variation", "exposure_variation_hz", "vibration_rad", "vibration_hz"]:
				var value: Variant = effects.get(key, 1.0 if key == "exposure_gain" else 0.0)
				if not (value is int or value is float) or not is_finite(float(value)) or float(value) < 0.0:
					push_error("Invalid camera effect " + key + " for " + camera_id)
					get_tree().quit(1)
					return
			var focus: Variant = effects.get("focus", {})
			if not focus is Dictionary or not str(focus.get("mode", "fixed")) in ["fixed", "auto"]:
				push_error("Invalid focus configuration for " + camera_id)
				get_tree().quit(1)
				return
			for key in ["distance_m", "max_distance_m", "response_m_s", "blur_px_per_diopter", "max_blur_px"]:
				var focus_value: Variant = focus.get(key, 1.0)
				if not (focus_value is int or focus_value is float) or not is_finite(float(focus_value)) or float(focus_value) <= 0.0:
					push_error("Invalid focus parameter " + key + " for " + camera_id)
					get_tree().quit(1)
					return
			var crop: Variant = entry.get("crop", {})
			if not crop is Dictionary:
				push_error("Invalid crop for " + camera_id)
				get_tree().quit(1)
				return
			if not crop.is_empty():
				var reference: Variant = crop.get("reference_resolution_px", [])
				var rect: Variant = crop.get("rect_px", [])
				if not reference is Array or reference.size() != 2 or not rect is Array or rect.size() != 4:
					push_error("Invalid crop dimensions for " + camera_id)
					get_tree().quit(1)
					return
				for item in reference + rect:
					if not (item is int or item is float) or not is_finite(float(item)):
						push_error("Invalid crop coordinate for " + camera_id)
						get_tree().quit(1)
						return
				if float(reference[0]) <= 0 or float(reference[1]) <= 0 or float(rect[0]) < 0 or float(rect[1]) < 0 or float(rect[2]) <= 0 or float(rect[3]) <= 0 or float(rect[0]) + float(rect[2]) > float(reference[0]) or float(rect[1]) + float(rect[3]) > float(reference[1]):
					push_error("Crop outside reference for " + camera_id)
					get_tree().quit(1)
					return
				var scale := maxf(float(dimensions[0]) / float(rect[2]), float(dimensions[1]) / float(rect[3]))
				var render_size := [ceili(float(reference[0]) * scale), ceili(float(reference[1]) * scale)]
				if render_size[0] > 8192 or render_size[1] > 8192:
					push_error("Crop requires render dimensions above 8192 for " + camera_id)
					get_tree().quit(1)
					return
				entry["render_resolution_px"] = render_size
			entry["noise_seed"] = int(settings.get("random_seed", 0)) + int(entry.get("noise_seed", 0))
			entry["resolution_px"] = dimensions
			entry["fov_deg"] = fov
			entry["jpeg_quality"] = quality
			entry["calibration_suffix"] = "" if is_equal_approx(fov, default_fov) else "_f%.6f" % fov
			if not crop.is_empty():
				entry["calibration_suffix"] += "_c" + JSON.stringify(crop).sha256_text().substr(0, 12)
			if bool(effects.get("enabled", false)) and distortion.any(func(x): return float(x) != 0.0):
				entry["calibration_suffix"] += "_d" + JSON.stringify(distortion).sha256_text().substr(0, 12)
			camera_settings_by_id[camera_id] = entry
			var frequency := int(entry.get("hz", 0))
			if frequency <= 0 or frequency > tick_hz:
				push_error("Invalid camera frequency for " + camera_id)
				get_tree().quit(1)
				return
			sensor_scheduler.configure("camera_" + camera_id, frequency, bool(entry.get("enabled", true)))
		other_camera_settings = camera_settings_by_id.duplicate(true)
		central_camera_owner = str(settings.get("central_camera_owner", "none"))
		# "per_team" : chaque équipe a sa propre caméra "central" (jaune : mât central, bleue : seconde caméra du mât,
		# identifiant interne central_blue). Aucune acquisition partagée.
		if central_camera_owner not in ["none", "yellow", "blue", "both", "per_team"]:
			push_error("Invalid central camera owner")
			get_tree().quit(1)
			return
		if central_camera_owner in ["blue", "per_team"]:
			other_sensor_scheduler.configure("camera_central", int(camera_settings_by_id.central.hz), bool(camera_settings_by_id.central.get("enabled", true)))
		var blue_cameras: Dictionary = settings.get("blue_cameras", {})
		var blue_camera_ids := ["lateral", "robot"]
		if central_camera_owner == "per_team":
			blue_camera_ids.push_front("central")
			blue_camera_ids.append_array(SUPPORT_IDS)
			# La caméra bleue "central" est rendue par la caméra du mât central_blue : son calibration_id le dit.
			other_camera_settings["central"]["calibration_label"] = "central_blue"
		for camera_id in blue_camera_ids:
			var blue_camera: Dictionary = blue_cameras.get(camera_id, {})
			var blue_profile_name := str(blue_camera.get("profile", ""))
			if not blue_profile_name.is_empty():
				var blue_profiles: Dictionary = settings.get("camera_profiles", {})
				if not blue_profiles.has(blue_profile_name):
					push_error("Unknown blue camera profile for " + camera_id)
					get_tree().quit(1)
					return
				other_camera_settings[camera_id].merge(blue_profiles[blue_profile_name], true)
			for key in ["resolution_px", "jpeg_quality"]:
				if blue_camera.has(key):
					other_camera_settings[camera_id][key] = blue_camera[key]
			var dimensions: Variant = other_camera_settings[camera_id].get("resolution_px", [])
			var quality := float(other_camera_settings[camera_id].get("jpeg_quality", .85))
			if not dimensions is Array or dimensions.size() != 2 or int(dimensions[0]) < 16 or int(dimensions[1]) < 16 or int(dimensions[0]) > 8192 or int(dimensions[1]) > 8192 or not is_finite(quality) or quality < 0 or quality > 1:
				push_error("Invalid blue camera configuration for " + camera_id)
				get_tree().quit(1)
				return
			var crop: Dictionary = other_camera_settings[camera_id].get("crop", {})
			if not crop.is_empty():
				var reference: Array = crop.reference_resolution_px
				var rect: Array = crop.rect_px
				var scale := maxf(float(dimensions[0]) / float(rect[2]), float(dimensions[1]) / float(rect[3]))
				var render_size := [ceili(float(reference[0]) * scale), ceili(float(reference[1]) * scale)]
				if render_size[0] > 8192 or render_size[1] > 8192:
					push_error("Blue camera crop requires dimensions above 8192")
					get_tree().quit(1)
					return
				other_camera_settings[camera_id]["render_resolution_px"] = render_size
			var rate := int(blue_camera.get("hz", other_camera_settings[camera_id].get("hz", 30)))
			if rate <= 0 or rate > tick_hz:
				push_error("Invalid blue camera frequency for " + camera_id)
				get_tree().quit(1)
				return
			var enabled := bool(blue_camera.get("enabled", other_camera_settings[camera_id].get("enabled", true)))
			other_camera_settings[camera_id]["hz"] = rate
			other_camera_settings[camera_id]["enabled"] = enabled
			other_camera_settings[camera_id]["noise_seed"] = int(blue_camera.get("noise_seed", int(other_camera_settings[camera_id].get("noise_seed", 0)) + 100003))
			other_sensor_scheduler.configure("camera_" + camera_id, rate, enabled)
		sensor_session_id = "%s-%s" % [Time.get_unix_time_from_system(), Time.get_ticks_usec()]
	physics_mode = "--physics" in OS.get_cmdline_user_args()
	match_mode = "--match" in OS.get_cmdline_user_args() or sensor_mode
	dual_robot = dual_robot and match_mode
	if dual_idle_opponent and dual_robot:
		if central_camera_owner == "both":
			push_error("Shared central camera requires two autonomous robots")
			get_tree().quit(1)
			return
		controller_ready[1] = true
	if match_mode:
		physics_mode = true
		lidar_enabled = sensor_lidar_enabled if sensor_mode else true
	build_lighting()
	build_table()
	build_stones()
	build_robot()
	if physics_mode:
		gripper = configured_gripper("yellow")
		robot.add_child(gripper)
		gripper.setup(robot as CharacterBody3D, stones, gripper_config)
		gripper.fault_attempts = (gripper_config.get("fault_grasp_attempts", {}) as Dictionary).get("yellow", [])
	build_other_robot()
	if sensor_mode and "--experimental-range-sensors" in OS.get_cmdline_user_args():
		var experimental_config: Dictionary = sensor_configuration.simulation.get("experimental_hardware", {})
		var yellow_config: Dictionary = experimental_config.get("yellow", {})
		var blue_config: Dictionary = experimental_config.get("blue", {})
		experimental_hardware = preload("res://hardware_lab/match_sensors.gd").new("yellow", robot as CharacterBody3D, 1, yellow_config)
		if dual_robot:
			other_experimental_hardware = preload("res://hardware_lab/match_sensors.gd").new("blue", other_robot as CharacterBody3D, 100004, blue_config)
	if dual_robot and match_mode:
		other_robot.position = Vector3(1.16, 0, 0)
		other_robot.rotation.y = -PI / 2.0
		other_gripper = configured_gripper("blue")
		other_robot.add_child(other_gripper)
		other_gripper.setup(other_robot as CharacterBody3D, stones, gripper_config)
		other_gripper.fault_attempts = (gripper_config.get("fault_grasp_attempts", {}) as Dictionary).get("blue", [])
		if sensor_mode:
			other_imu_model = preload("res://imu.gd").new()
			var imu_pos := configured_camera_vector(imu_mount_config, "position_m", Vector3.ZERO)
			var imu_rpy := configured_camera_vector(imu_mount_config, "rpy_rad", Vector3.ZERO)
			other_imu_model.configure(imu_pos, imu_rpy, imu_gravity)
			other_imu_model.configure_effects(other_dynamics_profile.imu, int(sensor_configuration.simulation.get("blue_imu_random_seed", int(dynamics_profile.imu.get("random_seed", int(sensor_configuration.simulation.get("random_seed", 0)) + 2)) + 100003)))
			other_imu_model.reset(other_robot.global_transform)
	if match_mode:
		robot.position = Vector3(-1.16, 0, 0)
		robot.rotation.y = PI / 2.0
	else:
		update_robot(0.0)
	if camera_evaluation_enabled:
		for arg in OS.get_cmdline_user_args():
			if arg.begins_with("--camera-benchmark-robot-pose="):
				var parts := arg.trim_prefix("--camera-benchmark-robot-pose=").split(",")
				if parts.size() != 3 or not parts[0].is_valid_float() or not parts[1].is_valid_float() or not parts[2].is_valid_float():
					push_error("Invalid camera benchmark robot pose")
					get_tree().quit(1)
					return
				robot.position = Vector3(float(parts[0]), 0, float(parts[1]))
				robot.rotation.y = float(parts[2])
	if sensor_mode:
		imu_model.reset(robot.global_transform)
		var pami_config: Dictionary = sensor_configuration.simulation.get("pami", {})
		if bool(pami_config.get("enabled", false)):
			if not dual_robot:
				push_error("PAMI fleet requires a two-robot match (--dual-robot or --dual-idle)")
				get_tree().quit(1)
				return
			var pami_profiles: Variant = JSON.parse_string(FileAccess.get_file_as_string("res://pami_profiles.json"))
			pami_fleet = preload("res://pami_fleet.gd").new()
			add_child(pami_fleet)
			var pami_error: String = pami_fleet.setup(self, pami_config, pami_profiles if pami_profiles is Dictionary else {})
			if not pami_error.is_empty():
				push_error(pami_error)
				get_tree().quit(1)
				return
	build_cameras()
	if dual_robot and sensor_mode:
		add_camera(other_robot, configured_camera_vector(camera_mount_config, "robot", Vector3(0, 0.226, -0.103)), configured_camera_vector(camera_target_config, "robot", Vector3(0, 0.105, -0.95)), 66)
		other_camera = cameras.pop_back()
		camera_mounts.pop_back()
		other_camera.fov = float(other_camera_settings["robot"].fov_deg)
		var lateral_mount := configured_camera_vector(camera_mount_config, "lateral", lateral_mount_default())
		var lateral_target := configured_camera_vector(camera_target_config, "lateral", lateral_target_default())
		add_camera(self, Vector3(-lateral_mount.x, lateral_mount.y, -lateral_mount.z), Vector3(-lateral_target.x, lateral_target.y, -lateral_target.z), 73)
		other_lateral_camera = cameras.pop_back()
		if team_mounts():
			box(self, Vector3(0.075, 0.048, 0.046), camera_mounts.back().position, stand_material(camera_mounts.back().position, material(Color("#3a4856"))))
		camera_mounts.pop_back()
		other_lateral_camera.fov = float(other_camera_settings["lateral"].fov_deg)
		if team_mounts():
			# Blue's candidate supports: the yellow sites rotated by 180 degrees about the vertical (one camera each).
			for id in SUPPORT_IDS:
				var mount := configured_camera_vector(camera_mount_config, id, support_mount_default(id))
				var target := configured_camera_vector(camera_target_config, id, support_target_default())
				if bool(other_camera_settings[id].get("enabled", false)):
					add_support_mast(Vector3(-mount.x, mount.y, -mount.z), "blue")
				add_camera(self, Vector3(-mount.x, mount.y, -mount.z), Vector3(-target.x, target.y, -target.z), 73)
				other_support_cameras[id] = cameras.pop_back()
				camera_mounts.pop_back()
				other_support_cameras[id].fov = float(other_camera_settings[id].fov_deg)
	if sensor_mode:
		for i in range(1, 5):
			cameras[i].fov = float(camera_settings_by_id[CAMERA_IDS[i]].fov_deg)
		if dual_robot and central_camera_owner == "per_team":
			cameras[4].fov = float(other_camera_settings["central"].fov_deg)
			for i in range(5, 7):
				cameras[i].fov = float(camera_settings_by_id[CAMERA_IDS[i]].fov_deg)
	if camera_evaluation_enabled:
		for arg in OS.get_cmdline_user_args():
			if arg.begins_with("--camera-benchmark-occlusion="):
				var id := arg.trim_prefix("--camera-benchmark-occlusion=")
				var index := CAMERA_IDS.find(id)
				if index < 1:
					push_error("Invalid evaluation occluder camera")
					get_tree().quit(1)
					return
				var blocker := StaticBody3D.new()
				cameras[index].add_child(blocker)
				blocker.position = Vector3(0, 0, -0.75)
				add_box_shape(blocker, Vector3(0.35, 0.35, 0.02), Vector3.ZERO)
				box(blocker, Vector3(0.35, 0.35, 0.02), Vector3.ZERO, material(Color(0.25, 0.25, 0.25)))

	var show_hud := true
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--camera="):
			var index := CAMERA_IDS.find(arg.trim_prefix("--camera="))
			if index >= 0:
				selected_camera = index
		elif arg == "--clean":
			show_hud = false
		elif arg == "--shake":
			shake = true
		elif arg.begins_with("--bridge-port="):
			var value := arg.get_slice("=", 1)
			if not value.is_valid_int() or int(value) < 1 or int(value) > 65535:
				push_error("Invalid command port: " + value)
				get_tree().quit(1)
				return
			command_port = int(value)
		elif arg == "--sensor-effects":
			sensor_effects = true
		elif arg == "--venue":
			venue_enabled = true
		elif arg == "--lidar":
			lidar_enabled = true
		elif arg.begins_with("--command-port=") or arg.begins_with("--match-port="):
			var port := arg.get_slice("=", 1)
			if not port.is_valid_int() or int(port) < 1 or int(port) > 65535:
				push_error("Port de commande invalide : " + port)
				get_tree().quit(1)
				return
			command_port = int(port)
		elif arg == "--stream":
			stream_port = 8765
		elif arg.begins_with("--stream-port="):
			var port := arg.trim_prefix("--stream-port=")
			if not port.is_valid_int() or int(port) < 1 or int(port) > 65535:
				push_error("Port de flux invalide : " + port)
				get_tree().quit(1)
				return
			stream_port = int(port)
	if physics_mode and stream_port > 0 and not match_mode:
		push_error("Le mode physique interactif ne prend pas encore en charge le flux synchronisé.")
		get_tree().quit(1)
		return
	if match_mode:
		if sensor_effects:
			push_error("Le mode match physique ne prend pas encore en charge les effets caméra temporels.")
			get_tree().quit(1)
			return
		if stream_port == 0:
			stream_port = 8765
		match_bridge = preload("res://match_bridge.gd").new()
		add_child(match_bridge)
		var bridge_error: Error = match_bridge.start(self, command_port, false, yellow_controller_token)
		if bridge_error != OK:
			push_error("Port de commande %d indisponible : " % command_port + error_string(bridge_error))
			get_tree().quit(1)
			return
	if dual_robot and match_mode and not dual_idle_opponent:
		if command_port >= 65535:
			push_error("Dual robot requires an available second command port")
			get_tree().quit(1)
			return
		other_bridge = preload("res://match_bridge.gd").new()
		add_child(other_bridge)
		var other_error: Error = other_bridge.start(self, command_port + 1, true, blue_controller_token)
		if other_error != OK:
			push_error("Second robot command port unavailable: " + error_string(other_error))
			get_tree().quit(1)
			return
	if match_mode:
		var supervisor_nonce := ""
		for argument in OS.get_cmdline_user_args():
			if argument.begins_with("--supervisor-nonce="):
				supervisor_nonce = argument.trim_prefix("--supervisor-nonce=")
		for arg in OS.get_cmdline_user_args():
			if arg.begins_with("--supervisor-port="):
				var port_text := arg.trim_prefix("--supervisor-port=")
				if not port_text.is_valid_int() or int(port_text) < 1 or int(port_text) > 65535:
					push_error("Invalid supervisor port")
					get_tree().quit(1)
					return
				if supervisor_nonce.is_empty():
					push_error("Supervisor nonce required")
					get_tree().quit(1)
					return
				supervisor_bridge = preload("res://supervisor_bridge.gd").new()
				add_child(supervisor_bridge)
				var supervisor_error: Error = supervisor_bridge.start(self, int(port_text), supervisor_nonce)
				if supervisor_error != OK:
					push_error("Supervisor port unavailable: " + error_string(supervisor_error))
					get_tree().quit(1)
					return
	if observe_dual and (not sensor_mode or not dual_robot or dual_idle_opponent or supervisor_bridge == null):
		push_error("Dual observation requires sensor mode, two robots and a supervisor endpoint")
		get_tree().quit(1)
		return
	if observe_lossless:
		if observe_lossless_cameras and DisplayServer.get_name() == "headless":
			push_error("Camera-inclusive recording requires graphical rendering")
			get_tree().quit(1)
			return
		if not observe_lossless_cameras:
			if DisplayServer.get_name() != "headless":
				push_error("Lossless nonvisual profile requires headless mode")
				get_tree().quit(1)
				return
			for id in ["camera_central", "camera_lateral", "camera_robot", "camera_support_a", "camera_support_b"]:
				if sensor_scheduler.sensors[id].enabled:
					push_error("Lossless nonvisual profile requires all cameras disabled")
					get_tree().quit(1)
					return
			for id in ["camera_lateral", "camera_robot"] + (["camera_central", "camera_support_a", "camera_support_b"] if central_camera_owner == "per_team" else []):
				if other_sensor_scheduler.sensors[id].enabled:
					push_error("Lossless nonvisual profile requires both robots' cameras disabled")
					get_tree().quit(1)
					return
		for settings in [dynamics_profile.imu, other_dynamics_profile.imu, encoder_settings, other_encoder_settings, lidar_parameters, other_lidar_parameters]:
			if not is_finite(float(settings.get("latency_s", 0.0))) or float(settings.get("latency_s", 0.0)) < 0.0 or float(settings.get("latency_s", 0.0)) > 1.0:
				push_error("Lossless observation requires sensor latency between 0 and 1 second")
				get_tree().quit(1)
				return
		supervisor_bridge.process_mode = Node.PROCESS_MODE_ALWAYS
		match_bridge.process_mode = Node.PROCESS_MODE_ALWAYS
		other_bridge.process_mode = Node.PROCESS_MODE_ALWAYS
	if venue_enabled:
		build_venue()
		update_venue(0.0)
	for perf_arg in OS.get_cmdline_user_args():
		if perf_arg.begins_with("--perf-log="):
			perf_log_path = perf_arg.trim_prefix("--perf-log=")
			if FileAccess.file_exists(perf_log_path):
				DirAccess.remove_absolute(perf_log_path)
			perf.enabled = true
			RenderingServer.frame_post_draw.connect(perf_on_draw)
	if "--dashboard" in OS.get_cmdline_user_args() and sensor_mode:
		call_deferred("build_dashboard")
	if show_hud:
		build_hud()
		if lidar_enabled:
			build_lidar_display()
	select_camera(selected_camera)
	if match_mode:
		if not dual_robot:
			update_other_robot(0.0)
		if sensor_mode and not lidar_enabled:
			lidar_scan.resize(Lidar.POINTS)
			lidar_scan.fill(0.0)
			last_lidar_time = 0.0
		update_lidar(0.0)
	if stream_port > 0:
		stream = CameraStream.new()
		stream.perf = perf
		stream.arena_draws = self
		add_child(stream)
		var stream_cameras := cameras.slice(2, 4) if dual_robot else cameras.slice(1, 5 if sensor_mode else 4)
		var stream_camera_ids := ["lateral", "robot"] if dual_robot else CAMERA_IDS.slice(1, 5 if sensor_mode else 4)
		if dual_robot and central_camera_owner in ["yellow", "both", "per_team"]:
			stream_cameras.push_front(cameras[1])
			stream_camera_ids.push_front("central")
		for id in enabled_support_ids():
			stream_cameras.append(cameras[CAMERA_IDS.find(id)])
			stream_camera_ids.append(id)
		var error := stream.start(stream_port, get_world_3d(), stream_cameras,
			set_stream_time, sensor_effects, get_lidar_scan if lidar_enabled or sensor_mode else Callable(),
			get_match_time if match_mode else Callable(), sensor_mode, stream_camera_ids, sensor_session_id, camera_resolution, camera_settings_by_id, capture_camera_truth if camera_evaluation_enabled else Callable(), sensor_session_id if dual_robot else "", "yellow" if dual_robot else "", yellow_controller_token)
		if error != OK:
			push_error("Impossible d'ouvrir le port %d : %s" % [stream_port, error_string(error)])
			get_tree().quit(1)
		start_beacon_streams(stream, "yellow", yellow_controller_token)
		if dual_robot and sensor_mode and not dual_idle_opponent:
			if stream_port > 65532:
				push_error("Dual robot requires a second camera port")
				get_tree().quit(1)
				return
			other_stream = CameraStream.new()
			other_stream.perf = perf
			other_stream.arena_draws = self
			add_child(other_stream)
			var blue_cameras: Array[Camera3D] = [other_lateral_camera, other_camera]
			var blue_ids := ["lateral", "robot"]
			if central_camera_owner == "blue":
				blue_cameras.push_front(cameras[1])
				blue_ids.push_front("central")
			elif central_camera_owner == "per_team":
				# Caméra du mât bleu (central_blue) servie sous l'identifiant SDK "central" au seul programme bleu.
				blue_cameras.push_front(cameras[4])
				blue_ids.push_front("central")
			for id in enabled_support_ids(true):
				blue_cameras.append(other_support_cameras[id])
				blue_ids.append(id)
			var other_stream_error := other_stream.start(stream_port + 3, get_world_3d(), blue_cameras, set_stream_time, false, Callable(), get_match_time, true, blue_ids, sensor_session_id + "-blue", camera_resolution, other_camera_settings, Callable(), sensor_session_id, "blue", blue_controller_token)
			if other_stream_error != OK:
				push_error("Second camera port unavailable: " + error_string(other_stream_error))
				get_tree().quit(1)
				return
			if central_camera_owner == "both":
				stream.shared_target = other_stream
			start_beacon_streams(other_stream, "blue", blue_controller_token)
			if observe_lossless_cameras:
				stream.process_mode = Node.PROCESS_MODE_ALWAYS
				other_stream.process_mode = Node.PROCESS_MODE_ALWAYS
				stream.observation_camera_callback = observe_camera
				other_stream.observation_camera_callback = observe_camera
				stream.observation_camera_finished = camera_capture_finished
				other_stream.observation_camera_finished = camera_capture_finished
				stream.observation_camera_failure = abort_observation
				other_stream.observation_camera_failure = abort_observation
		if pami_fleet != null:
			# Team station: fixed cameras of the team, re-served from the team's own captures (no extra render).
			var station_config: Dictionary = sensor_configuration.simulation.get("pami", {})
			station_stream = CameraStream.new()
			add_child(station_stream)
			var no_sources: Array[Camera3D] = []
			var station_error := station_stream.start(int(station_config.get("station_camera_port", 8791)), get_world_3d(), no_sources, set_stream_time, false, Callable(), get_match_time, true, [], sensor_session_id + "-station", camera_resolution, camera_settings_by_id, Callable(), "", "", "")
			if station_error != OK:
				push_error("Station camera port unavailable: " + error_string(station_error))
				get_tree().quit(1)
				return
			stream.station_target = station_stream
			stream.station_camera_ids = pami_fleet.station_camera_ids


## DISTRIBUTED-PERCEPTION-001: one camera port per fixed beacon camera of a team ("simulation.beacons").
## The beacon computer receives its own camera's frames (the camera cable), authenticated with the team token;
## with "withhold_from_robot" those cameras are no longer in the robot's stream. Ports: base_port + index for
## yellow, base_port + 10 + index for blue, in the order of "cameras".
func start_beacon_streams(team_stream: CameraStream, team: String, token: String) -> void:
	var settings: Dictionary = sensor_configuration.get("simulation", {}).get("beacons", {}) if sensor_configuration is Dictionary else {}
	if not bool(settings.get("enabled", false)) or team_stream == null:
		return
	var base := int(settings.get("base_port", 8800)) + (10 if team == "blue" else 0)
	var ids: Array = settings.get("cameras", ["central", "lateral"])
	var no_sources: Array[Camera3D] = []
	for index in range(ids.size()):
		var id: String = ids[index]
		if not id in team_stream.stream_camera_ids:
			push_warning("Beacon camera %s is not enabled for %s" % [id, team])
			continue
		var beacon := CameraStream.new()
		beacon.perf = perf
		add_child(beacon)
		var error := beacon.start(base + index, get_world_3d(), no_sources, set_stream_time, false, Callable(), get_match_time, true, [id], team_stream.session_id + "-beacon-" + id, camera_resolution, {}, Callable(), team_stream.match_session_id, team_stream.owner_id, token)
		if error != OK:
			push_error("Beacon camera port %d unavailable: %s" % [base + index, error_string(error)])
			get_tree().quit(1)
			return
		team_stream.beacon_targets[id] = beacon
		if bool(settings.get("withhold_from_robot", true)):
			team_stream.withheld_camera_ids.append(id)
		# Stands for the output of the calibration procedure given to the beacon computer (not served on any link).
		var calibration_dir := str(settings.get("calibration_dir", ""))
		if not calibration_dir.is_empty():
			var calibrations: Dictionary = sensor_calibrations(team == "blue")
			if calibrations.has(id):
				var file := FileAccess.open(calibration_dir.path_join("%s_%s.json" % [team, id]), FileAccess.WRITE)
				if file != null:
					file.store_string(JSON.stringify(calibrations[id]))
					file.close()
				else:
					push_error("Cannot write beacon calibration to " + calibration_dir)
		print("Balise %s/%s : 127.0.0.1:%d" % [team, id, base + index])


func build_lighting() -> void:
	var world := WorldEnvironment.new()
	var environment := Environment.new()
	environment.background_mode = Environment.BG_COLOR
	environment.background_color = Color("#171e27")
	environment.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	environment.ambient_light_color = Color("#e6edf9")
	environment.ambient_light_energy = 0.47
	world.environment = environment
	add_child(world)

	var light := DirectionalLight3D.new()
	light.rotation_degrees = Vector3(-62.0, -27.0, 0.0)
	light.light_energy = 0.53
	light.shadow_enabled = true
	light.directional_shadow_max_distance = 12.0
	add_child(light)


func material(color: Color) -> StandardMaterial3D:
	var result := StandardMaterial3D.new()
	result.albedo_color = color
	result.roughness = 0.9
	return result


func mesh_at(parent: Node3D, mesh: Mesh, position_on_parent: Vector3,
		surface: Material) -> MeshInstance3D:
	var instance := MeshInstance3D.new()
	instance.mesh = mesh
	instance.material_override = surface
	instance.position = position_on_parent
	parent.add_child(instance)
	return instance


func box(parent: Node3D, dimensions: Vector3, center: Vector3,
		surface: Material) -> MeshInstance3D:
	var mesh := BoxMesh.new()
	mesh.size = dimensions
	return mesh_at(parent, mesh, center, surface)


func lidar_obstacle(node: Node3D, dimensions: Vector3) -> void:
	node.set_meta("lidar_size", dimensions)
	lidar_obstacles.append(node)


func build_table() -> void:
	box(self, Vector3(3.044, 0.09, 2.044), Vector3(0, -0.045, 0), material(Color("#424852")))
	if physics_mode:
		static_collision(Vector3(3.0, 0.09, 2.0), Vector3(0, -0.045, 0), 2)
	var mat_surface := material(Color.WHITE)
	mat_surface.albedo_texture = MAT_TEXTURE
	mat_surface.texture_filter = BaseMaterial3D.TEXTURE_FILTER_LINEAR_WITH_MIPMAPS_ANISOTROPIC
	var playmat := PlaneMesh.new()
	playmat.size = Vector2(TABLE_WIDTH, TABLE_DEPTH)
	mesh_at(self, playmat, Vector3(0, 0.0002, 0), mat_surface)

	var rim := material(Color("#81868d"))
	for side in [-1.0, 1.0]:
		if physics_mode:
			static_collision(Vector3(3.044, RIM_HEIGHT, RIM_THICKNESS), Vector3(0, RIM_HEIGHT / 2.0, side * (TABLE_DEPTH + RIM_THICKNESS) / 2.0))
			static_collision(Vector3(RIM_THICKNESS, RIM_HEIGHT, TABLE_DEPTH), Vector3(side * (TABLE_WIDTH + RIM_THICKNESS) / 2.0, RIM_HEIGHT / 2.0, 0))
		var long_rim := box(self, Vector3(TABLE_WIDTH + 2.0 * RIM_THICKNESS, RIM_HEIGHT, RIM_THICKNESS),
			Vector3(0, RIM_HEIGHT / 2.0, side * (TABLE_DEPTH + RIM_THICKNESS) / 2.0), rim)
		var short_rim := box(self, Vector3(RIM_THICKNESS, RIM_HEIGHT, TABLE_DEPTH),
			Vector3(side * (TABLE_WIDTH + RIM_THICKNESS) / 2.0, RIM_HEIGHT / 2.0, 0), rim)
		lidar_obstacle(long_rim, Vector3(TABLE_WIDTH + 2.0 * RIM_THICKNESS, RIM_HEIGHT, RIM_THICKNESS))
		lidar_obstacle(short_rim, Vector3(RIM_THICKNESS, RIM_HEIGHT, TABLE_DEPTH))
	for x in [-1.22, 1.22]:
		for z in [-0.74, 0.74]:
			box(self, Vector3(0.085, 0.71, 0.085), Vector3(x, -0.445, z), rim)

	box(self, Vector3(28, 0.04, 28), Vector3(0, -0.82, 0), material(Color("#252d37")))


func build_stones() -> void:
	var cardboard := material(Color("#b98b51"))
	var marker := material(Color.WHITE)
	marker.albedo_texture = STONE_TAG
	marker.texture_filter = BaseMaterial3D.TEXTURE_FILTER_NEAREST
	var marker_mesh := QuadMesh.new()
	marker_mesh.size = Vector2(0.1066666667, 0.1066666667)

	# Approximate centers read from the grid in figure 8. Positive Z faces the public.
	for side in [-1.0, 1.0]:
		stone_stack(Vector3(0, 0, side * 0.50), PI / 2.0, cardboard, marker, marker_mesh)
		for x in [-1.08, -0.465, 0.465, 1.08]:
			stone_stack(Vector3(x, 0, side * 0.92), 0.0, cardboard, marker, marker_mesh)


func stone_stack(center: Vector3, heading: float, cardboard: Material,
		marker: Material, marker_mesh: QuadMesh) -> void:
	var stack := Node3D.new()
	stack.position = center
	stack.rotation.y = heading
	add_child(stack)
	for layer in range(3):
		var height := 0.055 + 0.110 * layer
		var stone: Node3D = stack
		var visual_height := height
		if physics_mode:
			var body := RigidBody3D.new()
			body.mass = STONE_MASS
			body.collision_mask = 3
			body.continuous_cd = true
			body.position = Vector3(0, height, 0)
			body.can_sleep = true
			stack.add_child(body)
			add_box_shape(body, Vector3(0.320, 0.109, 0.110), Vector3.ZERO)
			stones.append(body)
			stone = body
			visual_height = 0.0
		var stone_mesh := box(stone, Vector3(0.320, 0.109, 0.110), Vector3(0, visual_height, 0), cardboard)
		lidar_obstacle(stone_mesh, Vector3(0.320, 0.109, 0.110))
		for face in range(4):
			var label := mesh_at(stone, marker_mesh, Vector3(0, visual_height, 0), marker)
			label.position += Vector3(0, 0, 0.0552).rotated(Vector3.RIGHT, face * PI / 2.0)
			label.rotation.x = face * PI / 2.0
			if camera_evaluation_enabled and stone is RigidBody3D:
				evaluation_markers.append({"node": label, "stone": stone, "level": layer + 1, "face": face})


func build_robot() -> void:
	robot = CharacterBody3D.new() if physics_mode else Node3D.new()
	robot.name = "Robot"
	add_child(robot)
	if physics_mode:
		(robot as CharacterBody3D).safe_margin = 0.001
		add_box_shape(robot, chassis_dimensions, Vector3(0, chassis_dimensions.y / 2.0, 0))
	var ochre := material(Color("#ffb832"))
	var housing := material(Color("#263746"))
	var rubber := material(Color("#20242b"))
	var self_body := Node3D.new()
	robot.add_child(self_body)
	self_body.position = Vector3(0, chassis_dimensions.y / 2.0, 0)
	lidar_obstacle(self_body, chassis_dimensions)
	box(robot, Vector3(chassis_dimensions.x, 0.074, chassis_dimensions.z), Vector3(0, 0.083, 0), ochre)
	box(robot, Vector3(0.195, 0.092, 0.175), Vector3(0, 0.166, 0.020), housing)
	box(robot, Vector3(0.115, 0.028, 0.079), Vector3(0, 0.226, -0.045), ochre)
	box(robot, Vector3(0.036, 0.025, 0.018), Vector3(0, 0.226, -0.091), housing)
	build_mast(robot, false)
	if dual_robot:
		var mast_proxy := Node3D.new()
		robot.add_child(mast_proxy)
		mast_proxy.position = Vector3(0, 0.3425, 0)
		lidar_obstacle(mast_proxy, Vector3(0.070, 0.175, 0.070))

	var tire := CylinderMesh.new()
	tire.top_radius = wheel_radius
	tire.bottom_radius = wheel_radius
	tire.height = 0.033
	for x in [-wheel_half_track, wheel_half_track]:
		for z in [-wheel_half_wheelbase, wheel_half_wheelbase]:
			var axle := Node3D.new()
			axle.position = Vector3(x, wheel_radius, z)
			robot.add_child(axle)
			wheels.append(axle)
			mesh_at(axle, tire, Vector3.ZERO, rubber).rotation.z = PI / 2.0
			for offset in [-0.020, 0.0, 0.020]:
				var roller := box(axle, Vector3(0.002, 0.006, 0.030),
					Vector3(signf(x) * 0.017, 0, offset), ochre)
				roller.rotation.x = signf(x * z) * PI / 4.0


func build_mast(parent: Node3D, register_obstacle: bool) -> void:
	var mast_material := material(Color("#485565"))
	box(parent, Vector3(0.070, 0.126, 0.070), Vector3(0, 0.318, 0), mast_material)
	box(parent, Vector3(0.070, 0.031, 0.070), Vector3(0, 0.4145, 0), mast_material)
	if register_obstacle:
		var mast_proxy := Node3D.new()
		parent.add_child(mast_proxy)
		mast_proxy.position = Vector3(0, 0.3425, 0)
		lidar_obstacle(mast_proxy, Vector3(0.070, 0.175, 0.070))
	box(parent, Vector3(0.070, 0.020, 0.070), Vector3(0, 0.42, 0), material(Color("#323942")))
	var lidar_visual := CylinderMesh.new()
	lidar_visual.top_radius = 0.017645
	lidar_visual.bottom_radius = 0.017645
	lidar_visual.height = 0.0126
	box(parent, Vector3(0.03859, 0.0207, 0.03859), Vector3(0, 0.37465, 0), material(Color("#373f48")))
	mesh_at(parent, lidar_visual, Vector3(0, 0.3913, 0), material(Color("#de5b46")))
	# Organizer identification plate: 100 mm square, 20 mm thick, with a
	# 70 mm ArUco and a 10 mm white margin inside the 5 mm team border.
	var team_color := Color("#3688ca") if register_obstacle else Color("#ffb832")
	var plate := box(parent, Vector3(0.100, 0.020, 0.100), Vector3(0, 0.440, 0), material(team_color))
	plate.name = "RobotIdentificationPlate"
	box(parent, Vector3(0.090, 0.0002, 0.090), Vector3(0, 0.4501, 0), material(Color.WHITE))
	var tag_material := material(Color.WHITE)
	tag_material.albedo_texture = ROBOT_TAG_BLUE if register_obstacle else ROBOT_TAG_YELLOW
	tag_material.texture_filter = BaseMaterial3D.TEXTURE_FILTER_NEAREST
	var tag_mesh := QuadMesh.new()
	tag_mesh.size = Vector2(0.070, 0.070)
	var tag := mesh_at(parent, tag_mesh, Vector3(0, 0.4503, 0), tag_material)
	tag.name = "RobotAruco"
	tag.rotation.x = -PI / 2.0


func build_other_robot() -> void:
	other_robot = CharacterBody3D.new() if physics_mode else Node3D.new()
	other_robot.name = "RobotAdverse"
	add_child(other_robot)
	if physics_mode:
		(other_robot as CharacterBody3D).safe_margin = 0.001
		# Même gabarit que le robot jaune (chassis_dimensions_godot_m), pour un duel équitable.
		add_box_shape(other_robot, chassis_dimensions, Vector3(0, chassis_dimensions.y / 2.0, 0))
		other_robot.transform = scripted_other_pose(0.0)
	var blue := material(Color("#3688ca"))
	box(other_robot, Vector3(chassis_dimensions.x, 0.074, chassis_dimensions.z), Vector3(0, 0.083, 0), blue)
	box(other_robot, Vector3(0.195, 0.135, 0.175), Vector3(0, 0.1875, 0), material(Color("#283b50")))
	build_mast(other_robot, true)


func build_lidar_display() -> void:
	var overlay := CanvasLayer.new()
	add_child(overlay)
	lidar_display = LidarView.new()
	lidar_display.set_anchors_preset(Control.PRESET_TOP_RIGHT)
	lidar_display.offset_left = -258
	lidar_display.offset_right = -12
	lidar_display.offset_top = 12
	lidar_display.offset_bottom = 258
	overlay.add_child(lidar_display)


func get_lidar_scan() -> Dictionary:
	return {"distances": lidar_scan, "time": last_lidar_time, "monotonic_us": last_lidar_monotonic_us}


# Opt-in evaluation-only capture. No ground truth is included in camera packets.
func capture_camera_truth(id: String, sequence: int, camera: Camera3D, time_s: float) -> void:
	if not camera_evaluation_enabled:
		return
	var truth: Array[Dictionary] = []
	var optical_flip := Basis(Vector3(1, 0, 0), Vector3(0, -1, 0), Vector3(0, 0, -1))
	var camera_inverse := camera.global_transform.affine_inverse()
	var origin := camera.global_position
	var local_corners := [Vector3(-.04, .04, 0), Vector3(.04, .04, 0), Vector3(.04, -.04, 0), Vector3(-.04, -.04, 0)]
	for item in evaluation_markers:
		var label: Node3D = item.node
		var body: CollisionObject3D = item.stone
		var transform := label.global_transform
		if transform.basis.z.dot(origin - transform.origin) <= 0.0:
			continue
		var relative := camera_inverse * transform
		var optical_position := optical_flip * relative.origin
		if optical_position.z <= 0.01:
			continue
		var optical_rotation := optical_flip * relative.basis * optical_flip
		var corners := []
		var visibility := []
		for point in local_corners:
			var world_point: Vector3 = transform * point
			var optical: Vector3 = optical_flip * (camera_inverse * world_point)
			corners.append([optical.x, optical.y, optical.z])
			var direction := (world_point - origin).normalized()
			var query := PhysicsRayQueryParameters3D.create(origin, world_point + direction * 0.003)
			var hit := get_world_3d().direct_space_state.intersect_ray(query)
			visibility.append(hit.is_empty() or hit.get("collider") == body)
		truth.append({"corners_optical_m": corners, "visible_corners": visibility,
			"level": item.level, "face": item.face,
			"stone_speed_mps": (item.stone as RigidBody3D).linear_velocity.length(),
			"position_optical_m": [optical_position.x, optical_position.y, optical_position.z],
			"rotation_optical": [[optical_rotation.x.x, optical_rotation.y.x, optical_rotation.z.x],
				[optical_rotation.x.y, optical_rotation.y.y, optical_rotation.z.y],
				[optical_rotation.x.z, optical_rotation.y.z, optical_rotation.z.z]]})
	camera_truth_queue.append({"camera_id": id, "sequence": sequence, "time_s": time_s,
		"session_id": sensor_session_id, "markers": truth,
		"robot_speed_mps": evaluation_robot_velocity.length()})
	if camera_truth_queue.size() > 64:
		camera_truth_queue.pop_front()
		camera_truth_drops += 1


func evaluation_state() -> Dictionary:
	var stone_states: Array[Dictionary] = []
	for stone in stones:
		stone_states.append({"position_godot_m": [stone.global_position.x, stone.global_position.y, stone.global_position.z],
			"rotation_godot_rad": [stone.global_rotation.x, stone.global_rotation.y, stone.global_rotation.z],
			"velocity_godot_mps": [stone.linear_velocity.x, stone.linear_velocity.y, stone.linear_velocity.z]})
	return {"time_s": simulation_time,
		"robot_position_godot_m": [robot.global_position.x, robot.global_position.y, robot.global_position.z],
		"robot_rotation_godot_rad": [robot.global_rotation.x, robot.global_rotation.y, robot.global_rotation.z],
		"robot_velocity_godot_mps": [evaluation_robot_velocity.x, evaluation_robot_velocity.y, evaluation_robot_velocity.z],
		"robot_yaw_rate_radps": evaluation_robot_yaw_rate,
		"requested_wheel_rad_s": Array(drivetrain.requested), "actual_wheel_rad_s": Array(drivetrain.actual),
		"wheel_rotation_rad": Array(encoder_angles), "traction_body_velocity": [drivetrain.effective.x, drivetrain.effective.y, drivetrain.effective.z],
		"traction_parameters": dynamics_profile.get("drivetrain", {}).duplicate(true), "surface_traction": drivetrain.surface_traction.duplicate(), "collision_stalled": drivetrain.collision_stalled,
		"wheel_inferred_body_velocity": [Mecanum.body_velocity(drivetrain.actual, wheel_radius, wheel_half_track + wheel_half_wheelbase).x, Mecanum.body_velocity(drivetrain.actual, wheel_radius, wheel_half_track + wheel_half_wheelbase).y, Mecanum.body_velocity(drivetrain.actual, wheel_radius, wheel_half_track + wheel_half_wheelbase).z],
		"actual_body_velocity": [evaluation_robot_velocity.dot(robot.global_basis.x), -evaluation_robot_velocity.dot(robot.global_basis.z), evaluation_robot_yaw_rate],
		"opponent_position_godot_m": [other_robot.global_position.x, other_robot.global_position.y, other_robot.global_position.z],
		"opponent_rotation_godot_rad": [other_robot.global_rotation.x, other_robot.global_rotation.y, other_robot.global_rotation.z],
		"opponent_velocity_godot_mps": [evaluation_opponent_velocity.x, evaluation_opponent_velocity.y, evaluation_opponent_velocity.z],
		"stones": stone_states, "events": evaluation_events.duplicate(true),
		"collision_ticks": evaluation_collision_ticks.duplicate(true),
		"pamis": pami_fleet.truth() if pami_fleet != null else []}


func sensor_calibrations(second := false) -> Dictionary:
	var result := {}
	var godot_to_standard := Basis(Vector3(0, -1, 0), Vector3(0, 0, 1), Vector3(-1, 0, 0))
	var optical_to_godot := Basis(Vector3(1, 0, 0), Vector3(0, -1, 0), Vector3(0, 0, -1))
	var calibrated := range(1, 5)
	if team_mounts() and dual_robot:
		calibrated.append_array([5, 6])
	for i in calibrated:
		var camera: Camera3D = cameras[i]
		var id: String = CAMERA_IDS[i]
		var settings := camera_settings_by_id
		var label := id
		if second and dual_robot:
			if id == "lateral": camera = other_lateral_camera
			if id == "robot": camera = other_camera
			if id in SUPPORT_IDS:
				camera = other_support_cameras[id]
			if id == "central" and central_camera_owner == "per_team":
				camera = cameras[4]
				label = str(other_camera_settings.central.get("calibration_label", "central_blue"))
			settings = other_camera_settings
		var dimensions: Array = settings.get(id, {}).get("resolution_px", [camera_resolution.x, camera_resolution.y])
		var width: int = int(dimensions[0])
		var height: int = int(dimensions[1])
		var transform := camera.global_transform
		var parent := "world"
		if i == 3:
			transform = (other_robot if second and dual_robot else robot).global_transform.affine_inverse() * transform
			parent = "robot_base"
		var rotation := godot_to_standard * transform.basis * optical_to_godot
		var translation := godot_to_standard * transform.origin
		var crop: Dictionary = settings.get(id, {}).get("crop", {})
		var ref: Array = crop.get("reference_resolution_px", [width, height])
		var rect: Array = crop.get("rect_px", [0, 0, ref[0], ref[1]])
		var focal := float(ref[1]) / (2.0 * tan(deg_to_rad(camera.fov) / 2.0))
		var sx := float(width) / float(rect[2])
		var sy := float(height) / float(rect[3])
		var effects: Dictionary = settings.get(id, {}).get("effects", {})
		var coefficients: Array = effects.get("distortion", [0.0, 0.0, 0.0, 0.0, 0.0]) if bool(effects.get("enabled", false)) else []
		result[id] = {"calibration_id": "sim_%s_%dx%d_v1%s" % [label, width, height, settings.get(id, {}).get("calibration_suffix", "")], "width": width, "height": height,
			"intrinsic_matrix": [[focal * sx, 0, (float(ref[0]) / 2.0 - float(rect[0])) * sx], [0, focal * sy, (float(ref[1]) / 2.0 - float(rect[1])) * sy], [0, 0, 1]],
			"distortion_model": "brown_conrady" if not coefficients.is_empty() and coefficients.any(func(x): return float(x) != 0.0) else "none", "distortion_coefficients": coefficients if not coefficients.is_empty() and coefficients.any(func(x): return float(x) != 0.0) else [], "parent_frame": parent,
			"parent_from_optical": [[rotation.x.x, rotation.y.x, rotation.z.x, translation.x],
				[rotation.x.y, rotation.y.y, rotation.z.y, translation.y],
				[rotation.x.z, rotation.y.z, rotation.z.z, translation.z], [0, 0, 0, 1]]}
	return result


func enable_lossless_recording() -> void:
	# Only the network and renderer continue while a recording capture is pending.
	# The scene tree pause freezes all physics bodies, not just the sensor clock.
	match_bridge.process_mode = Node.PROCESS_MODE_ALWAYS
	stream.process_mode = Node.PROCESS_MODE_ALWAYS
	stream.lossless_recording = true
	recording_state = "active"
	stream.recording_failure_callback = abort_recording
	stream.recording_cameras_enabled = false
	for camera_id in ["camera_central", "camera_lateral", "camera_robot", "camera_central_blue", "camera_support_a", "camera_support_b"]:
		if sensor_scheduler.sensors[camera_id].enabled:
			stream.recording_cameras_enabled = true
	if stream.recording_cameras_enabled and DisplayServer.get_name() != "headless":
		get_tree().paused = true
		stream.recording_deadline_us = Time.get_ticks_usec() + stream.RECORDING_TIMEOUT_US


func abort_recording(reason: String) -> void:
	if recording_state == "aborted":
		return
	recording_state = "aborted"
	recording_error = reason
	push_warning("Recording aborted: " + reason)
	paused = true
	remote_drive = Vector3.ZERO
	remote_wheels = PackedFloat32Array()
	get_tree().paused = true
	if stream != null and stream.recording_failure.is_empty():
		stream.abort_recording(reason)


func recording_barrier() -> Dictionary:
	# Called from the main thread: freeze physics before reading the counters.
	# Pending rendered camera packets may still arrive after this snapshot.
	paused = true
	recording_state = "finalizing"
	stream.recording_terminal = true
	get_tree().paused = true
	remote_drive = Vector3.ZERO
	remote_wheels = PackedFloat32Array()
	# Drain already acquired samples even when their simulated delivery time is
	# in the future: simulation time will no longer advance after the freeze.
	for pair in [[pending_encoders, encoder_samples], [pending_imu, imu_samples]]:
		while not pair[0].is_empty():
			var delivered: Dictionary = pair[0].pop_front()
			delivered.erase("_deliver_at")
			pair[1].append(delivered)
			if pair[1].size() > ENCODER_QUEUE_LIMIT: pair[1].pop_front()
	while not pending_lidar.is_empty():
		lidar_samples.append(pending_lidar.pop_front().scan)
		if lidar_samples.size() > LIDAR_QUEUE_LIMIT: lidar_samples.pop_front()
	var expected := {}
	for id in sensor_scheduler.sensors:
		var state: Dictionary = sensor_scheduler.sensors[id]
		if not state.enabled or id == "lidar_delivery":
			continue
		var output_id: String = str(id).trim_prefix("camera_") if str(id).begins_with("camera_") else str(id)
		expected[output_id] = int(state.sequence)
	if sensor_lidar_enabled:
		expected["lidar"] = rolling_sequence if physics_mode else maxi(0, last_lidar_turn)
	return {"session_id": sensor_session_id, "time_s": simulation_time,
		"expected": expected, "match_ended": match_ended}


# Best-effort observer is independent of robot queues. Overflow is explicit;
# it is diagnostic only and never constitutes a lossless completion barrier.
func observe(owner: String, kind: String, value: Dictionary) -> void:
	if kind == "measurement" and telemetry_tap.is_valid() and not value.has("camera_id"):
		telemetry_tap.call(owner, value)
	if not observe_dual or observation_terminal:
		return
	if observation_queue.size() >= OBSERVATION_QUEUE_LIMIT:
		if observe_lossless:
			abort_observation("observation queue overflow")
			return
		observation_queue.pop_front()
		observation_drops += 1
	var camera_bytes := 0
	if kind == "measurement" and value.has("camera_id"):
		camera_bytes = str(value.image.base64).length()
		if observe_lossless and observation_camera_bytes + camera_bytes > OBSERVATION_CAMERA_LIMIT_BYTES:
			abort_observation("camera observation byte limit exceeded")
			return
	var entry := {"owner": owner, "kind": kind, "time": simulation_time, "value": value.duplicate(true)}
	observation_camera_bytes += camera_bytes
	if kind == "measurement":
		entry.value.metadata["match_session_id"] = sensor_session_id
		entry.value.metadata["owner_id"] = owner
	else:
		var key := owner + ":" + kind
		observation_event_counts[key] = int(observation_event_counts.get(key, 0)) + 1
	observation_queue.append(entry)
	if observe_lossless and not observation_paused and observation_queue.size() >= OBSERVATION_PAUSE_AT:
		observation_paused = true
		observation_deadline_us = Time.get_ticks_usec() + OBSERVATION_STALL_TIMEOUT_US
		get_tree().paused = true


func remove_observations(count: int) -> void:
	for item in observation_queue.slice(0, count):
		if item.kind == "measurement" and item.value.has("camera_id"):
			observation_camera_bytes -= str(item.value.image.base64).length()
	observation_queue = observation_queue.slice(count)
	assert(observation_camera_bytes >= 0)
	if count > 0 and observation_paused and match_ended:
		observation_deadline_us = Time.get_ticks_usec() + OBSERVATION_STALL_TIMEOUT_US
	if observation_finalizing:
		flush_final_observations()


func flush_final_observations() -> void:
	# Only the recorder receives acquisitions whose simulated delivery falls after
	# match end. Never advance physics or deliver these early to controllers.
	for pair in [[pending_encoders, "yellow", false], [pending_imu, "yellow", false], [pending_lidar, "yellow", true], [other_pending_encoders, "blue", false], [other_pending_imu, "blue", false], [other_pending_lidar, "blue", true]]:
		while not pair[0].is_empty() and observation_queue.size() < OBSERVATION_PAUSE_AT and observation_error.is_empty():
			var sample: Dictionary = pair[0].pop_front()
			if pair[2]:
				sample = sample.scan
			else:
				sample.erase("_deliver_at")
			observe(pair[1], "measurement", sample)
		if not pair[0].is_empty():
			if observation_paused:
				observation_deadline_us = Time.get_ticks_usec() + OBSERVATION_STALL_TIMEOUT_US
			return
	observation_finalizing = false
	observation_terminal = true


func resume_observation() -> void:
	if observe_lossless and observation_paused and observation_error.is_empty() and not observation_terminal and not observation_finalizing and observation_queue.size() < OBSERVATION_PAUSE_AT / 2 and observation_camera_pending == 0 and observation_camera_bytes < OBSERVATION_CAMERA_RESUME_BYTES:
		observation_paused = false
		observation_deadline_us = 0
		get_tree().paused = false


# Called on the main thread once per encoded image. The queue contains a
# bounded number of images; oversized frames fail closed instead of being lost.
func observe_camera(descriptor: Dictionary, jpeg: PackedByteArray) -> void:
	if jpeg.size() > 8 * 1024 * 1024:
		abort_observation("camera JPEG exceeds 8 MiB recording limit")
		return
	var id: String = descriptor.sensor_id
	var owner: String = descriptor.owner_id
	var metadata := {"sensor_id": id, "sequence": descriptor.sequence,
		"acquisition_time_s": descriptor.acquisition_time_s, "frame_id": descriptor.frame_id,
		"valid": descriptor.valid, "schema_version": 1, "session_id": descriptor.session_id,
		"acquisition_monotonic_us": descriptor.acquisition_monotonic_us,
		"match_session_id": sensor_session_id, "owner_id": owner}
	observe(owner, "measurement", {"metadata": metadata, "camera_id": id, "encoding": "jpeg",
		"width": descriptor.width, "height": descriptor.height,
		"calibration_id": descriptor.calibration_id, "image": {"base64": Marshalls.raw_to_base64(jpeg)}})


func camera_capture_finished() -> void:
	observation_camera_pending -= 1
	if observation_camera_pending < 0:
		abort_observation("unexpected camera completion")
		return
	resume_observation()


func check_observation_timeout() -> void:
	if observe_lossless and observation_paused and observation_error.is_empty() and Time.get_ticks_usec() >= observation_deadline_us:
		abort_observation("observer stalled for 30 wall-clock seconds")


func abort_observation(reason: String) -> void:
	if not observe_lossless or not observation_error.is_empty():
		return
	observation_error = reason
	observation_terminal = true
	finish_match("observer_failure")
	get_tree().paused = true


func observation_barrier() -> Dictionary:
	if not observe_lossless or not observation_terminal or not observation_error.is_empty() or match_end_reason != "duration_elapsed" or not observation_queue.is_empty() or observation_camera_pending != 0 or observation_camera_bytes != 0:
		return {}
	var expected := []
	for pair in [["yellow", sensor_scheduler], ["blue", other_sensor_scheduler]]:
		for id in ["wheel_encoders", "imu"]:
			var state: Dictionary = pair[1].sensors[id]
			if state.enabled:
				expected.append({"owner": pair[0], "sensor": id, "count": int(state.sequence)})
	if sensor_lidar_enabled:
		expected.append({"owner": "yellow", "sensor": "lidar", "count": rolling_sequence})
	if other_lidar_enabled:
		expected.append({"owner": "blue", "sensor": "lidar", "count": other_lidar_sequence})
	if observe_lossless_cameras:
		for pair in [["yellow", sensor_scheduler], ["blue", other_sensor_scheduler]]:
			for id in ["lateral", "robot"]:
				var state: Dictionary = pair[1].sensors["camera_" + id]
				if state.enabled:
					expected.append({"owner": pair[0], "sensor": id, "count": int(state.sequence)})
		if central_camera_owner == "per_team":
			for pair in [["yellow", sensor_scheduler], ["blue", other_sensor_scheduler]]:
				var team_central: Dictionary = pair[1].sensors.camera_central
				if team_central.enabled:
					expected.append({"owner": pair[0], "sensor": "central", "count": int(team_central.sequence)})
				for id in SUPPORT_IDS:
					var support_state: Dictionary = pair[1].sensors["camera_" + id]
					if support_state.enabled:
						expected.append({"owner": pair[0], "sensor": id, "count": int(support_state.sequence)})
		elif central_camera_owner != "none":
			var central_scheduler = other_sensor_scheduler if central_camera_owner == "blue" else sensor_scheduler
			var central_state: Dictionary = central_scheduler.sensors.camera_central
			if central_state.enabled:
				expected.append({"owner": "shared" if central_camera_owner == "both" else central_camera_owner, "sensor": "central", "count": int(central_state.sequence)})
	var events := []
	for key in observation_event_counts:
		var parts := str(key).split(":", false, 1)
		events.append({"owner": parts[0], "sensor": parts[1], "count": observation_event_counts[key]})
	return {"match_session_id": sensor_session_id, "expected": expected, "expected_events": events, "drops": observation_drops}


func observe_feedback() -> void:
	if not observe_dual:
		return
	for team in ["yellow", "blue"]:
		var actuator: Gripper = gripper if team == "yellow" else other_gripper
		observe(team, "actuator", {"height": actuator.height, "target_height": actuator.target_height,
			"status": actuator.status, "holding": is_instance_valid(actuator.held)})


func update_lidar(time: float) -> void:
	if not lidar_enabled:
		return
	if physics_mode:
		acquire_physical_lidar(time)
		return
	var period := 1.0 / lidar_hz if sensor_mode else Lidar.SCAN_PERIOD
	var completed_turn := floori((time + 0.000001) / period)
	var scan_end := completed_turn * period
	if time < last_lidar_time or completed_turn != last_lidar_turn:
		last_lidar_turn = completed_turn
		var acquisition_time := time if sensor_mode else scan_end
		if completed_turn == 0:
			lidar_scan.resize(Lidar.POINTS)
			lidar_scan.fill(0.0)
		elif physics_mode:
			lidar_scan = Lidar.scan(robot, lidar_obstacles, acquisition_time, Callable(), null, Callable(), Callable(), lidar_height, period)
		else:
			lidar_scan = Lidar.scan(robot, lidar_obstacles, scan_end, scripted_robot_pose,
				other_robot, scripted_other_pose, scripted_person_pose)
		last_lidar_time = acquisition_time
		last_lidar_monotonic_us = sensor_ticks_usec()
		if sensor_mode and completed_turn > 0:
			lidar_samples.append({"metadata": {"sensor_id": "lidar", "sequence": completed_turn - 1,
				"acquisition_time_s": acquisition_time, "frame_id": "lidar", "valid": true,
				"schema_version": 1, "session_id": sensor_session_id,
				"acquisition_monotonic_us": last_lidar_monotonic_us},
				"scan_id": completed_turn - 1, "start_time_s": acquisition_time,
				"end_time_s": acquisition_time, "distances_m": Array(lidar_scan),
				"angle_min_rad": 0.0, "angle_increment_rad": -TAU / Lidar.POINTS,
				"point_time_offsets_s": [], "min_range_m": Lidar.MIN_RANGE,
				"max_range_m": Lidar.MAX_RANGE, "valid_points": [], "intensity": null})
			var scan: Dictionary = lidar_samples.back()
			for distance in lidar_scan:
				scan.point_time_offsets_s.append(0.0)
				scan.valid_points.append(distance > 0.0)
			if lidar_samples.size() > LIDAR_QUEUE_LIMIT:
				lidar_samples.pop_front()
		if lidar_display:
			lidar_display.distances = lidar_scan
			lidar_display.queue_redraw()


# Rays are batched at physics boundaries; every timestamp is the actual world
# state used for those rays. No interpolation or world rewind is performed.
func sample_lidar_ray(pose: Transform3D, obstacles: Array[Node3D], angle: float,
		mount: Vector3, rotation: Vector3, minimum: float, maximum: float,
		rng: RandomNumberGenerator, parameters: Dictionary) -> float:
	var blocked := false
	for sector in parameters.get("blind_sectors_rad", []):
		if sector is Array and sector.size() == 2:
			var begin := fposmod(float(sector[0]), TAU)
			var span := fposmod(float(sector[1]) - float(sector[0]), TAU)
			if fposmod(angle - begin, TAU) <= span:
				blocked = true
	var distance := 0.0
	if not blocked:
		var error := rng.randfn(0.0, float(parameters.get("angular_noise_rad", 0.0)))
		var hit: Dictionary = Lidar.trace(pose, obstacles, angle + error, mount, rotation, maximum)
		var ideal: float = hit.distance
		var probability := clampf(float(hit.reflectivity) * (1.0 - float(parameters.get("missing_probability", 0.0))) * (1.0 - float(parameters.get("range_loss", 0.0)) * ideal / maximum), 0.0, 1.0)
		if ideal >= minimum and rng.randf() < probability:
			distance = ideal + rng.randfn(0.0, float(parameters.get("distance_noise_m", 0.0)) * (1.0 + ideal / maximum))
			var quantum := float(parameters.get("quantization_m", 0.0))
			if quantum > 0.0:
				distance = snappedf(distance, quantum)
			if distance < minimum or distance > maximum:
				distance = 0.0
		if rng.randf() < float(parameters.get("spurious_probability", 0.0)):
			distance = rng.randf_range(minimum, maximum)
	return distance


func acquire_physical_lidar(time: float) -> void:
	if not sensor_mode:
		lidar_parameters = {"measurement_hz": 4500.0}
	if time <= 0.0:
		if lidar_scan.is_empty():
			lidar_scan.resize(Lidar.POINTS)
			lidar_scan.fill(0.0)
			last_lidar_time = 0.0
		return
	var completed := mini(rolling_count, floori((time - rolling_start) / rolling_period * rolling_count + 0.00001))
	var minimum := float(lidar_parameters.get("min_range_m", Lidar.MIN_RANGE))
	var maximum := float(lidar_parameters.get("max_range_m", Lidar.MAX_RANGE))
	var mount := configured_camera_vector(lidar_parameters, "mount_position_godot_m", Vector3(0, lidar_height, 0))
	var rotation := configured_camera_vector(lidar_parameters, "mount_rotation_godot_rad", Vector3.ZERO)
	var visible_obstacles: Array[Node3D] = []
	for obstacle in lidar_obstacles:
		if is_instance_valid(obstacle) and not robot.is_ancestor_of(obstacle):
			visible_obstacles.append(obstacle)
	while rolling_distances.size() < completed:
		var angle := TAU * float(rolling_distances.size()) / rolling_count
		var distance := sample_lidar_ray(robot.global_transform, visible_obstacles, angle, mount, rotation, minimum, maximum, lidar_rng, lidar_parameters)
		rolling_distances.append(distance)
		rolling_times.append(time)
	if rolling_distances.size() >= rolling_count:
		var offsets: Array[float] = []
		var valid: Array[bool] = []
		var first_time: float = rolling_times[0]
		for i in range(rolling_distances.size()):
			offsets.append(rolling_times[i] - first_time)
			valid.append(rolling_distances[i] > 0.0)
		var stamp := sensor_ticks_usec()
		var scan := {"metadata": {"sensor_id": "lidar", "sequence": rolling_sequence,
			"acquisition_time_s": time, "frame_id": "lidar", "valid": true,
			"schema_version": 1, "session_id": sensor_session_id,
			"acquisition_monotonic_us": stamp},
			"scan_id": rolling_sequence, "start_time_s": first_time, "end_time_s": time,
			"distances_m": Array(rolling_distances), "angle_min_rad": 0.0,
			"angle_increment_rad": -TAU / rolling_count, "point_time_offsets_s": offsets,
			"min_range_m": minimum, "max_range_m": maximum, "valid_points": valid, "intensity": null}
		pending_lidar.append({"due": time + float(lidar_parameters.get("latency_s", 0.0)), "scan": scan})
		rolling_sequence += 1
		rolling_start += rolling_period
		var variation := float(lidar_parameters.get("rotation_variation", 0.0))
		rolling_period = (1.0 / lidar_hz if sensor_mode else Lidar.SCAN_PERIOD) / maxf(0.1, 1.0 + lidar_rng.randf_range(-variation, variation))
		rolling_count = maxi(1, roundi(float(lidar_parameters.get("measurement_hz", 4500.0)) * rolling_period))
		rolling_distances = PackedFloat32Array()
		rolling_times = []
	while not pending_lidar.is_empty() and pending_lidar[0].due <= time:
		var delivered: Dictionary = pending_lidar.pop_front().scan
		lidar_scan = PackedFloat32Array(delivered.distances_m)
		last_lidar_time = delivered.end_time_s
		last_lidar_monotonic_us = delivered.metadata.acquisition_monotonic_us
		if sensor_mode:
			lidar_samples.append(delivered)
			observe("yellow", "measurement", delivered)
			if tick_log != null:
				tick_log.sample("yellow", delivered)
			if lidar_samples.size() > LIDAR_QUEUE_LIMIT:
				lidar_samples.pop_front()
		if lidar_display:
			lidar_display.distances = lidar_scan
			lidar_display.queue_redraw()


func valid_lidar_parameters(p: Dictionary) -> bool:
	var minimum := float(p.get("min_range_m", Lidar.MIN_RANGE))
	var maximum := float(p.get("max_range_m", Lidar.MAX_RANGE))
	var frequency := float(p.get("measurement_hz", 4500.0))
	if not is_finite(minimum) or not is_finite(maximum) or minimum < 0.0 or maximum <= minimum or not is_finite(frequency) or frequency <= 0.0 or frequency > 100000.0:
		return false
	for key in ["distance_noise_m", "angular_noise_rad", "quantization_m", "latency_s"]:
		var value := float(p.get(key, 0.0))
		if not is_finite(value) or value < 0.0:
			return false
	for key in ["missing_probability", "spurious_probability", "range_loss", "rotation_variation"]:
		var value := float(p.get(key, 0.0))
		if not is_finite(value) or value < 0.0 or value > 1.0 or (key == "rotation_variation" and value >= 1.0):
			return false
	if not p.get("blind_sectors_rad", []) is Array:
		return false
	for sector in p.get("blind_sectors_rad", []):
		if not sector is Array or sector.size() != 2 or not is_finite(float(sector[0])) or not is_finite(float(sector[1])):
			return false
	for key in ["mount_position_godot_m", "mount_rotation_godot_rad"]:
		if p.has(key):
			if not p[key] is Array or p[key].size() != 3:
				return false
			for value in p[key]:
				if not is_finite(float(value)):
					return false
	return true


## Mount defaults of the mast cameras. With one private central camera per team (per_team) each team's cameras sit
## on its own colour, as the rules assign the supports (general rules G.3: fixed supports "attribués à l'équipe",
## three per team along its own end edge; G.4: the shared platform on the back edge has one half per colour).
## World +Y is the yellow side, i.e. Godot -X: yellow's lateral mast is on the yellow end edge and its central camera
## on the upright over the yellow half of the platform. The blue camera is derived by the same rotation/mirror as before.
func team_mounts() -> bool:
	return central_camera_owner == "per_team"


## Camera masts and mounts are painted in the colour of the team they belong to (per_team): Godot -X is the yellow
## side. Otherwise (legacy modes, one camera set) they keep the neutral grey.
var team_stand_materials := {}


func stand_material(position: Vector3, neutral: Material, owner_team := "") -> Material:
	if not (team_mounts() and dual_robot):
		return neutral
	var team := owner_team if not owner_team.is_empty() else ("yellow" if position.x < 0.0 else "blue")
	if not team_stand_materials.has(team):
		team_stand_materials[team] = material(Color("#eac750") if team == "yellow" else Color("#559cff"))
	return team_stand_materials[team]


func support_mount_default(id: String) -> Vector3:
	# Yellow team frame, Godot axes (world +Y is Godot -X, world +X is Godot -Z): on the yellow end edge, 0.96 m high.
	var site: Array = SUPPORT_WORLD_XY[id]
	return Vector3(-float(site[1]), 0.96, -float(site[0]))


func support_target_default() -> Vector3:
	return Vector3(0.0, 0.05, 0.0)


## Active candidate cameras of the team ids in a two-robot per_team match, in a fixed order.
func enabled_support_ids(second := false) -> Array:
	var result := []
	if not (team_mounts() and dual_robot):
		return result
	for id in SUPPORT_IDS:
		if bool((other_camera_settings if second else camera_settings_by_id)[id].get("enabled", false)):
			result.append(id)
	return result


func add_support_mast(mount: Vector3, owner_team: String) -> void:
	var stand := material(Color("#3a4856"))
	var size := Vector3(0.038, mount.y - 0.024, 0.040)   # up to the underside of the camera box, directly below it
	var centre := Vector3(mount.x, size.y / 2.0, mount.z)
	lidar_obstacle(box(self, size, centre, stand_material(mount, stand, owner_team)), size)
	box(self, Vector3(0.075, 0.048, 0.046), mount, stand_material(mount, stand, owner_team))


func central_mount_default(blue := false) -> Vector3:
	return Vector3(0.11 if (blue == team_mounts()) else -0.11, 1.44, -1.12)


func lateral_mount_default() -> Vector3:
	return Vector3(-float(LATERAL_WORLD_XY[1]), 0.96, -float(LATERAL_WORLD_XY[0])) if team_mounts() else Vector3(1.59, 0.96, 0.72)


func lateral_target_default() -> Vector3:
	return Vector3(0.15, 0.06, 0.15) if team_mounts() else Vector3(-0.15, 0.06, -0.15)


func configured_camera_vector(config: Dictionary, key: String, fallback: Vector3) -> Vector3:
	var value: Variant = config.get(key, null)
	if value is Array and value.size() == 3:
		return Vector3(float(value[0]), float(value[1]), float(value[2]))
	return fallback


func build_cameras() -> void:
	add_camera(self, Vector3(0, 2.58, 2.52), Vector3(0, 0.20, 0), 54)
	add_camera(self, configured_camera_vector(camera_mount_config, "central", central_mount_default()), configured_camera_vector(camera_target_config, "central", Vector3(0, 0, 0.08)), 76)
	add_camera(self, configured_camera_vector(camera_mount_config, "lateral", lateral_mount_default()), configured_camera_vector(camera_target_config, "lateral", lateral_target_default()), 73)
	add_camera(robot, configured_camera_vector(camera_mount_config, "robot", Vector3(0, 0.226, -0.103)), configured_camera_vector(camera_target_config, "robot", Vector3(0, 0.105, -0.95)), 66)
	# Seconde caméra du mât central, pour l'équipe bleue : symétrique de la jaune par rapport à l'axe x = 0.
	add_camera(self, configured_camera_vector(camera_mount_config, "central_blue", central_mount_default(true)), configured_camera_vector(camera_target_config, "central_blue", Vector3(0, 0, 0.08)), 76)

	if team_mounts() and dual_robot:
		for id in SUPPORT_IDS:
			var mount := configured_camera_vector(camera_mount_config, id, support_mount_default(id))
			add_camera(self, mount, configured_camera_vector(camera_target_config, id, support_target_default()), 73)
			if bool(camera_settings_by_id[id].get("enabled", false)):
				add_support_mast(mount, "yellow")
	var stand := material(Color("#3a4856"))
	for support in [
		[Vector3(0.045, 1.40, 0.043), Vector3(0.11, 0.70, -1.17)],
		[Vector3(0.045, 1.40, 0.043), Vector3(-0.11, 0.70, -1.17)],
		[Vector3(0.038, 0.936, 0.040), Vector3(1.594, 0.468, 0.93) if team_mounts() and dual_robot else Vector3(1.65, 0.46, 0.72)]
	] + ([[Vector3(0.038, 0.936, 0.040), Vector3(-1.594, 0.468, -0.93)]] if team_mounts() and dual_robot else []):
		var mast := box(self, support[0], support[1], stand_material(support[1], stand))
		lidar_obstacle(mast, support[0])
	for index in [1, 2, 4]:
		box(self, Vector3(0.075, 0.048, 0.046), camera_mounts[index].position, stand_material(camera_mounts[index].position, stand))


func add_camera(parent: Node3D, mount_position: Vector3, local_target: Vector3,
		field_of_view: float) -> void:
	var mount := Node3D.new()
	parent.add_child(mount)
	mount.position = mount_position
	mount.look_at(parent.to_global(local_target))
	var camera := Camera3D.new()
	camera.fov = field_of_view
	camera.near = 0.012
	camera.far = 25.0
	mount.add_child(camera)
	camera_mounts.append(mount)
	cameras.append(camera)


func build_hud() -> void:
	var overlay := CanvasLayer.new()
	add_child(overlay)
	var panel := PanelContainer.new()
	panel.position = Vector2(20, 20)
	var style := StyleBoxFlat.new()
	style.bg_color = Color(0.06, 0.09, 0.13, 0.91)
	style.set_corner_radius_all(8)
	style.content_margin_top = 10
	style.content_margin_bottom = 10
	style.content_margin_left = 14
	style.content_margin_right = 14
	panel.add_theme_stylebox_override("panel", style)
	overlay.add_child(panel)
	var labels := VBoxContainer.new()
	panel.add_child(labels)
	indicator = Label.new()
	indicator.add_theme_font_size_override("font_size", 22)
	labels.add_child(indicator)
	var controls := Label.new()
	controls.text = "1 Vue générale  ·  2 Centrale  ·  3 Latérale  ·  4 Robot  ·  5 Centrale bleue\nEspace Pause  ·  R Rejouer  ·  V Vibrations"
	if physics_mode:
		controls.text = "Z/S Avancer/reculer  ·  Q/D Translation latérale  ·  A/E Tourner\nH/J/K Niveaux  ·  U Levage  ·  O Ouvrir  ·  P Fermer\n1–5 Caméras  ·  Espace Pause  ·  R Rejouer"
	if stream_port > 0:
		controls.text = "1 Vue générale  ·  2 Centrale  ·  3 Latérale  ·  4 Robot  ·  5 Centrale bleue\nFlux Python sur 127.0.0.1:%d" % stream_port
	controls.modulate = Color("#c1cdd9")
	labels.add_child(controls)


func select_camera(index: int) -> void:
	selected_camera = index
	cameras[index].make_current()
	refresh_hud()


func refresh_hud() -> void:
	if indicator == null:
		return
	var state := "  ·  Pause" if paused else ""
	state += "  ·  Vibrations" if shake else ""
	if gripper:
		state += "  ·  Pince : " + gripper.status + "  ·  " + str(roundi(gripper.height * 1000)) + " mm"
	indicator.text = CAMERA_LABELS[selected_camera] + state


func _unhandled_key_input(event: InputEvent) -> void:
	var key := event as InputEventKey
	if key == null or not key.pressed or key.echo:
		return
	var code := int(key.physical_keycode)
	if code >= KEY_1 and code <= KEY_5:
		select_camera(code - KEY_1)
		return
	if stream != null or match_mode:
		return
	match code:
		KEY_SPACE:
			paused = not paused
			if physics_mode:
				for stone in stones:
					if stone != gripper.held:
						stone.freeze = paused
		KEY_R:
			if physics_mode:
				get_tree().reload_current_scene()
				return
			simulation_time = 0.0
			wheel_distance = 0.0
			paused = false
			update_robot(0.0)
			update_vibrations()
		KEY_V:
			shake = not shake
			update_vibrations()
		KEY_H:
			if gripper and not paused: gripper.set_level(0)
		KEY_J:
			if gripper and not paused: gripper.set_level(1)
		KEY_K:
			if gripper and not paused: gripper.set_level(2)
		KEY_U:
			if gripper and not paused: gripper.lift_clearance()
		KEY_O:
			if gripper and not paused: gripper.open()
		KEY_P:
			if gripper and not paused: gripper.close()
	refresh_hud()


# Readiness uses monotonic wall time because simulation time is frozen before start.
# Once the first controller is ready, disconnect/reconnect does not extend the deadline.
func check_ready_timeout() -> void:
	if dual_robot and not match_started and not match_ended and ready_deadline_us > 0 and Time.get_ticks_usec() >= ready_deadline_us:
		finish_match("controller_ready_timeout")


func finish_match(reason: String) -> void:
	if match_ended:
		return
	match_ended = true
	match_end_reason = reason
	if trace_file != null:
		write_physics_trace()
		trace_file.flush()
	observe("match", "lifecycle", {"state": "ended", "reason": reason})
	if observe_lossless:
		if reason == "duration_elapsed":
			observation_finalizing = true
			flush_final_observations()
		else:
			observation_terminal = true
	remote_drive = Vector3.ZERO
	other_drive = Vector3.ZERO
	remote_wheels = PackedFloat32Array()
	other_wheels = PackedFloat32Array()
	remote_deadline = 0.0
	other_deadline = 0.0
	if pami_fleet != null:
		pami_fleet.stop_all()
	if evaluation_enabled:
		evaluation_events.append({"type": "match_ended", "time_s": simulation_time, "reason": reason})


var perf_log_path := ""
var perf_log_next_wall := 0.0
## Control-loop instrumentation (CONTROL-LOOP-STABILITY-001), active only with --perf-log=.
var perf = preload("res://perf_probe.gd").new()
var perf_last_process_us := 0
var perf_last_physics_us := 0
var perf_last_flush_sim := 0.0


func write_perf_log() -> void:
	var wall := Time.get_ticks_msec() / 1000.0
	if wall < perf_log_next_wall:
		return
	perf_log_next_wall = wall + 1.0
	var file := FileAccess.open(perf_log_path, FileAccess.READ_WRITE if FileAccess.file_exists(perf_log_path) else FileAccess.WRITE)
	file.seek_end()
	var line := {"wall_s": wall, "sim_s": simulation_time, "fps": Engine.get_frames_per_second(),
		"static_mem_mb": OS.get_static_memory_usage() / 1048576.0, "video_mem_mb": RenderingServer.get_rendering_info(RenderingServer.RENDERING_INFO_VIDEO_MEM_USED) / 1048576.0,
		"started": match_started, "ended": match_ended, "physics_hz": Engine.physics_ticks_per_second,
		"max_physics_steps_per_frame": Engine.max_physics_steps_per_frame, "sim_advance_s": simulation_time - perf_last_flush_sim}
	perf_last_flush_sim = simulation_time
	line["perf"] = perf.flush()
	file.store_line(JSON.stringify(line))
	file.close()


func _process(_delta: float) -> void:
	if perf.enabled:
		var now := Time.get_ticks_usec()
		if perf_last_process_us > 0:
			perf.add("frame_ms", (now - perf_last_process_us) / 1000.0)
		perf_last_process_us = now
		perf.count("frames")
	gate_window_draw()
	check_ready_timeout()
	if vclock_waiting:
		# Lockstep barrier: the simulation waits for the controllers. Do not spin a core while they compute
		# (requests are still served by the bridges' own _process).
		OS.delay_usec(300)
	if not perf_log_path.is_empty():
		write_perf_log()


## dashboard_hz > 0: draw the main window only when due. The decision is taken in _process, before this
## iteration's draw. Camera captures do not depend on it (forced draws).
func gate_window_draw() -> void:
	# render_main=false wins over a configured dashboard rate: the main window is then never drawn.
	if dashboard_hz <= 0.0 or DisplayServer.get_name() == "headless" \
			or (not render_main and "--dashboard" not in OS.get_cmdline_user_args()):
		return
	var now := Time.get_ticks_usec()
	var due := now >= next_window_draw_us
	RenderingServer.render_loop_enabled = due
	if due:
		var period := roundi(1_000_000.0 / dashboard_hz)
		next_window_draw_us = maxi(next_window_draw_us + period, now - period)


func perf_on_draw() -> void:
	perf.count("draws")


func _physics_process(delta: float) -> void:
	if not perf.enabled:
		physics_step(delta)
		return
	var start := Time.get_ticks_usec()
	if perf_last_physics_us > 0:
		# Wall time between consecutive physics ticks: 1/physics_hz when the physics keeps pace with real time,
		# ~0 inside a burst (several ticks run back to back to catch up after a long frame).
		perf.add("physics_gap_ms", (start - perf_last_physics_us) / 1000.0)
	perf_last_physics_us = start
	perf.count("physics_ticks")
	physics_step(delta)
	perf.add("physics_step_ms", (Time.get_ticks_usec() - start) / 1000.0)


func write_physics_trace() -> void:
	if trace_origin < 0:
		trace_origin = physics_tick - 1
	# Two digests of the stones: exact bits, and positions/angles rounded to 1 um / 1 urad (what a physics engine
	# running on another CPU could still reproduce).
	var stone_hash := 0
	var rounded_hash := 0
	for stone in stones:
		stone_hash = hash([stone_hash, stone.global_position, stone.global_rotation])
		rounded_hash = hash([rounded_hash, snapped(stone.global_position.x, 0.000001), snapped(stone.global_position.y, 0.000001),
			snapped(stone.global_position.z, 0.000001), snapped(stone.global_rotation.x, 0.000001),
			snapped(stone.global_rotation.y, 0.000001), snapped(stone.global_rotation.z, 0.000001)])
	var y := robot.global_position
	var b := other_robot.global_position
	var c := evaluation_collision_ticks
	var pamis := PackedStringArray()
	if pami_fleet != null:
		for unit in pami_fleet.truth():
			pamis.append("[%.9f,%.9f,%.9f]" % [unit.pose_world[0], unit.pose_world[1], unit.pose_world[2]])
	trace_file.store_line("[%d,%.6f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%d,%d,[%d,%d,%d,%d],[%s]]" % [physics_tick - trace_origin, simulation_time,
		y.x, y.z, robot.global_rotation.y, b.x, b.z, other_robot.global_rotation.y, rounded_hash, stone_hash,
		c.yellow.stone, c.yellow.other, c.blue.stone, c.blue.other, ",".join(pamis)])


func physics_step(delta: float) -> void:
	if paused or (stream != null and not match_mode):
		return
	if vclock_enabled:
		# Lockstep. The physics server (rigid-body stones) is stepped by the engine after this callback, so it is
		# switched off whenever this tick must not run: otherwise the stones would keep moving while the match
		# waits for the controllers, and the table would drift away from the simulated time.
		#   1. a fixed number of settle ticks (stones fall and come to rest), whatever the wall clock does;
		#   2. frozen until both controllers are ready (and again after the end);
		#   3. a running match never goes past the instant granted by the supervisor.
		vclock_waiting = false
		if physics_tick < vclock_settle_ticks:
			physics_tick += 1
			PhysicsServer3D.set_active(true)
			return
		if not match_started or match_ended:
			PhysicsServer3D.set_active(false)
			return
		if simulation_time + delta > vclock_grant_s + 1e-9:
			vclock_waiting = true
			PhysicsServer3D.set_active(false)
			return
		PhysicsServer3D.set_active(true)
	physics_tick += 1
	# Motion commands received since the previous tick take effect now, for both robots before either moves
	# (discarded while the match is not running).
	if match_bridge != null:
		match_bridge.apply_motion()
	if other_bridge != null:
		other_bridge.apply_motion()
	if match_mode:
		if not match_started or match_ended:
			return
		if simulation_time >= 100.0:
			finish_match("duration_elapsed")
			return
	var previous_robot_position := robot.global_position
	var previous_opponent_position := other_robot.global_position
	var previous_yaw := robot.global_rotation.y
	simulation_time = minf(simulation_time + delta, 100.0) if match_mode else simulation_time + delta
	if physics_mode:
		drive_robot(delta)
		if match_bridge != null:
			match_bridge.note_applied()
		gripper.advance(delta)
		refresh_hud()
	else:
		update_robot(delta)
	update_vibrations()
	update_venue(simulation_time)
	if dual_robot:
		drive_other_robot(delta)
		if other_bridge != null:
			other_bridge.note_applied()
		other_gripper.advance(delta)
	else:
		update_other_robot(simulation_time)
	if experimental_hardware != null:
		experimental_hardware.advance(get_world_3d().direct_space_state, simulation_time)
		if other_experimental_hardware != null:
			other_experimental_hardware.advance(get_world_3d().direct_space_state, simulation_time)
	if pami_fleet != null:
		pami_fleet.physics_step(delta, simulation_time)
	if observe_dual and simulation_time >= next_feedback_time:
		observe_feedback()
		next_feedback_time = simulation_time + 0.1
	if trace_file != null and match_started and not match_ended and physics_tick % trace_every == 0:
		write_physics_trace()
	if tick_log != null and match_started:
		tick_log.state()
	if evaluation_enabled:
		evaluation_robot_velocity = (robot.global_position - previous_robot_position) / delta
		evaluation_opponent_velocity = (other_robot.global_position - previous_opponent_position) / delta
		evaluation_robot_yaw_rate = angle_difference(previous_yaw, robot.global_rotation.y) / delta
		if gripper.status != evaluation_last_gripper_status:
			evaluation_events.append({"type": "gripper_status", "time_s": simulation_time, "status": gripper.status})
			evaluation_last_gripper_status = gripper.status
			if evaluation_events.size() > 256:
				evaluation_events.pop_front()
	update_lidar(simulation_time)
	if sensor_mode:
		imu_current = imu_model.advance(robot.global_transform, delta)
		if dual_robot:
			other_imu_current = other_imu_model.advance(other_robot.global_transform, delta)
			acquire_other_lidar(simulation_time)
		var camera_samples := {}
		var other_camera_samples := {}
		var send_lidar := false
		for sample in sensor_scheduler.advance():
			if sample.sensor_id == "imu":

				var angular: Vector3 = imu_current.angular_velocity_rad_s
				var force: Vector3 = imu_current.specific_force_m_s2
				pending_imu.append({"metadata": {"sensor_id": "imu", "sequence": sample.sequence,
					"acquisition_time_s": simulation_time, "frame_id": "imu", "valid": true,
					"schema_version": 1, "session_id": sensor_session_id,
					"acquisition_monotonic_us": sensor_ticks_usec()},
					"angular_velocity_rad_s": [angular.x, angular.y, angular.z],
					"specific_force_m_s2": [force.x, force.y, force.z], "_deliver_at": simulation_time + float(dynamics_profile.imu.get("latency_s", 0.0))})
				if imu_samples.size() > ENCODER_QUEUE_LIMIT:
					imu_samples.pop_front()
				continue
			if sample.sensor_id == "lidar_delivery":
				continue
			if str(sample.sensor_id).begins_with("camera_"):
				camera_samples[str(sample.sensor_id).trim_prefix("camera_")] = sample.sequence
				continue

			var ticks: Array[int] = []
			for wheel_id in wheel_order:
				var wheel_index: int = CANONICAL_WHEELS.find(wheel_id)
				var scales: Array = encoder_settings.get("calibration_scale", [1.0, 1.0, 1.0, 1.0])
				var noise_ticks := float(encoder_settings.get("noise_ticks", 0.0))
				var noise := encoder_rng.randfn(0, noise_ticks) if noise_ticks > 0 else 0.0
				ticks.append(roundi(encoder_angles[wheel_index] / TAU * encoder_ticks_per_revolution * float(scales[wheel_index]) + noise))
			if encoder_rng.randf() < float(encoder_settings.get("drop_probability", 0.0)):
				continue
			pending_encoders.append({
				"metadata": {"sensor_id": sample.sensor_id, "sequence": sample.sequence,
					"acquisition_time_s": simulation_time, "frame_id": "robot_base",
					"valid": true, "schema_version": 1, "session_id": sensor_session_id,
					"acquisition_monotonic_us": sensor_ticks_usec()},
				"wheel_ids": wheel_order.duplicate(),
				"cumulative_ticks": ticks, "ticks_per_revolution": encoder_ticks_per_revolution, "_deliver_at": simulation_time + float(encoder_settings.get("latency_s", 0.0))})
			if encoder_samples.size() > ENCODER_QUEUE_LIMIT:
				encoder_samples.pop_front()
		if dual_robot:
			for sample in other_sensor_scheduler.advance():
				if sample.sensor_id == "imu":
					var other_angular: Vector3 = other_imu_current.angular_velocity_rad_s
					var other_force: Vector3 = other_imu_current.specific_force_m_s2
					other_pending_imu.append({"metadata": {"sensor_id": "imu", "sequence": sample.sequence, "acquisition_time_s": simulation_time, "frame_id": "imu", "valid": true, "schema_version": 1, "session_id": sensor_session_id + "-blue", "acquisition_monotonic_us": sensor_ticks_usec()}, "angular_velocity_rad_s": [other_angular.x, other_angular.y, other_angular.z], "specific_force_m_s2": [other_force.x, other_force.y, other_force.z], "_deliver_at": simulation_time + float(other_dynamics_profile.imu.get("latency_s", 0.0))})
				elif str(sample.sensor_id).begins_with("camera_"):
					other_camera_samples[str(sample.sensor_id).trim_prefix("camera_")] = sample.sequence
				else:
					var other_ticks: Array[int] = []
					for wheel_id in wheel_order:
						var index: int = CANONICAL_WHEELS.find(wheel_id)
						var scales: Array = other_encoder_settings.get("calibration_scale", [1.0, 1.0, 1.0, 1.0])
						var noise_ticks := float(other_encoder_settings.get("noise_ticks", 0.0))
						var noise := other_encoder_rng.randfn(0, noise_ticks) if noise_ticks > 0 else 0.0
						other_ticks.append(roundi(other_encoder_angles[index] / TAU * encoder_ticks_per_revolution * float(scales[index]) + noise))
					if other_encoder_rng.randf() >= float(other_encoder_settings.get("drop_probability", 0.0)):
						other_pending_encoders.append({"metadata": {"sensor_id": "wheel_encoders", "sequence": sample.sequence, "acquisition_time_s": simulation_time, "frame_id": "robot_base", "valid": true, "schema_version": 1, "session_id": sensor_session_id + "-blue", "acquisition_monotonic_us": sensor_ticks_usec()}, "wheel_ids": wheel_order.duplicate(), "cumulative_ticks": other_ticks, "ticks_per_revolution": encoder_ticks_per_revolution, "_deliver_at": simulation_time + float(other_encoder_settings.get("latency_s", 0.0))})
		for pair in [[pending_encoders, encoder_samples, "yellow"], [pending_imu, imu_samples, "yellow"], [other_pending_encoders, other_encoder_samples, "blue"], [other_pending_imu, other_imu_samples, "blue"]]:
			while not pair[0].is_empty() and pair[0][0]._deliver_at <= simulation_time + 0.000000001:
				var delivered: Dictionary = pair[0].pop_front()
				delivered.erase("_deliver_at")
				pair[1].append(delivered)
				if tick_log != null:
					tick_log.sample(pair[2], delivered)
				observe(pair[2], "measurement", delivered)
				if pair[1].size() > ENCODER_QUEUE_LIMIT: pair[1].pop_front()
		if dual_robot and central_camera_owner not in ["yellow", "both", "per_team"]:
			camera_samples.erase("central")
		if dual_robot:
			# En dual-robot, central_blue n'est jamais servie sous son nom interne : en mode per_team elle l'est au programme
			# bleu sous l'identifiant "central" (ordonnanceur bleu), sinon la caméra partagée suit central_camera_owner.
			camera_samples.erase("central_blue")
		if observe_lossless_cameras:
			observation_camera_pending = int(not camera_samples.is_empty()) + int(not other_camera_samples.is_empty())
			if observation_camera_pending > 0:
				if stream.capturing or other_stream.capturing:
					abort_observation("camera acquisition still pending")
					return
				observation_paused = true
				observation_deadline_us = Time.get_ticks_usec() + OBSERVATION_STALL_TIMEOUT_US
				get_tree().paused = true
		if (not camera_samples.is_empty() or send_lidar) and stream != null:
			stream.acquire_physics(simulation_time, camera_samples)
		if dual_robot and other_stream != null and not other_camera_samples.is_empty():
			other_stream.acquire_physics(simulation_time, other_camera_samples)
		flush_camera_draw()


## isolate_camera_draws: render every capture requested during this physics tick in one forced draw, without the
## main window. The capture viewports keep their own update mode; only the root viewport is switched off.
func request_camera_draw(_tag: String) -> void:
	camera_draw_requested = true


func flush_camera_draw() -> void:
	if not camera_draw_requested:
		return
	camera_draw_requested = false
	isolated_force_draw("capture")


func isolated_force_draw(tag: String) -> void:
	var start := Time.get_ticks_usec()
	var root_rid := get_viewport().get_viewport_rid()
	# Skip the main window by disabling its updates, not by deactivating it: an inactive root viewport also stops
	# its child capture viewports from being drawn, and get_image() then returned the previous capture (or a blank
	# first frame). Window viewports update when visible by default.
	RenderingServer.viewport_set_update_mode(root_rid, RenderingServer.VIEWPORT_UPDATE_DISABLED)
	RenderingServer.force_draw(false)
	RenderingServer.viewport_set_update_mode(root_rid, RenderingServer.VIEWPORT_UPDATE_WHEN_VISIBLE)
	if perf.enabled:
		perf.add("force_draw_ms." + tag, (Time.get_ticks_usec() - start) / 1000.0)
		perf.count("force_draws")


func add_box_shape(parent: CollisionObject3D, size: Vector3, center: Vector3) -> void:
	var shape := BoxShape3D.new()
	shape.size = size
	shape.margin = 0.001
	var collision := CollisionShape3D.new()
	collision.shape = shape
	collision.position = center
	parent.add_child(collision)


func static_collision(size: Vector3, center: Vector3, layer := 1) -> void:
	var body := StaticBody3D.new()
	body.collision_layer = layer
	add_child(body)
	add_box_shape(body, size, center)


# Surface rectangles use world X/Z bounds in metres. Later rectangles override
# earlier ones; each wheel contact samples independently.
func update_wheel_surfaces(body: Node3D, model) -> void:
	var offsets := [Vector3(-wheel_half_track, 0, -wheel_half_wheelbase), Vector3(-wheel_half_track, 0, wheel_half_wheelbase), Vector3(wheel_half_track, 0, -wheel_half_wheelbase), Vector3(wheel_half_track, 0, wheel_half_wheelbase)]
	var zones: Array = model.config.get("surface_zones", [])
	for i in range(4):
		var point: Vector3 = body.global_transform * offsets[i]
		var factor := 1.0
		for zone in zones:
			var bounds: Array = zone.bounds_xz
			if point.x >= float(bounds[0]) and point.x <= float(bounds[1]) and point.z >= float(bounds[2]) and point.z <= float(bounds[3]):
				factor = clampf(float(zone.traction), 0.0, 1.0)
		model.surface_traction[i] = factor

func lidar_mount_yaw(team: String) -> float:
	var parameters := lidar_parameters if team == "yellow" else other_lidar_parameters
	return configured_camera_vector(parameters, "mount_rotation_godot_rad", Vector3.ZERO).y


func build_dashboard() -> void:
	if DisplayServer.get_name() == "headless":
		return
	dashboard = preload("res://dashboard.gd").new(self)
	add_child(dashboard)
	telemetry_tap = Callable(dashboard, "on_measurement")
	if stream != null:
		stream.frame_tap = Callable(dashboard, "on_camera")
		stream.tap_owner = "yellow"
		stream.delivery_tap = Callable(dashboard, "on_delivery")
	if other_stream != null:
		other_stream.frame_tap = Callable(dashboard, "on_camera")
		other_stream.tap_owner = "blue"
		other_stream.delivery_tap = Callable(dashboard, "on_delivery")
	for selftest_arg in OS.get_cmdline_user_args():
		if selftest_arg.begins_with("--dashboard-selftest="):
			add_child(preload("res://dashboard_selftest.gd").new(self, dashboard, selftest_arg.trim_prefix("--dashboard-selftest=")))


func wheel_command_speeds(normalized: PackedFloat32Array) -> PackedFloat32Array:
	var max_rad_s := robot_speed / wheel_radius
	var out := PackedFloat32Array([0, 0, 0, 0])
	for i in range(4):
		out[i] = clampf(normalized[i], -1.0, 1.0) * max_rad_s
	return out


func drive_robot(delta: float) -> void:
	# Physical key codes use QWERTY positions: W/A/Q correspond to Z/Q/A on AZERTY.
	var turn := float(Input.is_physical_key_pressed(KEY_LEFT) or Input.is_physical_key_pressed(KEY_Q)) - float(Input.is_physical_key_pressed(KEY_RIGHT) or Input.is_physical_key_pressed(KEY_E))
	var forward := float(Input.is_physical_key_pressed(KEY_UP) or Input.is_physical_key_pressed(KEY_W)) - float(Input.is_physical_key_pressed(KEY_DOWN) or Input.is_physical_key_pressed(KEY_S))
	var right := float(Input.is_physical_key_pressed(KEY_D)) - float(Input.is_physical_key_pressed(KEY_A))
	if match_mode:
		var command_time := simulation_time if sensor_mode else Time.get_ticks_msec() / 1000.0
		var drive := remote_drive if command_time < remote_deadline else Vector3.ZERO
		right = drive.x
		forward = drive.y
		turn = drive.z
	var speeds := Mecanum.wheel_speeds(forward * robot_speed, right * robot_speed,
		turn * robot_turn_rate, wheel_radius, (wheel_half_track + wheel_half_wheelbase), robot_speed)
	if match_mode and remote_wheels.size() == 4 and (simulation_time if sensor_mode else Time.get_ticks_msec() / 1000.0) < remote_deadline:
		speeds = wheel_command_speeds(remote_wheels)
	var command := Mecanum.body_velocity(speeds, wheel_radius, (wheel_half_track + wheel_half_wheelbase))
	if sensor_mode:
		update_wheel_surfaces(robot, drivetrain)
		command = drivetrain.advance(speeds, delta, wheel_radius, wheel_half_track + wheel_half_wheelbase, is_instance_valid(gripper.held))
	move_robot_body(robot as CharacterBody3D, gripper, drivetrain, command, delta)
	for i in range(wheels.size()):
		var wheel_speed: float = drivetrain.actual[i] if sensor_mode else speeds[i]
		encoder_angles[i] += wheel_speed * delta
		wheels[i].rotation.x = fmod(wheels[i].rotation.x - wheel_speed * delta, TAU)


## The held stone is kinematic, so a shape query alone cannot transfer momentum
## to a free carton in its path. Apply a bounded impulse while retaining the
## collision guard; static, frozen, sideways and overhead bodies are not pushed.
func payload_contacts(actuator: Gripper, target: Transform3D) -> Array[Dictionary]:
	var query := PhysicsShapeQueryParameters3D.new()
	var shape := BoxShape3D.new()
	shape.size = actuator.STONE_SIZE - Vector3(0.004, 0.004, 0.004)
	query.shape = shape
	query.transform = target
	query.collision_mask = 3
	query.exclude = actuator.excluded_rids()
	return get_world_3d().direct_space_state.intersect_shape(query, 32)


func has_fixed_contact(contacts: Array[Dictionary]) -> bool:
	for contact in contacts:
		var body := contact.collider as RigidBody3D
		if body == null or body.freeze:
			return true
	return false


func is_supported_carton(payload: RigidBody3D, other: RigidBody3D) -> bool:
	if not is_instance_valid(payload) or not is_instance_valid(other):
		return false
	var local := payload.to_local(other.global_position)
	return local.y > 0.05 and local.y < 0.14 and absf(local.x) < 0.32 and absf(local.z) < 0.11


## Approximate the inertial load of a stack when its bottom is pushed: every
## carton whose centre rests over an already counted one. Layers shift on the
## first contact, and ignoring a shifted load leaves an impulse too small to
## overcome its friction. This only scales a bounded impulse; it never freezes
## or attaches the boxes.
func supported_contact_mass(stone: RigidBody3D) -> float:
	var total := stone.mass
	var supports: Array[RigidBody3D] = [stone]
	var index := 0
	while index < supports.size():
		var base := supports[index]
		index += 1
		for other in stones:
			if not is_instance_valid(other) or other.freeze or other.collision_layer == 0 or supports.has(other):
				continue
			var local := base.to_local(other.global_position)
			if absf(local.y - Gripper.STONE_SIZE.y) < 0.015 and absf(local.x) < Gripper.STONE_SIZE.x / 2.0 \
					and absf(local.z) < Gripper.STONE_SIZE.z / 2.0:
				total += other.mass
				supports.append(other)
	return total


## Inelastic normal impulse using reduced mass, bounded by the provisional traction.
## The robot remains kinematic: this approximates the transfer, not full recoil.
func contact_impulse(robot_mass: float, load_mass: float, deficit: float, delta: float, count: int = 1) -> float:
	if robot_mass <= 0.0 or load_mass <= 0.0 or delta <= 0.0 or count <= 0:
		return 0.0
	var reduced_mass := robot_mass * load_mass / (robot_mass + load_mass)
	return minf(robot_push_force_n * delta / count, reduced_mass * maxf(0.0, deficit))


func push_payload_blockers(actuator: Gripper, target: Transform3D, motion: Vector3, delta: float, mass: float = -1.0) -> bool:
	if motion.length_squared() < 0.000000001 or not is_instance_valid(actuator.held):
		return false
	var direction := motion.normalized()
	var bodies: Array[RigidBody3D] = []
	for contact in payload_contacts(actuator, target):
		var other := contact.collider as RigidBody3D
		if other == null or other.freeze or bodies.has(other) or is_supported_carton(actuator.held, other):
			continue
		var offset := other.global_position - actuator.held.global_position
		if Vector3(offset.x, 0, offset.z).dot(direction) <= 0.02:
			continue
		bodies.append(other)
	var moving := false
	for other in bodies:
		var along := other.linear_velocity.dot(direction)
		moving = moving or along > maxf(0.001, 0.1 * motion.length() / delta)
		var deficit := maxf(0.0, motion.length() / delta - along)
		var impulse := contact_impulse(robot_mass_kg if mass <= 0.0 else mass, supported_contact_mass(other), deficit, delta, bodies.size())
		other.apply_central_impulse(direction * impulse)
	return moving


## The collision query stops rotation but does not itself push dynamic bodies.
## Transfer a bounded tangential impulse and keep the query as the guard.
func push_rotation_blockers(contacts: Array[Dictionary], pivot: Vector3, turn_rate: float, delta: float, payload: RigidBody3D = null, mass: float = -1.0) -> bool:
	var bodies: Array[RigidBody3D] = []
	for contact in contacts:
		var other := contact.collider as RigidBody3D
		if other == null or other.freeze or bodies.has(other):
			continue
		# An upper carton already resting on the payload is a load, not a
		# separate obstacle to which we may add an artificial push.
		if is_supported_carton(payload, other):
			continue
		bodies.append(other)
	var moving := false
	for other in bodies:
		var lever := other.global_position - pivot
		lever.y = 0.0
		if lever.length_squared() < 0.000001:
			continue
		var tangent := Vector3.UP.cross(lever).normalized() * signf(turn_rate)
		var target_speed := absf(turn_rate) * lever.length()
		var along := other.linear_velocity.dot(tangent)
		moving = moving or along > maxf(0.001, 0.1 * target_speed)
		var deficit := maxf(0.0, target_speed - along)
		var impulse := contact_impulse(robot_mass_kg if mass <= 0.0 else mass, supported_contact_mass(other), deficit, delta, bodies.size())
		other.apply_central_impulse(tangent * impulse)
	return moving


## The kinematic test and the node transform can be out of sync at high tick
## rates. Check candidate poses against fixed bodies before applying motion.
func robot_fixed_overlap_at(body: CharacterBody3D, actuator: Gripper, candidate: Transform3D) -> bool:
	var query := PhysicsShapeQueryParameters3D.new()
	query.collision_mask = body.collision_mask
	query.exclude = actuator.excluded_rids()
	for child in body.get_children():
		if child is CollisionShape3D and not child.disabled:
			query.shape = child.shape
			query.transform = candidate * child.transform
			if has_fixed_contact(get_world_3d().direct_space_state.intersect_shape(query, 32)):
				return true
	return false


func limit_static_axis(body: CharacterBody3D, actuator: Gripper, motion: Vector3) -> Vector3:
	# Preserve the existing recovery behavior if a scenario starts overlapped.
	if motion.length_squared() < 0.000000001 or robot_fixed_overlap_at(body, actuator, body.global_transform):
		return motion
	var candidate := body.global_transform
	candidate.origin += motion
	if not robot_fixed_overlap_at(body, actuator, candidate):
		return motion
	var low := 0.0
	var high := 1.0
	for _i in range(8):
		var mid := (low + high) / 2.0
		candidate = body.global_transform
		candidate.origin += motion * mid
		if robot_fixed_overlap_at(body, actuator, candidate):
			high = mid
		else:
			low = mid
	return motion * low


## If the diagonal is stopped by a fixed obstacle, preserve safe tangential
## motion instead of scaling both components to almost zero at every tick.
func limit_static_motion(body: CharacterBody3D, actuator: Gripper, motion: Vector3) -> Vector3:
	var best := limit_static_axis(body, actuator, motion)
	if best.length_squared() >= motion.length_squared() * 0.999999:
		return best
	for axis_motion in [Vector3(motion.x, 0.0, 0.0), Vector3(0.0, 0.0, motion.z)]:
		var candidate := limit_static_axis(body, actuator, axis_motion)
		if candidate.dot(motion) > best.dot(motion):
			best = candidate
	return best


func move_robot_body(body: CharacterBody3D, actuator: Gripper, model, command: Vector3, delta: float) -> void:
	var contact_mass := robot_mass_kg if body == robot else other_robot_mass_kg
	var start_position := body.global_position
	var rotation_blocked := false
	var rotation_blocker_moving := false
	if command.z != 0.0:
		var shape_query := PhysicsShapeQueryParameters3D.new()
		var candidate := body.global_transform.rotated_local(Vector3.UP, command.z * delta)
		# `exclude` returns a copy: appending to it silently did nothing, so the held stone (touching the jaws)
		# blocked every rotation.  Build the complete list first, then assign it.
		shape_query.exclude = actuator.excluded_rids()
		shape_query.collision_mask = body.collision_mask
		var rotation_clear := true
		for child in body.get_children():
			if child is CollisionShape3D and not child.disabled:
				shape_query.shape = child.shape
				shape_query.transform = candidate * child.transform
				var contacts := get_world_3d().direct_space_state.intersect_shape(shape_query, 32)
				if not contacts.is_empty():
					rotation_blocker_moving = push_rotation_blockers(contacts, body.global_position, command.z, delta, null, contact_mass) and not has_fixed_contact(contacts)
					rotation_clear = false
					break
		if rotation_clear and actuator.held and not actuator.payload_clear(candidate * actuator.held_relative):
			var contacts := payload_contacts(actuator, candidate * actuator.held_relative)
			rotation_blocker_moving = push_rotation_blockers(contacts, body.global_position, command.z, delta, actuator.held, contact_mass) and not has_fixed_contact(contacts)
			rotation_clear = false
		if rotation_clear:
			body.global_transform = candidate
		else:
			rotation_blocked = true
	var motion := (body.global_basis.x * command.x - body.global_basis.z * command.y) * delta
	var intended_motion := motion
	motion = limit_static_motion(body, actuator, motion)
	var payload_blocked := false
	var payload_moving := false
	if actuator.held and motion.length_squared() > 0.000000001:
		var payload_target := body.global_transform * actuator.held_relative
		payload_target.origin += motion
		if not actuator.payload_clear(payload_target):
			payload_blocked = true
			payload_moving = push_payload_blockers(actuator, payload_target, motion, delta, contact_mass) and not has_fixed_contact(payload_contacts(actuator, payload_target))
			motion = Vector3.ZERO
			actuator.status = "déplacement bloqué"
	var collision := body.move_and_collide(motion, true)
	if collision:
		if evaluation_enabled or trace_file != null:
			var owner := "yellow" if body == robot else "blue"
			var kind := "stone" if collision.get_collider() is RigidBody3D else "other"
			evaluation_collision_ticks[owner][kind] += 1
		var travel := collision.get_travel()
		travel.y = 0.0
		body.position += travel.limit_length(motion.length())
		var stone := collision.get_collider() as RigidBody3D
		if stone:
			var push := -collision.get_normal()
			push.y = 0.0
			if push.length_squared() > 0.01:
				push = push.normalized()
				var speed_deficit := maxf(0.0, maxf(0.0, motion.dot(push) / delta) - stone.linear_velocity.dot(push))
				var impulse := contact_impulse(contact_mass, supported_contact_mass(stone), speed_deficit, delta)
				stone.apply_central_impulse(push * impulse)
		var normal := collision.get_normal()
		normal.y = 0.0
		if normal.length_squared() > 0.01:
			var slide := collision.get_remainder().slide(normal.normalized())
			slide.y = 0.0
			slide = slide.limit_length(maxf(0.0, motion.length() - travel.length()))
			var slide_collision := body.move_and_collide(slide, true)
			body.position += slide if slide_collision == null else slide_collision.get_travel().limit_length(slide.length())
	else:
		body.position += motion
	body.position.y = 0.0
	if sensor_mode:
		var intended_distance := intended_motion.length()
		var progress := (body.global_position - start_position).dot(intended_motion) / (intended_distance * intended_distance) if intended_distance > 0.000001 else 1.0
		var obstruction := (intended_distance > 0.000001 and progress < float(model.config.get("collision_blocked_fraction", 0.5)) and not (payload_blocked and payload_moving)) or (rotation_blocked and not rotation_blocker_moving and intended_distance <= 0.000001)
		model.resolve_obstruction(obstruction, delta)
		if model.has_method("observe_body_velocity") and delta > 0.0:
			# Le modèle d'efforts garde sa propre vitesse : on lui rend celle que les collisions ont laissée.
			var achieved := (body.global_position - start_position) / delta
			model.observe_body_velocity(Vector3(achieved.dot(body.global_basis.x), -achieved.dot(body.global_basis.z), 0.0 if rotation_blocked else command.z))

func get_match_time() -> float:
	return simulation_time


func set_stream_time(next_time: float, sample_only := false) -> void:
	var previous_time := simulation_time
	var previous_distance := wheel_distance
	if next_time == 0.0 and not sample_only:
		simulation_time = 0.0
		wheel_distance = 0.0
	var delta := next_time - simulation_time
	simulation_time = next_time
	update_robot(delta)
	update_vibrations()
	update_venue(next_time)
	update_other_robot(next_time)
	if not sample_only:
		update_lidar(next_time)
	if sample_only:
		simulation_time = previous_time
		wheel_distance = previous_distance


func build_venue() -> void:
	var dark := material(Color("#292f3a"))
	var metal := material(Color("#69717b"))
	var jackets := [material(Color("#bd4d3e")), material(Color("#32738a")), material(Color("#b19a4a"))]
	# Truss and luminaires are above the play area.
	box(self, Vector3(4.5, 0.08, 0.08), Vector3(0, 2.8, -1.6), metal)
	for x in [-2.15, 2.15]:
		var pillar := box(self, Vector3(0.08, 3.6, 0.08), Vector3(x, 1.0, -1.6), metal)
		lidar_obstacle(pillar, Vector3(0.08, 3.6, 0.08))
	for x in [-1.25, 0.0, 1.25]:
		box(self, Vector3(0.20, 0.14, 0.18), Vector3(x, 2.7, -1.6), dark)
		var spotlight := SpotLight3D.new()
		spotlight.position = Vector3(x, 2.62, -1.6)
		add_child(spotlight)
		spotlight.look_at(Vector3(x * 0.35, 0, 0))
		spotlight.spot_range = 5.0
		spotlight.spot_angle = 35.0
		spotlight.light_energy = 0.55
		spotlight.shadow_enabled = true
		venue_lights.append(spotlight)
	# Broadcast camera on a tripod at the public side.
	var camera_tripod := box(self, Vector3(0.08, 1.5, 0.08), Vector3(2.15, -0.02, 1.55), dark)
	lidar_obstacle(camera_tripod, Vector3(0.08, 1.5, 0.08))
	box(self, Vector3(0.25, 0.16, 0.36), Vector3(2.15, 0.77, 1.55), dark)
	for i in range(3):
		var person := Node3D.new()
		add_child(person)
		var torso := box(person, Vector3(0.30, 0.65, 0.18), Vector3(0, 1.0, 0), jackets[i])
		torso.set_meta("person_index", i)
		lidar_obstacle(torso, Vector3(0.30, 0.65, 0.18))
		box(person, Vector3(0.20, 0.22, 0.20), Vector3(0, 1.44, 0), material(Color("#caa98c")))
		for x in [-0.08, 0.08]:
			box(person, Vector3(0.11, 0.60, 0.12), Vector3(x, 0.38, 0), dark)
		people.append(person)


func update_venue(time: float) -> void:
	if not venue_enabled:
		return
	for i in range(people.size()):
		people[i].transform = scripted_person_pose(i, time)
	for i in range(venue_lights.size()):
		venue_lights[i].light_energy = 0.50 + 0.16 * sin(time * 0.7 + i * 1.7)


func scripted_person_pose(index: int, time: float) -> Transform3D:
	return Transform3D(Basis.IDENTITY, Vector3(1.9 * sin(time * 0.22 + index * 2.1), -0.80, 2.15 + index * 0.28))


func update_robot(delta: float) -> void:
	# La trajectoire reste dans le couloir libre entre les deux carrières centrales.
	var phase := TAU * fmod(simulation_time, LOOP_DURATION) / LOOP_DURATION
	var tangent := Vector3(1.23 * sin(phase), 0, 0.185 * cos(phase))
	robot.position = Vector3(-1.23 * cos(phase), 0, 0.185 * sin(phase))
	robot.rotation.y = atan2(-tangent.x, -tangent.z)
	wheel_distance += tangent.length() * TAU / LOOP_DURATION * delta
	for wheel in wheels:
		wheel.rotation.x = -fmod(wheel_distance / wheel_radius, TAU)


func acquire_other_lidar(time: float) -> void:
	# Independent progressive scan with the same configured model and its own RNG.
	if not other_lidar_enabled or time <= 0.0:
		return
	var count := other_rolling_count
	var completed := mini(count, floori((time - other_rolling_start) / other_rolling_period * count + 0.00001))
	var obstacles: Array[Node3D] = []
	for obstacle in lidar_obstacles:
		if is_instance_valid(obstacle) and not other_robot.is_ancestor_of(obstacle):
			obstacles.append(obstacle)
	var minimum := float(other_lidar_parameters.get("min_range_m", Lidar.MIN_RANGE))
	var maximum := float(other_lidar_parameters.get("max_range_m", Lidar.MAX_RANGE))
	var mount := configured_camera_vector(other_lidar_parameters, "mount_position_godot_m", Vector3(0, lidar_height, 0))
	var rotation := configured_camera_vector(other_lidar_parameters, "mount_rotation_godot_rad", Vector3.ZERO)
	while other_rolling_distances.size() < completed:
		var angle := TAU * float(other_rolling_distances.size()) / count
		var distance := sample_lidar_ray(other_robot.global_transform, obstacles, angle, mount, rotation, minimum, maximum, other_lidar_rng, other_lidar_parameters)
		other_rolling_distances.append(distance)
		other_rolling_times.append(time)
	if other_rolling_distances.size() >= count:
		var offsets: Array[float] = []
		var valid: Array[bool] = []
		var first_time: float = other_rolling_times[0]
		for i in range(count):
			offsets.append(other_rolling_times[i] - first_time)
			valid.append(other_rolling_distances[i] > 0.0)
		var scan := {"metadata": {"sensor_id": "lidar", "sequence": other_lidar_sequence, "acquisition_time_s": time, "frame_id": "lidar", "valid": true, "schema_version": 1, "session_id": sensor_session_id + "-blue", "acquisition_monotonic_us": sensor_ticks_usec()}, "scan_id": other_lidar_sequence, "start_time_s": first_time, "end_time_s": time, "distances_m": Array(other_rolling_distances), "angle_min_rad": 0.0, "angle_increment_rad": -TAU / count, "point_time_offsets_s": offsets, "min_range_m": minimum, "max_range_m": maximum, "valid_points": valid, "intensity": null}
		other_pending_lidar.append({"due": time + float(other_lidar_parameters.get("latency_s", 0.0)), "scan": scan})
		other_lidar_sequence += 1
		other_rolling_start += other_rolling_period
		var variation := float(other_lidar_parameters.get("rotation_variation", 0.0))
		other_rolling_period = (1.0 / other_lidar_hz) / maxf(0.1, 1.0 + other_lidar_rng.randf_range(-variation, variation))
		other_rolling_count = maxi(1, roundi(float(other_lidar_parameters.get("measurement_hz", 4500.0)) * other_rolling_period))
		other_rolling_distances = PackedFloat32Array()
		other_rolling_times = []
	while not other_pending_lidar.is_empty() and other_pending_lidar[0].due <= time:
		var delivered: Dictionary = other_pending_lidar.pop_front().scan
		other_lidar_samples.append(delivered)
		observe("blue", "measurement", delivered)
		if tick_log != null:
			tick_log.sample("blue", delivered)
		if other_lidar_samples.size() > LIDAR_QUEUE_LIMIT: other_lidar_samples.pop_front()


func drive_other_robot(delta: float) -> void:
	# Experimental independent actuator endpoint. Commands expire in simulation time.
	var drive := other_drive if simulation_time < other_deadline else Vector3.ZERO
	var speeds := Mecanum.wheel_speeds(drive.y * robot_speed, drive.x * robot_speed,
		drive.z * robot_turn_rate, wheel_radius, wheel_half_track + wheel_half_wheelbase, robot_speed)
	if other_wheels.size() == 4 and simulation_time < other_deadline:
		speeds = wheel_command_speeds(other_wheels)
	var command := Mecanum.body_velocity(speeds, wheel_radius, wheel_half_track + wheel_half_wheelbase)
	if sensor_mode:
		update_wheel_surfaces(other_robot, other_drivetrain)
		command = other_drivetrain.advance(speeds, delta, wheel_radius, wheel_half_track + wheel_half_wheelbase, is_instance_valid(other_gripper.held))
	move_robot_body(other_robot as CharacterBody3D, other_gripper, other_drivetrain, command, delta)
	for i in range(4):
		other_encoder_angles[i] += (other_drivetrain.actual[i] if sensor_mode else speeds[i]) * delta


func update_other_robot(time: float) -> void:
	var target := scripted_other_pose(time)
	if not physics_mode:
		other_robot.transform = target
		return
	var body := other_robot as CharacterBody3D
	var query := PhysicsShapeQueryParameters3D.new()
	query.shape = (body.get_child(0) as CollisionShape3D).shape
	var orientation := body.global_transform
	orientation.basis = target.basis
	query.transform = orientation * (body.get_child(0) as CollisionShape3D).transform
	query.exclude = [body.get_rid()]
	query.collision_mask = body.collision_mask
	if get_world_3d().direct_space_state.intersect_shape(query, 1).is_empty():
		body.global_basis = target.basis
	var direction := target.origin - body.position
	direction.y = 0.0
	var motion := direction.limit_length(ROBOT_SPEED * get_physics_process_delta_time())
	var collision := body.move_and_collide(motion, true)
	if collision == null:
		body.position += motion
		return
	var travel := collision.get_travel()
	travel.y = 0.0
	body.position += travel.limit_length(motion.length())
	var stone := collision.get_collider() as RigidBody3D
	if stone and not stone.freeze:
		var push := -collision.get_normal()
		push.y = 0.0
		if push.length_squared() > 0.01:
			push = push.normalized()
			var deficit := maxf(0.0, maxf(0.0, motion.dot(push) / get_physics_process_delta_time()) - stone.linear_velocity.dot(push))
			stone.apply_central_impulse(push * contact_impulse(other_robot_mass_kg, supported_contact_mass(stone), deficit, get_physics_process_delta_time()))
	body.position.y = 0.0


func scripted_other_pose(time: float) -> Transform3D:
	var phase := TAU * fmod(time, LOOP_DURATION) / LOOP_DURATION
	var position := Vector3(1.10 * cos(phase), 0, -0.65 + 0.08 * sin(phase))
	var yaw := atan2(1.10 * sin(phase), -0.08 * cos(phase))
	return Transform3D(Basis(Vector3.UP, yaw), position)


func scripted_robot_pose(time: float) -> Transform3D:
	var phase := TAU * fmod(time, LOOP_DURATION) / LOOP_DURATION
	var tangent := Vector3(1.23 * sin(phase), 0, 0.185 * cos(phase))
	var position := Vector3(-1.23 * cos(phase), 0, 0.185 * sin(phase))
	return Transform3D(Basis(Vector3.UP, atan2(-tangent.x, -tangent.z)), position)


func update_vibrations() -> void:
	# Transitoires paramétrés pour visualiser l'effet d'un passage et d'un virage.
	# Les fréquences et amplitudes sont illustratives, en attendant des mesures.
	var fixed_elapsed := fposmod(simulation_time - 4.5, LOOP_DURATION / 2.0)
	var robot_elapsed := fposmod(simulation_time, LOOP_DURATION / 2.0)
	for index in range(1, cameras.size()):
		var elapsed := robot_elapsed if index == 3 else fixed_elapsed
		var strength := 0.018 if index == 3 else 0.006
		var amplitude := strength * exp(-elapsed * 5.0) if shake else 0.0
		cameras[index].rotation = Vector3(
			amplitude * sin(TAU * 12.0 * elapsed),
			0.0,
			0.45 * amplitude * sin(TAU * 9.0 * elapsed)
		)


# Experimental designs remain opt-in for both team instances.
func configured_gripper(team: String) -> Gripper:
	var args := OS.get_cmdline_user_args()
	if "--experimental-guided-gripper" in args or ("--experimental-guided-gripper=" + team) in args:
		return preload("res://hardware_lab/guided_gripper.gd").new()
	if "--experimental-stack-gripper" in args or ("--experimental-stack-gripper=" + team) in args:
		return preload("res://hardware_lab/stack_gripper.gd").new()
	return Gripper.new()
