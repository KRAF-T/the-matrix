extends CanvasLayer
## Live match dashboard: score/clock bar, one telemetry panel per team, shared central camera.
##
## Data policy
## * Every value comes from the same delivered sensor samples the match programs receive
##   (latency, noise, drops and degradation included), via Arena.telemetry_tap and the
##   CameraStream.frame_tap. Nothing is reconstructed for display.
## * Samples are kept by reference and never mutated. Camera thumbnails use the GPU texture of
##   the capture viewport (no image copy); full resolution is only sampled when zoomed.
## * The UI refreshes at REFRESH_HZ, independently of the sensor rates.
## * Privileged simulator values (actuator model) are labelled "DIAG SIMULATEUR".
##   The score is read from Arena.match_score; no competition rules are implemented here.

const REFRESH_HZ := 10.0
const TEAMS := ["yellow", "blue"]
const COLORS := {"yellow": Color("#eac750"), "blue": Color("#559cff")}
const BAR_BG := {"yellow": Color("#302b1d"), "blue": Color("#192d46")}
const WHEEL_LABELS := ["AV G", "AR G", "AV D", "AR D"]   # canonical order FL, RL, FR, RR
const WHEEL_ROWS := [0, 2, 1, 3]                           # display order AV G, AV D, AR G, AR D
const LIDAR_VIEW_RANGE_M := 4.0
const HISTORY := 24
const STALE_FACTOR := 3.0

var arena
var teams := {}
var central := {}
var central_state := "unavailable"
var central_stats := {"yellow": {}, "blue": {}}
var refresh_accumulator := 0.0
var wall_prev := 0.0
var sim_prev := 0.0
var speed_ratio := 1.0
var root: Control
var top_bar: PanelContainer
var panels := {}
var widgets: Array = []
var central_panel: PanelContainer
var central_rect: TextureRect
var central_label: Label
var zoom_layer: Control
var result_layer: Control
var result_labels := {}
var result_note: Label
var result_dismissed := false
var result_shown_frames := 0
var zoom_rect: TextureRect
var zoom_label: Label
var zoom_source := {}
var clock_label: Label
var state_label: Label
var score_labels := {}
var score_note: Label
var link_labels := {}
var program_labels := {}
var field_mode := false
var _stylebox_cache := {}
var capture_dir := ""
var capture_times: Array = [0.0, 5.0, 20.0, 40.0, 60.0, 90.0]


class TeamData extends RefCounted:
	var lidar: Dictionary = {}
	var lidar_times: Array = []
	var imu: Dictionary = {}
	var imu_times: Array = []
	var enc: Dictionary = {}
	var enc_times: Array = []
	var enc_history: Array = []
	var enc_rates := PackedFloat32Array([0, 0, 0, 0])
	var enc_valid := false
	var cameras: Dictionary = {}
	var camera_stats: Dictionary = {}


func _init(owner_arena) -> void:
	arena = owner_arena
	layer = 20
	for team in TEAMS:
		teams[team] = TeamData.new()


func _ready() -> void:
	process_mode = Node.PROCESS_MODE_ALWAYS
	root = Control.new()
	root.set_anchors_preset(Control.PRESET_FULL_RECT)
	root.mouse_filter = Control.MOUSE_FILTER_IGNORE
	add_child(root)
	_build_top_bar()
	for team in TEAMS:
		_build_panel(team)
	_build_central()
	_build_zoom()
	_build_result()
	get_tree().root.size_changed.connect(_layout)
	_layout()
	for argument in OS.get_cmdline_user_args():
		if argument.begins_with("--dashboard-capture="):
			capture_dir = argument.trim_prefix("--dashboard-capture=")
			DirAccess.make_dir_recursive_absolute(capture_dir)
		elif argument.begins_with("--dashboard-capture-every="):
			var every := maxf(1.0, float(argument.trim_prefix("--dashboard-capture-every=")))
			capture_times = []
			var stamp_s := 0.0
			while stamp_s <= 100.0:
				capture_times.append(stamp_s)
				stamp_s += every
	wall_prev = Time.get_ticks_msec() / 1000.0
	sim_prev = arena.simulation_time


# -- telemetry intake (references only) ---------------------------------------------------------

func on_measurement(owner_id: String, sample: Dictionary) -> void:
	if not teams.has(owner_id):
		return
	var data: TeamData = teams[owner_id]
	var time := float(sample.metadata.acquisition_time_s)
	if sample.has("distances_m"):
		data.lidar = sample
		_push(data.lidar_times, time)
	elif sample.has("angular_velocity_rad_s"):
		data.imu = sample
		_push(data.imu_times, time)
	elif sample.has("cumulative_ticks"):
		data.enc = sample
		_push(data.enc_times, time)
		_update_encoder_rates(data, sample, time)


## True when each team owns a private "central" camera (central_camera_owner = "per_team"): the central camera is
## then an ordinary camera of the team panel, with its own captured/delivered counters, not a shared one.
func per_team_central() -> bool:
	return arena.central_camera_owner == "per_team"


func _stats(container: Dictionary, camera_id: String) -> Dictionary:
	if not container.has(camera_id):
		container[camera_id] = {"captured": 0, "delivered": 0, "captured_seq": -1, "last_seq": -1, "last_time": 0.0, "times": []}
	return container[camera_id]


## A frame has been rendered by the simulator (the thumbnail shows the GPU texture of this capture).
func on_camera(owner_id: String, camera_id: String, descriptor: Dictionary, output: SubViewport) -> void:
	var entry := {"output": output, "size": output.size, "seq": descriptor.sequence,
		"time": float(descriptor.acquisition_time_s), "valid": bool(descriptor.valid), "id": camera_id}
	if camera_id == "central" and not per_team_central():
		var times: Array = central.get("times", [])
		_push(times, entry.time)
		entry.times = times
		central = entry
		for owner in TEAMS:       # one shared render, delivered separately to each program
			var shared := _stats(central_stats[owner], "central")
			shared.captured += 1
			shared.captured_seq = int(descriptor.sequence)
		return
	if not teams.has(owner_id):
		return
	var data: TeamData = teams[owner_id]
	var history: Array = data.cameras.get(camera_id, {}).get("times", [])
	_push(history, entry.time)
	entry.times = history
	data.cameras[camera_id] = entry
	var stats := _stats(data.camera_stats, camera_id)
	stats.captured += 1
	stats.captured_seq = int(descriptor.sequence)


## A packet carrying these frames has been completely written to the program's socket.
func on_delivery(owner_id: String, metas: Array) -> void:
	if not teams.has(owner_id):
		return
	for meta in metas:
		var stats: Dictionary
		if meta.id == "central" and not per_team_central():
			stats = _stats(central_stats[owner_id], "central")
		else:
			stats = _stats(teams[owner_id].camera_stats, str(meta.id))
		stats.delivered += 1
		stats.last_seq = int(meta.sequence)
		stats.last_time = float(meta.time)
		_push(stats.times, float(meta.time))


## Captured-versus-delivered summary for one camera and one program.
## state: "ok" | "lagging" (delivery behind the capture) | "stale" (nothing delivered recently) | "undelivered".
func delivery_summary(stats: Dictionary) -> Dictionary:
	if stats.is_empty() or int(stats.delivered) == 0:
		return {"state": "undelivered", "alert": "", "text": "livrée : aucune image reçue"}
	var hz := effective_hz(stats.times)
	var age := maxf(0.0, arena.simulation_time - float(stats.last_time))
	var lag := int(stats.captured_seq) - int(stats.last_seq)
	var lost := maxi(0, int(stats.captured) - int(stats.delivered))
	var summary_state := "ok"
	var alert := ""
	if age > maxf(1.0, STALE_FACTOR / maxf(hz, 0.5)):
		summary_state = "stale"
		alert = "NON LIVRÉE depuis %.1f s" % age
	elif lag > 3:
		summary_state = "lagging"
		alert = "en retard de %d images" % lag
	return {"state": summary_state, "alert": alert, "text": "livrée %.0f Hz #%d · perdues %d" % [hz, int(stats.last_seq), lost]}


func _push(history: Array, time: float) -> void:
	history.append(time)
	if history.size() > HISTORY:
		history.pop_front()


func _update_encoder_rates(data: TeamData, sample: Dictionary, time: float) -> void:
	var ticks: Array = sample.cumulative_ticks
	var ids: Array = sample.wheel_ids
	var ordered := [0, 0, 0, 0]
	for i in range(ids.size()):
		var canonical: int = arena.CANONICAL_WHEELS.find(ids[i])
		if canonical >= 0:
			ordered[canonical] = ticks[i]
	data.enc_history.append([time, ordered])
	while data.enc_history.size() > 2 and time - float(data.enc_history[1][0]) >= 0.1:
		data.enc_history.pop_front()
	var oldest: Array = data.enc_history[0]
	var dt := time - float(oldest[0])
	if dt >= 0.04:
		var tpr := float(sample.ticks_per_revolution)
		for i in range(4):
			data.enc_rates[i] = (float(ordered[i]) - float(oldest[1][i])) / tpr * TAU / dt
		data.enc_valid = true


func effective_hz(times: Array) -> float:
	if times.size() < 2:
		return 0.0
	var span := float(times[-1]) - float(times[0])
	return float(times.size() - 1) / span if span > 0.0 else 0.0


# -- build -------------------------------------------------------------------------------------

func _style(color: Color, radius := 5, margin := 6) -> StyleBoxFlat:
	var key := str(color) + str(radius) + str(margin)
	if _stylebox_cache.has(key):
		return _stylebox_cache[key]
	var style := StyleBoxFlat.new()
	style.bg_color = color
	style.set_corner_radius_all(radius)
	style.set_content_margin_all(margin)
	_stylebox_cache[key] = style
	return style


func _label(text: String, size := 12, color := Color("#cbd5e1")) -> Label:
	var label := Label.new()
	label.text = text
	label.add_theme_font_size_override("font_size", size)
	label.add_theme_color_override("font_color", color)
	return label


func _build_top_bar() -> void:
	top_bar = PanelContainer.new()
	top_bar.add_theme_stylebox_override("panel", _style(Color("#14171d"), 8, 6))
	root.add_child(top_bar)
	var row := HBoxContainer.new()
	row.add_theme_constant_override("separation", 8)
	top_bar.add_child(row)
	for team in TEAMS:
		var box := PanelContainer.new()
		box.add_theme_stylebox_override("panel", _style(BAR_BG[team], 5, 6))
		box.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		var inner := HBoxContainer.new()
		box.add_child(inner)
		var title := VBoxContainer.new()
		title.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		var name_label := _label("ÉQUIPE JAUNE" if team == "yellow" else "ÉQUIPE BLEUE", 11, COLORS[team])
		var link := _label("● programme déconnecté", 10, Color("#9ca3af"))
		link_labels[team] = link
		var program := _label("", 9, Color("#9ca3af"))
		program.visible = false
		program_labels[team] = program
		title.add_child(name_label)
		title.add_child(link)
		title.add_child(program)
		var score := _label("—", 28, COLORS[team])
		score_labels[team] = score
		if team == "yellow":
			inner.add_child(title)
			inner.add_child(score)
		else:
			name_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
			link.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
			program.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
			inner.add_child(score)
			inner.add_child(title)
		if team == "blue":
			row.add_child(_center_block())
		row.add_child(box)


func _center_block() -> Control:
	var block := VBoxContainer.new()
	block.custom_minimum_size = Vector2(190, 0)
	clock_label = _label("01:40", 24, Color.WHITE)
	clock_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	state_label = _label("ATTENTE", 9, Color("#9ca3af"))
	state_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	score_note = _label("", 9, Color("#e0a44a"))
	score_note.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	block.add_child(clock_label)
	block.add_child(state_label)
	block.add_child(score_note)
	return block


func _build_panel(team: String) -> void:
	var panel := PanelContainer.new()
	panel.add_theme_stylebox_override("panel", _style(Color("#20242c"), 5, 4))
	root.add_child(panel)
	panels[team] = panel
	var scroll := ScrollContainer.new()
	scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	panel.add_child(scroll)
	var column := VBoxContainer.new()
	column.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	column.add_theme_constant_override("separation", 4)
	scroll.add_child(column)
	var lidar := LidarWidget.new(self, team)
	var motors := MotorsWidget.new(self, team)
	var imu := ImuWidget.new(self, team)
	var cameras := CamerasWidget.new(self, team)
	var camera_title := "CAMÉRAS · %d · ÉQUIPE %s" % [3 + arena.enabled_support_ids(team == "blue").size(), "JAUNE" if team == "yellow" else "BLEUE"] if per_team_central() else "CAMÉRAS"
	for item in [["LIDAR", lidar, "lidar"], ["MOTEURS · PRÉHENSEUR", motors, "motors"], ["IMU · ODOMÉTRIE", imu, "imu"], [camera_title, cameras, "cameras"]]:
		item[1].kind = item[2]
		column.add_child(_section(item[0], item[1], team))
		widgets.append(item[1])


func _section(title: String, body: Control, team: String) -> Control:
	var box := VBoxContainer.new()
	var header := Button.new()
	header.toggle_mode = true
	header.button_pressed = true
	header.alignment = HORIZONTAL_ALIGNMENT_LEFT
	header.flat = true
	header.add_theme_font_size_override("font_size", 11)
	header.add_theme_color_override("font_color", COLORS[team])
	header.text = "▾ " + title
	header.toggled.connect(func(pressed: bool):
		body.visible = pressed
		header.text = ("▾ " if pressed else "▸ ") + title)
	box.add_child(header)
	box.add_child(body)
	return box


func _build_central() -> void:
	central_panel = PanelContainer.new()
	central_panel.add_theme_stylebox_override("panel", _style(Color("#2b3038"), 4, 3))
	root.add_child(central_panel)
	var column := VBoxContainer.new()
	central_panel.add_child(column)
	central_rect = TextureRect.new()
	central_rect.expand_mode = TextureRect.EXPAND_IGNORE_SIZE
	central_rect.stretch_mode = TextureRect.STRETCH_KEEP_ASPECT_CENTERED
	central_rect.custom_minimum_size = Vector2(240, 135)
	central_rect.mouse_filter = Control.MOUSE_FILTER_STOP
	central_rect.gui_input.connect(func(event): _thumbnail_input(event, "central", ""))
	column.add_child(central_rect)
	central_label = _label("Caméra centrale (partagée)", 8, Color("#eeeeee"))
	central_label.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	column.add_child(central_label)


func _build_zoom() -> void:
	zoom_layer = Control.new()
	zoom_layer.set_anchors_preset(Control.PRESET_FULL_RECT)
	zoom_layer.visible = false
	zoom_layer.mouse_filter = Control.MOUSE_FILTER_STOP
	root.add_child(zoom_layer)
	var dim := ColorRect.new()
	dim.color = Color(0, 0, 0, 0.85)
	dim.set_anchors_preset(Control.PRESET_FULL_RECT)
	dim.mouse_filter = Control.MOUSE_FILTER_IGNORE
	zoom_layer.add_child(dim)
	zoom_rect = TextureRect.new()
	zoom_rect.expand_mode = TextureRect.EXPAND_IGNORE_SIZE
	zoom_rect.stretch_mode = TextureRect.STRETCH_KEEP_ASPECT_CENTERED
	zoom_rect.texture_filter = CanvasItem.TEXTURE_FILTER_LINEAR_WITH_MIPMAPS
	zoom_rect.set_anchors_preset(Control.PRESET_FULL_RECT)
	zoom_rect.offset_top = 36
	zoom_rect.mouse_filter = Control.MOUSE_FILTER_IGNORE
	zoom_layer.add_child(zoom_rect)
	zoom_label = _label("", 14, Color.WHITE)
	zoom_label.position = Vector2(12, 8)
	zoom_layer.add_child(zoom_label)
	zoom_layer.gui_input.connect(func(event):
		if event is InputEventMouseButton and event.pressed:
			close_zoom())


func _thumbnail_input(event: InputEvent, camera_id: String, team: String) -> void:
	if event is InputEventMouseButton and event.pressed and event.button_index == MOUSE_BUTTON_LEFT:
		open_zoom(camera_id, team)


func open_zoom(camera_id: String, team: String) -> void:
	zoom_source = {"id": camera_id, "team": team}
	zoom_layer.visible = true
	_refresh_zoom()


func close_zoom() -> void:
	zoom_layer.visible = false
	zoom_source = {}
	zoom_rect.texture = null


func _refresh_zoom() -> void:
	if zoom_source.is_empty():
		return
	var entry: Dictionary = central if zoom_source.id == "central" and zoom_source.team == "" else teams[zoom_source.team].cameras.get(zoom_source.id, {})
	if entry.is_empty():
		zoom_label.text = "Aucune image reçue (clic pour fermer)"
		return
	zoom_rect.texture = entry.output.get_texture()
	zoom_label.text = "%s · %s · source %dx%d · %.1f Hz · âge %.2f s   (clic ou Échap pour fermer)" % [
		zoom_source.team if zoom_source.team != "" else "partagée", entry.id, entry.size.x, entry.size.y,
		effective_hz(entry.times), maxf(0.0, arena.simulation_time - entry.time)]

# -- end-of-match screen --------------------------------------------------------------------------

## Shown once the supervisor has scored the finished match (Arena.match_score). The simulator itself keeps
## running so the window stays open; Enter quits, Esc or a click hides the screen, F3 brings it back.
func _build_result() -> void:
	result_layer = Control.new()
	result_layer.set_anchors_preset(Control.PRESET_FULL_RECT)
	result_layer.visible = false
	result_layer.mouse_filter = Control.MOUSE_FILTER_STOP
	root.add_child(result_layer)
	var dim := ColorRect.new()
	dim.color = Color(0, 0, 0, 0.78)
	dim.set_anchors_preset(Control.PRESET_FULL_RECT)
	dim.mouse_filter = Control.MOUSE_FILTER_IGNORE
	result_layer.add_child(dim)
	var center := CenterContainer.new()
	center.set_anchors_preset(Control.PRESET_FULL_RECT)
	center.mouse_filter = Control.MOUSE_FILTER_IGNORE
	result_layer.add_child(center)
	var column := VBoxContainer.new()
	column.add_theme_constant_override("separation", 10)
	center.add_child(column)
	var title := _label("MATCH TERMINÉ", 30, Color.WHITE)
	title.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	column.add_child(title)
	var row := HBoxContainer.new()
	row.add_theme_constant_override("separation", 60)
	row.alignment = BoxContainer.ALIGNMENT_CENTER
	column.add_child(row)
	for team in TEAMS:
		var box := VBoxContainer.new()
		box.custom_minimum_size = Vector2(300, 0)
		row.add_child(box)
		var name := _label("ÉQUIPE JAUNE" if team == "yellow" else "ÉQUIPE BLEUE", 16, COLORS[team])
		name.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
		box.add_child(name)
		var score := _label("—", 72, COLORS[team])
		score.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
		box.add_child(score)
		var detail := _label("", 13)
		detail.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
		box.add_child(detail)
		result_labels[team] = {"score": score, "detail": detail}
	result_note = _label("", 12, Color("#e0a44a"))
	result_note.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	result_note.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	result_note.custom_minimum_size = Vector2(700, 0)
	column.add_child(result_note)
	var hint := _label("Entrée : quitter · Échap ou clic : masquer · F3 : réafficher", 12, Color("#9ca3af"))
	hint.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	column.add_child(hint)
	result_layer.gui_input.connect(func(event):
		if event is InputEventMouseButton and event.pressed:
			result_dismissed = true
			result_layer.visible = false)


func _detail_text(detail: Dictionary) -> String:
	if detail.is_empty():
		return ""
	return "%d pierre(s) en zone · %d mur(s) · arrivée %d pt" % [int(detail.get("stones_in_zones", 0)), int(detail.get("walls", 0)), int(detail.get("arrival", 0))]


func _refresh_result() -> void:
	var scored: bool = arena.match_ended and not arena.match_score.is_empty()
	result_layer.visible = scored and not result_dismissed
	if not scored:
		return
	if result_layer.visible and not capture_dir.is_empty():
		# Validation aid: with --dashboard-capture the end screen is saved too, once it has been drawn.
		result_shown_frames += 1
		if result_shown_frames in [3, 15, 40]:
			RenderingServer.force_draw()   # an occluded window is not redrawn by itself once the cameras stop rendering
			get_viewport().get_texture().get_image().save_png("%s/dashboard_result_%d.png" % [capture_dir, result_shown_frames])
			print("DASHBOARD_RESULT_CAPTURE frame=%d state=%s sim=%.2f" % [result_shown_frames, match_state(), arena.simulation_time])
	for team in TEAMS:
		result_labels[team].score.text = str(arena.match_score.get(team, "—"))
		result_labels[team].detail.text = _detail_text(arena.match_score_detail.get(team, {}))
	result_note.text = "SCORE PARTIEL, calculé par le superviseur d'après l'état final de la table : graal, PAMI, bombardement et constructions verticales ne sont pas modélisés et comptent 0. Ce n'est pas un score officiel." if bool(arena.match_score.get("partial", true)) else ""


# -- layout, keys, refresh ---------------------------------------------------------------------

func _layout() -> void:
	if root == null:
		return
	var window := get_tree().root.get_visible_rect().size
	var compact := window.x < 1000.0
	var panel_width := clampf(window.x * (0.2 if not compact else 0.26), 160.0, 280.0)
	var bar_height := 62.0
	top_bar.position = Vector2(10, 8)
	top_bar.size = Vector2(window.x - 20, bar_height)
	for team in TEAMS:
		var panel: PanelContainer = panels[team]
		panel.size = Vector2(panel_width, window.y - bar_height - 26)
		panel.position = Vector2(10 if team == "yellow" else window.x - panel_width - 10, bar_height + 16)
	var central_width := 250.0 if not compact else 200.0
	central_panel.visible = not per_team_central() and not field_mode
	central_panel.size = Vector2(central_width, 200)
	central_panel.position = Vector2((window.x - central_width) / 2.0, window.y - 210)


func _unhandled_key_input(event: InputEvent) -> void:
	var key := event as InputEventKey
	if key == null or not key.pressed or key.echo:
		return
	match key.physical_keycode:
		KEY_F1:
			root.visible = not root.visible
		KEY_F2:
			field_mode = not field_mode
			for team in TEAMS:
				panels[team].visible = not field_mode
			top_bar.visible = not field_mode
			central_panel.visible = not field_mode and not per_team_central()
		KEY_ESCAPE:
			if result_layer.visible:
				result_dismissed = true
				result_layer.visible = false
			else:
				close_zoom()
		KEY_F3:
			result_dismissed = not result_dismissed
			_refresh_result()
		KEY_ENTER, KEY_KP_ENTER:
			if arena.match_ended and not arena.match_score.is_empty():
				get_tree().quit()


var frames := 0


func _capture_if_due() -> void:
	frames += 1
	if frames < 60:
		return
	if capture_dir.is_empty() or capture_times.is_empty() or arena.simulation_time < float(capture_times[0]):
		return
	var stamp: float = capture_times.pop_front()
	get_viewport().get_texture().get_image().save_png("%s/dashboard_%03d.png" % [capture_dir, int(stamp)])


func _process(delta: float) -> void:
	_capture_if_due()
	refresh_accumulator += delta
	if refresh_accumulator < 1.0 / REFRESH_HZ:
		return
	refresh_accumulator = 0.0
	_refresh_speed()
	if not root.visible:
		return
	_refresh_bar()
	for widget in widgets:
		if widget.is_visible_in_tree():
			widget.refresh()
	if not per_team_central():
		_refresh_central()
	_refresh_zoom()
	_refresh_result()


func _refresh_speed() -> void:
	var wall := Time.get_ticks_msec() / 1000.0
	if wall - wall_prev >= 0.5:
		speed_ratio = (arena.simulation_time - sim_prev) / (wall - wall_prev)
		wall_prev = wall
		sim_prev = arena.simulation_time


func match_state() -> String:
	if arena.match_ended:
		return "TERMINÉ"
	if arena.paused or get_tree().paused:
		return "PAUSE"
	if arena.match_started:
		return "EN COURS"
	if arena.controller_ready[0] or arena.controller_ready[1]:
		return "PRÊT"
	return "ATTENTE"


## One line from the program's self-description: "name · language · v version · par author", unknown parts left out.
static func program_text(info: Dictionary) -> String:
	var parts: Array[String] = []
	for field in ["name", "language"]:
		if not str(info.get(field, "")).is_empty():
			parts.append(str(info[field]))
	if not str(info.get("version", "")).is_empty():
		parts.append("v" + str(info.version))
	if not str(info.get("author", "")).is_empty():
		parts.append("par " + str(info.author))
	return " · ".join(parts)


func _bridge_connected(bridge) -> bool:
	return bridge != null and bridge.client != null and bridge.client.get_status() == StreamPeerTCP.STATUS_CONNECTED


func _refresh_bar() -> void:
	var elapsed: float = minf(arena.simulation_time, 100.0)
	var remaining := maxf(0.0, 100.0 - elapsed)
	clock_label.text = "%02d:%02d" % [int(remaining) / 60, int(remaining) % 60]
	state_label.text = "%s · écoulé %.1f s · ×%.2f" % [match_state(), elapsed, speed_ratio]
	var bridges := {"yellow": arena.match_bridge, "blue": arena.other_bridge}
	var links := {"yellow": _bridge_connected(arena.match_bridge), "blue": _bridge_connected(arena.other_bridge)}
	var scored: bool = not arena.match_score.is_empty()
	for team in TEAMS:
		var connected: bool = links[team]
		link_labels[team].text = "● programme connecté" if connected else "● programme déconnecté"
		link_labels[team].add_theme_color_override("font_color", Color("#7ddc8a") if connected else Color("#9ca3af"))
		var program: String = program_text(bridges[team].program_info) if connected else ""
		program_labels[team].text = program
		program_labels[team].visible = not program.is_empty()
		score_labels[team].text = str(arena.match_score.get(team, "—")) if scored else "—"
	if not scored:
		score_note.text = "SCORE NON ÉVALUÉ"
	else:
		score_note.text = "SCORE PARTIEL" if bool(arena.match_score.get("partial", true)) else ""


func _refresh_central() -> void:
	central_state = "unavailable"
	if central.is_empty():
		central_label.text = "Caméra centrale · indisponible"
		central_label.add_theme_color_override("font_color", Color("#e0a44a"))
		return
	central_rect.texture = central.output.get_texture()
	var age: float = maxf(0.0, arena.simulation_time - central.time)
	var hz := effective_hz(central.times)
	var captured_stale := age > maxf(1.0, STALE_FACTOR / maxf(hz, 0.5))
	central_state = "stale" if captured_stale else "ok"
	var lines := "centrale partagée %dx%d · capturée %.0f Hz #%d%s" % [central.size.x, central.size.y, hz, int(central.seq), " · PÉRIMÉE" if captured_stale else ""]
	for owner in TEAMS:
		var summary := delivery_summary(central_stats[owner].get("central", {}))
		lines += "\n%s : %s%s" % ["jaune" if owner == "yellow" else "bleu", summary.text, " · " + str(summary.alert) if str(summary.alert) != "" else ""]
		if summary.state != "ok" and central_state == "ok":
			central_state = summary.state
	central_label.text = lines
	central_label.add_theme_color_override("font_color", Color("#eeeeee") if central_state == "ok" else Color("#e0a44a"))


# -- widgets -----------------------------------------------------------------------------------

class TelemetryWidget extends Control:
	## "ok" | "stale" | "unavailable" | "lagging" | "undelivered": exposed for tests and the validation report.
	var state := "unknown"
	var kind := ""
	var dash
	var team: String
	var data

	func _init(owner_dash, owner_team: String) -> void:
		dash = owner_dash
		team = owner_team
		data = dash.teams[team]
		mouse_filter = Control.MOUSE_FILTER_IGNORE

	func refresh() -> void:
		queue_redraw()

	func text(position: Vector2, value: String, font_size := 10, color := Color("#cbd5e1")) -> void:
		draw_string(ThemeDB.fallback_font, position, value, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size, color)

	func now() -> float:
		return dash.arena.simulation_time


class LidarWidget extends TelemetryWidget:
	func _init(owner_dash, owner_team: String) -> void:
		super(owner_dash, owner_team)
		custom_minimum_size = Vector2(0, 124)

	func _draw() -> void:
		var side := minf(size.x, size.y - 30.0)
		var center := Vector2(size.x / 2.0, 18.0 + side / 2.0)
		var radius := side * 0.46
		var color: Color = dash.COLORS[team]
		draw_rect(Rect2(0, 0, size.x, size.y), Color("#161a20"))
		var scan: Dictionary = data.lidar
		var hz: float = dash.effective_hz(data.lidar_times)
		if scan.is_empty():
			state = "unavailable"
			text(Vector2(6, 14), "LIDAR · INDISPONIBLE (aucun scan reçu)", 10, Color("#e0a44a"))
			return
		var age := maxf(0.0, now() - float(scan.end_time_s))
		var period := 1.0 / hz if hz > 0.0 else 0.2
		var stale := age > maxf(0.5, period * dash.STALE_FACTOR)
		state = "stale" if stale else "ok"
		text(Vector2(6, 11), "LIDAR · %.1f Hz · âge %.2f s%s" % [hz, age, "  PÉRIMÉ" if stale else ""], 10,
			Color("#e0a44a") if stale else Color("#cbd5e1"))
		for meters in range(1, int(dash.LIDAR_VIEW_RANGE_M) + 1):
			var r: float = radius * float(meters) / dash.LIDAR_VIEW_RANGE_M
			draw_arc(center, r, 0.0, TAU, 48, Color("#424954"), 0.8)
			if meters % 2 == 0:
				text(center + Vector2(r + 2, -2), "%dm" % meters, 8, Color("#6b7380"))
		draw_line(center + Vector2(-radius, 0), center + Vector2(radius, 0), Color("#424954"), 0.8)
		draw_line(center + Vector2(0, -radius), center + Vector2(0, radius), Color("#424954"), 0.8)
		text(center + Vector2(-radius + 2, -3), "Y", 8, Color("#8c95a3"))
		text(center + Vector2(4, -radius + 8), "X avant", 8, color)
		var distances: Array = scan.distances_m
		var valid: Array = scan.valid_points
		var count := distances.size()
		var angle_min := float(scan.angle_min_rad)
		var step := float(scan.angle_increment_rad)
		var mount_yaw: float = dash.arena.lidar_mount_yaw(team)
		var invalid := 0
		var nearest := INF
		var nearest_angle := 0.0
		var scale: float = radius / dash.LIDAR_VIEW_RANGE_M
		for i in range(count):
			var angle := angle_min + step * float(i) + mount_yaw      # robot frame: x forward, y left, CCW positive
			var direction := Vector2(-sin(angle), -cos(angle))        # screen: up = forward, right = robot right
			if not bool(valid[i]):
				invalid += 1
				draw_rect(Rect2(center + direction * (radius + 3.0) - Vector2(0.5, 0.5), Vector2(1.2, 1.2)), Color("#7a4040"))
				continue
			var d := float(distances[i])
			if d < nearest:
				nearest = d
				nearest_angle = angle
			if d > dash.LIDAR_VIEW_RANGE_M:
				continue
			draw_rect(Rect2(center + direction * d * scale - Vector2(0.8, 0.8), Vector2(1.7, 1.7)), color)
		draw_rect(Rect2(center - Vector2(6, 6), Vector2(12, 12)), color, true)
		draw_line(center, center + Vector2(0, -12), Color.WHITE, 1.5)
		var near_text := "—" if nearest == INF else "%.2f m @ %d°" % [nearest, int(round(rad_to_deg(nearest_angle)))]
		text(Vector2(6, size.y - 6), "valides %d/%d · invalides %d · proche %s" % [count - invalid, count, invalid, near_text], 9)


class MotorsWidget extends TelemetryWidget:
	func _init(owner_dash, owner_team: String) -> void:
		super(owner_dash, owner_team)
		custom_minimum_size = Vector2(0, 96)

	func _draw() -> void:
		var arena = dash.arena
		var color: Color = dash.COLORS[team]
		var drive = arena.drivetrain if team == "yellow" else arena.other_drivetrain
		var limit: float = arena.ROBOT_SPEED / arena.wheel_radius        # normalized command 1.0, rad/s
		var max_wheel := float(drive.config.get("max_wheel_rad_s", limit))
		var age := 1e9
		if not data.enc.is_empty():
			age = maxf(0.0, now() - float(data.enc.metadata.acquisition_time_s))
		var stale: bool = data.enc.is_empty() or age > 0.5
		state = ("unavailable" if data.enc.is_empty() else "stale") if stale else "ok"
		for row in range(4):
			var wheel: int = dash.WHEEL_ROWS[row]
			var y := 5.0 + row * 15.0
			text(Vector2(2, y + 8), dash.WHEEL_LABELS[wheel], 9, Color("#a9b0bc"))
			var bar := Rect2(34, y, maxf(30.0, size.x - 150.0), 9)
			var half := bar.size.x / 2.0
			draw_rect(bar, Color("#404650"))
			draw_line(Vector2(bar.position.x + half, y - 1), Vector2(bar.position.x + half, y + 10), Color("#7d8794"), 1.0)
			var command := float(drive.requested[wheel])
			var measured := float(data.enc_rates[wheel]) if data.enc_valid and not stale else 0.0
			var measured_x := bar.position.x + half + clampf(measured / limit, -1.0, 1.0) * half
			draw_rect(Rect2(minf(bar.position.x + half, measured_x), y, absf(measured_x - bar.position.x - half), 9),
				color if not stale else Color("#5b616b"))
			var command_x := bar.position.x + half + clampf(command / limit, -1.0, 1.0) * half
			draw_rect(Rect2(command_x - 1.0, y - 2.0, 2.0, 13.0), Color.WHITE)
			var wheel_state := "arrêt"
			if absf(command) >= limit * 0.99 or absf(float(drive.actual[wheel])) >= max_wheel * 0.99:
				wheel_state = "SAT"
			elif absf(measured) > 0.15 or absf(command) > 0.15:
				wheel_state = "actif"
			var arrow := "▲" if measured > 0.15 else ("▼" if measured < -0.15 else "•")
			var short: String = {"arrêt": "arr", "actif": "act", "SAT": "SAT"}[wheel_state]
			text(Vector2(bar.end.x + 4, y + 8), "%s%+.1f Δ%+.1f %s" % [arrow, measured, measured - command, short], 8,
				Color("#e0a44a") if wheel_state == "SAT" else (Color("#5b616b") if stale else Color("#cbd5e1")))
		var gripper = arena.gripper if team == "yellow" else arena.other_gripper
		if gripper != null:
			text(Vector2(2, size.y - 16), "pince : %s · %d mm" % [gripper.status, roundi(gripper.height * 1000.0)], 9)
		text(Vector2(2, size.y - 4), "barre = mesure encodeur (±%.1f rad/s) · trait = consigne%s" % [limit, " · PÉRIMÉ" if stale else ""], 7,
			Color("#e0a44a") if stale else Color("#6b7380"))


class ImuWidget extends TelemetryWidget:
	func _init(owner_dash, owner_team: String) -> void:
		super(owner_dash, owner_team)
		custom_minimum_size = Vector2(0, 112)

	func _draw() -> void:
		var arena = dash.arena
		var y := 10.0
		var imu: Dictionary = data.imu
		text(Vector2(2, y), "MESURE BRUTE · IMU", 9, Color("#8fb3ff"))
		y += 11.0
		if imu.is_empty():
			state = "unavailable"
			text(Vector2(2, y), "IMU indisponible (aucun échantillon)", 9, Color("#e0a44a"))
			y += 11.0
		else:
			var age := maxf(0.0, now() - float(imu.metadata.acquisition_time_s))
			var f: Array = imu.specific_force_m_s2
			var w: Array = imu.angular_velocity_rad_s
			text(Vector2(2, y), "a  x %+.2f  y %+.2f  z %+.2f m/s²" % [f[0], f[1], f[2]], 9)
			y += 11.0
			text(Vector2(2, y), "lacet ωz %+.1f °/s" % rad_to_deg(w[2]), 9)
			y += 11.0
			var stale := age > 0.5
			state = "stale" if stale else "ok"
			text(Vector2(2, y), "%.0f Hz · âge %.2f s %s" % [dash.effective_hz(data.imu_times), age, "PÉRIMÉ" if stale else "OK"], 9,
				Color("#e0a44a") if stale else Color("#a8d7ac"))
			y += 12.0
		text(Vector2(2, y), "ESTIMATION · encodeurs → châssis", 9, Color("#8fb3ff"))
		y += 11.0
		var estimated := Vector3.ZERO
		if data.enc_valid:
			estimated = arena.Mecanum.body_velocity(data.enc_rates, arena.wheel_radius, arena.wheel_half_track + arena.wheel_half_wheelbase)
			text(Vector2(2, y), "avant %+.2f  droite %+.2f m/s  ωz %+.1f °/s" % [estimated.y, estimated.x, rad_to_deg(-estimated.z)], 9)
		else:
			text(Vector2(2, y), "encodeurs indisponibles", 9, Color("#e0a44a"))
		y += 12.0
		text(Vector2(2, y), "DIAG SIMULATEUR (privilégié)", 9, Color("#e0a44a"))
		y += 11.0
		var drive = arena.drivetrain if team == "yellow" else arena.other_drivetrain
		if data.enc_valid:
			var gap := Vector2(drive.effective.x - estimated.x, drive.effective.y - estimated.y).length()
			text(Vector2(2, y), "écart modèle/encodeurs %.3f m/s" % gap, 9, Color("#e0a44a") if gap > 0.03 else Color("#cbd5e1"))
		y += 11.0
		text(Vector2(2, y), "l'IMU seule ne voit pas tout glissement en translation", 7, Color("#6b7380"))


class CamerasWidget extends TelemetryWidget:
	const THUMB := Vector2(88, 50)   # 3 rows per team at 1280 x 720 (was 96 x 54 with 2 rows)
	var rects := {}
	var infos := {}

	func _init(owner_dash, owner_team: String) -> void:
		super(owner_dash, owner_team)
		var column := VBoxContainer.new()
		column.set_anchors_preset(Control.PRESET_FULL_RECT)
		column.mouse_filter = Control.MOUSE_FILTER_IGNORE
		column.add_theme_constant_override("separation", 2)
		add_child(column)
		var camera_ids := ["robot", "lateral"]
		if dash.per_team_central():
			camera_ids.append("central")     # the team's own mast camera (blue: internal id central_blue)
		camera_ids.append_array(dash.arena.enabled_support_ids(team == "blue"))   # optional beacon-support cameras
		custom_minimum_size = Vector2(0, float(camera_ids.size()) * (THUMB.y + 2.0))
		for camera_id in camera_ids:
			var row := HBoxContainer.new()
			row.mouse_filter = Control.MOUSE_FILTER_IGNORE
			row.add_theme_constant_override("separation", 4)
			var rect := TextureRect.new()
			rect.expand_mode = TextureRect.EXPAND_IGNORE_SIZE
			rect.stretch_mode = TextureRect.STRETCH_KEEP_ASPECT_CENTERED
			rect.custom_minimum_size = THUMB
			rect.mouse_filter = Control.MOUSE_FILTER_STOP
			rect.gui_input.connect(func(event): dash._thumbnail_input(event, camera_id, team))
			var info := Label.new()
			info.add_theme_font_size_override("font_size", 8)
			info.size_flags_horizontal = Control.SIZE_EXPAND_FILL
			info.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
			row.add_child(rect)
			row.add_child(info)
			column.add_child(row)
			rects[camera_id] = rect
			infos[camera_id] = info

	func refresh() -> void:
		var worst := "ok"
		for camera_id in rects:
			var entry: Dictionary = data.cameras.get(camera_id, {})
			var title: String = {"robot": "embarquée", "lateral": "latérale", "central": "centrale (mât)", "support_a": "support A", "support_b": "support B"}[camera_id]
			if entry.is_empty():
				infos[camera_id].text = "%s\nindisponible\naucune image capturée" % title
				infos[camera_id].add_theme_color_override("font_color", Color("#e0a44a"))
				worst = "unavailable"
				continue
			rects[camera_id].texture = entry.output.get_texture()
			var age := maxf(0.0, now() - entry.time)
			var hz: float = dash.effective_hz(entry.times)
			var captured_stale := age > maxf(1.0, dash.STALE_FACTOR / maxf(hz, 0.5))
			var delivery: Dictionary = dash.delivery_summary(data.camera_stats.get(camera_id, {}))
			var camera_state: String = "stale" if captured_stale else str(delivery.state)
			infos[camera_id].text = "%s %dx%d\ncapturée %.0f Hz #%d%s%s\n%s%s" % [title, entry.size.x, entry.size.y, hz, int(entry.seq),
				" PÉRIMÉE" if captured_stale else "", "" if entry.valid else " INVALIDE", delivery.text,
				"\n" + str(delivery.alert) if str(delivery.alert) != "" else ""]
			infos[camera_id].add_theme_color_override("font_color", Color("#cbd5e1") if camera_state == "ok" else Color("#e0a44a"))
			if camera_state != "ok" and worst == "ok":
				worst = camera_state
		state = worst
