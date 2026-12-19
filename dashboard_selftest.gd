extends Node
## Dashboard self-test, enabled with `--dashboard-selftest=DIR` (graphical dual match with two programs).
##
## It drives the real dashboard during a live match: synthetic F1/F2/Esc key events (the same path as the
## keyboard), a click on a thumbnail, a section fold, and a *real* sensor freeze (the yellow robot's IMU,
## wheel encoders, LiDAR and cameras stop being produced while the simulation keeps running, the blue robot is
## the live control). It writes DIR/selftest.json with the state of every widget at each step and DIR/*.png.

var arena
var dash
var out_dir := ""
var steps: Array = []
var step_index := 0
var report := {"checks": [], "snapshots": {}}
var frames := 0
# The team's central camera is left running: robot and lateral must rejoin its frame packets after the freeze.
var frozen_ids := ["imu", "wheel_encoders", "lidar_delivery", "camera_robot", "camera_lateral"]


func _init(owner_arena, owner_dash, directory: String) -> void:
	arena = owner_arena
	dash = owner_dash
	out_dir = directory
	DirAccess.make_dir_recursive_absolute(out_dir)
	process_mode = Node.PROCESS_MODE_ALWAYS
	var stall_mode := false
	for argument in OS.get_cmdline_user_args():
		if argument == "--dashboard-selftest-stall":
			stall_mode = true
	if stall_mode:
		steps = [[6.0, "snapshot:before_stall"], [24.0, "snapshot:stalled"], [28.0, "snapshot:stalled_later"],
			[48.0, "snapshot:resumed"], [50.0, "finish_stall"]]
		return
	steps = [
		[4.0, "nominal"],
		[6.0, "press_f2"], [7.5, "snapshot:field_mode"], [8.0, "press_f2"], [9.0, "snapshot:panels_back"],
		[10.0, "press_f1"], [11.0, "snapshot:hidden_all"], [11.5, "press_f1"], [12.5, "snapshot:shown_again"],
		[14.0, "freeze_yellow"], [19.0, "snapshot:yellow_frozen"],
		[20.0, "unfreeze_yellow"], [25.0, "snapshot:yellow_recovered"],
		[26.0, "fold_yellow_lidar"], [27.0, "snapshot:section_folded"], [27.5, "fold_yellow_lidar"],
		[28.0, "zoom_yellow_robot"], [29.5, "snapshot:zoom_open"], [30.0, "press_escape"], [31.0, "snapshot:zoom_closed"],
		[32.0, "finish"]]


func _key(code: Key) -> void:
	for pressed in [true, false]:
		var event := InputEventKey.new()
		event.physical_keycode = code
		event.keycode = code
		event.pressed = pressed
		Input.parse_input_event(event)


func _check(name: String, passed: bool, detail := "") -> void:
	report.checks.append({"name": name, "passed": passed, "detail": detail})


func _widgets_of(team: String) -> Dictionary:
	var found := {}
	for widget in dash.widgets:
		if widget.team == team:
			found[widget.kind] = widget
	return found


func _snapshot(label: String) -> void:
	var snap := {"time_s": arena.simulation_time, "dashboard": {"root_visible": dash.root.visible, "field_mode": dash.field_mode,
		"top_bar_visible": dash.top_bar.visible, "central_visible": dash.central_panel.visible, "zoom_open": dash.zoom_layer.visible,
		"central_state": dash.central_state}}
	for team in dash.TEAMS:
		var entry := {"panel_visible": dash.panels[team].visible}
		var widgets := _widgets_of(team)
		for kind in widgets:
			entry[kind] = widgets[kind].state
			entry[kind + "_visible"] = widgets[kind].is_visible_in_tree()
		entry["camera_stats"] = {}
		for camera_id in dash.teams[team].camera_stats:
			var stats: Dictionary = dash.teams[team].camera_stats[camera_id]
			entry.camera_stats[camera_id] = {"captured": stats.captured, "delivered": stats.delivered, "captured_seq": stats.captured_seq, "last_delivered_seq": stats.last_seq}
		if "cameras" in widgets:
			entry["camera_text"] = {}
			for camera_id in widgets.cameras.infos:
				entry.camera_text[camera_id] = widgets.cameras.infos[camera_id].text
		snap[team] = entry
	snap["central_text"] = dash.central_label.text
	snap["window"] = [get_viewport().get_visible_rect().size.x, get_viewport().get_visible_rect().size.y]
	for team in dash.TEAMS:
		var scroll: ScrollContainer = dash.panels[team].get_child(0)
		var content: Control = scroll.get_child(0)
		snap[team]["content_height"] = content.get_combined_minimum_size().y
		snap[team]["viewport_height"] = scroll.size.y
		snap[team]["needs_scroll"] = content.get_combined_minimum_size().y > scroll.size.y + 0.5
	var central_rect: Rect2 = dash.central_panel.get_global_rect()
	snap["central_rect"] = [central_rect.position.x, central_rect.position.y, central_rect.size.x, central_rect.size.y]
	snap["camera_thumbnails_visible"] = 0
	for team in dash.TEAMS:
		for widget in dash.widgets:
			if widget.team == team and widget.kind == "cameras":
				for rect in widget.rects.values():
					var r: Rect2 = rect.get_global_rect()
					if widget.is_visible_in_tree() and r.end.y <= snap.window[1] and r.size.x > 20.0 and r.size.y > 20.0:
						snap["camera_thumbnails_visible"] += 1
	if dash.central_panel.is_visible_in_tree() and not dash.central.is_empty():
		snap["camera_thumbnails_visible"] += 1
	report.snapshots[label] = snap
	get_viewport().get_texture().get_image().save_png("%s/selftest_%s.png" % [out_dir, label])


func _run(action: String) -> void:
	if action == "nominal":
		_snapshot("nominal")
	elif action == "press_f2":
		_key(KEY_F2)
	elif action == "press_f1":
		_key(KEY_F1)
	elif action == "press_escape":
		_key(KEY_ESCAPE)
	elif action.begins_with("snapshot:"):
		_snapshot(action.trim_prefix("snapshot:"))
	elif action == "freeze_yellow":
		for id in frozen_ids:
			if arena.sensor_scheduler.sensors.has(id):
				arena.sensor_scheduler.sensors[id].enabled = false
		arena.lidar_enabled = false
	elif action == "unfreeze_yellow":
		for id in frozen_ids:
			if arena.sensor_scheduler.sensors.has(id):
				arena.sensor_scheduler.sensors[id].enabled = true
		arena.lidar_enabled = true
	elif action == "fold_yellow_lidar":
		var header: Button = dash.panels["yellow"].find_children("*", "Button", true, false)[0]
		header.button_pressed = not header.button_pressed
	elif action == "zoom_yellow_robot":
		dash.open_zoom("robot", "yellow")
	elif action == "finish":
		_evaluate()
	elif action == "finish_stall":
		_evaluate_stall()


func _write_report() -> void:
	var failed := 0
	for check in report.checks:
		if not check.passed:
			failed += 1
	report["failed"] = failed
	var file := FileAccess.open(out_dir + "/selftest.json", FileAccess.WRITE)
	file.store_string(JSON.stringify(report, "  "))
	file.close()
	print("DASHBOARD_SELFTEST failed=%d of %d" % [failed, report.checks.size()])


func _evaluate_stall() -> void:
	var s: Dictionary = report.snapshots
	var before: Dictionary = s.before_stall.yellow.camera_stats.robot
	var stalled: Dictionary = s.stalled_later.yellow.camera_stats.robot
	var blue_stalled: Dictionary = s.stalled_later.blue.camera_stats.robot
	_check("before the stall, captured and delivered sequences agree", absi(int(before.captured_seq) - int(before.last_delivered_seq)) <= 3, str(before))
	_check("during the stall frames keep being captured", int(stalled.captured_seq) > int(before.captured_seq) + 100, str(stalled))
	_check("during the stall delivery lags far behind capture", int(stalled.captured_seq) - int(stalled.last_delivered_seq) > 50, str(stalled))
	_check("the stalled program's cameras widget flags it", s.stalled_later.yellow.cameras in ["lagging", "stale"], str(s.stalled_later.yellow.cameras))
	_check("the stalled camera text states captured and delivered sequences", "capturée" in s.stalled_later.yellow.camera_text.robot and "livrée" in s.stalled_later.yellow.camera_text.robot and ("NON LIVRÉE" in s.stalled_later.yellow.camera_text.robot or "en retard" in s.stalled_later.yellow.camera_text.robot), s.stalled_later.yellow.camera_text.robot)
	_check("the other program is unaffected", int(blue_stalled.captured_seq) - int(blue_stalled.last_delivered_seq) <= 3 and s.stalled_later.blue.cameras == "ok", str(blue_stalled))
	_check("after the program resumes delivery recovers", s.resumed.yellow.cameras == "ok", str(s.resumed.yellow.cameras) + " " + str(s.resumed.yellow.camera_text.robot))
	_write_report()


func _evaluate() -> void:
	var s: Dictionary = report.snapshots
	_check("F2 hides panels, top bar and central camera", s.field_mode.dashboard.field_mode and not s.field_mode.yellow.panel_visible and not s.field_mode.blue.panel_visible and not s.field_mode.dashboard.top_bar_visible and not s.field_mode.dashboard.central_visible)
	_check("F2 again restores the panels", not s.panels_back.dashboard.field_mode and s.panels_back.yellow.panel_visible and s.panels_back.blue.panel_visible and s.panels_back.dashboard.top_bar_visible)
	_check("F1 hides the whole dashboard", not s.hidden_all.dashboard.root_visible)
	_check("F1 again shows it", s.shown_again.dashboard.root_visible)
	for kind in ["lidar", "motors", "imu", "cameras"]:
		_check("%s of the frozen yellow robot is stale/unavailable" % kind, s.yellow_frozen.yellow[kind] in ["stale", "unavailable", "lagging", "undelivered"], str(s.yellow_frozen.yellow[kind]))
		_check("%s of the live blue robot stays ok during the freeze" % kind, s.yellow_frozen.blue[kind] == "ok", str(s.yellow_frozen.blue[kind]))
		_check("%s of yellow recovers" % kind, s.yellow_recovered.yellow[kind] == "ok", str(s.yellow_recovered.yellow[kind]))
	_check("no panel needs scrolling at the current window size", not s.nominal.yellow.needs_scroll and not s.nominal.blue.needs_scroll, "%s: content %.0f px for %.0f px" % [str(s.nominal.window), s.nominal.yellow.content_height, s.nominal.yellow.viewport_height])
	var expected_thumbnails := 6 if dash.per_team_central() else 5
	_check("all cameras are visible at once (per_team: 3 per team; legacy: 4 private + shared central)", s.nominal.camera_thumbnails_visible == expected_thumbnails, "%d of %d" % [s.nominal.camera_thumbnails_visible, expected_thumbnails])
	_check("nominal start has every widget ok", s.nominal.yellow.lidar == "ok" and s.nominal.blue.cameras == "ok", "")
	_check("folding a section hides its widget", not s.section_folded.yellow.lidar_visible and s.nominal.yellow.lidar_visible)
	_check("clicking a thumbnail opens the zoom, Esc closes it", s.zoom_open.dashboard.zoom_open and not s.zoom_closed.dashboard.zoom_open)
	var failed := 0
	for check in report.checks:
		if not check.passed:
			failed += 1
	report["failed"] = failed
	var file := FileAccess.open(out_dir + "/selftest.json", FileAccess.WRITE)
	file.store_string(JSON.stringify(report, "  "))
	file.close()
	print("DASHBOARD_SELFTEST failed=%d of %d" % [failed, report.checks.size()])


func _process(_delta: float) -> void:
	frames += 1
	if frames < 60 or step_index >= steps.size():
		return
	while step_index < steps.size() and arena.simulation_time >= float(steps[step_index][0]):
		_run(str(steps[step_index][1]))
		step_index += 1
