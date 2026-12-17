extends Control

var distances := PackedFloat32Array()

func _draw() -> void:
	var center := Vector2(size.x / 2.0, size.y / 2.0)
	var radius := minf(size.x, size.y) * 0.43
	draw_rect(Rect2(Vector2.ZERO, size), Color(0.04, 0.07, 0.11, 0.9))
	for fraction in [0.25, 0.5, 0.75, 1.0]:
		draw_arc(center, radius * fraction, 0.0, TAU, 64, Color("#415562"), 1.0)
	draw_line(center + Vector2(-radius, 0), center + Vector2(radius, 0), Color("#415562"))
	draw_line(center + Vector2(0, -radius), center + Vector2(0, radius), Color("#415562"))
	for i in range(distances.size()):
		var distance := distances[i]
		if distance <= 0.0 or distance > 4.0:
			continue
		var angle := TAU * float(i) / distances.size()
		var p := center + Vector2(sin(angle), -cos(angle)) * distance / 4.0 * radius
		draw_circle(p, 1.8, Color("#78f5a9"))
	draw_circle(center, 3.0, Color("#ffcf66"))
	draw_string(ThemeDB.fallback_font, Vector2(10, 20), "LIDAR 360°  |  4 m", HORIZONTAL_ALIGNMENT_LEFT, -1, 13, Color.WHITE)
	draw_string(ThemeDB.fallback_font, Vector2(10, size.y - 10), "Avant ↑", HORIZONTAL_ALIGNMENT_LEFT, -1, 12, Color("#cbd6df"))
