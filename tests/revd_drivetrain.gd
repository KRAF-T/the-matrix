extends SceneTree
## Modèle d'efforts Rev D seul (sans arène) : cinématique, limite de courant, adhérence, blocage.

const R := 0.03
const LEVER := 0.235

func profile() -> Dictionary:
	var profiles: Dictionary = JSON.parse_string(FileAccess.get_file_as_string("res://dynamics_profiles.json"))
	return profiles.revd.drivetrain

func run_for(model, command: PackedFloat32Array, seconds: float) -> Dictionary:
	var pose := Vector3.ZERO   # x droite, y avant, cap
	for i in range(roundi(seconds * 120.0)):
		var v: Vector3 = model.advance(command, 1.0 / 120.0, R, LEVER)
		var c := cos(pose.z)
		var s := sin(pose.z)
		pose += Vector3(c * v.x - s * v.y, s * v.x + c * v.y, v.z) / 120.0
	return {"pose": pose}

func _initialize() -> void:
	var Mecanum = load("res://mecanum.gd")
	var Model = load("res://revd_drivetrain.gd")
	# Avance à 0,3 m/s : vitesse atteinte, trajectoire droite.
	var m = Model.new()
	m.configure(profile())
	var fwd: PackedFloat32Array = Mecanum.wheel_speeds(0.3, 0.0, 0.0, R, LEVER, 1.0)
	var res := run_for(m, fwd, 1.5)
	assert(absf(m.effective.y - 0.3) < 0.01, "vitesse %f" % m.effective.y)
	assert(absf(res.pose.x) < 0.001 and absf(res.pose.z) < 0.002)
	print("revd avance 1,5 s : %.4f m, vy %.5f m/s" % [res.pose.y, m.effective.y])
	# Translation à droite.
	m = Model.new()
	m.configure(profile())
	run_for(m, Mecanum.wheel_speeds(0.0, 0.3, 0.0, R, LEVER, 1.0), 1.0)
	assert(absf(m.effective.x - 0.3) < 0.01 and absf(m.effective.y) < 0.002)
	# Rotation.
	m = Model.new()
	m.configure(profile())
	run_for(m, Mecanum.wheel_speeds(0.0, 0.0, 1.6, R, LEVER, 10.0), 1.0)
	assert(absf(m.effective.z - 1.6) < 0.05)
	# Échelon sans rampe : 4 A au plus, galets qui patinent, accélération ≤ μg/√2.
	var fast := profile().duplicate()
	fast.max_linear_accel_m_s2 = 1000.0
	m = Model.new()
	m.configure(fast)
	var cmd: PackedFloat32Array = Mecanum.wheel_speeds(1.3, 0.0, 0.0, R, LEVER, 10.0)
	var peak_i := 0.0
	var peak_slip := 0.0
	var peak_acc := 0.0
	var last := 0.0
	for i in range(60):
		var v: Vector3 = m.advance(cmd, 1.0 / 120.0, R, LEVER)
		peak_acc = maxf(peak_acc, (v.y - last) * 120.0)
		last = v.y
		for k in range(4):
			peak_i = maxf(peak_i, absf(m.current[k]))
			peak_slip = maxf(peak_slip, absf(m.slip[k]))
	assert(peak_i <= 4.0 + 0.000001 and peak_i > 3.9)
	assert(peak_slip > 0.1)
	assert(peak_acc < 0.6 * 9.81 / sqrt(2.0) * 1.05, "acc %f" % peak_acc)
	print("revd échelon : I %.2f A, glissement %.2f m/s, a %.2f m/s²" % [peak_i, peak_slip, peak_acc])
	# Contre un mur : l'arène rend une vitesse nulle. À 4 A le moteur dépasse l'adhérence des galets
	# (μN/√2 par roue) : les roues patinent et le courant retombe à ce que demande le frottement.
	m = Model.new()
	m.configure(profile())
	for i in range(120):
		m.advance(fwd, 1.0 / 120.0, R, LEVER)
		m.observe_body_velocity(Vector3.ZERO)
	for k in range(4):
		assert(absf(m.slip[k]) > 0.1 and absf(m.current[k]) > 1.0 and absf(m.current[k]) < 4.0)
	print("revd contre un mur : roues %.1f rad/s, I %.2f A" % [m.actual[0], m.current[0]])
	# Une roue sur surface glissante dévie la trajectoire.
	m = Model.new()
	m.configure(profile())
	m.surface_traction = [0.2, 1.0, 1.0, 1.0]
	var one := run_for(m, fwd, 1.5)
	assert(absf(one.pose.z) > 0.002 or absf(one.pose.x) > 0.002)
	print("Rev D drivetrain: kinematics, current limit, traction limit, wall stall and surface traction verified")
	quit()
