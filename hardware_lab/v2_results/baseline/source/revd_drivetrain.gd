extends RefCounted
## Châssis Mecanum Rev D (dossier d'équipe du 9 décembre 2026, édition 1.1) : modèle d'efforts.
##
## Même interface que drivetrain.gd ; il est choisi quand le profil de dynamique contient
## "model": "revd". Ordre des roues : FL, RL, FR, RR. Les consignes reçues (rad/s roue) sont
## celles que la navigation envoie ; ce modèle joue le reste de la chaîne :
##   STM32 : rampe en vitesse de base, désaturation, CAN vers les contrôleurs (retard)
##   MicroSpora : boucle de vitesse PI sur codeur quantifié, courant de phase limité (4 A)
##   GL30 KV290 : modèle électrique linéaire, plafond de tension batterie
##   courroie 20/80, η 95 %, roue Ø60 : inerties ramenées, pertes
##   galets à 45° : effort transmis le long de l'axe du galet seulement, plafonné par μN
##   base rigide 3 ddl, report de charge selon la hauteur du centre de gravité
## Les valeurs par défaut reprennent chassis-revd-sim/revd_sim/params.py, où chacune porte
## sa provenance (DOC, DEDUIT ou ESTIME). Repère interne : x avant, y gauche, ω anti-horaire.

const SQ2 := 1.4142135623730951
const G_EARTH := 9.81
# Par indice FL, RL, FR, RR.
const SX: Array[float] = [1.0, -1.0, 1.0, -1.0]       # +1 essieu avant
const SY: Array[float] = [1.0, 1.0, -1.0, -1.0]       # +1 côté gauche
const S_ROLLER: Array[float] = [-1.0, 1.0, 1.0, -1.0] # signe de vy (gauche) dans la cinématique
const C_YAW: Array[float] = [-1.0, -1.0, 1.0, 1.0]    # signe de ω

const DEFAULTS := {
	"physics_substep_s": 0.00025,
	"kv_rpm_per_v": 290.0, "phase_resistance_ohm": 2.11, "phase_current_limit_a": 4.0,
	"rotor_inertia_kg_m2": 6.0e-6, "motor_viscous_nm_s": 2.0e-6, "motor_coulomb_nm": 2.0e-3,
	"gear_ratio": 4.0, "belt_efficiency": 0.95, "wheel_inertia_kg_m2": 5.0e-5,
	"wheel_rolling_resistance": 0.015,
	"friction": [0.6, 0.6, 0.6, 0.6], "slip_velocity_m_s": 0.02, "roller_rolling_resistance": 0.04,
	"radius_scale": [1.0, 1.0, 1.0, 1.0],
	"mass_kg": 6.0, "payload_mass_kg": 0.09, "cog_height_m": 0.06, "cog_offset_m": [0.0, 0.0],
	"yaw_inertia_kg_m2": 0.09, "half_wheelbase_m": 0.110, "half_track_m": 0.125,
	"battery_voltage_v": 12.0, "battery_resistance_ohm": 0.04,
	"controller_hz": 1000.0, "encoder_cpr": 16384, "speed_filter_hz": 150.0,
	"speed_bandwidth_hz": 15.0, "current_bandwidth_hz": 800.0,
	"can_latency_s": 0.001, "max_linear_accel_m_s2": 2.5, "max_angular_accel_rad_s2": 12.0,
	"speed_margin": 0.85,
}

var config: Dictionary = {}
var requested := PackedFloat32Array([0, 0, 0, 0])
var actual := PackedFloat32Array([0, 0, 0, 0])
var effective := Vector3.ZERO
var surface_traction := [1.0, 1.0, 1.0, 1.0]
var blocked_time := 0.0
var collision_stalled := false   # pas de verrouillage : moteurs et galets décident seuls

# Diagnostics (A, m/s, N, V, A).
var current: Array[float] = [0.0, 0.0, 0.0, 0.0]
var slip: Array[float] = [0.0, 0.0, 0.0, 0.0]
var normal: Array[float] = [0.0, 0.0, 0.0, 0.0]
var v_bus := 12.0
var i_bus := 0.0

var _c: Dictionary = {}
var _vx := 0.0
var _vy := 0.0
var _wz := 0.0
var _ax := 0.0
var _ay := 0.0
var _w: Array[float] = [0.0, 0.0, 0.0, 0.0]
var _motor_angle: Array[float] = [0.0, 0.0, 0.0, 0.0]
var _last_count: Array[int] = [0, 0, 0, 0]
var _speed_est: Array[float] = [0.0, 0.0, 0.0, 0.0]
var _integ: Array[float] = [0.0, 0.0, 0.0, 0.0]
var _i_cmd: Array[float] = [0.0, 0.0, 0.0, 0.0]
var _setpoint: Array[float] = [0.0, 0.0, 0.0, 0.0]   # rad/s moteur, côté MicroSpora
var _ramped := Vector3.ZERO              # vx, vy, ω après rampe STM32
var _can: Array = []
var _time := 0.0
var _next_ctrl := 0.0


func configure(settings: Dictionary) -> void:
	config = settings.duplicate(true)
	_c = DEFAULTS.duplicate(true)
	_c.merge(settings, true)
	v_bus = float(_c.battery_voltage_v)


func _ke() -> float:
	return 60.0 / (TAU * float(_c.kv_rpm_per_v))


func advance(command: PackedFloat32Array, delta: float, radius: float, lever: float, payload: bool = false) -> Vector3:
	if _c.is_empty():
		configure(config)
	requested = command.duplicate()
	# Cinématique directe nominale de la consigne (repère arène : x droite, y avant).
	var target := Vector3(
		radius * (command[0] - command[1] - command[2] + command[3]) / 4.0,
		radius * (command[0] + command[1] + command[2] + command[3]) / 4.0,
		radius * (-command[0] - command[1] + command[2] + command[3]) / (4.0 * lever))
	var dt := float(_c.physics_substep_s)
	var steps := maxi(1, ceili(delta / dt - 0.000001))
	dt = delta / steps
	for _k in range(steps):
		_substep(dt, target, radius, lever, payload)
	for i in range(4):
		actual[i] = _w[i]
	effective = Vector3(-_vy, _vx, _wz)
	return effective


## Vitesse réellement obtenue après résolution des collisions, dans le repère de l'arène.
func observe_body_velocity(achieved: Vector3) -> void:
	_vx = achieved.y
	_vy = -achieved.x
	_wz = achieved.z
	effective = achieved


func resolve_obstruction(blocked: bool, delta: float) -> void:
	blocked_time = blocked_time + delta if blocked else 0.0


func _substep(dt: float, target: Vector3, radius: float, lever: float, payload: bool) -> void:
	var G := float(_c.gear_ratio)
	var ke := _ke()
	var R := float(_c.phase_resistance_ohm)
	var i_lim := float(_c.phase_current_limit_a)
	var mass := float(_c.mass_kg) + (float(_c.payload_mass_kg) if payload else 0.0)
	var ratio := float(_c.half_wheelbase_m) / (float(_c.half_wheelbase_m) + float(_c.half_track_m))
	var a_ := lever * ratio
	var b_ := lever - a_

	# STM32 + MicroSpora à la cadence des contrôleurs.
	if _time + 0.0000001 >= _next_ctrl:
		var period := 1.0 / float(_c.controller_hz)
		_next_ctrl += period
		# Rampe vectorielle (repère interne : x avant, y gauche).
		var tx := target.y
		var ty := -target.x
		var dvx := tx - _ramped.x
		var dvy := ty - _ramped.y
		var dn := sqrt(dvx * dvx + dvy * dvy)
		var step_lin := float(_c.max_linear_accel_m_s2) * period
		if dn > step_lin:
			dvx *= step_lin / dn
			dvy *= step_lin / dn
		var dw := clampf(target.z - _ramped.z, -float(_c.max_angular_accel_rad_s2) * period, float(_c.max_angular_accel_rad_s2) * period)
		_ramped = Vector3(_ramped.x + dvx, _ramped.y + dvy, _ramped.z + dw)
		var sp: Array[float] = [0.0, 0.0, 0.0, 0.0]
		var peak := 0.0
		for i in range(4):
			sp[i] = (_ramped.x + S_ROLLER[i] * _ramped.y + C_YAW[i] * lever * _ramped.z) / radius
			peak = maxf(peak, absf(sp[i]))
		var w_max := float(_c.speed_margin) * float(_c.battery_voltage_v) / ke / G
		if peak > w_max:
			var k := w_max / peak
			_ramped *= k
			for i in range(4):
				sp[i] *= k
		for i in range(4):
			sp[i] *= G
		_can.append({"t": _time + float(_c.can_latency_s), "sp": sp})
		while not _can.is_empty() and _can[0].t <= _time + 0.0000001:
			_setpoint = _can.pop_front().sp as Array[float]
		# Boucles de vitesse.
		var cpr := int(_c.encoder_cpr)
		var wc := TAU * float(_c.speed_bandwidth_hz)
		var j_eq := float(_c.rotor_inertia_kg_m2) + (float(_c.wheel_inertia_kg_m2) + mass / 4.0 * radius * radius) / (G * G)
		var kp := j_eq * wc / ke
		var ki := kp * wc / 4.0
		var alpha := 1.0 - exp(-TAU * float(_c.speed_filter_hz) * period)
		for i in range(4):
			var count := floori(_motor_angle[i] / TAU * cpr)
			var raw := float(count - _last_count[i]) * TAU / cpr / period
			_last_count[i] = count
			_speed_est[i] += alpha * (raw - _speed_est[i])
			var e: float = _setpoint[i] - _speed_est[i]
			var unsat: float = kp * e + _integ[i]
			if absf(unsat) < i_lim or unsat * e < 0.0:
				_integ[i] = clampf(_integ[i] + ki * e * period, -i_lim, i_lim)
			_i_cmd[i] = clampf(kp * e + _integ[i], -i_lim, i_lim)

	# Électrique.
	var i_filter := 1.0 - exp(-TAU * float(_c.current_bandwidth_hz) * dt)
	var p_elec := 0.0
	for i in range(4):
		var wm: float = _w[i] * G
		var hi := (v_bus - ke * wm) / R
		var lo := (-v_bus - ke * wm) / R
		current[i] = clampf(current[i] + (clampf(_i_cmd[i], lo, hi) - current[i]) * i_filter, lo, hi)
		p_elec += current[i] * (R * current[i] + ke * wm)
	i_bus = p_elec / maxf(v_bus, 1.0)
	v_bus = float(_c.battery_voltage_v) - float(_c.battery_resistance_ohm) * i_bus

	# Charges normales avec report de charge.
	var h := float(_c.cog_height_m)
	var cog: Array = _c.cog_offset_m
	for i in range(4):
		var n := mass * G_EARTH / 4.0
		n += mass * G_EARTH * (SX[i] * float(cog[0]) / (4.0 * a_) + SY[i] * float(cog[1]) / (4.0 * b_))
		n -= mass * h * (SX[i] * _ax / (4.0 * a_) + SY[i] * _ay / (4.0 * b_))
		normal[i] = maxf(0.0, n)

	# Roues (implicite sur le glissement) et efforts au sol.
	var j_w := float(_c.wheel_inertia_kg_m2) + G * G * float(_c.rotor_inertia_kg_m2)
	var vs := float(_c.slip_velocity_m_s)
	var eta := float(_c.belt_efficiency)
	var mu: Array = _c.friction
	var rscale: Array = _c.radius_scale
	var fx := 0.0
	var fy := 0.0
	var mz := 0.0
	for i in range(4):
		var px: float = SX[i] * a_
		var py: float = SY[i] * b_
		var s: float = S_ROLLER[i]
		var ri := radius * float(rscale[i])
		var vcx := _vx - _wz * py
		var vcy := _vy + _wz * px
		var v_g := (vcx + s * vcy) / SQ2
		var v_f := (-s * vcx + vcy) / SQ2
		var mu_n := float(mu[i]) * clampf(float(surface_traction[i]), 0.0, 1.0) * normal[i]
		var wi: float = _w[i]
		var wm := wi * G
		var tau := G * eta * ke * current[i]
		tau -= G * (float(_c.motor_viscous_nm_s) * wm + float(_c.motor_coulomb_nm) * tanh(wm / 5.0))
		tau -= float(_c.wheel_rolling_resistance) * normal[i] * ri * tanh(wi * ri / 0.01)
		var sigma := v_g - wi * ri / SQ2
		var th := tanh(sigma / vs)
		var f_g := -mu_n * th
		var f := (tau - ri / SQ2 * f_g) / j_w
		var dfdw := -(ri * ri / 2.0) * mu_n * (1.0 - th * th) / (vs * j_w)
		wi += dt * f / (1.0 - dt * dfdw)
		_w[i] = wi
		_motor_angle[i] += wi * G * dt
		sigma = v_g - wi * ri / SQ2
		f_g = -mu_n * tanh(sigma / vs)
		var f_f := -float(_c.roller_rolling_resistance) * normal[i] * tanh(v_f / 0.005)
		var fxi := (f_g - s * f_f) / SQ2
		var fyi := (s * f_g + f_f) / SQ2
		fx += fxi
		fy += fyi
		mz += px * fyi - py * fxi
		slip[i] = sigma

	# Base rigide.
	_ax = fx / mass
	_ay = fy / mass
	var vx0 := _vx
	_vx += (_ax + _wz * _vy) * dt
	_vy += (_ay - _wz * vx0) * dt
	_wz += mz / float(_c.yaw_inertia_kg_m2) * dt
	_time += dt
