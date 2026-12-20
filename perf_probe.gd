extends RefCounted
## Timing probe for the control-loop instrumentation (CONTROL-LOOP-STABILITY-001).
##
## Collects samples per key and summarises them (count, mean, p50, p95, p99, max) once per wall second in the
## `--perf-log=` file. Disabled (no allocation, no cost beyond a bool test) unless a perf log is requested.
## Every time is wall (real) time in milliseconds unless the key ends in `_sim_ms` (simulation time).

var enabled := false
var series := {}
var counters := {}


func add(key: String, value: float) -> void:
	if not enabled:
		return
	if not series.has(key):
		series[key] = PackedFloat64Array()
	var values: PackedFloat64Array = series[key]
	values.append(value)
	series[key] = values


func count(key: String, amount := 1) -> void:
	if enabled:
		counters[key] = int(counters.get(key, 0)) + amount


static func summarise(values: PackedFloat64Array) -> Dictionary:
	if values.is_empty():
		return {"n": 0}
	var sorted := values.duplicate()
	sorted.sort()
	var total := 0.0
	for value in sorted:
		total += value
	var n := sorted.size()
	return {"n": n, "mean": total / n, "p50": sorted[int(0.50 * (n - 1))], "p95": sorted[int(round(0.95 * (n - 1)))],
		"p99": sorted[int(round(0.99 * (n - 1)))], "max": sorted[n - 1]}


func flush() -> Dictionary:
	var out := {}
	for key in series:
		out[key] = summarise(series[key])
	for key in counters:
		out[key] = counters[key]
	series.clear()
	counters.clear()
	return out
