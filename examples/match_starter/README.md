# Starter match program

Exercises and **checks** every public SDK interface (sensors, `drive`, `set_wheels`, gripper, clock, safe stop)
and prints PASS/FAIL for each; it exits nonzero if a check fails. Only the Python standard library is needed.
Run from the repository root with Godot installed (graphical, so cameras work).

```sh
python3 match_supervisor.py examples/match_starter/supervisor.json     # both teams, one command
```

or by hand, in three terminals:

```sh
godot --path . -- --sensor-foundations --dual-robot --clean
python3 -m examples.match_starter.main --team yellow
python3 -m examples.match_starter.main --team blue
```

Both programs must be started: the clock only runs once both have called `ready()`. The program takes about
30 simulated seconds, then stops its robot and exits; the simulator keeps running to 100 s. See the
[developer guide](../../docs/MATCH-DEVELOPER-GUIDE.md) and the [SDK reference](../../docs/MATCH-SDK-REFERENCE.md);
single-purpose scripts are in `examples/sdk_snippets/`, the advanced program in `examples/reference_match/`.
