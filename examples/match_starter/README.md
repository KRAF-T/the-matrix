# Experimental match starter

Run from the repository root with Python 3.10+ and Godot. This example requests
forward chassis motion for two simulated seconds, then stops. It is not an
obstacle avoidance system. The simulator is not a physical robot driver.

```sh
godot --path . -- --sensor-foundations --dual-robot --clean
python3 -m examples.match_starter.main --team yellow
python3 -m examples.match_starter.main --team blue
```

Run the controller commands in separate terminals. Both must start before the
match clock advances. Pass `--command-port` and `--camera-port` when the
simulator uses non-default ports. The context manager stops the controlled robot
on normal exit or an exception. Commands use normalized chassis motion and
expire after 0.5 simulated seconds. Neither this demo nor the current local
ports provide a security boundary. See `docs/dual-robot-match-status.md` for
remaining implementation gaps.
