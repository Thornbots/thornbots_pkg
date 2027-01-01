# thornbots_pkg

- `auto.launch.py` includes localization; never launch `sentry_localization` separately.
- CV selection, tracking and aiming come first. Don't start firing work unless asked.
- Only `mcb_relay` publishes aim and relocalization to the bridge; only `waypoint_nav` publishes NAV_GOAL.
  Aim planning and firing belong to the MCB.
- Localization belongs in `sentry_localization`, worlds in `sim`.
- Runtime nodes are Rust (`rust/`) with unit-tested ROS-free cores; Python is for launch and tests. Read
  [Rust nodes](../ros2_dji_serial_bridge/README.md#rust-nodes) first.
- Create callbacks in nodes that `chain_benchmark` measures with `node::subscribe` and `node::timer`, or it
  cannot time them.
- Read [Constraints](README.md#constraints) before changing a tuning value, stamp or TF lookup.
