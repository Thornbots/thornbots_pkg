# thornbots_pkg

- `auto.launch.py` includes localization; never launch `sentry_localization` separately.
- CV selection, tracking and aiming come first. Don't start firing work unless asked.
- Only `mcb_relay` publishes aim and relocalization to the bridge; only `waypoint_nav` publishes NAV_GOAL.
  Aim planning and firing belong to the MCB.
- Localization belongs in `sentry_localization`, worlds in `sim`.
- Runtime nodes are C++ with unit-tested ROS-free cores; Python is for launch and `operator_workflow`.
- Read [Constraints](README.md#constraints) before changing a tuning value, stamp or TF lookup.
