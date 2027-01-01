# thornbots_pkg

The Sentry's robot package: description, raw odometry and TF, CV target selection and tracking, and
the relay to the MCB. `auto.launch.py` is the only entry point and includes `sentry_localization`.
Rules: [game context](../docs/ARCC_2026_SENTRY_CONTEXT.md).

## Build, launch and test

```bash
cd /workspaces/isaac_ros-dev
colcon build --symlink-install --packages-select thornbots_pkg sentry_localization
source install/setup.bash          # every new terminal, or you run the image's old copy
ros2 launch thornbots_pkg auto.launch.py                          # robot: bridge, lidar, wall time
ros2 launch thornbots_pkg auto.launch.py real_hardware:=false     # sim: start sim.launch.py first
ros2 launch thornbots_pkg auto.launch.py --show-args
colcon test --packages-select thornbots_pkg --ctest-args -j1 && colcon test-result --verbose
python3 -m pytest test/test_operator_workflow.py                  # from this package, no ROS
```

- The robot service reads `AUTO_LAUNCH_ARGS` from `/etc/thornbots/launch.env`
  ([startup](../isaac-ros-startup/README.md#use)); restart `thornbots` after a change.
- `localization_mode`: [modes](../sentry_localization/README.md#contract-with-thornbots_pkg).
- Wait for every node to exit before relaunching: leftovers publish TF. `pgrep -af -- --ros-args` must be empty.
- The MCB follows NAV_GOALs only with the remote's right switch up. `nav_route:=square` drives the
  [test square](../nav_pkg/README.md#square-test-route).

### Measured plate normals

`target_tracker` fuses `roi_depth_node`'s plate normals into yaw while `use_measured_normal` is true, the
default. In sim, with the old panel and the depth node's default `normal_yaw_px_std`, they beat no normals on
turned plates at 1 to 3 px of corner noise; at 3 px moving targets are about 0.035 rad worse at p95 than without
them. Turn them off when [PLATE-yaw](../docs/ROBOT_TESTS.md#lidar-and-camera) says so: add the argument to
the line in `/etc/thornbots/launch.env`, keeping any arguments already there, and restart:

```bash
AUTO_LAUNCH_ARGS="use_measured_normal:=false"
sudo systemctl restart thornbots
```

`ros2 param set /target_tracker use_measured_normal false` switches it at once, until the next restart.

### Detection producer

Run exactly one `/cv/panel_detections` publisher. `external` (default) starts none: the boot service runs
the [YOLO launch](../realsense-yolov8-nitros-bridge/README.md#full-robot-pipeline). `camera` includes it
(hardware only); its exit stops the whole launch. Never use it beside the boot service.

### Remote DDS and Foxglove

On a robot remote DDS is off: laptop `ros2` sees nothing; use Foxglove at `ws://<robot IP>:8765`. Set
`THORNBOTS_REMOTE_DDS=true` in `launch.env` and restart, or pass `remote_dds:=true`. Inspecting shells
must match. With it on, the launch unsets `ROS_LOCALHOST_ONLY`, so traffic leaves the machine.

### Node failures

On hardware, nodes restart after 2 s, at most 100 times; `sllidar_node` without limit.
`waypoint_nav` with `nav_route:=square` stays dead (a new square would start where the robot is). Nothing
ends the launch; the log says `process has died`. A restarted `mcb_relay` sends no fix until its gates
pass; the MCB keeps the last. Sim restarts nothing.

## Field-day and room workflow

`operator_workflow` runs each step and prints the next. Use a new `$SESSION` per attempt
and keep its whole folder. Below, `...` is `ros2 run thornbots_pkg operator_workflow`.

Before power-on, put the robot on its start mark facing +y (heading π/2, both teams) and keep it still
while the IMU settles, or heading drifts. After an SWD flash, power-cycle the MCB: a warm reset leaves the
Pico I2C dead. That also reboots the Jetson: re-sync the clock, restart the container, start a new
session. **Boot with the controller off and the head straight.** After startup, put both
switches in the middle, turn it on and keep it on; turning it off invalidates the attempt. Right switch up is
autonomous drive, left switch up is automatic fire. Stay parked for steps 2, 4, 5.

1. `sudo systemctl stop thornbots`. In a sourced container terminal (keep open):
   `export SESSION=/workspaces/isaac_ros-dev/maps/oct31-red-01` (blue: `oct31-blue-01`), then
   `ros2 run thornbots_pkg operator_workflow mapping "$SESSION"`.
2. Second terminal, same `SESSION`: check head yaw ≈ 0 with `ros2 run tf2_ros tf2_echo root head`
   (then Ctrl-C), and **before moving** `... boot-pose "$SESSION"`.
3. Drive ≤0.4 m/s, head still, covering the field
   ([coverage](../sentry_localization/README.md#broad-field-coverage)). Before rough ground `... pause "$SESSION"`;
   on level ground let it settle, `... resume "$SESSION"`, head centred. Return to start, park chassis and head, check
   coverage, loop closure and scan/wall overlap. **Before stopping mapping**: `... save "$SESSION"`.
4. `... align "$SESSION" --yaw 1.5707963267948966`. Radians, never degrees. Team comes from the captured
   referee; x/y default to its start; optional `--x`/`--y` must be within 0.3 m of it.
5. Ctrl-C mapping. Park at the team start: `... localize "$SESSION"`. Wait for **LOCALIZE PASS**, check
   RViz overlap, leave it running. **FAIL:** stay parked, read observed/expected pose, stop the stack,
   fix the cause; never run autonomy on a failed or wrong-looking map. No-map fallback:
   `localization_mode:=none use_rf2o:=false`.

- Room: `mapping --room`, boot, save, `prepare-room`, `localize`; keeps room coordinates, both starts on
  the boot spot. Practice field: `mapping --no-referee --team red|blue`. `localize` always needs a
  real referee team. Field checks time out after `--timeout` (60 s).
- **Nothing checks the physical heading**: registration trusts π/2. Check heading and referee config.
- Saving needs the live session and `map->root` within 0.15 m and 0.15 rad of boot.
- `backup/` is recovery material, not a map. After a failed save or doubtful boot, map in a new session.
- Registration resamples: thin walls can move a cell, inspect them. Never load the pose graph as a field
  graph or edit the YAML yaw.
- LOCALIZE PASS is not map correctness. Longer check: `... convergence "$SESSION" --hold 30 --samples 20
  --max-distance 0.15 --max-std 0.15`.
- Foxglove runs on 8765 (SSH tunnel if blocked). Use the robot's ROS domain: the running-stack check
  sees only its own. `--rf2o` fuses rf2o; default raw wheel odometry.
- Sim: add `--sim-time`, and `real_hardware:=false` to mapping and localize. Timeouts use wall time.

## Parked room health check

Park chassis **and head**; `ros2 run thornbots_pkg room_check` only listens. Exit 0 pass, 1 fail,
2 collection error. **SKIP means unverified**; `require_referee`, `require_rf2o`, `require_localization`
make it fail. `-p camera:=true` checks YOLO rate and latency. `-p stale_cv:=true`: stop YOLO and check
states clear about 0.6 s later. The MCB doesn't gate fire on detection age: only that clear or its link
timeout releases a stale target.

## Chain benchmark

`ros2 run thornbots_pkg chain_benchmark --bag <bag>` (or `--synthetic 20`) replays detections on domain 99.
Only Orin numbers describe the robot; check the printed prefix. Rerun after a `WARNING`.

## Full-stack frame time

`test/test_full_stack_ros.py` runs the boot service's two launches, with recording, on 60 rendered pictures
a second. No picture may drop, and 99% must reach each stage up to `target_tracker` within one frame
(16.67 ms). Only the camera, lidar and MCB are stand-ins, so real camera delay and the send to the MCB aren't
timed. The stand-in MCB keeps the [protocol's schedule](../ros2_dji_serial_bridge/UART_PROTOCOL.md#message-types);
firmware that skips a POSE to send REF_SYS makes the slowest 1% wait about 10 ms longer.

It needs an Orin, a built workspace and a TensorRT engine; elsewhere it skips. Stop the robot's stack first:

```bash
FULL_STACK_ENGINE=<engine.plan> FULL_STACK_NETWORK=960x544 \
  colcon test --packages-select thornbots_pkg --ctest-args -R full_stack
```

`FULL_STACK_MEASURE_S` (60) sets the length and `FULL_STACK_REPORT` a JSON file for the numbers.

## Nodes

### pose_translator

`odom` is raw MCB odometry, never relocalized; `root` is heading-fixed. See [aim frames](../ros2_dji_serial_bridge/README.md#aim-and-navigation-frames).

### mcb_relay

Only publisher of aim and RELOCALIZE; owns `type_c_based_patrol`. Gates reject old, uncertain, jumping or
off-start fixes; `/mcb/navigation_odom` estimates the MCB's position from sent fixes; it isn't firmware
feedback. Fixes are recomputed at least 0.3 s apart. A changed fix repeats up to three times, until a later
PING 7; absolute fixes also refresh every 1 s.

`recover_after_mcb_reboot` (off) accepts a first fix near the last position after raw odometry restarts.
**Off is not a motion interlock**: a reboot near start passes the normal gate, and a raw step ≤1 m isn't
seen. **Keep it off**: a rebooted MCB assumes the head faced +y, so a wrong boot heading turns pose and
drive, and the first RELOCALIZE drives the wrong way; sim doesn't show it. Enable only once heading is
restored before RELOCALIZE, REBOOT-heading in [ROBOT_TESTS](../docs/ROBOT_TESTS.md#parked-localization)
passes, and operators restart localization after carrying the robot.

### point_to_cv_target

Idle look: last enemy 3 s, hit direction 2 s, [lidar track](#lidar_tracker), then `idle_direction`. Never
fires. `red_start_*`/`blue_start_*` feed every node and are unsurveyed: set measured ones in `AUTO_LAUNCH_ARGS`.

### lidar_tracker

`enable_lidar_tracker:=true` or `lidar_looks:=true`; needs a saved map. Run T23 in
[ROBOT_TESTS](../docs/ROBOT_TESTS.md#lidar-and-camera) first. Localization off by more than
`lidar_obstacle_margin_m` turns walls into tracks.

### match_wifi_guard

`match_wifi_off:=true`: three REF_SYS with `game_stage` 4 drop Wi-Fi, and SSH and Foxglove, until reboot
([host](../isaac-ros-startup/README.md#match-wi-fi-disconnect-opt-in)).

## Constraints

- Before the first REF_SYS with a team, or after `robot_id` 0, `target_selector` passes allies as targets.
  Losing REF_SYS later keeps the last team.
- `target_selector` waits `lost_hold_s` before replacing an unseen target with another known robot, and
  votes each robot's class over `class_vote_s` for the priority bonus. Vote only after the team filter, or
  an ally beside an enemy can be outvoted into a target.
- `target_selector` sends confidence 1.0, so it means time since capture (clear ~550 ms). Raw scores clear
  the target several times a second.
- Lockstep sim hooks stay off on the robot. Waiting for `sim_tx_flushed` inside the input gate deadlocks.
- Forward stamps unchanged (only a clear is new), or stale data looks fresh to the MCB.
- Never feed `/cv/tracker/target_state` to the relay: it bypasses assignment.
- Only the camera launch gets `fastdds_local_camera.xml`. Without its 16 MB shared-memory segment, recording
  video stalls detections for over 100 ms; given to every node, each one that dies leaves 16 MB in `/dev/shm`.
- `pose_latency_s` 0: the bridge already stamps POSE when its frame starts sending. A positive value makes the
  tracker wait that much longer for a pose.
- Confidence: max once per capture; tracker and manager share `confidence_decay_tau_s`.
- `model_drift` predicts as the MCB does, not with the Singer model, or wrong updates go out.
- No TF lookup timeout in `target_tracker`/`point_to_cv_target`: it starves `/tf`, dropping detections.
- `process_noise_jerk` < 20, or spin reads as jinking; `process_noise_yaw_accel` not 5 (lags) or 15.
- Don't raise `BACK_FACING_COS` to 0: edge-on panels mis-assign.
- `panel_group_radius_m` > 0.4: panels are 0.38 m apart, so one robot splits.
- Use `PanelDetection.normal` for tilt; `corners` share one depth.
- Use a normal only when its mirror about the line of sight fails `normal_gate_nis`: `roi_depth_node`
  publishes IPPE's lower-error pose, which is the mirror about half the time.
- `mcb_relay` `max_std_m` ≥ 0.12 m for the EKF fallback, or parked fixes block.
- `dead_odom_std` 0 (fixes didn't recover); `/odom` covariance non-zero (EKF weighting).
- `robot_state_publisher` faster than POSE, or rf2o reads head motion as chassis motion.
- `angle_compensate` true: rf2o and SLAM need a fixed beam count.
- `lidar_stamp_from_first_sample` false until LIDAR-stamp passes; lidar mount and blind-sector arguments
  are unmeasured, confirm them on the robot.
- With remote DDS off, no profile lists another machine. No `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`
  (4 participants). New robots go in `config/fastdds_udp_only.xml` and `isaac_ros_common/docker/fastdds_cable.xml`.

## Licence

[GPL 3.0](LICENSE) or later.
