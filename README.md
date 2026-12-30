# thornbots_pkg

The Sentry's robot package: robot description, raw odometry and TF, CV target selection and
tracking, and the relay to the MCB. `auto.launch.py` is the only entry point for the robot stack
and includes `sentry_localization` itself. Game rules are in the
[game context](../docs/ARCC_2026_SENTRY_CONTEXT.md).

## Build and launch

In a container terminal:

```bash
cd /workspaces/isaac_ros-dev
colcon build --symlink-install --packages-select thornbots_pkg sentry_localization
source install/setup.bash          # in every new terminal
ros2 pkg prefix thornbots_pkg      # must print a /workspaces/isaac_ros-dev/ path
```

A fresh shell sources only the image's own copy in `/workspaces/ros2_ws`. Without the `source`
line you run old code instead of your edit.

```bash
# Robot (default): also starts the serial bridge and the lidar driver, on wall time.
ros2 launch thornbots_pkg auto.launch.py

# Sim: start `ros2 launch sim sim.launch.py` first.
ros2 launch thornbots_pkg auto.launch.py real_hardware:=false

ros2 launch thornbots_pkg auto.launch.py --show-args   # every argument and default
```

- `real_hardware` also sets `use_sim_time`; false keeps the launch off the serial devices.
- `localization_mode` picks the `map->nav_odom` owner:
  [modes](../sentry_localization/README.md#contract-with-thornbots_pkg).
- The robot service takes arguments from `AUTO_LAUNCH_ARGS` in `/etc/thornbots/launch.env`
  ([startup options](../isaac-ros-startup/README.md#use)). Restart `thornbots` after a change.
- For rviz on a hardware run, build `sim` and run
  `rviz2 -d $(ros2 pkg prefix sim)/share/sim/rviz/config.rviz`.
- Stop with Ctrl+C and wait for every node to exit before relaunching. Leftover nodes keep
  publishing TF and make the next run jitter. `pgrep -af -- --ros-args` must come back empty.

### Detection producer

Run exactly one publisher of `/cv/panel_detections`.

- `detection_producer:=external` (default): this launch starts none. On a robot the boot service
  runs the [YOLO launch](../realsense-yolov8-nitros-bridge/README.md#full-robot-pipeline) beside
  it; in sim, `sim.launch.py spawn_target:=true` or a bench supplies it.
- `detection_producer:=camera`: this launch includes the YOLO launch and passes its arguments
  through. It needs `real_hardware:=true` and the Isaac ROS packages. If the perception container
  exits, the whole launch stops. Don't use it while the boot service or another YOLO launch runs.

```bash
ros2 launch thornbots_pkg auto.launch.py detection_producer:=camera engine_file_path:=<engine> decoder:=yolo26
```

### Remote DDS and Foxglove

On a robot, remote DDS is off and Foxglove is on. **`ros2 topic` or `ros2 node` from a laptop sees
nothing by default**; use Foxglove at `ws://<robot IP>:8765`.

- To get cross-machine `ros2` back, set `THORNBOTS_REMOTE_DDS=true` in `/etc/thornbots/launch.env`
  and `sudo systemctl restart thornbots`, or pass `remote_dds:=true` to a manual launch.
- A shell that inspects the stack must use the same setting as the stack.
- With remote DDS on, `ROS_LOCALHOST_ONLY` does not keep traffic on the machine: the launch unsets it.
- `THORNBOTS_FOXGLOVE` controls Foxglove for the service and `operator_workflow`. `sim` launches
  take `foxglove:=`, default `$THORNBOTS_FOXGLOVE` or false.
- Nodes given `udp_env` in the launch file never use shared memory, so a shell can still see them if
  the shared-memory files are deleted ([RemoveIPC](../isaac-ros-startup/README.md#design-notes)).
  `dds_transport:=udp_only` does this for every node this file starts, but not for
  `sentry_localization`'s nodes or the camera launch.

## Testing

```bash
colcon test --packages-select thornbots_pkg --ctest-args -j1
colcon test-result --verbose
python3 -m pytest test/test_operator_workflow.py   # from this package; needs no ROS
```

The tests start their own nodes and need no robot or sim. The full mapping test against a fake MCB is
opt-in because `sim` depends on this package: build `sim`, then rebuild this package with
`--cmake-args -DTHORNBOTS_MMM_SIM_TEST=ON`. Localization drift tests are in
[sim](../sim/README.md#localization-drift-suite).

## Nodes

Runtime nodes are C++ with a ROS-free core where there is logic to test.

| Node | In | Out |
| --- | --- | --- |
| `pose_translator` | `/dji_serial_bridge/pose` | `/odom` (raw wheel odometry), `/joint_states`. No TF |
| `odom_tf_broadcaster` | `/odom`, `/localization/odom` | TF `odom->root` and `nav_odom->odom` |
| `lidar_self_filter` | `/scan_raw` | `/scan`, head blind sector blanked |
| `lidar_tracker` (off by default) | `/scan`, `/map`, `/cv/target_state`, `/cv/panel_detections`, `/dji_serial_bridge/ref_sys`, TF | `/lidar/tracks` (`map` frame), `/lidar/markers` |
| `match_wifi_guard` (off by default) | `/dji_serial_bridge/ref_sys` | host Wi-Fi disconnect request file |
| `mmm` | PING, `/scan`, `/odom`, `/joint_states`, `/dji_serial_bridge/ref_sys`, TF `map->root` | PING, SLAM reset, map save, host shutdown request file (opt-in) |
| `mcb_relay` (hardware) | `/localization/map_odom` or `/localization/odom`, `/odom`, `/cv/target`, `/cv/target_state`, `/dji_serial_bridge/ref_sys`, `/dji_serial_bridge/ping_from_mcb` | bridge `~/relocalize`, `~/cv_target`, `~/target_state`; `/mcb/navigation_odom` |
| `waypoint_nav` (hardware, from [thornbots_nav](../nav_pkg/README.md)) | `/dji_serial_bridge/ref_sys`, `/mcb/navigation_odom` | bridge `~/nav_goal` |
| `target_selector` | `/cv/panel_detections`, `/dji_serial_bridge/ref_sys` | `/cv/robot_panels` (the chosen robot's panels), `/cv/panel_detection` and `/cv/panel_polygon` (the best panel, for viewing) |
| `target_tracker` | `/cv/robot_panels`, TF | `/cv/tracker/target_state` (raw estimate), `/cv/tracker/measurement` (header of each detection used) |
| `target_manager` | `/cv/tracker/target_state` | `/cv/target_state` (assign, update, refresh, clear) |
| `point_to_cv_target` | `/cv/target_state`, `/dji_serial_bridge/ref_sys`, TF; `/lidar/tracks` with `lidar_looks` | `/cv/target` (idle look, only while no target is assigned) |

```
/dji_serial_bridge/pose --[pose_translator]--> /odom --[odom_tf_broadcaster]--> odom->root TF
                              |                   \-> sentry_localization --> /localization/odom --[odom_tf_broadcaster]--> nav_odom->odom TF
                              \-> /joint_states --[robot_state_publisher]--> TF below root
/scan_raw (sllidar_node or sim) --[lidar_self_filter]--> /scan --> sentry_localization --> map->nav_odom TF
PING, /scan, /odom, joints, ref_sys, TF --[mmm]--> PING, slam_toolbox/reset, map_autosaver/save_now

/cv/panel_detections --[target_selector]--> /cv/robot_panels --[target_tracker]--> /cv/tracker/target_state
    --[target_manager]--> /cv/target_state --[mcb_relay]--> bridge --> UART --> MCB (plans aim and fire)
/cv/target_state, ref_sys --[point_to_cv_target]--> /cv/target --[mcb_relay]--> bridge --> UART --> MCB
                                                              \-[sim cv_head_aim]--> head commands
/localization/map_odom, /odom --[mcb_relay, gated]--> ~/relocalize --> bridge --> UART --> MCB
/mcb/navigation_odom, ref_sys --[waypoint_nav]--> ~/nav_goal --> bridge --> UART --> MCB
```

- The MCB follows NAV_GOALs only with the remote's right switch up.
- `nav_route:=square` drives the off-field [test square](../nav_pkg/README.md#square-test-route).
- `nav_planner:=nav2` also starts `nav2_planner_host` ([Nav2 planner](../nav_pkg/README.md#nav2-planner)).
  It needs `localization_mode:=amcl`, or `slam` with `load_map:=true`.

### CV interface

[TargetState](../ros2_dji_serial_bridge/msg/TargetState.msg) is the boundary. `target_tracker`
corrects the state up to its publish-time stamp; the MCB
[propagates, plans and fires](../firmware/MCBV3/README.md#aim-and-navigation-odometry) from there.
Detections, target state and aim use raw `odom`, because corrections to `map` can jump mid-shot.
See [aim and navigation frames](../ros2_dji_serial_bridge/README.md#aim-and-navigation-frames).

### Node failures

On hardware, `auto.launch.py` handles a node that exits by itself:

| Node | On exit | Why |
| --- | --- | --- |
| all not listed below | restarted after 2 s, at most 100 times, then left dead | Each rebuilds its state from live input. The cap bounds the shared memory that killed nodes leave behind |
| `sllidar_node` | restarted after 2 s, without limit | It exits on purpose while scanning will not start, for example with the lidar unplugged |
| `waypoint_nav`, `nav_route:=pipes` | restarted like the others | It [joins the route](../nav_pkg/README.md#restarting-mid-game) where the robot is. Off the route it sends no goal and logs `NO NAV_GOAL`; the MCB holds the last goal |
| `waypoint_nav`, `nav_route:=square` | left dead | A new process would start a new square at the robot's current position |
| `nav2_planner_host` | restarted like the others | `waypoint_nav` finishes its plan, then drives the fixed route or [holds position](../nav_pkg/README.md#nav2-planner) |
| `mmm` | left dead | A new process would acknowledge a save for a session it no longer has. Restart the stack and map again |

None of these ends the launch, since a stack restart also drops detection and localization, and
navigation can only seed near raw odometry zero. The log names each exit (`process has died`). A
restarted `mcb_relay` sends no correction until localization passes its [startup gates](#mcb_relay)
again; the MCB keeps the last one. Simulation restarts nothing, so a crash shows up in a run.
[`sentry_localization`](../sentry_localization/README.md#node-failures) sets its own nodes' policy.

### match_wifi_guard

`match_wifi_off:=true` starts it. After three consecutive REF_SYS messages with `game_stage == 4` it
writes one request per process, even if the write fails, and never reconnects Wi-Fi. Foxglove and SSH
over Wi-Fi then drop until a reboot. See the
[host setup and restoration](../isaac-ros-startup/README.md#match-wi-fi-disconnect-opt-in).

## MCB Mapping Machine

`mmm` lets the driver map from the controller. It runs with the normal stack; disable it with
`enable_mmm:=false`. Run only one PING coordinator. States, acknowledgments and retries are in the
[wire contract](../ros2_dji_serial_bridge/UART_PROTOCOL.md#ping-id5--mcb-mapping-machine-and-link-check).

**It maps only when the stack runs `localization_mode:=mapping`.** On a normal AMCL boot a
controller start is refused: the MCB goes to Done, which disables drive and stops the indexer, and only an
MCB power-cycle recovers. This is intended. Use `operator_workflow` for mapping sessions.

1. **Start** clears the SLAM graph and creates `map_save_dir/mmm-<count>/`.
2. **Boot capture** needs fresh lidar with constant geometry, raw `/odom`, chassis joints and TF, and
   two stationary seconds. A field session also needs the referee team and raw `/odom` within 0.30 m of
   zero. `seed_explicit_team:=red|blue` replaces the referee for practice; `mmm_room:=true` (the sim
   default) skips both checks and keeps room coordinates. Failure or `mmm_timeout_s` sends 6
   (setup failed), and a new start tries again.
3. **Ready** means parked for two seconds within 0.50 m and 15 degrees of the captured boot. It is lost
   beyond 0.60 m or 18 degrees, on movement, or without fresh TF. Driving away returns to mapping.
4. **Save** from Ready writes a validated `snapshot/`. The robot must stay parked, with raw `/odom`
   within 0.50 m of zero and chassis yaw within 0.03 rad of boot, until it finishes. Any other save goes to
   `incomplete-<n>/`: recovery material, never validated. A failed Ready save, or an incomplete one
   while the MCB may be in Ready, sends 4 to bring the MCB back out of Done.

**An acknowledgment means received, not stored. Keep power on until the log says `MMM SAVE COMPLETE`.**
A lidar geometry change during a session blocks saving until a new start. Registering and deploying the
map stay manual. The [save service](../sentry_localization/README.md#explicit-mapping-snapshots) owns the
bundle format.

`mmm_shutdown_after_save:=true` asks the host to power off after a validated Ready save, through the
[opt-in host mechanism](../isaac-ros-startup/README.md#mmm-shutdown-opt-in). Incomplete saves never do.

## Field-day and room workflow

`operator_workflow` runs the mapping, boot-capture, save, registration and AMCL acceptance steps.
`$SESSION` names one attempt's folder; choose a new name for every attempt.

### Field-day card — keep the robot parked at its start for steps 2, 4 and 5

Before power-on, place the robot on its start mark with the chassis facing +y
(chassis heading π/2 for both teams) and keep it still while the
IMU settles; moving it during settling caused heading drift. After any SWD
flash, power-cycle the MCB before trusting odometry: a warm reset leaves the
Pico I2C dead. MCB power-cycling also reboots the Jetson (shared power); re-sync
the clock, restart the container and begin a new session. Turning the controller
off during a session invalidates that attempt; keep it on throughout.

1. Stop the existing robot service with `sudo systemctl stop thornbots`
   (or stop the manual launch). In a sourced robot-container terminal,
   choose a **new** session and start mapping (keep this terminal open):
   `export SESSION=/workspaces/isaac_ros-dev/maps/oct31-red-01`
   then `ros2 run thornbots_pkg operator_workflow mapping "$SESSION"`.
2. In a second terminal, set the same `SESSION`; check head yaw ≈ 0 with
   `ros2 run tf2_ros tf2_echo root head` (Ctrl-C after checking), then capture **before moving**:
   `ros2 run thornbots_pkg operator_workflow boot-pose "$SESSION"`.
3. Drive ≤0.4 m/s with the head still, covering the whole field
   ([broad-field coverage](../sentry_localization/README.md#broad-field-coverage)). Before crossing rough or
   raised ground: `ros2 run thornbots_pkg operator_workflow pause "$SESSION"`.
   Stop on level ground, let the chassis settle, then `... resume "$SESSION"`
   and keep the head centred and still. Return to the captured start, park the
   chassis and head, and inspect coverage/loop closure and scan/wall overlap.
   Save **before stopping mapping**:
   `ros2 run thornbots_pkg operator_workflow save "$SESSION"`.
4. Register the boot chassis heading in radians. Team comes from
   the captured referee message. **Both teams face +y**, chassis heading π/2:
   `ros2 run thornbots_pkg operator_workflow align "$SESSION" --yaw 1.5707963267948966`.
   For blue, use `oct31-blue-01` as the session in step 1.
   x/y default to the team's contract start. Optional surveyed `--x`/`--y`
   refinements must stay within 0.3 m of the contract team start. Never enter degrees.
5. Stop mapping with Ctrl-C. Park at the live team's contract start. Run:
   `ros2 run thornbots_pkg operator_workflow localize "$SESSION"`.
   Wait for **LOCALIZE PASS**, check RViz scan/wall overlap, and leave it running.
   **FAIL:** stay parked, read the observed/expected pose and fix the cause;
   do not enable autonomous operation on a failed or visually wrong map.

### Room rehearsal and practice

- Room: `mapping "$SESSION" --room`, the same boot and save steps, `prepare-room "$SESSION"`, then
  `localize "$SESSION"`. Mapping, boot and save need no referee. It keeps boot coordinates and makes
  no field registration claim. `localize` puts both team starts on the captured spot and holds the
  idle look.
- Practice field without a referee: `mapping "$SESSION" --no-referee --team red` (or `blue`). Boot and
  save inherit the choice.
- `localize` always waits for a real referee team from the MCB, including in both cases above. An
  explicit team cannot unlock AMCL.

### Operator reference

- Each successful step prints the next command. `check "$SESSION"` and `preflight` also run alone.
- `mapping` and `localize` start Foxglove on port 8765, read-only, and stop it with the launch. Use an SSH
  tunnel if the port is unreachable.
- Use the robot's ROS domain and middleware. The check for an already running stack cannot see another domain.
- Keep the whole session directory. `backup/` autosaves are recovery material, not a validated map.
  Stopping without a save prints a warning and the backup path.
- Saving needs the same live mapping session and `map->root` within 0.15 m and 0.15 rad of boot. Stay
  parked throughout.
- Both teams boot facing +y. **Nothing checks the physical heading**: the wire carries no chassis yaw, so
  registration trusts the pi/2 contract. Check the robot's heading before power-on, and the referee
  configuration against the field. `--yaw` takes radians.
- Mapping and localize use raw wheel odometry; `--rf2o` fuses rf2o and the EKF instead. Raw input keeps rf2o's lidar
  corrections out of SLAM's scan matching, but wheel slip on the robot is untested.
- Field startup checks the referee team and that raw odometry is near zero before it starts the backend.
  It waits for the referee without a deadline. `--no-referee` skips only the referee check.
- Preflight and boot capture reject a lidar whose beam count or angles change between scans.
- A registered map works for either team. Registration resamples the image; thin walls can move by a cell,
  so inspect them. The pose graph stays in its boot frame: never load it as a field graph. Editing the YAML
  yaw instead does not work for AMCL.
- LOCALIZE PASS means the filter converged at the start, not that the map is right. RViz inspection stays
  required. For a longer parked check, in another terminal:
  `ros2 run thornbots_pkg operator_workflow convergence "$SESSION" --hold 30 --samples 20 --max-distance 0.15 --max-std 0.15`.
- After a failed save or doubtful boot capture, keep the session and map again in a new one. After a failed
  localize, stay parked and stop the stack. The fallback without a map is
  `auto.launch.py localization_mode:=none use_rf2o:=false`.
- In simulation add `--sim-time` to mapping, boot-pose, save, localize and convergence, and
  `real_hardware:=false` to mapping and localize. Timeouts always use wall time.

## Parked room health check

Start the normal stack, park the chassis **and head**, then run this passive observer. It only
subscribes: no motion, services or MCB traffic.

```bash
ros2 run thornbots_pkg room_check
# longer drift sample:
ros2 run thornbots_pkg room_check --ros-args -p duration_s:=60.0 -p output_dir:=/workspaces/isaac_ros-dev/evidence
# camera and YOLO rate, capture-to-state latency; show a tracked panel:
ros2 run thornbots_pkg room_check --ros-args -p camera:=true
```

It checks rates and gaps of POSE, head TF, REF_SYS and scans, fixed scan geometry, stamps, rf2o output and
parked drift, and writes a dated `room-evidence/` directory. Exit codes: 0 pass, 1 failed check,
2 collection error.

- **SKIP means unverified**, not passed. `require_referee`, `require_rf2o` and `require_localization`
  turn a missing part into a failure. rf2o is absent by default in the operator workflow.
- Rates and gaps are what this observer received, not proof of loss on the wire. rf2o, SLAM and AMCL drop
  counts are lower bounds, since nodes throttle those logs.
- It tests parked repeatability, not surveyed accuracy.
- The camera block fails with no valid target; it does not invent a latency.
- In sim add `use_sim_time:=true`.

`-p stale_cv:=true` is a diagnostic for lost detections: show a tracked panel, then stop the YOLO launch
yourself while the rest keeps running. It reports whether assigned states stop about 0.6 s after the last
detection while idle looks continue. If you changed `confidence_decay_tau_s` or `clear_confidence`, pass
the same values. It never changes the exit code. The MCB does not gate fire on detection age, so a stale target
is released only by this clear or the MCB's link timeout.

## Chain benchmark

`chain_benchmark` replays detections into the installed selector, tracker and manager at their recorded
pace and prints a Markdown table: time per callback, latency from the detection stamp, drops and peak CPU.

```bash
ros2 run thornbots_pkg chain_benchmark --bag /path/to/bag
ros2 run thornbots_pkg chain_benchmark --synthetic 20    # 20 s of generated 60 Hz input
# record on a robot with a target in view:
ros2 bag record /cv/panel_detections /dji_serial_bridge/ref_sys /tf /tf_static
```

- **Only the Orin's numbers describe the robot.** Synthetic input shows harness and chain cost, not real load.
- The run prints the install prefix it measured. Check it before comparing two tables.
- It uses ROS domain 99 on loopback, so nothing reaches a running relay. Leave the Isaac ROS graph
  running to measure under its load.
- Latency includes the age the detection had when recorded; its own row shows that part. The
  `/cv/target_state` row counts only frames the manager chose to send, so a low `n` there is not loss.
- A `WARNING` line means the host stalled the replay: rerun before blaming the chain.
- An LTTng session sees no callback events from a benchmarked node.
- `--drop-every N` and `--delay-ms X` inject faults to check the harness itself.

## Design

### pose_translator

```
map -> nav_odom -> odom -> root -> head, lidar, camera, muzzle
                            \-> chassis_yaw -> body, wheels, armor
```

| Transform | Owner |
| --- | --- |
| `map->nav_odom` | AMCL or slam_toolbox, in `sentry_localization` |
| `nav_odom->odom` | `odom_tf_broadcaster`: fused position minus raw position at the same stamp, translation only |
| `odom->root` | `odom_tf_broadcaster`, from raw MCB POSE |
| below `root` | `robot_state_publisher`, from `/joint_states` |

- `odom` is raw MCB odometry and is never relocalized. `nav_odom` has the same axes but can jump with
  corrections, so it is not a [REP 105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)
  odometry frame. Navigation cannot rotate the aim axes.
- `root` is heading-fixed, unlike REP 105's `base_link`; rf2o's `fixed_heading` and the EKF assume it.
  Chassis yaw goes out only as the `chassis_yaw` joint (0 until the firmware sends it). The head hangs off
  `root` at the MCB's world head yaw, so a spinning chassis moves neither `root->lidar` nor `root->camera`.
- `vel_x` and `vel_y` are already world-frame.
- `dead_odom_std` widens the `/odom` covariance while the MCB reports its pods dead
  ([`odom_status`](../ros2_dji_serial_bridge/UART_PROTOCOL.md#pose-id2--chassis-pose-and-gimbal-angles) 2).

#### Odometry pods

The CAD import omits the encoder pods; the four `wheel_*` links are drive wheels. The motor-to-CAD yaw
datum is unknown.

### Robot geometry

`urdf/sentry.urdf.xacro` follows the team's CAD.

- `head` +x is the gun's horizontal forward, +y left, and positive head yaw is counter-clockwise. Zero pitch
  is horizontal.
- `camera` is the RGB lens with REP 103 body axes, not optical axes, because detections are deprojected with
  the colour intrinsics.
- `muzzle` is the aiming origin, on the pitch axis between the flywheels. The bore front is 173 mm ahead of it.
- z=0 is the lowest exported wheel, not the settled ground plane.

### lidar_self_filter

The lidar is bolted to the head, so the head's blind sector is fixed in the scan frame and needs no joint
states. Sim uses the same filter; its lidar does not see the robot otherwise.

The mount (`lidar_x`, `lidar_y`, `lidar_z`, `lidar_yaw`, in `head`) and the sector (`lidar_blind_angle_start`,
`lidar_blind_angle_end`, which may cross scan zero) are launch arguments. They have not been measured since
the mount was returned upright: confirm them, the sectors at nose up and down, and the scan height on the robot.

### target_selector

It drops our own team's detections, scores the rest (confidence, closeness to the camera axis, priority
class), groups panels into robots by distance, and keeps one robot until another beats it by a margin for
several frames.

- **With no team known it shoots at everyone, allies included**: before the first REF_SYS, and while
  `robot_id` is 0.
- All of the robot's panels go to the tracker, since one panel per frame breaks its spin estimate.
- Two robots whose nearest panels are within `panel_group_radius_m` merge. This is not solved.
- `robot_track_id` survives short dropouts, but not camera or target motion beyond the 1 m gate.
- It does not use the tracker's prediction, which would need a TF lookup per frame.

### target_tracker

The target is the standard RoboMaster 4-panel armor model in `odom`: centre position, velocity and
acceleration, one panel's yaw, spin rate, two radii and the height offset between the panel pairs.
All four panels share a `class_id`, so spin must come from geometry.

- **Capture time** is the detection stamp less `camera_latency_s`; the camera TF is looked up
  `pose_latency_s` after that. Both are unmeasured. The bridge already removes the frame's wire time, so
  `pose_latency_s` must not include it.
- **TF**: a detection waits for TF to reach its capture time and is dropped with a logged error after
  `tf_max_wait_s`. It never falls back to a newer pose, whose bearing error would be the gap times the
  head's slew rate.
- **Noise** is larger along the camera ray than across it, and grows with range squared, so very distant
  outliers are weighted down rather than rejected.
- **Yaw** comes from the detection's measured normal when it has a good one. A panel seen alone is
  otherwise assumed to face the camera; without that a still target's yaw drifts and aim walks off it.
- **Hypotheses**: filters seeded at several spin rates run side by side and the likeliest leads. A single
  filter can lock onto a wrong spin for good. A still hypothesis pins velocity and spin at zero for a parked
  target, and gives up the lead within a fraction of a second when it moves off.
- **Outliers** are skipped; several in a row restart the position but keep spin and radii.
- The filter resets on a new track id, a backwards stamp, a long gap or such a restart. Empty frames keep
  the model while confidence decays.
- `log_innovations:=true` prints one line per update for tuning.

### target_manager

It decides what the MCB hears about the target: assign, update, refresh or clear. The rules and thresholds
are in the [wire contract](../ros2_dji_serial_bridge/UART_PROTOCOL.md#target-assignment-update-and-clear).

- It runs its decisions on a fixed 5 ms time grid. A late timer catches up, and an estimate first runs the
  ticks due before it, so results do not depend on callback order.
- A refresh needs new detections since the last send, so a dead camera cannot keep a target alive.
- Clear is sent once with no acknowledgment. If it is lost before a same-id reassignment, the MCB's planner
  is not reset.
- A stopped manager is covered by the MCB's 0.6 s link timeout.

#### Propagated YOLO confidence

For each accepted capture of the selected robot, let `q` be the highest confidence among its accepted
panels. The anchor becomes `max(decayed anchor, q)` at that capture time, and confidence at state time `t`
is the anchor times `exp(-(t - capture) / confidence_decay_tau_s)`. The manager continues the same decay.

`target_selector` gates on the raw score but sends confidence 1.0, so on the robot confidence measures only
the time since the last accepted capture: a clear comes about 550 ms after it at the defaults.
Low-score frames would otherwise clear the target several times a second and drop the aim.

### mcb_relay

The only publisher of aim and relocalization to the bridge. CV messages pass through unchanged except
`type_c_based_patrol`, the MCB's patrol permission, which this node owns.

**Relocalize.** AMCL and saved-map SLAM use absolute `/localization/map_odom`. Mapping, blank-map SLAM and
`none` use `/localization/odom`, whose origin is the team start, since those maps have no field reference.
The relay predicts the pose to when the MCB will apply it. The firmware then holds a translation offset; no
yaw correction is sent and raw axes never move. UART latency, read delay and jitter are unmeasured estimates.

Defaults for the gates are in `mcb_relay.cpp` and `mcb_relay_core.hpp`:

- Old, uncertain or non-finite poses are dropped.
- The first absolute fix must stay consistent for a moment and lie near team start plus raw displacement.
  AMCL can settle confidently metres away, and this gate is what rejects it.
- Later fixes must exceed a change threshold, except resends and absolute refreshes. Only absolute fixes have
  a step cap and are dropped beyond a maximum jump, so a large wrong origin needs a plausible pose or an
  operator reset to recover.
- A few resends follow each correction until PING 7 confirms one, and valid absolute data is refreshed about
  once a second. PING 7 has no sequence number, so a late one can stop the resends of a newer fix.
- A backwards clock clears everything. A raw step over 1 m restarts the gates; with reboot recovery on, the
  last fix is kept to judge the next one.

`seed_explicit_team` sets the team start without a referee until a REF_SYS with a robot ID arrives. It does not
unlock [AMCL or saved-map SLAM](../sentry_localization/README.md#initial-field-position).

`/mcb/navigation_odom` is the position the firmware is estimated to hold: raw odometry plus the last sent
offset. `waypoint_nav` uses it so arrival follows what the MCB believes. A dropped fix separates the two
until the next refresh.

**MCB reboot recovery** (`recover_after_mcb_reboot`, default false). A reboot restarts raw odometry at zero
wherever the robot is, so away from team start the start gate then rejects correct fixes. With recovery on,
a first fix near the last held position or offset is accepted too.

**Recovery off does not stop the robot from moving.** A reboot near team start can pass the normal gate, and
a raw step of 1 m or less is not detected as a reboot.

**Leave it off. An MCB reboot also loses the heading and nothing restores it.** The MCB assumes the head faces
+y at boot. If it did not, POSE yaw, pod axes and drive axes are all turned from the field, and the first
RELOCALIZE lets auto-drive move the wrong way. The simulator does not show this. Before turning it on:

1. The heading must be restored or checked after a reboot, before the first RELOCALIZE.
2. REBOOT-heading in [ROBOT_TESTS](../docs/ROBOT_TESTS.md#parked-localization) must pass, including an
   MCB-only reset.
3. Operators must know that recovery never expires and cannot tell that the robot was carried. Restart
   localization after moving a robot by hand.

It helps a parked robot only: while the MCB is silent a moving robot's map pose goes wrong by metres.

### point_to_cv_target

It tells an idle head where to look. Idle points never fire. They permit the MCB's own hit turns
(`turn_to_hit`); the Jetson cannot aim at a hit, because the referee's angle is relative to the chassis and
POSE carries no chassis yaw.

- A target is active from an assigned state until a clear, or 0.6 s without an assigned state.
- Otherwise the look is, in order: the last enemy for 3 s, the gun's own direction for 2 s after a hit
  (whichever of these two is newer), a [lidar track](#lidar-looks), then `idle_direction`: `zone` (the
  enemy's start) or `hold`.
- The look turns at `idle_rate_rad_s` and ignores small bearing changes. Without a muzzle TF it repeats the
  last point; before the first one it sends nothing.
- Set `AUTO_LAUNCH_ARGS="idle_direction:=hold"` on the robot to hold instead of looking at the zone.

**Team starts.** `red_start_x`, `red_start_y`, `blue_start_x` and `blue_start_y` (metres from field centre,
x toward blue's base, y left) are set once here and feed navigation, localization, the relay, the idle look
and map registration. The defaults are the ARCC Season 2 3v3 Starting Zone centres and are not surveyed: put
measured values in `AUTO_LAUNCH_ARGS`. The Spooky Scrim field used (-3.53, -0.426) and (3.53, -0.426).
How they are used: [initial field position](../sentry_localization/README.md#initial-field-position).

#### Lidar looks

`lidar_looks:=true` (default false) lets an idle head look at lidar tracks so the camera can confirm them. It
prefers an enemy track, then a moving one, then the nearest, within 8 m, and finishes a look before
switching. A track the camera cannot settle within half a turn plus 2 s is skipped for 10 s. Looks never
fire or assign a target.

### lidar_tracker

It tracks robots around us from `/scan` for viewing and for [lidar looks](#lidar-looks). Start it with
`enable_lidar_tracker:=true` or `lidar_looks:=true`. Before using it on a robot, do T23 in
[ROBOT_TESTS](../docs/ROBOT_TESTS.md#lidar-and-camera).

- It needs a saved map (`amcl`, or `slam` with `load_map:=true`). A live map contains the robots too, so
  without a saved one it publishes an empty array and warns.
- Returns within `lidar_obstacle_margin_m` of a wall, in unknown space or off the map are dropped. If
  localization is wrong by more than that, walls become tracks.
- The rest are clustered into head-sized groups and tracked in `map`. Position is the visible surface's
  centroid, not the chassis centre. Ids change after a track expires.
- Our own blind sector covers the camera's view, so a track gets no returns while the camera looks at it.
  Tracks coast, then hold, long enough to outlast a look.
- Sweeps during fast head turns are skipped, and points are deskewed across the sweep.

| Label | Marker | Meaning |
| --- | --- | --- |
| `UNCHECKED` | yellow | The camera has not looked, or that look expired |
| `ENEMY` | red | Matched the assigned target. Kept until the track expires or a look finds no enemy |
| `CHECKED_EMPTY` | blue | The camera looked and saw no enemy. Lasts 10 s. A teammate, an unmapped obstacle, or an enemy hidden from the camera |

### Lockstep simulation hooks

All are off by default, and the robot must leave them off. Each acknowledgment topic carries a `Header` so
a bench can hold `/clock` until the chain has caught up.

| Node | Parameter | Effect |
| --- | --- | --- |
| `target_tracker` | `clock_ack_topic` | echoes each `/clock` update once `now()` reads it |
| | `target_state_none_topic` | marks a detection that produced no state |
| | `process_delay_s`, `process_align_s` | runs each update at a fixed sim time after capture |
| | `tf_lookahead_s` | waits until TF is this far past the query, so interpolation repeats exactly |
| `target_manager` | `state_ack_topic` | one ack per input, stamped with the driving frame, not the held model |
| | `consumer_ack_topic` | delays that ack until a consumer has every state it caused |
| | `target_state_none_topic` | marks an input that sent nothing. Pace on `state_ack_topic`, not on this |
| | `tick_ack_topic` | acks each decision tick |
| `point_to_cv_target` | `tick_topic`, `cv_target_none_topic` | marks each publish tick, or each that sent no point |
| | `state_ack_topic` | echoes each consumed state |
| | `allow_latest_tf:=false` | looks TF up at `tf_lookup_lag_s` and `nav_tf_lookup_lag_s` before now; misses are counted on `~/latest_tf_fallbacks` |
| `point_to_cv_target`, `target_manager` | `deterministic_epoch_zero` | starts timers at a true zero `/clock` |
| `mcb_relay` | `message_clock`, `raw_odom_ack_topic`, `relocalize_none_topic` | decides on the sample's stamp; acks odometry; marks a pose that sent no RELOCALIZE |
| `lidar_self_filter` | `latched` | keeps `/scan` for readers that connect late |

An ack from the manager does not prove UART delivery. For that, use the bridge's
[`sim_tx_flushed`](../ros2_dji_serial_bridge/README.md#simulation-capture-metadata), but never wait for it
inside the input gate: that deadlocks. Pace benches on `/cv/tracker/measurement`, not on `/cv/target_state`,
whose publish-time stamp hides a backlog.

## Constraints

- **`recover_after_mcb_reboot`**: keep false until the [heading conditions](#mcb_relay) are met, or the robot can
  drive the wrong way.
- **Stamps** (`target_manager`, `mcb_relay`): forward state and detection stamps unchanged. Restamping makes
  stale data look fresh to the MCB. Only a clear gets a new stamp.
- **Raw estimates**: never connect `/cv/tracker/target_state` to the relay. It bypasses assignment, and the MCB
  trusts what it is sent.
- **Confidence** (`target_confidence.hpp`): use the maximum once per capture. Don't sum panels or build it up
  over frames: they are not independent evidence. Tracker and manager must share one
  `confidence_decay_tau_s`.
- **`model_drift` in `target_manager_core.cpp`**: predict with the MCB's constant acceleration and rigid spin,
  not the EKF's Singer model, or updates are sent for the wrong differences.
- **TF lookups in `target_tracker` and `point_to_cv_target`**: never pass a timeout. It blocks the executor that
  serves `/tf`, and TF falls behind until almost every detection is dropped. The tracker's listener needs its own thread.
- **`process_noise_jerk`**: don't raise it to 20 or more. A spinning panel then reads as a jinking centre and the
  radius slams between its limits.
- **`process_noise_yaw_accel`**: don't go to 15, which breaks the sim's steady-state spin limits, or back to 5,
  which lags a fast spin-up so the target looks still.
- **`BACK_FACING_COS`**: don't tighten it to 90 degrees. Edge-on panels get mis-assigned and a wrong spin holds
  for seconds.
- **`panel_group_radius_m`**: adjacent panels of one robot are 0.38 m apart. At 0.4, noise splits one robot in two.
- **`PanelDetection.corners`**: they carry no plate tilt, since all four share one depth. Use `normal`.
- **`max_std_m` for the EKF fallback in `mcb_relay_core.hpp`**: the EKF's spread reaches about 0.12 m between
  scan fixes even when parked. A lower limit blocks normal fixes.
- **`dead_odom_std`**: keep 0. Raising it lowered the error during a pod freeze in simulation but fixes did not
  recover afterwards, because rf2o still takes the frozen motion as its prior.
- **`/odom` covariance in `pose_translator_node.cpp`**: unmeasured, but it must stay non-zero or the EKF cannot weight
  rf2o against it.
- **`publish_frequency` of `robot_state_publisher`**: keep it above the POSE rate. At the 20 Hz default the lidar's
  TF lags the scan and rf2o reads head motion as chassis motion.
- **`angle_compensate` in `auto.launch.py`**: keep true. rf2o and slam_toolbox need the same beam count every scan.
- **`lidar_stamp_from_first_sample`**: leave false until LIDAR-stamp in
  [ROBOT_TESTS](../docs/ROBOT_TESTS.md#lidar-and-camera) passes. Offsets tuned to the old stamp change with it.
- **`lidar_inverted`**: only for an upside-down mount. It negates scan angles so the `lidar` frame stays z-up.
- **DDS profiles**: with remote DDS off, no profile may list another machine, or discovery leaves this one. Don't
  use `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`: it finds only 4 participants per machine and the stack has more.
  A new robot goes in both `config/fastdds_udp_only.xml` and
  `isaac_ros_common/docker/fastdds_cable.xml`.
