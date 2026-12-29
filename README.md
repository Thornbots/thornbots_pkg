# thornbots_pkg

Hardware interface, robot description, and CV target selection for the Thornbots
ARC 2026 Sentry. It puts `/dji_serial_bridge/pose` (hardware or `sim`) and `/scan` on the graph,
runs `robot_state_publisher` off `urdf/sentry.urdf.xacro` (the `sentry_v2`
CAD's frames, with its meshes in `meshes/sentry_v2/`), publishes raw MCB
odometry as `/odom` and `odom->root`, and turns detections into a raw
world-frame (`odom`) `TargetState` for the MCB's aim planner, plus idle `CVTarget` looks. Fused navigation uses `nav_odom`;
localization backends are in
`sentry_localization/README.md`; game rules are in
`../docs/ARCC_2026_SENTRY_CONTEXT.md`.

## Nodes

| Node | In | Out |
| --- | --- | --- |
| `pose_translator` | `/dji_serial_bridge/pose` | `/odom` (raw wheel odom), `/joint_states`. No TF. |
| `odom_tf_broadcaster` | `/odom`, `/localization/odom` | raw `odom->root` and fused `nav_odom->odom` TF |
| `lidar_self_filter` | `/scan_raw` | `/scan`, head blind sector blanked |
| `lidar_tracker` (off by default) | `/scan`, `/map`, `/cv/target_state`, `/cv/panel_detections`, `/dji_serial_bridge/ref_sys` (team colour), TF | `/lidar/tracks` (robot tracks, `map` frame), `/lidar/markers` (rviz) |
| `match_wifi_guard` | `/dji_serial_bridge/ref_sys` | opt-in host Wi-Fi disconnect request |
| `mmm` | PING, `/scan`, `/odom`, `/joint_states`, referee team, `map->root` TF | PING, SLAM reset and localization save service; opt-in host shutdown request |
| `mcb_relay` | `/localization/map_odom` (mapping/blank-map slam/none: `/localization/odom`), `/odom`, `/cv/target`, `/cv/target_state`, `/dji_serial_bridge/ref_sys`, `/dji_serial_bridge/ping_from_mcb` | `dji_serial_bridge_node`'s `~/relocalize`, `~/cv_target`, `~/target_state`, `/mcb/navigation_odom`; sets `type_c_based_patrol` on both |
| `waypoint_nav` ([thornbots_nav](../nav_pkg/README.md)) | `/dji_serial_bridge/ref_sys`, `/mcb/navigation_odom` | `dji_serial_bridge_node`'s `~/nav_goal` (absolute field waypoint) |
| `target_selector` | `/cv/panel_detections`, `/dji_serial_bridge/ref_sys` (team colour) | `/cv/panel_detection` (one pick), `/cv/panel_polygon` (its corners), `/cv/robot_panels` (that robot's panels) |
| `target_tracker` | `/cv/robot_panels` | `/cv/tracker/target_state` (`TargetState`, odom frame, armor model); `/cv/tracker/measurement` (`Header` of each detection folded in); `clock_ack_topic` if set (bench only) |
| `target_manager` | `/cv/tracker/target_state` | `/cv/target_state` (assign/update/refresh/clear); optional consumed-input and no-send acknowledgments |
| `point_to_cv_target` | `/cv/target_state`, `/dji_serial_bridge/ref_sys`; `/lidar/tracks` with `lidar_looks` | `/cv/target` (`CVTarget`, odom frame, idle look, only while no target is tracked); `tick_topic`, `state_ack_topic` if set (bench only) |

`mcb_relay` forwards outgoing target state, idle looks and relocalization messages to the bridge;
pose translation, target selection and aiming consume the incoming pose/referee
topics shown above. `auto.launch.py` starts the relay with
`real_hardware:=true`; sim's `mcb_*` launches also start it explicitly. It
also starts `waypoint_nav` with `real_hardware:=true` unless
`enable_waypoint_nav:=false`; `nav_route:=square` selects its off-field
[test square](../nav_pkg/README.md#square-test-route). `nav_planner:=nav2` (default `fixed`)
also starts `nav2_planner_host` and drives between the ends of the route on
[Nav2 plans](../nav_pkg/README.md#nav2-planner); it needs `localization_mode:=amcl`, or `slam`
with `load_map:=true`. The MCB follows its
NAV_GOALs only with the remote's right switch up.
`point_to_cv_target` runs in both modes because
`/cv/target` idle looks also feed sim's `cv_head_aim`. The CV nodes each have an enable
arg (`enable_target_selector`, `enable_target_tracker`,
`enable_target_manager`, `enable_cv_target_bridge`) and a ROS-free core for unit tests (`include/thornbots_pkg/*_core.hpp`, or
`armor_tracker.hpp` for `target_tracker`). Runtime nodes are C++ (`src/`);
launch and the operator workflow use Python.

```
/dji_serial_bridge/pose --[pose_translator]--> /odom --[odom_tf_broadcaster]--> odom->root TF
                                           \-> sentry_localization --> /localization/odom --[odom_tf_broadcaster]--> nav_odom->odom TF
                          \-> /joint_states --[robot_state_publisher]--> rest of TF tree
/scan_raw (sllidar_node or sim) --[lidar_self_filter]--> /scan --> sentry_localization (map->nav_odom TF owned by slam_toolbox/amcl there)
TF: map -> nav_odom -> odom -> root
/dji_serial_bridge/ref_sys --[match_wifi_guard, opt-in]--> host Wi-Fi disconnect request
PING / scan / odom / joints / referee / TF --[mmm]--> PING, slam_toolbox/reset, map_autosaver/save_now

/localization/map_odom vs /odom        --[mcb_relay, gated]-------> dji_serial_bridge_node (~/relocalize) --> UART --> MCB
/mcb/navigation_odom + ref_sys         --[waypoint_nav, thornbots_nav]--> dji_serial_bridge_node (~/nav_goal)   --> UART --> MCB
/cv/panel_detections --[target_selector]--> /cv/robot_panels --[target_tracker]--> /cv/tracker/target_state
                                        \-> /cv/panel_detection (one pick), /cv/panel_polygon (rviz/foxglove)
/cv/tracker/target_state --[target_manager]--> /cv/target_state
/cv/target_state --[mcb_relay]--> dji_serial_bridge_node (~/target_state) --> UART --> MCB (plans aim and fire)
/cv/target_state, ref_sys --[point_to_cv_target]--> /cv/target (idle look, odom frame, only with no target)
/cv/target --[mcb_relay]--> dji_serial_bridge_node (~/cv_target) --> UART --> MCB
           \-[sim's cv_head_aim]--> /head_pan_cmd, /head_pitch_cmd (sim only, see sim/README.md)
```

### Node failures

On hardware, `auto.launch.py` handles a node that exits, for any reason, by itself:

| Node | On exit | Why |
| --- | --- | --- |
| `dji_serial_bridge`, `mcb_relay`, `pose_translator`, `odom_tf_broadcaster`, `robot_state_publisher`, `lidar_self_filter`, `lidar_tracker`, `target_selector`, `target_tracker`, `target_manager`, `point_to_cv_target`, `match_wifi_guard` | restarted after 2 s, at most 100 times per launch, then left dead | Each rebuilds its state from live input. A permanent fault costs one process start every 2 s for a few minutes and leaves the other nodes alone. The cap bounds the shared memory that killed nodes leave behind (about 0.5 MB each) |
| `sllidar_node` | restarted after 2 s, without limit | It exits on purpose while scanning will not start, for example with the lidar unplugged |
| `waypoint_nav`, `nav_route:=pipes` | restarted after 2 s, at most 100 times | It [joins the route](../nav_pkg/README.md#restarting-mid-game) where the robot is. Off the route it sends no goal and logs `NO NAV_GOAL`; the MCB holds the last goal |
| `waypoint_nav`, `nav_route:=square` | left dead | A new process would start a new square at the robot's current position |
| `nav2_planner_host` (`nav_planner:=nav2` only) | restarted after 2 s, at most 100 times | `waypoint_nav` finishes the plan it has. If it needs another one meanwhile, it drives the fixed route, or [holds position](../nav_pkg/README.md#nav2-planner) where that is blocked |
| `mmm` | left dead | A new process would acknowledge a save for a session it no longer has. Restart the stack and map again |

None of these ends the launch: a stack restart also drops detection and
localization, and navigation can only seed near raw odometry zero. The launch log
names each exit (`process has died`). After a restart `mcb_relay` sends no
correction until localization passes its [startup gates](#mcb_relay) again; the
MCB keeps the last one. Simulation (`real_hardware:=false`) restarts nothing, so a
crash still shows up in a run. `sentry_localization` sets its own nodes' policy.

### match_wifi_guard

`auto.launch.py match_wifi_off:=true` starts this C++ node; it is off by default,
including in simulation where the MCB emulator starts in battle. It subscribes
to `/dji_serial_bridge/ref_sys` (`RefSysStatus`, SensorDataQoS) and requires
three consecutive messages with `game_stage == 4`. Any other stage resets the
count. Once confirmed it attempts exactly one atomic request per process,
including when writing fails, and never reconnects on match end.
`match_wifi_request_file` forwards to the node's `request_file` parameter.
The ROS-free core tests cover debounce, one-shot behavior, exact contents,
permissions, temporary-file cleanup and a missing parent directory.
See the [host opt-in and request contract](../isaac-ros-startup/README.md#match-wi-fi-disconnect-opt-in)
for installation, Wi-Fi restoration and operational effects.

### MCB Mapping Machine

`auto.launch.py` starts the C++ `mmm` node with the normal stack. Disable it
with `enable_mmm:=false`, including as a launch argument to the manual
[operator workflow](#field-day-and-room-workflow). Only one PING coordinator
may run. The [wire contract](../ros2_dji_serial_bridge/UART_PROTOCOL.md#ping-id5--mcb-mapping-machine-and-link-check)
owns all MCB states, acknowledgments and retry timing.

On start, MMM requires the running `localization_mode` to be `mapping` and
calls Jazzy's `/slam_toolbox/reset` (`slam_toolbox/srv/Reset`,
`pause_new_measurements=false`) to clear the graph inside the live stack.
It creates `map_save_dir/mmm-<system-clock count>/`, then captures `boot.json`
and `session.json` after fixed-geometry fresh lidar, raw `/odom`, fresh
chassis joints and map TF, and at least two stationary seconds. Field capture
also requires the referee team and raw `/odom` within 0.30 m of its (0, 0)
boot start; practice without a referee uses `seed_explicit_team:=red|blue`.
Sim defaults `mmm_room:=true`;
hardware defaults false. `mmm_room:=true` captures room coordinates. Setup
failure or the `mmm_timeout_s` wall deadline sends 6; it never stops the service.
A fresh start after the wire work window creates a new session and resets the
mapping graph and readiness evidence. A start while saving sends 6 without
interrupting the save. Transient invalid scans restart fresh-scan evidence and
the boot stationary window; a real lidar geometry change fails setup and blocks
saves for that session.

The ROS-free `mmm_core` owns protocol bookkeeping, pose evidence and save
selection. Readiness requires TF no older than 0.5 s, `map->root` within
0.50 m and 15° (0.2618 rad) of captured boot to enter, and two seconds parked
within 0.03 m/0.03 rad. Hysteresis retains readiness up to 0.60 m and
18° (0.3142 rad). Leaving the outer limits or losing evidence announces mapping;
a parked return announces ready. The node never mirrors the MCB state machine.

Save requests are acknowledged before asynchronous work. Only the last completed
2 exchange plus a current parked start selects a validated `snapshot/`;
all other saves use distinct `incomplete-<counter>/` directories and are marked
unvalidated. Setup/busy requests are acknowledged without concurrent saves.
[Localization's save service](../sentry_localization/README.md#explicit-mapping-snapshots)
owns graph/image writing and bundle validation. MMM carries boot metadata into
the bundle and guards the parked condition through completion. In field mode,
this save guard allows raw `/odom` within 0.50 m of its (0, 0) boot start, while boot
capture keeps the tighter mark requirement above. Chassis yaw must remain within
0.03 rad of boot during capture and saving. Candidates stay
unvalidated until this guard passes; required files and directories are fsynced
before publishing `snapshot/` or requesting shutdown. Incomplete saves
are recovery material; registration and deployment remain manual steps. A failed
Ready save sends 4 and waits for its exchange before announcing 2 again at start.
So does a save taken as incomplete while the MCB may be in Ready (a 2 completed,
pending or timed out with no later 4): the MCB is in Done until that 4, which
is sent once the incomplete save finishes.

A controller-started MMM outside `localization_mode:=mapping` (a normal amcl boot) is refused: the
Jetson sends 6 and the MCB goes Setup→Done. MMM runs only on sentry, where Done disables drive
(`MappingMachine::canDrive`) and stops the indexer (`SingleIndexerSubsystem::finishRefresh`).
Nothing returns it to Main, and the Jetson will not send 4, so only an MCB power-cycle recovers. This is intended; use `operator_workflow`
for mapping sessions.

Host shutdown is disabled by default. `mmm_shutdown_after_save:=true` writes
`MMM_READY_SAVE_COMPLETE` followed by a newline to
`mmm_shutdown_request_file` only after a successful guarded Ready save.
Install the [opt-in host mechanism](../isaac-ros-startup/README.md#mmm-shutdown-opt-in)
to expose that path inside the container. Missing/unwritable paths are logged;
no shutdown is attempted from the container itself. Incomplete saves never request
shutdown. ACK means receipt, not durable storage; keep power on until saving
finishes. Physical storage/power timing still needs robot acceptance.

The full-stack fake-MCB launch test is opt-in because `sim` depends on this
package. Build `sim`, then rebuild `thornbots_pkg` with
`--cmake-args -DTHORNBOTS_MMM_SIM_TEST=ON` and run `colcon test
--packages-select thornbots_pkg`. It exercises start, ready, driving away,
parked return and validated save using the normal sim/robot entrypoints.
`test_mmm_core` covers protocol loss/retry termination, StartGate hysteresis,
save guards and failure recovery without ROS.

## CV interface

The [TargetState](../ros2_dji_serial_bridge/msg/TargetState.msg) boundary lets
the [aiming bench](../sim/README.md#run-the-tests) replace perception with
perfect state. [target_tracker](#target_tracker) owns correction up to the
state's publish-time stamp; the MCB [propagates and plans](../firmware/MCBV3/README.md#aim-and-navigation-odometry)
from there. Detections, target state and aim use raw,
never-relocalized `odom`, since
`map` corrections can jump mid-shot; `map` is for strategy. See
[firmware/frame coordination](../ros2_dji_serial_bridge/README.md#aim-and-navigation-frames)
and [remaining work](../docs/ROBOT_TESTS.md#moving-aim).

## Build and launch

In a container terminal, build:

```bash
cd /workspaces/isaac_ros-dev
colcon build --symlink-install --packages-select thornbots_pkg sentry_localization
```

In every new terminal, source the overlay:

```bash
source /workspaces/isaac_ros-dev/install/setup.bash
```

The image bakes its own copy of this package into `/workspaces/ros2_ws`, and a
fresh shell sources only that one. Skip the line above and you run the image's
old code instead of your edit. `ros2 pkg prefix thornbots_pkg` should print a
`/workspaces/isaac_ros-dev/` path.

`auto.launch.py` is the only entry point and includes `sentry_localization`'s
launch itself.

```bash
# Real hardware (default): also starts dji_serial_bridge_node and sllidar_ros2, wall-clock time.
ros2 launch thornbots_pkg auto.launch.py

# Sim: start `ros2 launch sim sim.launch.py` first; it provides /dji_serial_bridge/pose and /scan_raw.
ros2 launch thornbots_pkg auto.launch.py real_hardware:=false
```

`real_hardware` also sets `use_sim_time` (true when `real_hardware:=false`),
and setting it false keeps the launch off the real serial devices.
It accepts `true`/`1` and `false`/`0` in any case; other values stop the launch.

`localization_mode` (`amcl` default since 2026-10-30, `mapping`, `slam`,
`none`) picks the `map->nav_odom` owner. Under `mapping`, `load_map` defaults
false (a blank pose graph) and `autosave_map` defaults to
`real_hardware`. `/localization/odom` is published in every mode.
`use_rf2o` (default `true`) controls whether the navigation pose fuses
`/scan_odom` or passes through raw odometry; when enabled it starts
`rf2o_laser_odometry_node` to scan-match `/scan`. The MCB's raw POSE remains
`/odom` regardless.
Both, plus `map_file`, `load_map` and `odom_frame`, pass through to
`sentry_localization`.

Raw aim coordinates use the start-relative, field-aligned wire frame; see
[UART_PROTOCOL message types](../ros2_dji_serial_bridge/UART_PROTOCOL.md#message-types).
Navigation's corrected `nav_odom` does not change raw `odom` or the CV aim
frame.

```bash
ros2 launch thornbots_pkg auto.launch.py real_hardware:=false localization_mode:=mapping load_map:=false
ros2 launch thornbots_pkg auto.launch.py real_hardware:=false localization_mode:=none use_rf2o:=false
```

#### Detection producer

`detection_producer` says who publishes `/cv/panel_detections`. Run exactly one
producer.

- `external` (default): this launch starts none. On a robot the boot service runs
  the [YOLO launch](../realsense-yolov8-nitros-bridge/README.md#full-robot-pipeline)
  beside it; in sim, `sim.launch.py spawn_target:=true` or a bench launch supplies it.
- `camera`: this launch also includes that YOLO launch, with its serial bridge
  off. It needs `real_hardware:=true`, the Isaac ROS packages and the YOLO
  launch's own arguments, such as `engine_file_path`, which pass through. If the
  perception container exits, the whole launch stops. Don't use it while the boot
  service or a second YOLO launch is running.

```bash
ros2 launch thornbots_pkg auto.launch.py detection_producer:=camera \
  engine_file_path:=<engine> decoder:=yolo26
```

`dds_transport` picks the DDS transport per node. On `default`, most nodes use
the container profile (shared memory plus UDP), and six small high-level
publishers (`dji_serial_bridge`, `pose_translator`, `odom_tf_broadcaster`,
`robot_state_publisher`, `target_tracker`, `point_to_cv_target`) are pinned
to `config/fastdds_udp_only.xml`. That pinning buys visibility rather than
throughput: a node on shared memory is nearly invisible to `ros2 topic`/`node
list` run in a shell on the same machine, though other machines see it fine.
Pinning those keeps pose, odom, TF and the CV target greppable from a
robot terminal. `dds_transport:=udp_only` puts every node this file launches
on UDP; it does not reach `sentry_localization`'s nodes or the camera launch.

```bash
ros2 launch thornbots_pkg auto.launch.py dds_transport:=udp_only
```

#### Remote DDS and Foxglove

Defaults: **remote DDS off, Foxglove on** (robot); sim, tests and agent
containers have both off. Off-machine DDS is the `remote_dds` launch argument,
default `$THORNBOTS_REMOTE_DDS` (the robot service sets it from `launch.env`).
Off means discovery stays on the machine: `config/fastdds_local.xml` (shared memory
and loopback UDP, initial peers `127.0.0.1` only) as the default profile, no
`ROS_AUTOMATIC_DISCOVERY_RANGE` or `ROS_LOCALHOST_ONLY` (rcl lets the latter override
the range, which puts shared memory back on pinned nodes; so with `remote_dds` on,
setting it no longer keeps traffic on the machine), and the pinned nodes (and
`sentry_localization`'s two) on loopback-only `*_local.xml` twins of the UDP-only
profiles with `SYSTEM_DEFAULT`. The `LOCALHOST` range is not used: measured
2026-11-06, a 21-node sim stack under it, with or without the profile, timed out
its first lockstep hold, and without it passes (the stack has 37 DDS participants and LOCALHOST peers 4). A peers list
sends discovery to the robots, so off means no Tailscale peers in any profile.
**`ros2 topic`/`node` from a laptop over Tailscale therefore sees nothing
by default**; Foxglove (`ws://<robot IP>:8765`) is the way to look at a robot.
To get cross-machine `ros2` back, set `THORNBOTS_REMOTE_DDS=true` in the
robot's `/etc/thornbots/launch.env` and `sudo systemctl restart thornbots`
(or `remote_dds:=true` on a manual launch). Foxglove is
`THORNBOTS_FOXGLOVE` (`launch.env`, default `true`) for the service and
`operator_workflow`; `sim` launches take `foxglove:=`, default `$THORNBOTS_FOXGLOVE`
or false. A shell inspecting the stack must use the same setting as the stack.

`lidar_serial_port` and `lidar_baudrate` (`/dev/ttyUSB0`, `115200`) configure
the RPLIDAR A2M8 on hardware. `lidar_inverted` (default `false` for the upright
mount) sets the driver's `inverted`, which negates scan angles when enabled so
the `lidar` frame stays z-up for rf2o, AMCL and slam_toolbox.
`lidar_stamp_from_first_sample` (default `false`) sets the driver's
[`stamp_from_first_sample`](../sllidar_ros2/README.md#scan-stamp); leave it off until the
[LIDAR-stamp robot test](../docs/ROBOT_TESTS.md#lidar-and-camera). If the driver
exits because scanning will not start, the launch restarts it every 2 s. The driver uses
`angle_compensate: true` to
keep a fixed angular grid (720 bins on the measured A2M8), required by
rf2o and slam_toolbox. Uncompensated scans vary in beam count.
`lidar_x`, `lidar_y`, `lidar_z` (meters in `head`) and `lidar_yaw` (radians CCW
from head +X) override the lidar TF at launch; defaults use the Oct 26 CAD
translation and robot-measured scan-zero yaw (see [self-filter](#lidar_self_filter)).
`lidar_blind_angle_start` / `lidar_blind_angle_end` (-0.5585 / 1.0123 rad in the scan
frame) set the [self-filter sector](#lidar_self_filter), including across scan zero.
The docstring at the top of
`launch/auto.launch.py` documents only `real_hardware`; the other args are
described in their `DeclareLaunchArgument` `description=` strings.

This package has no rviz config; `sim` does, and `sim.launch.py` opens rviz2
itself. For a hardware run, build `sim` too and then:

```bash
rviz2 -d $(ros2 pkg prefix sim)/share/sim/rviz/config.rviz
```

Stop a launch with Ctrl+C and wait for every node to exit before relaunching;
don't `pkill` individual nodes. Leftover nodes keep publishing TF and make the
next run jitter. `pgrep -af -- --ros-args` lists every running node and should
come back empty (sim's nodes show up too while `sim.launch.py` runs).
Agents stopping backgrounded launches use `kill_launch.sh`: [Docker skill](../.claude/skills/isaac-ros-docker/SKILL.md#helper-scripts-never-hand-rolled-docker-exec).

## Testing

The tests exercise ROS-free cores, real tracker/manager ROS delivery and the
manager/relay/bridge handoff on a PTY. They create their own nodes and need no
running robot or sim stack. `colcon test` includes gtest and pytest lint checks:

```bash
cd /workspaces/isaac_ros-dev
colcon test --packages-select thornbots_pkg --ctest-args -j1
colcon test-result --verbose
./build/thornbots_pkg/test_armor_tracker   # the tracker's gtest alone
```

`test_armor_tracker.cpp` covers the armor EKF, the hypothesis bank, handoffs,
gating and the still hypothesis; `test_target_selector_core.cpp` scoring,
centrality, grouping and hysteresis;
`test_target_manager_core.cpp` confidence and managed send decisions,
`test_target_manager_node.cpp` stamps, clears and acknowledgments, and
`test_target_tracker_node.cpp` real ROS propagation, reset/loss delivery and
the seeded detection-stream measurement. `test_target_handoff_ros.py` checks
the real manager/relay/bridge path with byte-exact assign/clear flags.
`test_capture_stamp_ros.py` runs selector to bridge and checks that the capture
stamp, less `camera_latency_s` once, reaches the UART ages.
`test_chain_benchmark_ros.py` checks the [benchmark's](#chain-benchmark) drop and delay counts.
`test_mcb_relay_core.cpp` covers the relocalize
decision; `test_point_to_cv_target_core.cpp` the latency stat and idle looks;
`test_pose_translator_node.cpp` the stamp, frame,
joint and covariance mapping; `test_point_to_cv_target_node.cpp` the publish tick,
the consumer acknowledgment and the node's subscriptions: `TargetState` and
`RefSysStatus` (idle team/hit events), nothing else. The pytest run is
the ament copyright check of `include/`, `launch/`, `src/` and `test/`, and
the flake8 and pep257 checks of `launch/` and `test/`.
It also runs the ROS-free operator workflow geometry, artifact, convergence
and process-lifecycle regressions in `test/test_operator_workflow.py`.

The localization drift suite is `ros2 launch sim
localization_tests.launch.py`, which launches `auto.launch.py`; see
`sim/README.md`.

## Chain benchmark

`chain_benchmark` replays detections into the installed `target_selector`,
`target_tracker` and `target_manager` at their recorded pace and prints one
Markdown table to paste into a PR: p50/p95/p99 time per callback, latency from
the detection's header stamp, dropped/published counts and peak CPU.

```bash
ros2 pkg prefix thornbots_pkg     # must be the overlay with your edit, see Build and launch
ros2 run thornbots_pkg chain_benchmark --bag /path/to/bag
ros2 run thornbots_pkg chain_benchmark --synthetic 20    # no bag: 20 s of generated 60 Hz input
```

The run prints the prefix it measured; check it before comparing two tables.
**Only the Orin's numbers describe the robot.** x86 and Mac containers do not
predict them. `--synthetic` is deterministic and noise-free,
its table is labelled `SYNTHETIC input`, and it shows harness and chain
cost, not real detection load.

Record the bag on a robot with the normal stack up and a target in view (no bag
of real 60 Hz detections exists yet):

```bash
ros2 bag record /cv/panel_detections /dji_serial_bridge/ref_sys /tf /tf_static
```

- **Isolation:** the nodes run on ROS domain 99 (`--domain` changes it), loopback
  only, so nothing reaches a running stack's `mcb_relay`. An occupied domain
  is refused. Leave the Isaac ROS graph running to measure under its CPU load.
  Watch the GPU with `tegrastats` alongside; the CV chain itself uses none.
- **Stamps:** every header is shifted by one constant to the replay time, so
  latency includes the age the detection had when recorded; the
  `header stamp -> replay publish` row shows that part. The end of each interval
  is the DDS source timestamp of the output.
- **`/cv/target_state` row:** counts only frames the manager sent, by update or
  refresh, so it includes its [send policy](#target_manager)'s wait and `n` below
  the frame count is not loss. The tracker row covers every frame.
- **Drops:** messages published to a node minus callbacks it ran. The tracker's
  latency row also counts frames lost to missing TF.
  A `WARNING` line means the host stalled the replay itself: rerun it quieter
  before blaming the chain.
- **Callback time:** `libcallback_timer.so`, preloaded by the harness, stands in for
  the ros2_tracing tracepoints rclcpp already calls. The nodes are the production
  binaries and load nothing in a normal launch. It needs no LTTng session, but
  an LTTng session sees no callback events from a benchmarked node. Tracker work can also run
  in its 5 ms timer, when a frame waited for TF.
- **CPU:** the highest 1 s window; per node as a share of one core.

`--drop-every N` withholds every Nth frame after counting it as published, and
`--delay-ms X` sleeps in the selector's callback. Use them to check the harness
on a new machine; `test_chain_benchmark_ros.py` does so on every `colcon test`.

## Notes

Design rationale, kept here so in-code comments stay short.

### pose_translator

The TF tree is `map -> nav_odom -> odom
-> root`: raw MCB POSE supplies `/odom` and `odom->root`, while localization
provides the fused navigation pose and `map->nav_odom`. The broadcaster
interpolates raw position at the fused pose stamp to publish translation-only
`nav_odom->odom`; navigation cannot rotate the aim axes. It does not substitute
latest data or extrapolate. A backwards stamp or a discontinuous raw POSE step
clears raw history and pending navigation samples. Team selection preserves
the raw zero origin, as defined by the [wire owner](../ros2_dji_serial_bridge/UART_PROTOCOL.md#message-types).

`nav_odom` is an extra navigation reference whose axes stay aligned with raw
`odom`, matching the MCB's translation-only offset. Its pose can change with
navigation corrections; it is not the continuous odometry frame described by
[REP 105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst).
Raw `odom` retains that role after startup initialization.

Nobody has measured raw odom covariance. The placeholder is 1cm stddev on
position and velocity, everything else zero. It has to be non-zero so the
navigation EKF can weight `/scan_odom` (rf2o) against the raw POSE input.
Unset fields (z, roll, pitch, yaw) stay 0; `odom0_config` in `ekf.yaml`
fuses the adapter's explicit fixed navigation heading and excludes raw position.

While the pods are unreadable the firmware holds its last `x/y/vel` and sends
[`odom_status`](../ros2_dji_serial_bridge/UART_PROTOCOL.md#pose-id2--chassis-pose-and-gimbal-angles)
2. `dead_odom_std` (default 0: keep 1 cm; also an `auto.launch.py` argument) sets the xy
position and velocity stddev for those samples only, so a large value such as 10 leaves the
EKF on rf2o. Keep it at 0 until rf2o's prior is fixed: in six simulated 6 s freezes per
setting, 10 cut the peak navigation error during the freeze from about 0.18 m to 0.09-0.13 m,
but no run had correct fixes again 11 s after the pods caught up, against four of six at 0.
Values, stamps and joints pass through unchanged. Codes 1 and 3 carry live
drivetrain odometry and keep the normal covariance. rf2o reads `/odom` motion as its
scan-match prior and ignores covariance, so this does not stop it using frozen motion, or
the raw step when the pods catch up.

The adapter does not transform `/odom` yaw through EKF-derived TF. Its fused
navigation pose is `nav_odom`; it does not replace raw `/odom` or
`odom->root`.

`root` is heading-fixed, a deviation from REP 105's body-fixed `base_link`,
as rf2o's `fixed_heading` and the EKF assume.
`RobotPose.chassis_yaw` (0 until the firmware sends it) goes out only as the
URDF's `chassis_yaw` joint, which turns `body`, the wheels and the armor
under `root`. The head hangs off `root` with `headlink` at the MCB's world
head yaw (both joints turn about +z, counter-clockwise from above like
`head_yaw`; they turned about -z until 2026-10-03, which mirrored the camera
whenever the gimbal was off zero), so `root->lidar` and `root->camera` don't depend on chassis yaw,
and a spinning chassis can't reach localization. `robot_state_publisher`
publishes every POSE joint state (90 Hz); its 20 Hz default left the head
TF up to 50 ms behind each lidar scan, and rf2o read the head's swing in
that gap as chassis motion ([rf2o grading](../sentry_localization/README.md#configrf2oyaml)). `vel_x/vel_y` are the
MCB's world-frame velocity, so they need no rotation either. Not REP-105's
body-fixed `base_link`: nothing on the robot needs one yet, and a turning
`root` would mean freeing rf2o's heading and fusing a yaw into the EKF.

#### Odometry pods

The motor-to-CAD yaw datum is unknown, so source-part/channel labels are conditional.
The pods were omitted from the imported model; its four `wheel_*` links are
drive wheels, not encoder pods.

### target_selector

Team colour comes from `RefSysStatus.is_on_blue_team`: on blue it drops class
IDs 0-3, on red 4-7. With no colour given it passes every detection through
and shoots at all targets, allies included: before the first `RefSysStatus`
(always, in sim without a referee), and while `robot_id` is 0. That's
taproot's `RobotId::INVALID`, which the MCB sends until the referee assigns
an ID, with the blue bit reading 0, so the colour bit alone would read red.

Scoring is ported from the old C++ `detection_picker_node`: confidence +
`center_weight`*centrality + `priority_class_bonus` for `priority_class_ids`,
with `min_score` gating raw confidence only. Two things changed.

Centrality is now 3D. Pixel distance from image centre means nothing after
depth, so `centrality_3d()` uses bearing off the camera's +X axis: 1.0 at
boresight, 0.0 at `centrality_max_angle_rad` (45 degrees, about half the ~87
degree HFOV). Points behind the camera (`x<=0`) score 0.

Grouping is single-linkage at `panel_group_radius_m` (0.5). Adjacent panels
on one robot are `hypot(0.30, 0.24) = 0.384m` apart (opposite pairs
0.48-0.60m, never visible together). It was 0.4, and with 3cm detection noise
that split 43% of two-panel frames into two robots in sim (2026-09-17), which
starved the tracker of the second panel. Two robots whose nearest panels are
within 0.5m will merge; nobody has fixed that. Centroid linkage would instead
split one spinning robot as its centroid wanders. Clustering runs in camera
frame, which is metric because every panel in a `PanelDetectionArray` shares
one camera pose.

Every panel of the winning robot also goes out on `/cv/robot_panels`,
winner first, for `target_tracker`. The per-frame pick flips between two
visible panels, and one panel per frame drops the armor model's spin lock.

Hysteresis is per robot, since a spinning robot's panels vanish every
0.5-1s (145 degree exposure cone, 1-2Hz spin) and panel stickiness would
delay correct handoffs. `RobotHysteresis` keeps the incumbent's last centroid;
the nearest cluster continues it, and one challenger must win by `switch_margin`
(0.3) for `switch_hold_frames` (5) consecutive frames. The challenger is also
followed by position (cluster keys change between frames), so a different
robot, or a frame without it, restarts the count. Acquisition is immediate when there
is no incumbent or the nearest match is beyond `gate_radius_m`.
Empty detection frames leave the incumbent and its `robot_track_id` unchanged;
reappearance within the default 1 m gate retains the ID, including after a
short detection dropout. Camera/target motion beyond that gate can create a new ID.

The selector doesn't use `target_tracker`'s predicted centre. That would help
single-panel handoffs, but `/cv/target_state` is in `odom` and clustering is
in camera frame to avoid a per-frame TF lookup. Wiring it in means
transforming the prediction every frame or clustering in `odom`, both real
design changes. The last-centroid hold is a zero-order stand-in that is weaker
across long handoff gaps.

### target_tracker

The filter runs in `odom`. `root` moves with the sentry, which breaks constant
velocity under acceleration, and the camera also rotates with the gimbal.
`lookupTransform(odom, camera, capture + pose_latency_s)` corrects both.
`auto.launch.py` exposes `pose_latency_s` and `camera_latency_s` for
capture-time calibration. E2E's PTY fixture sets `pose_latency_s` to zero; its
hardware default remains the unmeasured 10 ms.
Capture time is the detection stamp less `camera_latency_s` (0, unmeasured):
the EKF updates at capture, and the TF lookup asks for the camera there. `pose_latency_s` (0.01, unmeasured, inside the documented 3-25ms range)
covers the delay `dji_serial_bridge_node`'s stamp leaves in:
`RobotPose` is stamped with the last-byte read time less the frame's wire
time, so USB-serial/read buffering and the MCB's sample-to-send delay remain
([UART_PROTOCOL](../ros2_dji_serial_bridge/UART_PROTOCOL.md)). Sweep it on
hardware; the bridge already removes wire time, so don't add it here.

A missing transform logs an error and drops the detection, with no stale or
zero fallback. In sim `robot_state_publisher` is always up, so a silent
fallback would hide a broken TF tree until competition.

A transform that is only behind is waited for. Each detection queues until
TF covers its capture time, then updates the filter with the camera pose from
that moment. After `tf_max_wait_s` (0.25) it is dropped and the gap logged.
It is never matched to the newest camera pose instead: the bearing error
would be the gap times the head's slew rate. That fallback was the rule
until 2026-09-25, and the gz estimation bench logs showed it using poses 0.12-0.25 s stale
while the head tracked a moving target. Every 5 s the node logs how long
detections waited, how many it dropped, and the sim time from capture to
the filter update. Waiting detections are retried every 5 ms of wall time,
not sim time: the estimation bench's `bench_world` holds sim time until this node has folded
in each frame's detection, so a sim-time retry would never fire.

`TargetState` is stamped at publish time, so it can't show a backlog: a
tracker ten frames behind still publishes "now". `/cv/tracker/measurement`
echoes each folded-in detection's header, and `bench_world` paces on that.
Pacing on `/cv/target_state` let the tracker sit 0.12-0.21 s behind at
`real_time_factor:=0` (2026-09-26), its KeepLast(10) queue full.

The publish-time stamp is `now()`, which reads `/clock` on its own thread,
so a detection arriving just after a `/clock` update could be stamped with
that tick or the one before, and repeat runs of the estimation bench
diverged. With `clock_ack_topic` set (the bench sets
`/cv/tracker/clock_ack`; off by default), the node echoes every clock
update once `now()` reads it, and `bench_world` sends a step's detections
only after the echo of the last tick arrives.

The estimation bench's input-consumption and no-send markers belong to
[target_manager](#target_manager); the sim stand-in owns aim ticks and
managed-model consumption acknowledgments (see its
[interface](../sim/README.md#mcb-aim-stand-in)). Publication on separate
DDS topics alone does not establish consumer completion.

Every TF lookup in `target_tracker` and `point_to_cv_target` is
non-blocking. `/tf` is serviced by the same executor as the detection
callback, and `Buffer.lookup_transform(timeout=...)` sleeps in a wall-clock
loop, so a 50ms wait per ~60Hz detection starved `/tf`. The buffer then fell
0.6-1.7s behind detections that TF itself was ~60ms ahead of, and the tracker
dropped nearly everything (2026-09-17, measured against a separate listener
on the same run). So `target_tracker` spins its listener on its own thread:
rclcpp's `TransformListener(spin_thread=true)` gives `/tf` a callback group
and executor of its own (rclpy's added the whole node to a second executor,
so the Python node used a separate `target_tracker_tf` node). A lookup that
fails while TF is behind waits; one that fails after TF caught up is retried
once before the detection is dropped, since the listener thread can catch up
between the two (2026-09-28: ~20 needless drops a run at ~27x).

The target is a 4-panel armor model, the standard RoboMaster anti-spin
tracker (rm_auto_aim's) reduced to position-only detections. On hardware
`class_id` is the robot's team and plate, the same on all four panels, so spin
can't come from handoffs; it has to come from geometry. The old `SpinDetector`
counted `class_id` changes and only worked because the emulator faked them.

`ArmorEKF` state is the centre's position, velocity and acceleration
(3-vectors at `POS`/`VEL`/`ACC` in `armor_tracker.hpp`), the tracked
panel's normal yaw,
spin rate `w`, both panel pairs' radii and the tracked pair's height `dz` above
the centre, with the other pair's height at `-dz`. Both radii carry covariance
and receive radius process noise, including while their pair is hidden. A
panel measures `centre + r * (cos yaw, sin yaw, 0) + (0, 0, dz)`. Only the
two pairs' difference is observable, so the centre is their mean height;
`dz` starts at 0 (0.05 m std), drifts at `q_dz` (0.005 m/sqrt(s)) and clamps
to +-0.15 m. Each detection
first associates to the nearest of the four predicted panels, skipping those
facing more than ~107 degrees from the camera; `k != 0` is a handoff, stepping
yaw by quarter turns and, on odd `k`, swapping radii and their covariance
rows/columns and flipping `dz` with its cross-covariances. Both radius bounds
and the height bound are enforced after position and facing-yaw updates.
A cut at exactly 90 degrees
mis-assigned edge-on panels whenever the camera moved 10cm and held a wrong
spin for seconds. `PanelDetection.corners` stay unused:
`roi_depth_node.cpp`'s `deprojectDetection()` puts all four at one
`mean_depth_m`, so real corners carry no panel tilt. Plate orientation
arrives instead as `normal`/`has_normal` (below).

Noise: `R`'s stddev along the camera ray is
`meas_noise_base_m + meas_noise_range_coeff * range_m^2` (depth error grows
with z^2); across it, `meas_noise_lateral_m` (0.04). `process_noise_accel` (2.0 m/s^2) drives the
centre, `process_noise_yaw_accel` (10.0 rad/s^2) the spin rate,
`process_noise_radius` (0.02) the radius, which clamps to 0.18-0.45m. These
came from a sweep against an emulator-shaped target; higher yaw noise lets a
jinking target's translation leak into `w`. The yaw noise was 5.0 until the
`mcb_match` ghosts' 20 rad/s^2 spin-up: half a second after the ramp, 5.0 was
still about 9 rad/s short, so the sentry shot during drive at a target it
believed still. 10.0 halves that lag and keeps every estimation limit that 5.0
meets; 15.0 broke the steady-state `yaw_rate_rad_s` limits.

`radius_prior_std` controls the initial radius uncertainty around
`panel_radius_m`, including bank reseeds. Position reacquisition that keeps
spin also keeps the learned radius uncertainty. `log_innovations` enables
one diagnostic line per updated detection: capture time, track, panel count,
lead hypothesis, associated panel, result (update/outlier/reacquire = 0/1/2),
pre-update residual/NIS/log determinant and post-update spin/radii/score.
It is off by default; parameter defaults live in `src/target_tracker.cpp`.

Acceleration is a Singer model: it decays over `accel_time_constant_s` (1.0)
and `process_noise_jerk` (3.0 m/s^3) drives it. From panel positions alone a
filter can't separate the centre accelerating from the panel spinning faster
than one spin period, so a loose model (jerk 20 and up) explained the 43 m/s^2
centripetal swing of a 2Hz panel as a jinking centre and slammed the radius
between its clamps. At jerk 3 it tracks the target's 6 m/s^2 braking at the
path ends. `acceleration` is published.

A panel seen alone faces the camera: its neighbours sit 90 degrees round, and
one within the detector's ~75 degree cone would be seen too. So a frame with
one panel also measures the tracked panel's yaw as the bearing to the camera,
+-`single_panel_yaw_std` (0.3 rad). Without it a still target's yaw was
unobservable and random-walked a quarter turn in 30 s, and since
the MCB rebuilds the facing panel from centre, yaw and radius, it
aimed up to 0.4 m off a target that never moved.

A detection with `has_normal` (`use_measured_normal`, on by default) also
measures its associated panel's yaw directly: the camera-frame normal is
rotated by the same TF as the position and its horizontal part's `atan2`
updates `yaw` (residual wrapped to +-pi) with std
`max(normal_yaw_std, normal_yaw_std_floor)` (floor 0.05 rad). Normals within
~17 degrees of vertical are skipped. It replaces the facing update for that
panel unless its std is at least `single_panel_yaw_std`: near head-on PnP yaw
is weak (`roi_depth_node` reports up to pi there), and such a normal used to
displace the facing prior and leave a still plate's yaw nearly unmeasured. It
also runs on multi-panel frames, so spin comes from each panel's
own yaw rate as well as its sweep. The yaw NIS is gated at `normal_gate_nis`
(10.83, chi-square(1) 99.9%): IPPE's mirrored pose reflects the normal about
the line of sight, landing twice the view angle off, so a flipped plate seen
obliquely is skipped (and the facing update used if the panel was alone);
near head-on the two solutions agree anyway. The node logs accepted and
rejected counts every 5 s. Without `has_normal` behaviour is unchanged.
The bank still ranks spin hypotheses on position alone; a normal only
updates the filters that accept it. The first detection of a track seeds
from the facing assumption; its normal is not used.

Innovation gating: a normalised innovation over `gate_nis` (16.3, 99.9% for 3
dof) is skipped, and `max_outliers` (3) in a row re-seed centre, velocity and
yaw from the panel while keeping `w` and the radii. Sim's `target_driver`
reverses instantly at each end of its path, which otherwise wrecked `w`.

`ArmorTracker` runs five `ArmorEKF`s seeded at `w` = 0, +-7, +-13 rad/s
(1-2Hz both ways) on every panel and publishes the lead, scored by an EWMA of
negative log-likelihood (NIS + log det S). NIS alone rewards the loosest
model, whose wide S shrinks every innovation. A single filter fed 15cm noise for its first second,
as when sim's head slews in from rest, locked onto a wrong spin for good on 6
of 10 seeds; the bank recovered on 9. The lead changes only once a challenger
beats it by `switch_margin` (1.0) for `switch_after_s` (0.5), since a noise
burst briefly favours a collapsed-radius wrong-sign hypothesis. A hypothesis
trailing the lead by `reseed_margin` (3.0) for `reseed_after_s` (1.0) is
re-seeded from the lead's centre and yaw, with its own spin prior and fresh
radii.

A sixth, still hypothesis (`still_hypothesis`) covers a parked,
non-spinning target: velocity, acceleration and `w` pinned at exactly 0,
the centre and yaw random-walking at `still_process_noise_pos` (0.02
m/sqrt(s)) and `still_process_noise_yaw` (0.05 rad/sqrt(s)). The moving
filters read a still target's noise as motion (velocity p95 0.19 m/s on
the gz estimation bench), which the aiming path turned into lead. The still filter
takes the lead at a 0.25 margin rather than 1.0, since it wins by only
~0.6 per sample, and hands it back once a CUSUM of the per-sample
log-likelihood ratio against the best moving filter passes
`still_exit_llr` (15). A single gated detection adds ~13, so one misfire
can't knock it out. On the gz estimation bench the parked cells read velocity and spin
exactly 0 and facing-panel p95 1.3 cm (flat), from 4.1 cm. A target that
pulls away at 6 m/s^2 is handed over after about 0.23 s, with up to 9 cm
error in between (4 cm without the still model); that came from a
unit-test probe, and the estimation bench has no drive-off cell to confirm it yet.

The filter resets on a `robot_track_id` change, backward capture time, a
`track_max_gap_s` gap or outlier-driven position reacquisition. It publishes usable models from the first accepted capture
on `/cv/tracker/target_state`, with accepted-capture `update_count`, explicit
`selected_track` and `reset` status. Empty frames retain the model and evidence
stamps while confidence decays; a gap retirement publishes an unusable reset
status. The selector forwards empty frames. Rejected/outlier detections never
refresh confidence or the contributing capture stamp. Status-only inputs identify
the driving frame separately in `input_stamp` for lockstep no-send acknowledgments.

Each model is `ArmorTracker::predicted()` at its state stamp, carrying predicted
covariance too. `panel` is the latest accepted measured position for diagnostics,
`radius` both pairs' radii, `z_offset` `[dz, -dz]`, and `acceleration` the centre's.
See the [CV interface](#cv-interface) for correction ownership.

<a id="target_manager-proposed"></a>

### target_manager

The C++ target manager sits between
`target_tracker` and `mcb_relay`, with a ROS-free core and source-declared tuning
parameters. The [wire contract](../ros2_dji_serial_bridge/UART_PROTOCOL.md#target-assignment-update-and-clear)
is the maintained home for assignment confidence, update triggers, refresh
cadence, clear semantics and their initial values. The
[MCBV3 planner](../firmware/MCBV3/README.md#mcbv3-aiming-planner)
owns continuous chase, shot windows, alignment and ballistics.

Topic flow:

```text
/cv/robot_panels -> target_tracker -> /cv/tracker/target_state
  -> target_manager -> /cv/target_state -> mcb_relay -> UART bridge -> MCB
                                      -> point_to_cv_target (idle selection)
```

`/cv/target_state` is the managed assignment boundary. Launch remaps the tracker's
raw output to `/cv/tracker/target_state`; raw estimates must not bypass the
manager into the relay. Estimation diagnostics and `/cv/tracker/measurement`
remain tied to every estimator update, including updates that send no managed
state. Truth-state aiming fixtures feed the manager's input too, so they test
the same handoff; the sim stand-in consumes the managed output.

The tracker folds in every detection and publishes estimates with
their measurement provenance, propagated YOLO confidence and covariance. It exposes
explicit selected-track/reset status to the manager; assignment has no
two-update requirement. No observation means confidence
decay, not an immediate clear on a single empty frame. Explicit retirement,
filter resets and track-id changes reach the manager even when the tracker
produces no usable model, including a switch whose transform is unavailable.
Track switch clears an old assignment
immediately if the replacement is still below the assign threshold; a confident
replacement can be assigned in the same callback. A confident same-id filter
reset emits clear before reassignment so the firmware resets its planner too.
Panel handoffs preserve robot identity.

The manager owns the last emitted model and its true state time, the current
candidate, and whether an assignment exists. On each estimate it
evaluates confidence first, then the protocol's drift/identity send rules. Its
refresh/decision ticks evaluate decaying confidence on a 5 ms grid of clock time,
each at its grid time: a late timer callback catches up, and an estimate first runs
the ticks due by its own time, against the previous estimate, so decisions do not
depend on callback order. A refresh due at an estimate's own stamp therefore forwards
the previous model, as it would had the timer run first. An
estimate is decided no earlier than its stamp, since this node's clock can trail the
tracker's. `tick_ack_topic` (lockstep simulation only) acknowledges each tick. A stale input is never made confident by publishing it again.
A refresh requires new contributing measurement evidence since the previous emitted
model; if input stops, send no repeated model to keep a dead tracker alive.
Confidence crossing the clear threshold or an explicit loss event clears the
assignment immediately on that evaluation; a stopped manager/tracker is also
bounded by the MCB's link timeout. Finite covariance remains only a numerical
sanity check, with no magnitude gate.
There is no manager dwell timer and no independent detection-age fire gate.

Carry model and detection stamps through unchanged when forwarding an estimate;
only actual model/covariance propagation advances state time. The manager
forwards estimates without predicting outgoing state, retaining their covariance
and state stamp; only its drift comparison uses constant-acceleration prediction.
Clear is a newly created decision stamped at that decision time. `mcb_relay`
keeps patrol-policy ownership and forwards clear without converting it into a look point. The bridge
does not contain any assignment policy.

`point_to_cv_target` consumes this assignment/clear boundary, remembers the
last assigned enemy, and resumes idle selection immediately on clear. It uses
the protocol's receipt-based 0.6 s assignment link deadline for a missing manager,
rather than a detection-age hold. Idle points never fire. The manager runs in
normal and sim launch paths with the same DDS profile as the other CV nodes.
For a per-input lockstep gate, set
`state_ack_topic:=/target_manager/frame_ack` (`std_msgs/msg/Header`). Every processed
input gets exactly one ack, whether it sends nothing, assigns, updates, refreshes
a held model or clears. The ack uses `input_stamp` (or `detection_stamp` for fixtures
without input provenance), retaining the input model's frame. In particular, an
empty frame that triggers a refresh gets its current input capture stamp in the
ack while the outgoing TARGET_STATE retains the held model's true state stamp.
Timer evaluations do not create input acks.

The frame ack follows the manager's publish calls. With `consumer_ack_topic` set,
it waits for one ordered consumer to acknowledge every state emitted through that
input, including both sends on same-ID reassignment. Connect the consumer before
inputs start. For coordinated UART, use
`consumer_ack_topic:=/dji_serial_bridge/tx_ack/target_state`: the barrier counts
decisions rather than comparing their model stamps. This establishes bridge queue
handoff with `sim_tx_queue`; the coordinator then flushes and waits on
[`sim_tx_flushed`](../ros2_dji_serial_bridge/README.md#simulation-capture-metadata).
Waiting for that flush inside the input gate would be circular. A frame ack alone
does not establish UART delivery.

Setting
`target_state_none_topic:=/target_manager/skip_ack` enables a `std_msgs/msg/Header`
for every input frame that sends nothing, using that same driving capture stamp.
Assignments, updates, refreshes and clears do not emit a skip. Use the all-input
frame ack for detector pacing; a skip alone cannot acknowledge a held-model send.
All acknowledgment parameters default to empty. With them disabled, there are no
fixture publishers/subscribers, acknowledgment headers or consumer counters to
maintain on the robot.

Core/unit coverage exercises YOLO score propagation, decay and hysteresis
boundaries, nonfinite data, confidence loss/clear, reassignment, track switches,
panel relabeling, MCB-model drift at a common timestamp, suppressed updates,
refreshes and stopped input. ROS coverage establishes stamp preservation,
empty/reset delivery, relay/bridge clear translation and lockstep progress.
Validate tuning with the real estimator path; do not substitute an offline
tracker copy. Deploy with matching firmware, bridge and sim integration. Measurements are
recorded in [the handoff investigation](docs/target-handoff-2026-11-12.md).

#### Propagated YOLO confidence

Maintain this confidence definition in the tracker, independently of EKF update
count and covariance magnitude. For each newly accepted capture of the selected
robot, let `q` be the maximum finite confidence of the panels actually associated
with that robot and accepted into its tracker update, bounded to `[0, 1]`. Use
the maximum once per capture; do not sum correlated panels or compound evidence
over repeated frames. Refresh the anchor to `(max(C(capture_time), q), capture_time)`,
so a low-score frame never lowers a fresher high score. Rejected/outlier
detections do not refresh it.

`target_selector` gates and scores on the detector's raw score (`min_score`,
kept on `/cv/panel_detection`) but sends `confidence = 1.0` on
`/cv/robot_panels`, so on the robot `q` is 1 and confidence measures time since
the last accepted capture. The 2026-12-06 sentry bag (run 301) showed
low-score frames and ~110 ms capture lag clearing the target several times a
second; each clear dropped the aim to the idle height. The manager reads
`TargetState.confidence` from `/cv/tracker/target_state`; this already carries
capture-to-state-time decay.

At state time `t`, publish `TargetState.confidence = q * exp(-dt / tau)`, where
`dt = max(0, t - capture_time)` and the initial decay time constant `tau` is
**0.60 s**. The capture time is the latency-corrected contributing detection
stamp, not receipt/publish time. Panel handoffs keep the robot's anchor; new
robot identity, tracker reset or backward clock jump clears it. No accepted
detection means exponential decay toward zero, never a timer-driven confidence
refresh. With `q = 1`, confidence falls to the 0.40 clear threshold about 550 ms
after the last accepted capture.

The manager continues this same decay from the input's carried state time:
`C(now) = input.confidence * exp(-max(0, now - input.header.stamp) / tau)`.
This is continuation of the same exponential, not a second decay of elapsed
capture time. It crosses the wire as the model's confidence at its carried
state stamp; the MCB does not gate shots on it. The wire contract owns the
[assign/clear thresholds and finite-data check](../ros2_dji_serial_bridge/UART_PROTOCOL.md#target-assignment-update-and-clear).

The shared ROS-free decay calculation lives in
`include/thornbots_pkg/target_confidence.hpp`. `confidence_decay_tau_s` is declared
in `src/target_tracker.cpp` and `src/target_manager.cpp`, fed from one launch
argument so they cannot use different decay constants. `assign_confidence` and
`clear_confidence` are declared in `src/target_manager.cpp`; configuration is
rejected unless `0 <= clear_confidence < assign_confidence <= 1` and
`tau > 0`. Defaults live in those source declarations.

### mcb_relay

The bridge stays a pure UART/DJI translator. In AMCL and saved-map SLAM,
`mcb_relay` consumes absolute `/localization/map_odom` in `map`, not the drifting
local EKF estimate. `auto.launch.py` selects team-start `/localization/odom`
in `nav_odom` for mapping, blank-map SLAM and `none`: their maps do not establish
an absolute field reference. Mapping retains its local-zero map and field-start
navigation independently. It does not claim a global drift correction.

`Relocalizer` interpolates raw `/odom` at the input stamp, predicts raw motion
to estimated firmware application time, and rotates **that displacement** by
the global pose's yaw. It adds the rotated displacement to the absolute pose.
Firmware then holds a translation offset from its current raw position; no yaw
correction is sent, and raw POSE/CV axes never move. `nav_odom->odom` remains
translation-only. The outgoing point is labelled `map` for absolute input,
`nav_odom` for the fallback, and stamped with predicted application time.
UART drops the stamp. Outbound UART latency (5 ms), firmware read delay (2 ms)
and latency spread (3 ms) remain unmeasured robot timing estimates.

The proposed AMCL policy is subject to review; defaults live in the node/core:

| Gate | Proposed value | Purpose |
| --- | --- | --- |
| Maximum xy std | 0.35 m | largest covariance eigenvalue, including speed/latency and prediction yaw uncertainty |
| Pose/raw age | 0.2 s | reject stale data and poses more than 0.05 s in the future |
| Startup | 0.1 s within 0.15 m offset spread; at most 1.0 m from team-start + raw displacement | require a valid referee-selected start and plausible stable field fix, even at zero offset |
| Correction trigger | max(0.10 m, 0.5 × std) | avoid small updates without allowing a 3-sigma AMCL deadband |
| Offset jump | 1.0 m | reject large discontinuities after startup |
| Correction step | 0.30 m | cap each translation-offset update after startup |
| Hold / refresh | 0.3 s / 1.0 s | bound send rate; refresh while global data remains valid |
| Retries | three | recalculate from fresh inputs; PING 7 after the latest send stops remaining retries |

The fallback has a 0.15 m maximum std, a 0.05 m / 3-sigma trigger and a 0.3 s hold.
Its input is the EKF, whose process noise (0.08 m²/s, also when parked) grows the xy
std from 0.02 m at each scan fix to about 0.12 m before the next. The limit accepts
that and one missed scan, and rejects a filter that has gone 0.28 s without a scan
fix. With `use_rf2o:=true` the trigger is therefore 0.1 to 0.35 m, so
the MCB gets its field start and not small later corrections.
The fallback shares input freshness and fresh-input retries. A clock reset or >1 m raw
step clears history and startup state. The startup prior only rejects an implausible
first fix: AMCL once settled [about 9 m away with a small
covariance](../docs/investigations/absolute-relocalize-2026-11-11.html). Subsequent corrections use absolute map poses. A wrong AMCL basin
stays unlocalized until the source recovers or an operator resets localization. Covariance must be finite and positive
semidefinite. Inputs rejected by the map-pose contract never produce fixes.
A rejected >1 m jump requires a subsequent plausible pose or operator recovery;
there is no automatic acceptance of a large new global origin.

An MCB reboot restarts raw odometry at zero wherever the robot is, so away from the start
the team-start prior rejects every correct fix. With `recover_after_reboot` (default false; `auto.launch.py`
`recover_after_mcb_reboot`), a >1 m raw step after an accepted fix also allows
a first fix within `max_reboot_error_m` (0.5 m) of either

- the last held navigation position: raw odometry restarted there. `reboot_coast_s`
  (default 0) widens this by that many seconds of the last speed, for rolling while the
  MCB was down; or
- the last held offset: raw odometry kept its origin, as when frozen pods catch up.

Every other startup gate still applies. Before the first accepted fix, and after a clock
reset, only the team start counts, so a wrong first fix is rejected as before. A relay that
restarts together with the MCB has no last position and also needs the team start. A
reboot within 1 m of raw zero is not seen as a reset; normal corrections handle it unless
the offset error exceeds the 1.0 m jump gate.

**It is off because an MCB reboot loses the heading and nothing restores it.** The MCB zeroes its
IMU yaw at boot and assumes the head faces +y. If the head faced anywhere else, POSE yaw, the
pod axes and the drive axes are all turned from the field by that angle. RELOCALIZE corrects only
position, and the first one lets auto-drive move, so the robot can drive the wrong way. With
recovery off it stays parked, unless it rebooted near enough to its start to pass the start gate.
The simulator feeds true yaw through a reboot, so its runs do not show this.

Before turning it on:

1. Heading must be restored or checked after a reboot, before the first RELOCALIZE.
2. The reboot-heading check in [ROBOT_TESTS](../docs/ROBOT_TESTS.md#parked-localization) must pass
   on the robot, including an MCB-only reset: a full power cycle also restarts the Jetson, which
   leaves the relay no last position to recover from.
3. Operators must know its limit: recovery never expires and cannot tell that the robot was carried
   while the MCB was down. A robot put back at its start while AMCL still reported the old spot
   resumed 3.7 m wrong. A time limit would not help, since that fix is accepted about 0.1 s after
   odometry returns. Restart localization after moving a robot by hand.

This recovers a parked robot, not reliably a moving one. A silent MCB leaves the EKF
coasting on its last velocity, and the raw step reaches rf2o as a false motion prior, so
navigation jumps by metres and AMCL must pull the map pose back. In simulation the map
was 0.2 to 2.7 m wrong 4 to 10 s after the MCB returned from a reboot at 2 m/s, at least
2 m in five of six runs. That is why `reboot_coast_s` is 0: no fix is safer than one that wrong.

`explicit_team` (`seed_explicit_team`) sets the team start without a referee, until a
REF_SYS with a nonzero robot ID arrives. It opens only this gate: AMCL and saved-map SLAM
still [wait for a referee](../sentry_localization/README.md#initial-field-position).

`/mcb/navigation_odom` estimates firmware's **held** position: raw odometry plus
the last sent offset after predicted application time. It is stamped with raw
odometry time, labelled in the selected navigation frame, and has child
`mcb_navigation` and unknown (infinite) xy covariance. It broadcasts no TF.
`waypoint_nav` uses it so arrival follows correction gating and step limits.
PING 7 confirms an applied fix, but has no sequence field: a late acknowledgement
can stop retries for a newer fix. A dropped fix can temporarily separate this
estimate from firmware; fresh retries and periodic refreshes restore agreement.
Sim scores firmware's actual held position through its private hosted readout, including dropped frames.
See the workspace's [dated measurements](../docs/investigations/absolute-relocalize-2026-11-11.html)
for before/after truth errors and the proposed thresholds' limits.

`cv_target` and `target_state` are straight republishes except for
`type_c_based_patrol`, which this node owns: its parameter of that name
(default false, MCB patrol permission) is written into both messages, so
`point_to_cv_target` neither declares nor sets it. The tracker's state goes to
the MCB on every update; the bridge stamps its ages at the write
([TARGET_STATE](../ros2_dji_serial_bridge/UART_PROTOCOL.md#target_state-id7--tracked-enemy-armor-model)).

### Robot geometry

`urdf/sentry.urdf.xacro` uses the team's 2026-10-26 low-resolution CAD.
Link and joint names retain their existing meanings: `head` +x is the gun's
horizontal forward direction, +y is left, and positive head yaw is CCW.
The CAD gun points along `lpr_yaw` -y and is elevated 20° in its exported
pose; imported pitch assets are rebased so zero pitch is horizontal.
`camera` is at the RGB FOV apex (44 mm left of the IR apex) with REP 103 body
axes, not optical axes: `/cv/panel_detections` are deprojected with the colour
intrinsics, so the frame is the colour lens.
`muzzle` is on the pitch axis between the flywheels, pointing along
pitch-frame +x. Its 1.903 mm lateral offset comes from the CAD bore centre;
the bore front is 172.976 mm ahead of this aiming origin.

The clearance datum places the lowest exported wheel on z=0. The exported
wheel bottoms differ by 32.5 mm, so this does not establish the real settled
ground plane. The heading-fixed [root convention](#pose_translator) is
unchanged. The earlier Oct 25 position-only fit differed
from CAD by **10.6 cm** in XY; the Oct 26 joint fit resolves the scan-zero yaw
and supports the CAD radius (see [self-filter](#lidar_self_filter)).

### lidar_self_filter

The lidar is bolted to the head, so the head's blind sector is fixed in the
lidar frame whatever the yaw, and a static angular filter needs no joint
states. It runs in sim and on hardware. Sim's lidar doesn't see the robot at
all (see `sim/README.md`), so this filter is the only thing modelling the
blind sector.

The lidar is upright again. Defaults restore the Oct 26 CAD translation in
`head` (-0.105, -0.193326, 0.101293) m, the fitted scan-zero yaw 0.5907 rad
CCW of the gun, and the level-pitch sector -0.5585..1.0123 rad in the scan
frame. These values have not been remeasured since the mount was returned
upright; confirm the mount, nose-up/down sectors and floor-to-scan height on the
robot.

`latched` (default false, lockstep simulation only) publishes `/scan` reliable and
transient-local, so a lockstep reader that matched after a scan still receives it.

The filter compares scan-frame angles without TF. Negative bounds and sectors
crossing scan zero are supported. Keep the simulated sensor mount and robot
TF consistent when overriding the mount; sim uses this same filter.

### lidar_tracker

Tracks other robots all around us from `/scan`, for viewing in rviz or Foxglove.
It commands nothing itself; `point_to_cv_target` can [look at its tracks](#lidar-looks).
Start it with `enable_lidar_tracker:=true` or `lidar_looks:=true` on
`auto.launch.py` (both default false). It needs a saved map (`localization_mode:=amcl`,
or `slam` with `load_map:=true`); otherwise it publishes an empty array and a
throttled warning, because a live map contains the robots too.

- **Map rejection**: a return within `lidar_obstacle_margin_m` (0.25 m) of an
  occupied cell, in unknown space or off the map is dropped. Localization has to be
  right to within the margin: beyond it walls become false tracks. A robot that
  close to a wall is not tracked.
- **Clusters**: neighbouring returns 0.10-0.45 m wide. A smaller cluster within
  0.4 m of a larger one is a fragment of the same robot. The scan plane cuts
  robots at head height, where our own head is 0.19-0.39 m wide.
- **Tracks**: nearest-neighbour association within 0.65 m and an alpha-beta
  filter. A track without returns coasts for 0.5 s, holds still and expires after 4 s,
  or, once checked, when that check does. Both outlast a look: our own [blind sector](#lidar_self_filter) covers the camera's
  view, so the lidar never sees what the camera looks at. Position is the centroid of the
  visible surface, not the chassis centre. Ids change after expiry.
- **Smear**: a sweep during which the lidar turned further than
  `max_lidar_rate_rad_s` (0.75, above the 0.5 rad/s idle look) allows is skipped; held
  tracks are still published, predicted to the scan. Points are deskewed across the
  sweep in measured order, which `sllidar` [publishes reversed](../sllidar_ros2/README.md)
  unless `lidar_inverted`, except in simulation, where Gazebo captures every ray at the stamp.
- **Time**: every lookup is at capture time. A scan waits up to 0.5 s for its TF. A sweep
  that ends less than 0.04 s after the last one used is skipped, because position noise
  over a tiny step reads as a huge speed. A stamp more than 0.5 s behind the last one is a
  restarted clock and drops every track.

Labels come from the camera, so a track is only ever as identified as the
detector made it:

| Label | Marker | Meaning |
| --- | --- | --- |
| `UNCHECKED` | yellow | The camera has not looked, or that look expired |
| `ENEMY` | red | Within 0.65 m of the assigned `TargetState`. Kept until the track expires or a look finds no enemy |
| `CHECKED_EMPTY` | blue | In view (0.35 rad of the camera axis, within 8 m) for an unbroken 0.6 s of live camera frames with no target assigned and no enemy panel detected. Lasts 10 s. A teammate, an obstacle missing from the map, or an enemy hidden from the camera |

### point_to_cv_target

The MCB plans everything after tracking (propagation, spin handling, panel
choice, lead, alignment and shot timing)
from the relayed `/cv/target_state`; see
[MCBV3 aiming](../firmware/MCBV3/README.md#aim-and-navigation-odometry) and the
[TARGET_STATE contract](../ros2_dji_serial_bridge/UART_PROTOCOL.md#target_state-id7--tracked-enemy-armor-model).
This node keeps what only the Jetson can know: whether a target is tracked and
where to look otherwise.

- **Target active** from an assigned `/cv/target_state` until explicit clear or
  0.6 s without an assigned-model receipt (exactly 0.6 s expires). Clear resumes
  idle selection immediately. Nonassigned frames cannot extend the deadline.
  Each assignment remembers the tracked centre as the last enemy; no raw-panel
  fallback or detection-age timeout remains.
- **Latest-TF fallback (hardware default).** The idle look reads the newest
  `odom<-muzzle` and `nav_odom->odom` transforms (`allow_latest_tf:=true`), which
  is what the robot runs and keeps. The simulator's lockstep E2E sets
  `allow_latest_tf:=false`, where each lookup is stamped before the tick, never the
  newest TF that happened to arrive: `tf_lookup_lag_s` (0.05 s: UART delivery plus the gaps between
  pose TFs) for `odom<-muzzle` and `nav_tf_lookup_lag_s` (0.1 s, more than the
  EKF's 33 ms period) for `nav_odom->odom`. A stamped lookup that fails after its frame
  pair has resolved once is counted on `~/latest_tf_fallbacks` (`UInt32`,
  latched) and the E2E harness fails the run on any count. A first stamp of zero
  is refused, since tf2 would read it as "newest".
- **Idle**: otherwise each tick publishes an `odom` `CVTarget`
  ([idle look contract](../ros2_dji_serial_bridge/UART_PROTOCOL.md#cv_target-id1--idle-look-point))
  with `turn_to_hit` set. `type_c_based_patrol` is left to
  [mcb_relay](#mcb_relay).
- **Tick**: the publish timer (`cv_target_publish_rate_hz`, 40) fires whether or
  not a point is sent. With `tick_topic` set (the lockstep benches) a `Header`
  goes out every tick, its frame empty when no point was sent;
  `state_ack_topic` echoes each consumed state's header. `cv_target_none_topic` (also
  lockstep only) publishes a `Header` on each tick that sent no point, so a chain can wait on
  that or the bridge's TX ack. `target_manager` marks each suppressed input on
  `target_state_none_topic`; `target_tracker` marks TF drops that produce no status, `mcb_relay` on
  `relocalize_none_topic` for every usable or invalid localization result that sends no RELOCALIZE, and
  `waypoint_nav` on `nav_goal_none_topic` for a tick without a goal. The simulator also sets
  `target_tracker`'s `process_delay_s`/`process_align_s` (run each update that long after the
  capture, stamped at that time instead of whenever the TF arrived) and `mcb_relay`'s
  `message_clock` (decide on the localization sample's stamp, not this node's clock) and
  `raw_odom_ack_topic`. With `process_delay_s` set, an empty frame waits its turn behind earlier ones
  before its status/no-send acknowledgment, so a later frame's mark cannot release an earlier tick; `tf_lookahead_s`
  (default 0) also makes the tracker wait until TF is that far past its query, because tf2
  returns a sample exactly or slerps at ratio 0 (1 ulp off) by whether the next one has arrived.
  All are off by default; the robot is unchanged.

Idle points are `odom` positions (`z` preserves the last enemy's `z` when
looking at the last enemy, or `idle_height_m`, 0.15, near armor height for
zone/hit/hold looks). They choose the last enemy until 3 s after assignment release, or
follow the gun for 2 s after REF_SYS reports a hit; the newer capture/event
wins. Firmware owns the hit turn; the Jetson never converts its
chassis-relative hit angle. With neither recent event, `idle_direction:=zone`
(default) looks at the enemy's starting zone; `idle_direction:=hold` follows the
current gun direction. Idle yaw changes at most `idle_rate_rad_s` (0.5 rad/s); a
new bearing must differ by `idle_switch_rad` (pi/6) before adoption. Hit/hold
looks follow the actual gun so firmware hit turns are not pulled back. Without
muzzle TF, idle frames retain the last commanded point; with none (boot, or
just after a team change) no `CV_TARGET` is sent until the TF arrives. Zone points are field coordinates transformed through
`nav_odom -> odom` before publication; until that transform exists the point
holds the muzzle bearing and never sends field coordinates as raw points.

#### Lidar looks

`lidar_looks:=true` on `auto.launch.py` (default false) lets an idle head look at
[lidar tracks](#lidar_tracker) so the camera can confirm them. A track ranks below
the last enemy and the hit hold and above the zone or hold look, so it never delays
returning to an enemy or a firmware hit turn. It never fires or assigns a target:
only the camera chain does.

- **Which track**: `ENEMY` first, then one moving at 0.3 m/s or more, then the
  nearest. It needs three supporting sweeps and to be within 8 m; `CHECKED_EMPTY`
  tracks are skipped. The choice is kept until the track expires or is checked, or
  an `ENEMY` track appears.
- **The look**: the predicted track position at `idle_height_m`, turning at the same
  `idle_rate_rad_s` cap as other idle looks. It re-aims when the bearing moved
  0.25 rad (or `idle_switch_rad` if smaller), so the track stays inside the tracker's
  0.35 rad look cone. An empty look of 0.6 s marks it checked and the head moves on.
- **Time limit**: a look that takes longer than half a turn at `idle_rate_rad_s` plus 2 s
  (8.3 s by default) is given up, and that track is skipped for 10 s. This happens when a
  robot circles faster than the head turns or camera frames stop. Looking time adds up per
  track until the head leaves it alone for 10 s, so dropouts, hits and looks at other
  tracks don't restart it; a new target does. A look already begun may drift to 8.5 m.
- **Data**: tracks convert from `map` to `odom` at their own stamp and are used for
  0.5 s. Without a saved map there are none and idle looks are unchanged.

The enemy zone is the other team's configured start, without a mirroring assumption.
An optional `idle_zone` array `[x, y]` overrides that look point in field
coordinates, through the same navigation-to-raw-frame composition.
An empty array keeps the team start. The parked sim fixture uses this to look
south toward its field-safe target paths without changing team starts.
`auto.launch.py` owns the four defaults: `red_start_x`, `red_start_y`,
`blue_start_x`, `blue_start_y` (metres from field centre, x toward blue's base,
y left). The defaults are the Starting Zone centres of the ARCC Season 2 3v3
Battlefield, red (-5.25, -3.0) and blue (5.25, -3.0), matching sim's default
[world](../sim/README.md#the-world-frame); they are not surveyed, so configure
measured values per robot (or the Spooky Scrim's (∓3.53, -0.426)) through
`AUTO_LAUNCH_ARGS` in `/etc/thornbots/launch.env`
([startup options](../isaac-ros-startup/README.md#use)). The same arguments feed
navigation, EKF/AMCL/saved-map SLAM priors, and operator field registration.
The REF_SYS blue flag chooses the opposing team's pair, including late blue
arrival and missing/zero robot ID. For practice without a referee,
`seed_explicit_team:=red|blue` (the node's `explicit_team`) sets the team instead,
until a REF_SYS with a nonzero robot ID arrives.

For the robot service, set `AUTO_LAUNCH_ARGS="idle_direction:=hold"` in
`/etc/thornbots/launch.env` and restart `thornbots` to hold instead of looking
at the zone. The startup script already forwards these arguments to
`auto.launch.py`; other launch settings can remain in the same variable.

`target_manager` drives the node, fed by `target_tracker` on hardware and by
`sim`'s `target_state_truth` on the aiming bench. For simulated
lockstep initialization, `deterministic_epoch_zero:=true` on `auto.launch.py`
makes this node wait for an actual zero `/clock` before creating its publish and
watchdog timers. It then publishes a reliable, transient-local zero-stamped
`~/epoch_zero_ready`; an advanced first clock leaves it unready. This
acknowledges only this node's timer setup, not TF, localization, input
consumption, or readiness of the rest of the robot stack.

`LatencyStat` logs the age of each state on arrival as a diagnostic.
Parameters that drove the Jetson planner (lead, latencies, spin, chase, panel
margin, fire lock and gates, `v_muzzle`, `gimbal_lag_s`, `robot_pose_topic`) no
longer exist; their firmware equivalents are in the MCBV3 README.

### Initial field position

See [localization's initial-position contract](../sentry_localization/README.md#initial-field-position)
and [field-day and room workflow](#field-day-and-room-workflow)
for navigation seeds, independent AMCL field poses and mapping a new field.

## Field-day and room workflow

`operator_workflow` runs the mapping, boot-capture, save, registration and AMCL acceptance steps.
`$SESSION` names one attempt's folder; choose a new name for every attempt.
`--room` rehearses without a referee, keeping boot coordinates instead of field registration.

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

### Preparation and rationale

`mapping` and `localize` also start `foxglove_bridge` on port 8765 (skipped
with `THORNBOTS_FOXGLOVE=false`). Connect
Foxglove to `ws://<robot IP>:8765` (use an SSH tunnel if the port is unreachable).
Only `connectionGraph` and `assets` capabilities are enabled: clients cannot
publish, call services or access parameters. The workflow stops its bridge
with the robot launch, including on failure; keep the workflow terminal open.
The robot image already supplies `ros-jazzy-foxglove-bridge`.

Rebuild/source the overlay before use (`colcon build --symlink-install
--packages-select sentry_localization thornbots_pkg`, then `source install/setup.bash`).
These commands run in the robot container. For the existing robot service see
[full robot pipeline](../realsense-yolov8-nitros-bridge/README.md#full-robot-pipeline).
Use the same ROS domain/middleware as the robot. The bounded existing-stack
check cannot detect nodes hidden in another domain.

One new session holds `session.json`, `boot.json`, `snapshot/`, `deployment/`
and independent `backup/` autosaves. Keep the whole directory. Autosaves run
while mapping; an unsaved Ctrl-C/SIGTERM prints a prominent warning and the
backup path. Backups are recovery material, not a validated deployment bundle.
The same warning prints if the launch exits on its own.
An explicit save validates fresh occupancy data and serialize service success,
then atomically installs PGM/YAML plus nonempty `.posegraph/.data` and boot data.
The manual operator workflow requires the live mapping session ID and a fresh `map->root` within
0.15 m/0.15 rad of captured boot. This is SLAM's pose, not raw odometry.
The controller-driven [MMM workflow](#mcb-mapping-machine) uses its own readiness gate.
Return to the boot mark and heading because boot anchors map registration and
the AMCL start; saving away from it breaks that provenance. Keep parked
throughout saving. Occupancy and graph are sequential snapshots, not one
transactional SLAM snapshot.

No operator odometry seed is accepted. Mapping and localize default to raw wheel
passthrough in `nav_odom`; it needs no seed. On the level-station sim map, raw
input passed the 21 m AMCL drive while rf2o/EKF failed it, and raw input keeps
rf2o's lidar corrections out of SLAM's own scan matching. `--rf2o` opts in to
rf2o/EKF. Sim wheels are exact, so wheel slip on the robot is untested.
Field startup first runs the raw-input
stack with only UART input and pose translation (no relay or command producers), verifies referee team and raw
start, and stops that stack before launching the selected backend. Field
rf2o/EKF startup then applies its own
[referee and raw-zero gate](../sentry_localization/README.md#initial-field-position),
with no referee deadline. Explicit `--no-referee` bypasses only the referee
gate: EKF still requires fresh raw x/y within 0.3 m of zero after restart. `--raw-odom` is retained as an
explicit alias for the wheel default. Room rehearsal uses `mapping "$SESSION" --room`,
then the same boot/save steps, `prepare-room "$SESSION"`, and `localize
"$SESSION"`. Room `localize` sets both team starts to the bundle's boot root,
so AMCL and the relay start there, and defaults `idle_direction:=hold`.
Room mode keeps boot coordinates and raw passthrough. It makes no
field registration claim. Map the whole field with the
[broad-field coverage](../sentry_localization/README.md#broad-field-coverage) procedure; a central loop alone
leaves much of the field unseen.

Room sessions record `frame_mode: room` and `team: null`; boot/save and
`prepare-room` need no referee (including `robot_id: 0`). On a practice field
without a referee, use `mapping "$SESSION" --no-referee --team red` (or blue)
for mapping and boot capture. Raw `/odom` must be within 0.3 m of zero.
Boot/save inherit the choice from `session.json`. AMCL localization always
waits for an actual MCB referee team, including room and `--no-referee` runs;
an explicit practice team cannot unlock AMCL or set its initial pose.

Boot capture requires 20 fixed-geometry fresh lidar scans and at least two
stationary seconds of stamped root/chassis data (3 cm/0.03 rad motion limit).
It records raw `/odom`, referee team and the live mapping session ID. Field
alignment derives team from that record; optional `--team` must agree. Raw
odometry must be within 0.3 m of zero; measured field x has the team's sign:
red negative, blue positive. Both teams boot facing +y: measured chassis heading must be within
0.25 rad of π/2. The field axes remain +x toward blue base, +y left, with CCW
positive yaw. `root` yaw remains zero; π/2 belongs only to the `chassis_yaw` joint.
Current [UART POSE](../ros2_dji_serial_bridge/UART_PROTOCOL.md#proposed-pose-chassis-yaw)
does not carry chassis yaw: the bridge publishes zero, so registration trusts
the π/2 boot contract (`BOOT_CHASSIS_YAW`) instead of captured chassis yaw.
Nothing checks the physical boot heading until the wire carries it; verify the
robot faces +y before power-on. Saved `boot.json` is never rewritten. `--yaw`
accepts radians only in [-pi, pi]; negative scientific notation is accepted.
These checks cannot replace checking the referee configuration and surveyed
heading against the physical field.

A field-aligned map can be used by either team. AMCL starts from the live team's
configured start with root yaw zero,
after a valid REF_SYS team report and a raw-zero boot check;
the map's captured team describes registration provenance. AMCL supplies
`map->nav_odom`. The equivalent correction is composed from same-stamp backend
and local poses into `/localization/map_odom`, which supplies absolute MCB fixes.
The local EKF input remains raw velocity/fixed heading and rf2o position;
room/`--raw-odom` uses raw odometry plus its configured start translation.
Automatic `localize` and standalone `convergence` both require samples no older
than 3 seconds, alongside the existing covariance, scan, TF and parked-pose gates.

The rigid registration maps captured boot root to the surveyed physical start.
It resamples cell centres into a yaw-zero occupancy raster; editing YAML yaw
alone is incorrect for AMCL. Thin surfaces can change by a cell; inspect them.
The graph stays untouched in its original boot frame. Do not load it as a
transformed field graph. Registration adjusts map localization only; firmware
routes, raw CV aim, odometry constants and movement are unchanged.

`localize` runs artifact/registration `check`, starts AMCL, then automatically
runs parked `convergence`; one final LOCALIZE PASS/FAIL reports the result.
Field convergence additionally compares current referee team/raw odometry with
the boot record. It requests stationary AMCL updates and requires five fresh
pose stamps over five seconds, xy std <=0.25 m, yaw std <=0.15 rad, distance from
registered start <=0.4 m and yaw difference <=0.25 rad, plus fresh scans and
stamped map/root/lidar TF. A timeout prints observed and expected pose and says
when the robot is away from its start. This is filter convergence, not an
independent proof of field accuracy. RViz wall/scan inspection remains required.

For a longer parked check in another terminal (keep the real head centred):
`ros2 run thornbots_pkg operator_workflow convergence "$SESSION" --hold 30 --samples 20 --max-distance 0.15 --max-std 0.15`.
`check "$SESSION"` and `preflight` are also available separately. Each successful
step prints its next command. For simulation add `--sim-time` to mapping,
boot-pose, save, localize and convergence, and `real_hardware:=false` to
mapping/localize. Timeouts use wall time even when simulation pauses.
With `--sim-time` the workflow's own node uses the UDP-only DDS profile: over
shared memory its `/clock` could fall behind `/scan` and reject a good scan as
stale. The launched stack keeps its transport.

The Oct 18 hardware lidar had variable beam count/angular increments; preflight
rejects that stream. Hardware scan consistency remains unvalidated. On a failed
save or doubtful boot provenance, retain the session and recapture/remap in a
new session. On failed localization keep parked and stop the stack before using
the existing odometry-only fallback (`auto.launch.py localization_mode:=none
use_rf2o:=false`), which makes no map-localization claim.

Offline workflow regression checks: `python3 -m pytest test/test_operator_workflow.py`
from this package. Package suites run through `colcon test
--packages-select thornbots_pkg sentry_localization`. ROS rehearsal additionally exercises
clock ordering, TF, serialization, seed gating and parked scan updates.

## Parked room health check

In a sourced robot-container terminal, start the normal stack, park the chassis
**and head**, then run this passive observer (30 seconds plus 3 seconds discovery):

```bash
ros2 run thornbots_pkg room_check
```

It subscribes only: no motion commands, services, parameter writes, PINGs or MCB
traffic. Leave the normal launch running. Each run creates a unique UTC-dated
`room-evidence/` subdirectory containing `summary.txt`, per-message receipts,
stamps and positions in `observations.csv`, per-stream `metrics.csv`, observed
`rosout.csv`, graph snapshots
and parameter/environment settings. Keep that directory alongside the normal
stack/bag logs. It records metadata, not images or a replayable rosbag. Exit codes
are 0 for passing observed checks, 1 for failed checks, 2 for a collection error.
**SKIP is unverified**, including optional components absent from the graph.
POSE, head TF, raw odometry and scans are always required; absence fails clearly.
A publisher that disappears after discovery fails its delivery/coverage check.

For a longer stationary drift sample ([T39](../docs/ROBOT_TESTS.md#parked-localization)):

```bash
ros2 run thornbots_pkg room_check --ros-args -p duration_s:=60.0 -p output_dir:=/workspaces/isaac_ros-dev/evidence
```

Default screening limits are POSE/head TF 90 Hz ±20%, maximum 100 ms gap;
REF_SYS 10 Hz ±30%, maximum 350 ms gap; scan delivery 10 Hz ±50%, maximum
500 ms gap; 720 fixed bins and exactly constant angular bounds/increment (matching rf2o). Rates use
counts over the entire observation window, including leading/trailing silence.
Gaps include both boundaries; these are observer receipt gaps, not proof of wire
loss. CSV stamps allow source-gap inspection. REF_SYS absence is SKIP without
`require_referee:=true`; unassigned `robot_id=0` is explicitly reported.
A present but stalled referee stream fails even without that flag.

`rf2o accepts scans` requires output for at least 80% of observed scans and no
500 ms output gap. It also reports `/scan_odom/quality` failed/no-increment
counts when available. Geometry bad/changed counts are exact for **received**
scans; rf2o skip/drop and SLAM/AMCL drop **log reports** are lower bounds because
nodes can throttle warnings and DDS can lose observations. Zero reports does
not prove zero internal drops. An absent rf2o/navigation/map backend is SKIP;
`require_rf2o:=true` and `require_localization:=true` make these required.
This accommodates the [room/field workflow](#field-day-and-room-workflow),
whose default raw-wheel mode intentionally does not run rf2o. The observer does
not save/register maps or request stationary AMCL updates.

Raw odometry must stay within 3 cm/0.03 rad of the first sample; navigation and
TF `map->root` within 15 cm/0.03 rad, over at least 90% of the chosen interval.
Maximum excursion (so a return to the start cannot hide drift), accumulated XY
path and coverage span are printed. This tests parked repeatability, not surveyed
accuracy. Stamps must be nonzero, monotonic, at most 500 ms old or 50 ms future;
`map->nav_odom` alone allows 1.1 s future for the backend transform tolerance.
Wall/ROS clock jumps, stopped sim time, stale/future stamps and interrupted
collection fail. These are screening defaults, not hardware acceptance claims.
Parameters `raw_drift_m`, `localization_drift_m`, `drift_rad`, `max_stamp_age_s`,
`max_future_s`, `pose_hz` and `scan_bins` can tighten or adapt the test; their
values are retained in the evidence. Use `use_sim_time:=true` in sim: rates/gaps
then use ROS time, with wall gaps also shown; collection duration stays wall time.
Sim startup allows up to 10 extra wall seconds for the first nonzero `/clock`;
no clock still fails clearly. The default gz pose emulator is 100 Hz, inside
the hardware screening band.

Optional camera/inference block (show a visible, tracked panel):

```bash
ros2 run thornbots_pkg room_check --ros-args -p camera:=true
```

It measures **delivered** raw camera and YOLO fps (60 Hz ±20% by default;
`camera_hz`/`yolo_hz` change expectations), not publisher-side sensor loss.
`camera_topic` defaults to `/color/image_raw` (`sensor_msgs/Image`). The detector
is read from either decoder: `yolo_topic`, default `/detections_output`
(`vision_msgs/Detection2DArray`, YOLOv8), or `keypoints_topic`, default
`/cv/armor_keypoints` (`dji_serial_bridge/ArmorKeypointsArray`, YOLO26). Empty
arrays count as frames. Both delivering fails the block instead of adding their
rates. Raw image subscription
adds transport/observer load, especially on UDP. Capture-to-state latency is the
receipt of each valid `/cv/tracker/target_state` minus its `input_stamp` (the
frame's capture stamp); managed `/cv/target_state` sends include timer refreshes,
so they are not used. At least 10 samples and 80% of valid states carrying a
stamp are required, with p95 <=200 ms (`latency_s`). State header age is never
called capture latency. Empty/no target fails this optional block instead of
inventing a latency.

Optional stale-CV diagnostic, in a separate run (not an acceptance requirement):

```bash
ros2 run thornbots_pkg room_check --ros-args -p stale_cv:=true -p duration_s:=30.0
```

First show a tracked panel and let tracked states arrive. During collection,
**you** stop the YOLO launch in its terminal; keep tracker, aiming and relay running.
The command never kills any process. It counts non-clear `/cv/target_state`
messages as active decisions and checks that none arrive later than
`confidence_decay_tau_s * ln(1 / clear_confidence) + 0.05 s` (600 ms at the
defaults 0.60 and 0.40; pass the same values if the manager's differ) after the
last YOLO receipt, with at least one second of continued observation of `/cv/target`
idle looks as proof the aiming node still runs. No state before the stop, no
producer stop or no subsequent idle looks reports NOT EXERCISED. The line is INFO with PASS/FAIL in its detail
and never changes the run's verdict or exit code. This diagnostic uses observer receipt time,
not capture time or the exact process-stop time; the MCB's 150 ms detection-age
firing gate is the firmware's.
