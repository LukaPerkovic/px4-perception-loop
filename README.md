# px4-perception-loop

A closed perception-to-control loop on a simulated UAV: an onboard detector finds a
person in the camera frame, and the aircraft turns to face them. Written in C++ for
ROS 2, flown against PX4 SITL.

**Demo:** from a 23.5° initial bearing error, the aircraft converges to within its
3° pointing deadband in under 10 seconds while holding position. Low framerate due to 
solution being run and recorded on a potato coincidentally having a shape of a laptop. 

![demo](docs/demo.gif)

## Architecture

```
camera ──► perception_node ──/detections──► behavior_node ──/target_intent──► vehicle_interface_node ──► PX4
           YOLO26n ONNX        ~4 Hz        FSM + hysteresis    13.3 Hz       link layer + control law
           384x640             vision_msgs  SEARCH / TRACK      uav_interfaces   uXRCE-DDS
```

Three nodes, one deliberate layering rule:

| Node | Owns | Must not know about |
|---|---|---|
| `perception_node` | pixels → detections | the aircraft |
| `behavior_node` | **what we want** (policy, FSM, debouncing) | PX4, camera intrinsics, geometry |
| `vehicle_interface_node` | **how to get it** (mechanism, geometry, control law) | — |

`behavior_node` publishes target position in **pixels**, never angles. It has no
camera intrinsics and shouldn't. All geometry lives one layer down, with the node
that already owns the aircraft. Swapping the camera changes one ROS parameter in one
node.

## Quick start

Four terminals.

```bash
# 1. uXRCE-DDS agent (carries PX4 telemetry and commands)
MicroXRCEAgent udp4 -p 8888

# 2. PX4 SITL + Gazebo Classic   (HEADLESS=1 skips gzclient only; physics is identical)
cd ~/PX4-Autopilot && HEADLESS=1 make px4_sitl gazebo-classic_typhoon_h480
# then at the pxh> prompt, paste config/sitl_params.txt once

# 3. the pipeline — three terminals, or use the launch file
cd ~/px4-perception-loop && source install/setup.bash

ros2 run perception_pkg perception_node \
  --ros-args -p model_path:=$PWD/models/yolo26n.onnx

ros2 run behavior_pkg behavior_node

ros2 run vehicle_interface_pkg vehicle_interface_node \
  --ros-args -p hfov_rad:=2.0 -p takeoff_alt_m:=2.0 -p yaw_gain:=0.6
```

Watch it work:
```bash
ros2 topic echo /target_intent
ros2 run rqt_image_view rqt_image_view /rgb/image_raw
```

### Two bridges, not one

PX4 telemetry travels over **uXRCE-DDS** (`MicroXRCEAgent`); the camera travels over a
separate **gazebo_ros** bridge. They are independent transports with independent
failure modes — if detections stop but telemetry continues, the aircraft lands on
stale intent rather than hovering blind.

## Setup from a clean machine

### 1. Underlay — `px4_msgs`

`px4_msgs` is large, slow to build, and changes rarely, so it lives in a separate
**underlay** workspace and stays out of this repo's build graph. It is pinned by
commit SHA in `underlay.repos` (generated with `vcs export --exact src`) — a lockfile,
and a necessary one: these messages are a **wire contract** with the flight
controller. A version mismatch does not fail at compile time, it fails at runtime as
a topic that never delivers. This is also why PX4 versions its topic names
(`vehicle_status_v4`, `vehicle_local_position_v1`).

```bash
sudo apt install python3-vcstool

mkdir -p ~/ros2_underlay/src && cd ~/ros2_underlay
vcs import src < ~/px4-perception-loop/underlay.repos

source /opt/ros/humble/setup.bash
colcon build --packages-select px4_msgs        # ~5 min, once per machine
```

Pin must match the PX4 firmware you fly against. Re-pin with:
```bash
cd ~/ros2_underlay && vcs export --exact src > ~/px4-perception-loop/underlay.repos
```

### 2. Detector weights

The ONNX model is **not committed** — it is a third-party artifact with its own
licence, and binary blobs do not belong in a source repo. Export it yourself:

```bash
pip install ultralytics onnx onnxruntime
mkdir -p ~/px4-perception-loop/models
yolo export model=yolo26n.pt format=onnx imgsz=[384,640]
# -> models/yolo26n.onnx
```

The node introspects the input tensor shape at runtime, so a different `imgsz` will
load — but the letterbox preprocessing and the inverse coordinate mapping assume the
exported geometry, so keep 384×640 unless you re-check both.

**ONNX, not `.pt`.** A `.pt` checkpoint is a Python pickle, and unpickling executes
arbitrary code. Never load one you did not produce. ONNX is a data format.

### 3. Build and source

```bash
cd ~/px4-perception-loop
colcon build
```

`~/.bashrc`, in this order — the overlay must come last so it shadows the underlay:
```bash
source /opt/ros/humble/setup.bash
[ -f ~/ros2_underlay/install/setup.bash ]       && source ~/ros2_underlay/install/setup.bash
[ -f ~/px4-perception-loop/install/setup.bash ] && source ~/px4-perception-loop/install/setup.bash
```

> `source` mutates one shell, not the machine. After `rm -rf install/` or moving a
> package, **open a new terminal** — a stale `AMENT_PREFIX_PATH` reports "package not
> found" and sends you debugging the wrong layer entirely.
> Check with: `echo $AMENT_PREFIX_PATH | tr ':' '\n'`

### 4. Airframe camera patch

The simulated camera needs a +10° downward pitch so a person at 3.5 m sits in frame.
This is a change to the PX4 airframe model, which lives **outside this repo** — it is
captured as a diff:

```bash
cd ~/PX4-Autopilot
git apply ~/px4-perception-loop/config/typhoon_h480_camera.patch
make clean && make px4_sitl gazebo-classic_typhoon_h480
```

The patch edits the `.sdf.jinja` **template**, not the generated `.sdf` — the `.sdf` is
regenerated at build time and any edit to it is silently lost on the next `make`.

The pitch is applied to the `<sensor><pose>`, not the link or joint pose. The typhoon's
gimbal controller actively drives link orientation, so rotations applied there are
cancelled within a frame while translations stick. Worth knowing before you debug a
camera that "won't tilt."

## Control law

Pixel offset → bearing, via a pinhole model:

```
f_pix   = (W / 2) / tan(HFOV / 2)                    # 320 / tan(1.0) ≈ 205.5 px
bearing = atan((center_x - W/2) / f_pix)             # + = target right of boresight
```

`HFOV` is a ROS parameter; `f_pix` is derived. Hardcoding `f_pix` would bake the
simulator's camera into the binary.

Bearing → yaw rate, proportional with deadband and clamp:

```
yaw_rate = clamp(gain * bearing, ±max_rate),  zero inside the deadband
```

| Parameter | Default | Why |
|---|---|---|
| `hfov_rad` | 2.0 | camera property, not a tuning knob |
| `yaw_gain` | 0.6 | sensing loop runs at ~4 Hz with ~0.4 s latency; the delay-limited stability bound is ≈1.2, so this leaves 2× margin |
| `yaw_deadband_rad` | 0.05 | detector noise would otherwise cause continuous twitch. **This sets the pointing accuracy: ±3°** |
| `max_yaw_rate` | 0.6 | bounds the worst command a bad detection can produce |
| `search_yaw_rate` | 0.2 | slow enough for the 3-frame acquisition hysteresis to latch |

Sign chain, verified in flight:
`target right → cx > W/2 → bearing > 0 → clockwise from nose → NED yaw increases → yawspeed > 0`.
No sign inversion anywhere.

The position setpoint stays **frozen** throughout; only heading is commanded.

## Design notes

**Level-triggered, not edge-triggered.** Setpoints and offboard-mode heartbeats are
re-sent every tick. A dropped packet costs one tick, not correctness. Only genuinely
irreversible actions (arm, set-mode, land) are edge-triggered commands, and those are
retried by a reconciliation loop.

**Reconciliation loop.** `vehicle_interface_node` holds a desired state (`LinkGoal`) and
a set of observed states from PX4, and acts only on the gap. An edge-triggered
primitive plus observed state plus retry gives level-triggered behaviour. It verifies
state, not acknowledgements — an ack means "received," `VehicleStatus` means "true."

**QoS matches trigger semantics.** PX4's `/fmu/out/*` publishers are BEST_EFFORT, so
subscribers use `rclcpp::SensorDataQoS()`. Streaming setpoints are best-effort too.
`VehicleCommand` is RELIABLE, because a dropped arm command is a dropped arm command.

**Watchdogs on every input stream.** `StreamWatch` distinguishes `NEVER_SEEN` from
`FRESH` from `STALE` — absence of state is not a state. If `VehicleStatus` goes stale
(~2.1 s, four missed messages at the measured 1.9 Hz) the node stops commanding
entirely: *never keep commanding a system you have stopped observing.* If
`/target_intent` goes stale (~3 s) the aircraft lands.

**Debouncing where it matters, once.** `behavior_node` applies 3-in / 5-out hysteresis
to detections, so a single dropped frame never changes mode. `vehicle_interface_node`
deliberately does **not** re-filter — coasting in two places compounds the lag.

**Frozen setpoints.** The hold point is captured at deliberate decision points only
(a goal transition, or one initial seed) and never from sensor input. Commanding your
own measured position is positive feedback with no restoring force.

**Failsafe is a surrender, not a pause.** On PX4 failsafe the node latches
`surrendered_` and stops issuing goals. Recovery requires an explicit parameter, a
clear failsafe for ~2 s, *and* independent confirmation the aircraft is still airborne.
Auto-recovery may continue an operation; it must never initiate one.

## Testing

Pure logic lives in ROS-free headers (`behavior.hpp`, `vehicle_interface.hpp`) and is
unit tested with gtest: the FSM transition table, the detection hysteresis filter, the
stream freshness watchdog, and the bearing/yaw-rate geometry.

```bash
colcon build --packages-select behavior_pkg vehicle_interface_pkg
./build/behavior_pkg/test_behavior            # run the binaries directly;
./build/vehicle_interface_pkg/test_vehicle_interface   # colcon test output is near-useless
```

## Performance & deployment

| | Measured |
|---|---|
| Inference (YOLO26n, 384×640, ONNX Runtime CPU, dev laptop) | ~0.18 s |
| End-to-end detection rate | ~4 Hz |
| Control loop | 13.3 Hz (75 ms) |
| Pointing accuracy | ±3° (deadband-limited) |
| Target platform | Jetson @ 15 FPS |

Levers to reach 15 FPS, in order of return:
1. **Execution provider** — TensorRT instead of ONNX Runtime CPU. Largest single win.
2. **Input resolution** — 384×640 is already reduced; further cuts trade small-target recall.
3. **Quantization** — INT8 last, because it needs a calibration set and a recall check.

**Why C++ rather than Python.** Not raw speed — the inference is in ONNX Runtime
either way. It's GIL-free concurrency for genuinely parallel callbacks, a smaller
runtime footprint, predictable latency with no GC pauses, and explicit control over
copies on the image path.

## Known issues

**Auto-land never completes in SITL.** `vehicle_land_detected` flags
(`ground_contact`, `in_descend`, …) flicker on touchdown, so `landed` never latches and
PX4 never auto-disarms. The `LANDING → IDLE` transition therefore never fires in
simulation. Suspected airframe SDF contact stiffness or terrain geometry.

The node's behaviour here is the *correct* failure mode: it waits in `LANDING`
indefinitely and never falsely reports touchdown. This is also why the `airborne()`
check ANDs `ARMED` with a measured altitude delta rather than trusting `landed` —
when a proxy observable is known-broken, use the one that answers the question.

**Not implemented:** translation toward the target (bearing only, no approach),
vertical tracking (the camera is pitched +10°; `center_y` is ignored), and multi-target
association.
