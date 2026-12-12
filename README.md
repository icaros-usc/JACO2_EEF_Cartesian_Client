# Jaco VLA

ROS 2 Humble client for a remote VLA model and a non-spherical Kinova Jaco Gen2
6DOF/two-finger arm (`j2n6s200`). Use Ubuntu 22.04, x86-64 and system Python 3.10.
The launch argument `controller` selects the arm driver. Both modes use the same
VLA connection, observation format, cameras, and recording options. Both drivers
serve `/jaco_cartesian/move` and publish state through the same ROS topics.

- `controller:=osc` (default) computes joint torques locally using operational-space control.
- `controller:=cartesian` uses the original Kinova Cartesian velocity interface and firmware IK.

The OSC driver follows LIBERO's fixed-impedance `OSC_POSE` from robosuite 1.4.1,
using `MountedJaco6DOF` and `JacoTwoFingerGripper` at revision `9adfc8f` of the
`straight_fingers` fork. The local loop evaluates the matching MuJoCo arm and
gripper model from measured joint feedback. It streams joint torques directly
through the Gen2 USB SDK, using the same actuator command as Kinova's ROS driver.
[robosuite source](https://github.com/szhaovas/robosuite/tree/9adfc8f20cd3c051fb2b69af55ade4aef2bf14f4)
· [Kinova torque interface](https://github.com/Kinovarobotics/kinova-ros#torque-control)

## Setup

Install [ROS Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
and the [Kinova Gen2 SDK](https://github.com/Kinovarobotics/kinova-ros), including
USB permissions. The workspace builds both drivers and requires the
[MuJoCo 3.3.7 Linux x86-64 release](https://github.com/google-deepmind/mujoco/releases/tag/3.3.7).
Set `MUJOCO_ROOT` to the extracted directory containing `include/` and `lib/` in
the build terminal. Run these Bash commands from the project root after
downloading the archive there.

```bash
sudo apt-get update
sudo apt-get install build-essential cmake python3-colcon-common-extensions \
  python3-rosdep python3-setuptools openssh-client libeigen3-dev
mkdir -p "$HOME/.local/opt"
tar -xzf mujoco-3.3.7-linux-x86_64.tar.gz -C "$HOME/.local/opt"
export MUJOCO_ROOT="$HOME/.local/opt/mujoco-3.3.7"
sudo rosdep init  # Skip if already initialized.
rosdep update
./scripts/install_dependencies.sh
```

For a nonstandard SDK installation, set `KINOVA_SDK_ROOT` to its prefix in each
build/launch terminal. The prefix must contain `include/` and `lib/` or `lib64/`.

Edit the files in `src/jaco_vla/config/` for your setup. The launch loads the
driver configuration selected by `controller`, followed by `control.yaml`.
Values in `control.yaml` take precedence when both files define the same setting.

- `cameras.yaml`: set serial numbers (keep the `_` prefix and quotes) and capture
  settings separately in the `overview` and `wrist` groups. Only RGB is used;
  keep unused depth, infrared and IMU streams disabled to reduce USB bandwidth.
- `control.yaml` contains the shared policy settings and driver timing, including
  `action_duration_s` and `command_watchdog_s`. Set
  `base_position_world` (metres) and `base_quaternion_world` (xyzw) to the
  robot base pose in the policy's world frame.
  Set `action_translation_scale` and `action_rotation_scale` to convert returned
  normalized deltas to metres and radians. The defaults are 0.05 m and 0.5 rad
  per unit along each world axis. Images retain capture resolution for server
  preprocessing.
- `osc.yaml` contains the OSC gains, torque and joint speed limits, finger
  timing, and tool calibration. The `tool_translation` and `tool_rotation`
  offsets are relative to MuJoCo's `grip_site`, which lies 17.5 mm along the
  nominal SDK TCP's positive z axis. Verify `kinova_velocity_scale` for your
  firmware. The default `2.0` follows the Kinova ROS driver's correction for
  half-speed joint velocity readings.
- `cartesian.yaml` contains the Cartesian velocity limits, Kinova SDK frame type,
  and tool calibration. The `tool_translation` and `tool_rotation` offsets are
  relative to the SDK TCP. For real hardware, set `kinova_frame_type` to match
  the Kinova SDK GUI. The default is `rotating`. The driver checks the firmware
  setting at startup.

Use `control_config:=/path/to/control.yaml` to load an existing custom shared or
combined configuration. In a combined file, the Cartesian driver gives the
legacy `cartesian_tool_translation` and `cartesian_tool_rotation` pair precedence
over the generic tool offsets. To split a combined configuration, keep the
`vla_client` block and shared driver timing in `control.yaml`. Move mode-specific
parameters under `ros__parameters` in `osc.yaml` or `cartesian.yaml`. Launch passes
each file only to its selected driver, so these files use the `/**` node pattern.
Move any legacy `cartesian_tool_*` values into the corresponding `tool_*` fields
in `cartesian.yaml`.

Connect exactly one arm and close the Kinova SDK GUI before launching.
Initialize the fingers with the native Kinova joystick before launching; opening
and closing them initializes the hand. The driver rejects uninitialized fingers.
The driver selects the arm automatically. `run.sh` loads the
required configuration; missing settings cause a startup error.

```bash
./scripts/build.sh
```

Rebuild and restart after changing configuration.

To exercise startup offline, select a driver with camera and policy inputs
disabled. The OSC mock uses the bundled MuJoCo model. The Cartesian mock uses the
original kinematic mock.

```bash
./scripts/run.sh controller:=osc sim:=mock launch_cameras:=false run_policy:=false
./scripts/run.sh controller:=cartesian sim:=mock launch_cameras:=false run_policy:=false
```

## Launch

Stop other robot drivers, then launch the arm and cameras with your selected mode.
Each launch starts one arm driver. To switch modes, stop the stack with Ctrl-C and
relaunch with the other `controller` value.

```bash
./scripts/run.sh \
  controller:=osc sim:=real view_camera_images:=true ssh_target:=your-ssh-alias \
  instruction:='Your task instruction'
```

Camera drivers start by default. Use `launch_cameras:=false` if they already run
separately, and `view_camera_images:=true` to open raw camera viewers.

Startup opens both fingers to `finger_open`, with either `run_policy` setting.
Add `gripper_xyz:='[0.2, -0.25, 0.5]'` to also move to an initial gripper position
in metres in the robot base frame, preserving the starting orientation. Omit it
to keep the current arm pose. Startup waits for the arm within 5 mm and 5 degrees
and both fingers within 2 degrees; a 30-second timeout stops startup.
`dry_run:=true` only previews these moves. Startup moves are excluded from recordings.

Use `run_policy:=false` to finish initial positioning without policy queries, an
SSH tunnel, or rollout recording. If startup sent a motion goal in OSC mode, it
holds the arm target until stopped. In Cartesian mode, the driver sends zero arm
velocity after the action interval.

```bash
./scripts/run.sh controller:=cartesian sim:=real view_camera_images:=true run_policy:=false \
  gripper_xyz:='[0.2, -0.25, 0.5]'
```

Add `trajectory_dir:=./rollouts` to record one episode per launch; the default
`trajectory_dir:=None` disables recording. Nintendo control needs no `instruction`;
recordings preserve an omitted instruction as an empty prompt.
Ctrl-C saves an `ep_00000/` directory (then `ep_00001/`, etc.) containing
`arrays.npz`, `metadata.json`, and an overview `rollout.mp4`, plus a dataset
`manifest.jsonl`, readable with `TrajectoryDataset` in `src/jaco_vla/src/dataset_utils.py`.
Each accepted action has the latest pre-action RGB images and world-frame state;
actions retain policy units before scaling. Optional server embeddings are stored
per query. Metadata records timing and the stop reason; task success is unknown
(`success: false`, `success_known: false`). Frames are buffered in memory until
shutdown. Dry runs and rejected goals add no steps.

For inference, run OpenPI's `scripts/serve_policy.py` with your trained policy
configuration and checkpoint. Add
`ssh_target:=your-vla-host-alias` to forward local port 8010 to remote port 8000,
or set `server_url` to the server's `ws://host:port` directly.
Launch uses the project-local `.venv` created by the dependency installer.

For Nintendo control, set `server_url: ws://127.0.0.1:8011` and `replan_steps: 1`
in `src/jaco_vla/config/control.yaml`. Start the local action server:

```bash
./.venv/bin/python src/jaco_vla/scripts/nintendo_server.py
```

In another terminal, launch the same arm/camera pipeline without SSH:

```bash
./scripts/run.sh sim:=real
```

The sticks use the data-collection mapping. ZL switches translation/rotation;
ZR toggles open/close; neutral sticks stop arm commands. Minus or disconnecting
the controller stops the server and faults the client. Cameras must still run.
Use Ctrl-C in the rollout terminal to stop the robot stack.

The eight-value `observation/state` is `[x, y, z, rx, ry, rz, left_finger, right_finger]`:
world-frame position in metres, a rotation vector in radians, and measured proximal
finger angles in radians (driver fingers 1, 2). Returned translation and rotation
deltas use world axes. The client scales them and converts them to the SDK base
frame. OSC clips the six arm action components to `[-1, 1]` before scaling and
applies each delta once at the measured end-effector pose. A zero rotation delta
retains the previous OSC orientation target. Cartesian mode forms an absolute
target from the latest measured SDK tool pose and scales the arm components
directly.
Normalized gripper predictions are clamped to `[-1, 1]` before finger calibration.
The policy receives RGB arrays as `observation/image` and `observation/wrist_image`,
and the instruction as `prompt`, matching OpenPI's LIBERO input adapter.

Inference starts automatically once observations and robot feedback are arriving.
The client discards each camera's first five seconds of frames to let colors
stabilize; set `overview_warmup_s` and `wrist_warmup_s` in `control.yaml` to adjust
these periods (zero disables warm-up). Each period starts at that camera's first
received frame; viewers show images immediately.
The client executes the first `replan_steps` actions from each prediction, then
queries the server again using the latest observations. Responses must contain at
least that many actions; remaining predictions are discarded. The client stops if
a required stream stops updating for `sensor_timeout_s`. Both modes use
`command_watchdog_s` to stop control when client heartbeats cease.

## Controller behavior

### OSC torque mode

The driver holds the latest arm target while inference is pending. It recomputes
torques every 5 ms with a nominal `action_duration_s` of 0.05 s, corresponding to
LIBERO's 20 Hz policy rate. It uses the model's Coriolis and centrifugal terms and
lets Kinova supply gravity compensation. The driver caps each torque command and
reduces torque in the direction of travel as a joint approaches its speed limit.
Success reports the elapsed arm interval. The target may still be converging
after the result.

Gen2 fingers move in position mode. When the aperture changes, the driver holds
the arm in joint position mode, pursues the new aperture for up to `finger_motion_s`,
then resumes OSC for the arm. A grasp can end the finger segment short of its
commanded aperture. Firmware can reject the transition back to torque when the arm
is in contact or under load. A rejected mode transition faults the driver.
[Kinova Gen2 user guide, pp. 39 and 65](https://assets.iqr-robot.com/wp-content/uploads/2023/08/20230814150305842714.pdf)

`motion_timeout_s` must exceed `action_duration_s + finger_motion_s`. Heartbeat
loss, stale feedback, a speed fault, cancellation, or driver shutdown exit torque
mode. If the process stops streaming commands, the SDK watchdog is configured to
return the arm to position mode.

### Native Cartesian mode

The driver converts the absolute target into Cartesian velocities capped by
`translation_speed_m_s` and `rotation_speed_rad_s`. It streams them through
`SendBasicTrajectory` every 5 ms for `action_duration_s`, then sends zero arm
velocity. The firmware handles IK. The driver tracks the latest gripper target
with bounded finger velocities during and between arm actions. A successful
result marks the end of the interval. Set `motion_timeout_s` above
`action_duration_s`.

## Stopping

Allow policy warm-up within `server_timeout_s` (default 30). A server error or
timeout stops inference while control utilities stay up.
**Ctrl-C in this terminal stops the stack.**
After a fault, fix its cause and restart. `dry_run:=true` previews targets without
sending motion goals; with `sim:=real`, it still connects to hardware.

Keep the hardware E-stop available. Both modes run without collision checking.
