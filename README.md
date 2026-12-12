# Jaco VLA

ROS 2 Humble client for a remote VLA model and local operational-space torque
control of a non-spherical Kinova Jaco Gen2 6DOF/two-finger arm (`j2n6s200`). Use
Ubuntu 22.04, x86-64 and system Python 3.10.

The controller follows LIBERO's fixed-impedance `OSC_POSE` from robosuite 1.4.1,
using `MountedJaco6DOF` and `JacoTwoFingerGripper` at revision `9adfc8f` of the
`straight_fingers` fork. The local loop evaluates the matching MuJoCo arm and
gripper model from measured joint feedback. It streams joint torques directly
through the Gen2 USB SDK, using the same actuator command as Kinova's ROS driver.
[robosuite source](https://github.com/szhaovas/robosuite/tree/9adfc8f20cd3c051fb2b69af55ade4aef2bf14f4)
· [Kinova torque interface](https://github.com/Kinovarobotics/kinova-ros#torque-control)

## Setup

Install [ROS Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
and the [Kinova Gen2 SDK](https://github.com/Kinovarobotics/kinova-ros), including
USB permissions. Install the [MuJoCo 3.3.7 Linux x86-64 release](https://github.com/google-deepmind/mujoco/releases/tag/3.3.7)
and set `MUJOCO_ROOT` to the extracted directory containing `include/` and `lib/`
in the build terminal. Run these Bash commands from the project root after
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

Edit `src/jaco_vla/config/` for your setup:

- `cameras.yaml`: set serial numbers (keep the `_` prefix and quotes) and capture
  settings separately in the `overview` and `wrist` groups. Only RGB is used;
  keep unused depth, infrared and IMU streams disabled to reduce USB bandwidth.
- `control.yaml` configures the policy, OSC gains and joint limits. Its defaults
  use the training gains and explicit hardware limits for torque and joint speed.
  Set `base_position_world` (metres) and `base_quaternion_world` (xyzw) to the
  robot base pose in the policy's world frame.
  Set `action_translation_scale` and `action_rotation_scale` to convert returned
  normalized deltas to metres and radians. The defaults are 0.05 m and 0.5 rad
  per unit along each world axis. The client clips each component to `[-1, 1]`
  before scaling. Images retain capture resolution for server preprocessing.
  `tool_translation` and `tool_rotation` add a calibration offset in MuJoCo's
  `grip_site` frame. The model already places that site 17.5 mm along the nominal
  SDK TCP's positive z axis. The default identity uses the training site directly.
  Verify `kinova_velocity_scale` for your firmware. The default `2.0` follows
  the Kinova ROS driver's correction for half-speed joint velocity readings.

Connect exactly one arm and close the Kinova SDK GUI before launching.
Initialize the fingers with the native Kinova joystick before launching; opening
and closing them initializes the hand. The driver rejects uninitialized fingers.
The driver selects the arm automatically. `run.sh` loads the
required configuration; missing settings cause a startup error.

```bash
./scripts/build.sh
```

Rebuild and restart after changing configuration.

To exercise startup offline, run the same loop against the bundled MuJoCo model
with camera and policy inputs disabled.

```bash
./scripts/run.sh sim:=mock launch_cameras:=false run_policy:=false
```

## Launch and stop

Stop other robot drivers, then launch the arm and cameras. The policy server
can be offline; the local control utilities still start:

```bash
./scripts/run.sh \
  sim:=real view_camera_images:=true ssh_target:=<SSH ALIAS> \
  instruction:='<TASK INSTRUCTION>'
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
SSH tunnel, or rollout recording. If startup sent a motion goal, the controller
keeps holding the arm target until stopped. For example:

```bash
./scripts/run.sh sim:=real view_camera_images:=true run_policy:=false \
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
deltas use world axes. The client converts them to the SDK base frame and the
driver applies each delta once to its measured end-effector pose. A zero rotation
delta retains the previous orientation target, matching `OSC_POSE`.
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
least that many actions; remaining predictions are discarded. This setting does
not change the server's prediction length. The driver holds the latest arm target
while inference is pending.
The client stops if a required stream stops updating
for `sensor_timeout_s`. The driver recomputes torques every 5 ms with a nominal
`action_duration_s` of 0.05 s, corresponding to LIBERO's 20 Hz policy rate. It uses
the model's Coriolis and centrifugal terms and lets Kinova supply gravity
compensation. The driver caps each torque command and reduces torque in the
direction of travel as a joint approaches its speed limit. Success reports the
elapsed arm interval. The target may still be converging after the result.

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
Allow policy warm-up within `server_timeout_s` (default 30). A server error or
timeout stops inference while control utilities stay up.
**Ctrl-C in this terminal stops the stack.**
After a fault, fix its cause and restart. `dry_run:=true` previews targets without
sending motion goals; with `sim:=real`, it still connects to hardware.

Keep the hardware E-stop available. The local OSC model has no collision checking.
