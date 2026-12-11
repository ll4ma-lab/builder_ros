# builder_ros

builder on the lab's real KUKA Med 14 and Allegro V5 hand, through ROS 2 Humble. builder itself holds no ROS code:
this repo adds the hardware side of Level 0 and the nodes that run builder's levels.

```
lab stack (system Humble, Python 3.10)          builder_ros                          builder (Python 3.12+)
  lbr_fri_ros2_stack: /lbr/joint_states,   <->  builder_level0 (system Humble)  <->  builder_nodes (builder-ros env)
    /lbr/state, forward_position_controller       reads the robot, streams          RosBackend: the `ros` platform
  allegro_hand_ros2_v5: /allegroHand/...           targets, latches faults           level demo nodes
  realsense: /env_cam/camera/...                 builder_msgs                       builder's Levels 0-3, unchanged
```

- **Level 0 is the only level that touches the robot.** On hardware it is split in two:
  - `builder_level0` is the robot-facing half, a ROS node on the system's Humble. It never imports builder.
  - `RosBackend` (in `builder_nodes`) is builder's `Backend` interface over ROS.
- **Levels 1–3 are builder's own code, unchanged.** Each asks only the level below it.
  - A level node imports only its level, which brings in the levels below. `level0_demo` imports `builder.level0`
    and nothing above.
- **Two Humbles, never in one process.**
  - builder needs MuJoCo 4 (Python ≥ 3.12), and the system Humble's `rclpy` is Python 3.10.
  - So the level nodes run in a RoboStack Humble env on Python 3.12 (`env/builder-ros.yml`), and talk to the system
    side over DDS.
  - `builder_msgs` is built once for each side.

## Packages

| Package | Built by | What it is |
| --- | --- | --- |
| `builder_msgs` | both sides | `Level0State`, `Level0Command`, `CameraFrame`, `GetFrames` |
| `builder_level0` | kuka_ws's colcon (system Humble) | The hardware Level 0 node and its launch file. Plain logic in `joints`, `limits`, `streaming`, `tactile`, `faults`, `cameras` |
| `builder_nodes` | pip, in the builder-ros env (`COLCON_IGNORE`) | The `ros` platform plugin (`platform.py`, `platform.yaml`), `RosBackend`, and the level demos (`builder-level0`, ...) |

## Setup

1. In kuka_ws, link this repo and build, in a shell with `/opt/ros/humble` sourced:

   ```bash
   ln -s ~/git_repos/lego_death_star_project/builder_ros ~/ros_workspaces/kuka_ws/src/builder_ros
   cd ~/ros_workspaces/kuka_ws && colcon build --symlink-install
   ```

   The Allegro packages build here too, if they haven't been built yet.
2. Create the builder-ros env, in a shell **without** ROS sourced (the script also cleans it):

   ```bash
   builder_ros/scripts/setup_env.sh
   ```

   This builds `builder_msgs` into `.conda/` and installs `../builder` and `builder_nodes` there in editable mode.

## Running

**Mock runs: isolate DDS first.** The mock arm uses the real arm's topic names. If the robot PC is up on the lab's
domain (14), a mock run on that domain would send commands to the real arm's controller. In both terminals:

```bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1   # any domain the lab doesn't use
```

Terminal 1 (system ROS sourced, kuka_ws built):

```bash
ros2 launch builder_level0 level0.launch.py                            # all mocked
ros2 launch builder_level0 level0.launch.py mode:=hardware hand:=none  # the real arm only
ros2 launch builder_level0 level0.launch.py mode:=hardware hand:=driver
```

With `mode:=hardware`, the robot PC runs the arm first:
`ros2 launch lbr_bringup hardware.launch.py model:=med14_allegro ctrl:=forward_position_controller`.
For `hand:=driver`, bring up CAN first (see `lbr_allegro.launch.py`'s docstring).

Terminal 2 (any shell):

```bash
builder_ros/scripts/run_level.sh 0      # Level 0: small arm moves and a hand curl, with Level 0's reports
```

Faults latch in `builder_level0` until cleared: `ros2 service call /builder/clear_faults std_srvs/srv/Trigger`.
Tare the fingertips, hand open and touching nothing: `ros2 service call /builder/tare_tactile std_srvs/srv/Trigger`.

## builder_level0's safety

- It sends nothing to a controller until a level node has sent a target. Until then the arm's controller and the
  hand's driver hold as they were.
- It starts from the measured joints.
- **Arm:** each 10 ms tick moves at most half of each joint's URDF velocity limit. Targets stay 2° inside the
  URDF's limits. The limits are read from `/lbr/robot_description`, the URDF the stack runs on.
  - CommandGuard aborts the arm's whole ros2_control process at the full speed limit, or past a position limit.
- **Hand:** it always gets all 16 positions, also clamped and slew-limited.
- **Faults:** `link_lost` (stale FRI clock, joint_states or tactile) and `safety_stop` (FRI session not
  COMMANDING_ACTIVE) latch.
  - While latched, nothing is sent and commands are ignored. A clear starts again from the measured joints.
- **`not_ready`** (no robot description or no measurement yet) is reported but not latched. `RosBackend` waits for
  it to clear at startup.
- **Only `builder_level0` may publish** to `forward_position_controller`. That's why `level0.launch.py` doesn't
  include `lbr_allegro.launch.py`, whose MoveIt Servo would be a second publisher.

## Checked on mock hardware (2026-12-11)

- **The RoboStack env (Python 3.12) runs builder.** MuJoCo 4.1.0, `rclpy` and `builder_msgs` load in one process,
  and builder's fast suite passes there.
- **The two Humbles talk over the default Fast DDS.**
  - From the env, `/builder/level0_state` arrives at 200 Hz on mock hardware (arm 100 Hz, plus the mock hand's
    100 Hz; the real driver gives about 333 Hz).
  - The one-way hop is 0.3 ms median, 0.5 ms worst.
  - A command shows up in the state's `command_seq` in 5 ms median, 10.7 ms worst. That's bounded by the state
    rate, not by DDS.
- **`run_level.sh 0` runs the Level 0 demo end to end**, with no faults and no late control periods.
  - The arm really moves: A1 goes 0 to 0.1 rad, at most 0.75 mrad per sample. CommandGuard aborts at about 60 mrad.
- **Killing the mock `ros2_control_node` latches `link_lost`** within the 200 ms mock timeout. `builder_level0`
  stops sending, and `/builder/clear_faults` refuses while the arm is still gone.

## Tests without ROS

```bash
cd builder_level0 && uvx --python 3.10 --with numpy --with pyyaml pytest test             # the node's logic
cd ../builder && PYTHONPATH=../builder_ros/builder_nodes uv run pytest ../builder_ros/builder_nodes  # conversions, plugin
```

## Known gaps (later milestones)

- **The scene camera has no calibration for this cell yet**, so `GetFrames` refuses.
  - Calibrate the color optical frame in `lbr_link_0` into `builder_level0/config/camera_calibration.yaml` (see
    `cameras.py`).
  - The old `kuka_bringup` file is the camera body in `world`, from the robotiq-era layout.
- **The tactile gain is the sensor sheet's estimate** (`config/tactile.yaml`). Check it with
  `ros2 run builder_level0 tactile_check --finger index --grams 200`.
- **The fingertip domes give a magnitude only**, so `TactileReading.force` is zero on the real robot.
  - Level 1's contacts and Place's touchdown need the truth-free estimators of milestone 2.
- **Level 1–3 demo nodes** come with milestone 2, once Level 1 runs without simulator truth.
