# K1 2v2 Simulator

2D kinematic soccer simulator that runs the **real, unmodified brain node** from
this repo against three scripted agents (teammate + two opponents, one a
keeper), emulating everything around it: motion stack, sensors, vision,
GameController, ball physics, and per-robot score tracking (individual — your
ranking metric — regardless of team).

```
                 +------------------------------- ROS 2 DDS --------------------------------+
                 |                                                                           |
  k1_sim_node.py |== /clock, /robocup/game_controller ==>|  brain_node (REAL, unmodified)   |
   (this file)   |== /odometer_state, /low_state,        |  ros2 launch brain launch.py     |
                 |   /head_pose, fall_down_recovery ==>  |    sim:=true tree:=game.xml      |
                 |== /booster_vision/detection ==>       |    role:=striker disable_com:=true
                 |<== LocoApiTopicReq (move/head/kick) ==|                                  |
                 |==> LocoApiTopicResp (mode query) ==>  |                                  |
                 |<== /kick_ball ========================|                                  |
                 |                                                                           |
                 |  scripted agents: blue2 (chaser), red1 (chaser), red2 (keeper)            |
                 |  physics: unicycle robots, ball friction, walls, goals, kickoff restarts  |
                 +---------------------------------------------------------------------------+
```

## WSL quick start (Windows laptop, no robot needed)

Both the sim and the brain run *inside* WSL2 (same host → automatic discovery).

1. **One-time**: install WSL2 + Ubuntu 22.04 (`wsl --install -d Ubuntu-22.04` in
   admin PowerShell), then ROS 2 Humble per
   [docs.ros.org](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
   plus `python3-colcon-common-extensions libopencv-dev libeigen3-dev
   libyaml-cpp-dev ros-humble-behaviortree-cpp`.
2. **Clone the repo into the WSL home filesystem** (NOT /mnt/c — builds are ~10x
   slower there): `git clone https://github.com/muaazgithub/K1_5v5_demo_1.715.git`.
3. **Messages-only build** (no SDK needed — enough for the sim):
   `colcon build --packages-select vision_interface booster_interface booster_msgs game_controller_interface`
   — note the folder `booster_ros2_interface` builds the package named
   `booster_interface`. For the real brain you additionally need the two
   prebuilt packages from the robot image (`rerun_sdk` + the Booster SDK),
   then `colcon build --packages-select brain`.
4. **Source + network env** in every terminal (or `~/.bashrc`):
   `source install/setup.bash`, `export ROS_LOCALHOST_ONLY=1`,
   `export ROS_DOMAIN_ID=42` (identical everywhere).
5. **Run**: sim first (`python3 simulator/k1_sim_node.py`), then the brain
   (`ros2 launch brain launch.py sim:=true tree:=game.xml role:=striker
   disable_com:=true disable_log:=true`). Without the brain package the sim
   runs with `--no-brain` and skips `/kick_ball` mirroring (visual kicks aim
   along the robot heading).
6. Results CSV lands in `simulator/`; copy to Windows via
   `\\wsl$\<distro>\home\<user>\...`.

## Prerequisites

1. **ROS 2** (Humble or newer) — on WSL2/Ubuntu or any Linux machine.
2. **The demo workspace built** — same as for the robot:
   `colcon build` (or `distribution/build_package.sh`) so that these message
   packages are importable: `vision_interface`, `booster_interface`,
   `booster_msgs`, `brain`, `game_controller_interface`.
   The brain node itself must also build (needs the Booster SDK installed the
   same way as on the robot).

## Run — full mode (real brain vs scripted agents)

Terminal 1 — the simulator:

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
source <workspace>/install/setup.bash
cd K1_5v5_demo_1.7/simulator
python3 k1_sim_node.py                     # real-time, 600 s match, CSV at end
```

Terminal 2 — the real brain (unmodified):

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
source <workspace>/install/setup.bash
ros2 launch brain launch.py sim:=true tree:=game.xml role:=striker disable_com:=true disable_log:=true
```

`sim:=true` sets `use_sim_time` for the brain (launch.py handles it). The
simulator publishes `/clock`, so everything runs on simulated time.

Tips:
- `--time-scale 2` runs the match twice as fast (wall time), `--match-secs 120`
  for quick iterations.
- `--seed N` reproduces a run exactly (noise/dropout use the seeded RNG).
- `--no-first-kickoff` makes the opponent kick off first (tests the S3 steal).
- `--no-visual-kick-skill` makes the sim ignore VisualKick RPCs — emulates the
  real robot's dead-kick-skill failure (P0-1) and exercises the brain's S10
  push-kick fallback (watch for `[RLVisionKick] ... push-kick fallback active`
  on the brain console).

## Run — physics-only mode (no brain needed)

```bash
python3 k1_sim_node.py --no-brain --time-scale 4 --match-secs 300
```

All four robots are scripted; useful to validate the referee state machine,
ball physics, goals and the score tracker on any machine (still needs the
message packages sourced).

## No-ROS sanity tests

```bash
python3 logic_check.py     # runs anywhere, verifies field geometry, kick model,
                           # keeper-gap aiming, intercept spot, camera blind zone
```

## What is emulated, and how honestly

| Subsystem | Approach | Notes |
|---|---|---|
| Motion RPCs | Parses `LocoApiTopicReq` (api 2000/2001/2004/2008/2017/2024/2031/2038/100011/100012) | `kMove` body `{"vx","vy","vyaw"}`, `kVisualKick` `{"start","version"}` — official Booster protocol values |
| Mode query | Answers api 2017 on `LocoApiTopicResp` with `{"mode": 4}` (kSoccer) | Same uuid-matching the brain expects |
| Odometry | Ground truth in the odom frame == field frame (+ optional yaw drift) | Localization still runs for real on goalposts |
| Vision | Ground truth + Gaussian noise (∝ range), dropouts, camera cone gated by simulated head pan/pitch | **Reproduces the real close-range ball blind zone** (~0.29 m at head pitch 0.7) |
| QoS | Matches the demo nodes exactly (vision: RELIABLE depth 1) | A mismatch here would silently blind the brain |
| GameController | Publishes `/robocup/game_controller` directly (legacy v12 semantics) | INITIAL→READY→SET→PLAY, kickoff alternation, READY early-exit when the brain reaches its spot |
| Kicks | `/kick_ball` power = desired kick range → ball speed `sqrt(2·decel·range)`; VisualKick kicks when ball at foot; RL kick apis use `kick_speed` directly | Kick delay + cooldown model the swing motion |
| Falls / penalties / comms | Not simulated (defaults) | The robot never falls; GC penalties always zero |

## Scoring & output

- Live scoreboard every 10 s sim time: per-team score **and per-robot goals +
  touch counts** (each robot's individual score is what the competition ranks).
- Every goal/out/play event is appended to a CSV (`--out` to choose the path):
  `sim_time, event, team, robot, blue_score, red_score`.

## What to look for (validating STRATEGY.MD)

1. **S2 first-strike**: time from PLAY to the brain's first kick. The sim's
   SET spot puts it 0.75 m from the ball; with `soft_kickoff: false` and the
   widened kickoff bearing gate, the first strike should happen within ~2 s.
2. **S5 keeper-gap aim**: with the red keeper shading one post, watch
   `field/kick_dir` in rerun / the kick direction in the CSV-adjacent logs —
   shots should go to the wider gap.
3. **S9 intercept**: place a rival near the ball (it happens naturally at
   50/50s) — the brain should switch to `intercept_ball` only when the rival is
   *nearer* to the ball than we are.
4. **Blind zone behavior**: at <0.3 m with the head not pitched down, the ball
   should visibly drop out of detections — exactly the failure mode seen on
   the real robot (P0-2 in `notes/k1-demo-fix-plan.md`).

## Known simplifications

- Out-of-bounds restarts are simplified (ball pushed back into play; no
  THROW_IN/CORNER secondary states yet).
- No team communication, no GameController UDP wire protocol (topic-direct),
  no falls/penalties, no halftime.
- 2D kinematics only — no gait dynamics, so walk speeds are optimistic.
- The teammate robot is published as label `Person` (matches the real vision
  stack), so the brain ignores it — consistent with the solo-striker premise.
