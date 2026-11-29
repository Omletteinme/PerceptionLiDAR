# PROJECT_CONTEXT.md — Sewer-Inspection Robot Digital Twin

**TL;DR.** A ROS 2 Jazzy + Gazebo Harmonic "digital twin" of a small differential-drive sewer-inspection robot (student robotics minor project, simulation only). It started as reliability-aware 2D-LiDAR localization and uncertainty-aware route planning, and now runs an integrated mission: explore a known corridor network, find and size debris and wall defects with a depth camera and LiDAR, drive to small debris, pick it up with a 5-joint arm and two-finger gripper, carry it to a tray at the entrance, resume, and write a report. A pure-NumPy core is shared by offline simulators (tests, experiments) and thin ROS nodes. Latest acceptance status (2026-11-27/28): headless Gazebo with clean sensors, 5 of 5 short demo missions and 5 of 5 full missions delivered every graspable object with no safe stop (one demo took 305 s against a 300 s target). No complete windowed run is recorded for this code, disturbed sensors have not been tried in Gazebo with the arm, and objects can still slip. Nothing is validated on real data. Work is in `~/sewer_ws` inside WSL2, on branch `feature/integration-fixes` (pushed to GitHub 2026-11-29, not merged into `main`).

---

## 1. Overview
- **What:** simulated sewer robot working a corridor network in which some debris is NOT on the prior map.
- **Two workstreams:** Account 1 (exploration, coverage, Mission Manager, task priority, report) and Account 2 (object-level debris, structural defects, arm and gripper, verified pick-and-place). Contract between them: `docs/mission_interfaces.md`.
- **Foundation (done earlier):** baseline vs reliability-aware particle filter, scan and odometry disturbances, localization health, blockage detection, uncertainty-aware routing, 30-seed sandbox study.
- **Graspable test objects:** S1 (6 cm cube), S2 (7 cm can, 9 cm tall), S4 (wood offcut 10 x 5 x 5 cm), S5 (rock). Designed NOT graspable: S3 (too wide), S6 (too heavy). Large blockages are only avoided.
- **Simulated vs custom:** Gazebo supplies physics, LiDAR, depth camera, IMU, wheel odometry, ground-truth pose and contact sensors. Localization, perception, arm control, planning, mission logic, health, disturbance injection and evaluation are custom. Ground truth is for scoring; the one exception is the optional simulated object pose (`use_sim_pose`), which can help confirm a lift and can veto a disposal.

## 2. Tech stack
- Host: Windows 11, **Ubuntu 24.04.4 LTS in WSL2** (WSLg shows GUI windows). All work inside the Linux filesystem (`~/sewer_ws`), never `/mnt/c`.
- **ROS 2 Jazzy**, **Gazebo Harmonic** (`gz sim` 8.15.0, dartsim physics, `ros_gz` bridge), **Nav2** (only `nav2_map_server` + lifecycle manager; Nav2 planners/costmaps are NOT used), **RViz2**, `xacro`, `colcon`.
- Python 3.12.3; numpy, scipy, pandas, matplotlib, PyYAML, pytest, all from apt (no separate pip env).
- Media tooling: ffmpeg, Xvfb + software GL for headless RViz capture. Install script: `install_stack.sh`.

## 3. Architecture
Pure-NumPy core modules (no ROS imports) are used by both the offline simulators and the ROS nodes.

```
Gazebo (inspection world + inspection robot: LiDAR, depth camera, IMU, arm, finger contacts)
   | /scan /odom /imu  depth + RGB  /joint_states  /contacts/*     ground truth + object poses: evaluation (and use_sim_pose)
   v
[scan_self_filter_node]  masks the arm out of /scan -> /scan_self_filtered
[scan / odom disturbance nodes]  optional
   v
[localizer_node] (baseline, reliability-aware): estimated pose, reliability scan, health, map->odom TF
   v
[blockage_detector_node] evidence grid, edge gaps        [inspection_node] /perception/debris, /perception/defects
   v                                                        v
[mission_manager_node]  one state machine (embeds exploration, coverage, task priority, report)
   |  route, route_yaw, route_vmax        /mission/task (PICKUP, DISPOSE, STOP)
   v                                          v
[route_follower_node] -> /cmd_vel        [manipulation_node] arm + gripper -> /manipulation/status, /disposal/status
```
- Only the route follower drives the base. Pickup and disposal count as successful only from verified status flags (finger contacts, finger gap, camera check of the tray).
- `route_planner_node` and `mission.launch.py` are the earlier point-to-goal system and still exist.

## 4. Directory structure (`~/sewer_ws`, git root)
```
PLAN.md                  project log: decisions, results, limitations
ACCOUNT2_README.md       perception + arm design and offline results (written before the Gazebo grasp fixes)
CLAUDE.md                working rules for the AI coding assistant
docs/                    mission_interfaces.md, account2_interface_review.md
src/
  sewer_description/     urdf/sewer_robot.urdf.xacro, sewer_robot_inspection.urdf.xacro (adds arm, gripper, depth camera)
  sewer_gazebo/          scripts/{gen_network,inspection_scene,gen_inspection_world}.py; worlds/, maps/, config/
  sewer_localization/    particle filters, reliability, health, disturbances
  sewer_perception/      blockage, camera_model, debris_detector, object_tracker, feasibility, defect_detector, inspection_core, nodes
  sewer_manipulation/    arm_kinematics, manipulation_controller, manipulation_bridge, nodes, launch/, config/
  sewer_planning/        graph, route_cost, pursuit, exploration, coverage_tracker, mission_manager, task_prioritizer, point_route, report_render, nodes; config/mission.yaml
  sewer_eval/            collisions, metrics, collision_counter_node
  sewer_bringup/         launch/{full_mission,mission_manager,exploration,mission,localization,robot_sim,view_b,demo}.launch.py, config/*.rviz
sandbox/                 offline simulators (sim2d, mission_sim_account2, fake_arm_world, render3d), evaluations, tests/
tests/                   live Gazebo tooling: demo_batch.sh, batch_summary.py, grasp_bench.{sh,py}, grasp_probe.py, account2_*, mission_*
logs/                    outputs (git-ignored)
```
Windows side: `C:\Users\jeevi\Desktop\RVU DOCS\Perception_Localisation\` holds `renders\` (3D clips and stills) and a copy of this file.

## 5. Key modules
**Localization and routing**
- `particle_filter.py` (baseline + `ReliabilityAwareFilter`), `reliability.py`, `health.py` (RELIABLE/DEGRADED/CRITICAL; a hostile-conditions detector, not a failure predictor), `disturbances.py`, `blockage.py` (evidence grid; blocked if gap < 0.50 m), `route_cost.py`.
- `pursuit.py`: pure pursuit, health speed factor, `ease()` (gentle accelerations and turns while carrying), `off_goal()` (re-arm if the arrived-at point moves).

**Mission (Account 1)**
- `mission_manager.py`: all mission states including recovery and SAFE_STOP. Stands still 1.5 s at a stand-off before PICKUP so the last camera view is taken at rest, rechecks graspability there, retries a dropped object once (`max_pickup_attempts` 2), publishes a speed cap while carrying (0.5 m/s).
- `task_prioritizer.py`: hard filters with reasons, then 0.4 size + 0.3 obstruction + 0.2 access + 0.1 graspability.
- `config/mission.yaml`: station at node A, gripper limits 0.11 / 0.32 / 0.15 m, stand-off 0.36 m + half the object's length, arrival tolerance 0.15 m.

**Perception and arm (Account 2)**
- Depth debris pipeline: frame-to-wall registration, height-band clustering, tracker; a small object's size and place come from recent near views (whole frames only). Graspable: width <= 9 cm (3 cm estimate slack at grasp time), height 3-15 cm, length <= 32 cm, estimated mass <= 0.5 kg (600 kg/m3), clear of walls, seen from two directions.
- Defects: LiDAR wall deviations (hole, damaged joint, deformation) and a camera crack filter.
- Arm: turret, shoulder, elbow, wrist pitch, wrist yaw, two sliding fingers (travel 0.075 m each, opening 0.15 m), contact sensor per finger. `manipulation_controller.py` holds `CtlParams` and the pickup/release sequences; three drop spots side by side in the tray; release is verified after the gripper lifts clear.
- **Grip model:** contact friction only, no attach-by-script. Each finger has four small sphere contact pads; finger position controller `p=300`, `d=8`, effort 50; once both fingers touch, they are commanded 0.045 m inside the stop point (about 13 N, independent of object width).

## 6. Data models
- Occupancy map: PGM + YAML (5 cm, walls only). Graph yaml: nodes, edges, start, goal, corridor_width. Networks: `sewer_network`, `sewer_network_v2` (the inspection world uses it) and a short `demo` graph A-J1-J2.
- `inspection_scene.py` is the single description of debris, defects and tray; `gen_inspection_world.py` writes the world, `inspection_truth.yaml` (**evaluation only**) and the station config. A test fails if generated files are stale.
- Mission messages are JSON in `std_msgs/String`, map frame only, validated in `mission_interfaces.py`.

## 7. APIs / interfaces
- Main launch: `ros2 launch sewer_bringup full_mission.launch.py` with `headless` (true), `rviz`, `demo` (short A-J1-J2 route), `speed` (0.7), `disturbed`, `severity`, `odom_disturbed`, `odom_severity`, `seed`, `record`, `world`, `require_manipulator`, `init_timeout`, `t_localization` / `t_account2` / `t_mission` (start-up waits 14 / 20 / 26 s).
- Perception/arm to mission: `/perception/debris`, `/perception/defects`, `/manipulation/status`, `/disposal/status`. Mission out: `/mission/task`, `/mission/state`, `/mission/report`, `route`, `route_yaw`, `route_vmax`.
- Viewing: `/exploration/map`, `/mission/markers`, `/perception/markers`.
- A report (report.json, report.md, map.png) is written when a mission ends.
- Older launch files (`mission`, `demo`, `exploration`, `view_b`, `localization`, `robot_sim`) remain.

## 8. Configuration and environment
- No secrets or API keys in the project. Script env vars: `OUT`, `MISSION_T` (demo_batch), `WORLD`, `BENCH_PY` (grasp_bench), `NETWORK`, `CHK_T`, `LOC_ARGS`, `MISSION_ARGS` (older scripts); `DISPLAY`/`WAYLAND_DISPLAY` from WSLg.
- Fixed per `CLAUDE.md`: ROS Jazzy, Gazebo Harmonic, WSL2 Ubuntu, `use_sim_time:=true`, headless for verification, clean up processes after every run.
- Inspection world physics step 4 ms (`PHYSICS_STEP`; classic worlds 1 ms). A 2 ms step ran the mission at about 0.45x real time.
- GitHub remote `origin` = `https://github.com/Omletteinme/PerceptionLiDAR.git`. The user handles GitHub credentials.

## 9. Set up, run, test (inside Ubuntu: `wsl -d Ubuntu`)
```bash
source /opt/ros/jazzy/setup.bash
cd ~/sewer_ws && colcon build --symlink-install && source install/setup.bash
# unit tests (offline): 181 passed, 1 skipped at the last run
cd ~/sewer_ws/sandbox && python3 -m pytest -q tests
# short demo with windows / full mission headless
ros2 launch sewer_bringup full_mission.launch.py demo:=true headless:=false rviz:=true
ros2 launch sewer_bringup full_mission.launch.py
# acceptance batches (headless, judged from simulator object poses)
bash ~/sewer_ws/tests/demo_batch.sh 5 demo:=true
bash ~/sewer_ws/tests/demo_batch.sh 5
# grasp bench: one pick-carry-drop per case, about 80 s; "stop" after a URDF change
bash ~/sewer_ws/tests/grasp_bench.sh --objects S1 --yaws 0,0.3
bash ~/sewer_ws/tests/grasp_bench.sh stop
# regenerate the inspection world after editing inspection_scene.py
cd ~/sewer_ws && python3 src/sewer_gazebo/scripts/gen_inspection_world.py --out src/sewer_gazebo
```
Run `colcon build --symlink-install` again after adding files under `src/`.

## 10. Conventions and quirks
- Ship complete files with a build and a check that was actually run. Mark "CUSTOM" vs "SIMULATED". Algorithms in pure-NumPy modules; ROS nodes are thin wrappers. Report failures as well as successes.
- Quirks:
  - GPU LiDAR ray-casts **visual** geometry at z about 0.13 m: visuals in that band above free space become phantom obstacles. New collision models count as collisions unless named `wall*` / `debris*`.
  - DDS discovery is flaky (`ros2 daemon stop` between runs) and **stale nodes survive stopped launches**: list processes before each test. `pkill -f` inside `bash -c "..."` can kill your own shell: use script files.
  - Files staged from Windows can get CRLF endings (`tr -d '\r'`). `gz sim` can hang (`pkill -9 -f "gz sim"`).
  - Grasping: held objects creep under DART contact friction; the finger force must not depend on object width; a camera view taken at rest aims the arm to 0-2 cm, a view from a moving approach is 3-8 cm off.
  - Particle filter: noise floors only while moving; particles may not end within 0.10 m of a wall.

## 11. Current state

### Integrated mission: Gazebo, headless, clean sensors (code of commit `6a59e9c`, 2026-11-27/28)
| run | demo: S1 S2 S4 in tray | demo wall time | full: S1 S2 S4 S5 in tray | full wall time |
|---|---|---|---|---|
| 1 | yes | 305 s | yes | 552 s |
| 2 | yes | 252 s | yes | 568 s |
| 3 | yes | 250 s | yes | 554 s |
| 4 | yes | 246 s | yes | 547 s |
| 5 | yes | 251 s | yes | 588 s |

- All ten: MISSION_COMPLETE, no SAFE_STOP, S3 and S6 never attempted. 35 of 35 deliveries ended in the tray: 33 clean, one cube dropped then retried, one rock in the tray but reported "disposal timed out".
- Probable, unverified cause of that report error: only three drop spots, so the fourth object is lowered onto the first.
- Demo time target (about 5 min): one run took 305 s.

### Not verified
- A complete windowed (3D + RViz) run. One started on 11-29 delivered the first object and picked up the second, and was found paused before finishing; it ran at about 0.66x real time while not paused. RViz logged a shader error (`indexed_8bit_image.vert`) under WSLg and has flickered before.
- Disturbed sensors in Gazebo with the arm (offline only: seed 0 with x2 scan noise + x2 slip delivered 3 of 4, no false successes).
- Objects other than the four test objects, or other layouts. Objects still slip now and then; one that lands out of sight is lost.
- Gazebo batch evaluation of the localization comparison (only a few single runs). Final demo video. Report. Real data.

### Localization study (earlier, unchanged)
- Sandbox, 30 seeds per condition (tables in PLAN.md): dead reckoning RMSE 0.31 m (clean) to 0.62 m (x5). Clean/x1/x2: both filters hold the estimate, baseline better by 5-10 mm. x3: equal in mean. x4: reliability-aware better (1.25 vs 1.92 m, 24/30 seeds) but both lose track. x5: both lost.
- Known limits: health state does not predict divergence; blockage B2 evidence is fragile under heavy water disturbance; the evidence grid is polluted by large localization error; heavy scan noise plus slip defeats both filters; two papers cited in the user's source PDF could not be verified.

### Other known debt
- The disposal tray is just inside the entrance (the build plan says outside).
- `ACCOUNT2_README.md` (status table, sections 5-6, 11 cm finger opening) predates the Gazebo grasp work.
- `sandbox/results/` holds an old untracked output file. Object mass is estimated from an assumed density.

## 11b. Development timeline (dates from PLAN.md and git, 2026)
- **10-27 to 10-29:** environment; robot; network generator; both particle filters (sandbox, then ROS); disturbances; blockage detector; uncertainty-aware planner and follower. Findings: corridors are weakly observable along their length; the cluster filter, not reliability weighting, prevents phantom blockages.
- **10-30 to 11-01:** 3D renders; plan refocused on the demo (paper-driven items set aside).
- **11-01 to 11-03:** roughening (an earlier headline gain was mostly baseline particle depletion), odometry error model, health state, collision counting, 30-seed study, demo launch, richer `sewer_network_v2`.
- **11-08:** Account 1: frontier exploration and coverage; Mission Manager and prioritization; disposal, resumption, robustness (x3 disturbance: 13/15 objects offline).
- **11-10 / 11-11:** Account 2: depth perception, defects, arm and verified pick-and-place; integration with one launch (offline only at that point). Merged to `main` through PRs 1-4.
- **11-13:** first live Gazebo integration fixes, RViz mission view, demo mode; no object delivered yet.
- **11-22:** first Gazebo pick-and-place; rest view before grasping, slow carrying; cube still unreliable.
- **11-27 / 11-28:** four-point finger pads, equal grip force, gentle carrying, drop spots, retry and recheck logic, grasp bench and batch harness; acceptance runs above.
- **11-29:** context file updated; branch pushed to GitHub.

## 12. Open questions and constraints
- Do not change the fixed environment (ROS Jazzy, Gazebo Harmonic, WSL2, no `/mnt/c` work) without asking. Do not delete outside `~/sewer_ws`. Keep ground truth evaluation-only. Stop if `sudo` asks for a password. Commit and push only when the user authorizes it.
- Pending decisions: merging `feature/integration-fixes` into `main`; moving the tray outside the entrance; whether to add a fourth drop spot; how many disturbed Gazebo runs to do; recording the demo video. A simulator grip assist (attaching the object to the gripper) was never approved and is not used.
- Claims the data support: the integrated clean-sensor mission works repeatably in headless simulation; reliability weighting helps in the hostile regime (x4) and costs a few mm in mild conditions. NOT supported: general superiority of the filter, failure prediction, robustness of grasping under disturbance, anything on real hardware.
- Performance: headless demo about 4-5 min wall, full mission about 9-10 min; the test suite takes about 2 min.

## 13. How to help me
You are helping with the project described above. If you cannot see the code, ask for specific files before changing them. Match the conventions: pure-NumPy core with thin ROS wrappers, "CUSTOM vs SIMULATED" labels, seeded and repeatable experiments, ground truth for scoring only. Give complete working code, say which commands to run and what to expect, state what you have not verified, and do not overstate what the evaluation shows.
