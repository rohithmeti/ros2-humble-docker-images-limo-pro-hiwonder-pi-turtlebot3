# limo2 shelf PICK / DROP: integration guide for the RMF side

**Written 2026-12-13, for whoever integrates limo2 into the Open-RMF delivery flow.** This file is the
interface contract. It covers what limo2 does by itself, what RMF has to call, and what is still
missing. Code: package `limo2_pallet_docking` on limo2 (`~/agilex_ws/src/limo2_pallet_docking`,
laptop copy `~/limo2_pallet_docking_copy`), node **`shelf_ops`**.

## 0. STATUS 2026-12-14: read this first

**limo2 side: DONE and tested on the robot.** `/limo2/shelf_pick` and `/limo2/shelf_drop` work end to end.
Final demo, recorded: pick docked at −0.4 cm / 0.0 cm / 0.1° and lifted; drop lowered the shelf and
reversed 0.646 m, 0.0 cm drift. Recordings are in `~/research_logs/{pick_20261214_012508,drop_20261214_012904}` on limo2.

**Still to do before RMF can use it (RMF / integration side):**
1. **Middleware.** limo2 currently runs **standalone on CycloneDDS** (`~/agilex_ws/limo2_dds.sh`) and RMF
   runs on Zenoh, so RMF cannot see limo2 right now. Start limo2 through the Zenoh launcher
   (`robot_zenoh.sh` / hub `Fleet_Zenoh.sh`) with:
   - bringup arguments `use_apriltag:=true tag_size:=0.040` (this also starts `pallet_finder`);
   - `PAYLOAD_SERVER=~/esp32_jack/jack_server.py`;
   - **plus** `ros2 run limo2_pallet_docking shelf_ops --ros-args -r __ns:=/limo2`;
   - and add `shelf_ops|shelf_stage|docking_pid|shelf_undock|pallet_finder` to `robot_zenoh.sh`'s kill list (`MATCH`).

   The nodes themselves don't depend on the middleware, but the whole stack has not yet been run under Zenoh.
2. **Hub `payload_handler.py`** (limo2 fleet adapter): dispense → call `/limo2/shelf_pick`, ingest →
   `/limo2/shelf_drop`. Call asynchronously, with a timeout of at least 120 s, and use `success` as the result.
   Make sure no Nav2 goal is active while it runs.
3. **Nav graph:** add a staging waypoint per shelf, **0.7–0.8 m in front of the legs**, facing the shelf.
   Tags are reliable up to about 1.0 m; beyond that detection drops sharply. Add a drop waypoint with
   0.7 m free behind it.
4. **Loaded driving (decision pending):** with the shelf lifted, the lidar sees the **right leg** at about
   0.19 m beside the robot (inside Nav2's `robot_radius` 0.20). It will probably block Nav2 while
   loaded. Fix by masking that spot while the jack is up (`laser_filters` box filter;
   recommended) or by narrowing the lidar angle to ±110°. This needs the owner's OK and has not been tested.

**Operational notes learned on the robot:**
- `pallet_finder` reads its config only at startup: **restart it after any config change**.
  `shelf_pick` refuses to run if the live values differ from the config file.
- Run exactly **one** `shelf_ops` (a second instance refuses to start).
- Tag glare on a glossy print makes that tag unreadable. Before a demo, check that both tags read
  with `~/research_logs/tools/tagrate.py`; both should be above 70 %.
- limo2's Wi-Fi drops often. Run multi-step jobs as detached scripts on the robot.
- Camera: brightness 50, contrast 48, backlight 2 (applied by the launch file; a sweep showed nothing better).
- For a low-bandwidth camera view in RViz: `~/research_logs/tools/cam_preview.py` →
  `/limo2/camera/preview/compressed`.

## 1. The delivery flow we want

| # | Who drives | Step |
|---|---|---|
| 1 | **RMF** | Delivery task awarded to limo2. Nav2 drives to the shelf's **staging waypoint**: about **0.6–0.9 m in front of the shelf, roughly facing it**. It doesn't need to be precise; within ±10 cm and ±25° is fine. |
| 2 | **limo2** (`/limo2/shelf_pick`) | Searches for the leg tags, aligns, drives in under the shelf (AprilTag + PID), then **raises the jack**. The shelf is now on the robot. |
| 3 | **RMF** | Drives to the **drop waypoint** carrying the shelf (see §7: loaded driving still to be checked once). |
| 4 | **limo2** (`/limo2/shelf_drop`) | **Lowers the jack**, then **reverses straight out** 0.65 m from under the shelf. No rotation. |
| 5 | **RMF** | Takes over again: next task, or back to the charger. |

Natural RMF mapping: a **delivery task** whose `pickup` is handled by a dispenser that calls
`/limo2/shelf_pick`, and whose `dropoff` is handled by an ingestor that calls `/limo2/shelf_drop`.
Report SUCCESS or FAILED from the service result. The existing hub-side `payload_handler.py` (limo2
fleet adapter) is the place for this. Today it calls `/limo2/jack_up` and `/limo2/jack_down` directly;
replace those calls with `shelf_pick` and `shelf_drop`.

## 2. Interface (all under namespace `/limo2`, only standard ROS types)

| Name | Type | Meaning |
|---|---|---|
| `/limo2/shelf_pick` | `std_srvs/Trigger` service | dock under the shelf, then jack up. **Blocks until done (≈20–60 s).** |
| `/limo2/shelf_drop` | `std_srvs/Trigger` service | jack down, then reverse out. **Blocks until done (≈15 s).** |
| `/limo2/shelf_stop` | `std_srvs/Trigger` service | abort the running operation now: children killed, zero velocity |
| `/limo2/shelf_ops/state` | `std_msgs/String`, **latched**, JSON | `{"op": IDLE\|PICK\|DROP, "step": CHECK\|DOCK_STAGE\|DOCK_APPROACH\|JACK_UP\|JACK_DOWN\|UNDOCK\|DONE, "result": RUNNING\|SUCCESS\|FAILED\|STOPPED, "detail": "...", "t": unix_time}` |
| `/limo2/jack_state` | `std_msgs/String`, latched (from `jack_server`) | `'0'` down, `'1'` up, `MOVING_UP`, `MOVING_DOWN`, `UNKNOWN`, `OFFLINE` |

- **Call the services with a timeout of ≥ 120 s** (async call, then wait on the future). A Trigger
  response only arrives at the end.
- `success=True` means the whole operation finished. `success=False` puts the reason in `message`,
  prefixed `FAILED:` or `STOPPED:`.
- **Only one operation at a time.** A second call while one is running returns `success=False`,
  `busy: ...` immediately.

## 3. Preconditions the caller must guarantee

| | PICK | DROP |
|---|---|---|
| Jack | `/limo2/jack_state == '0'` (down). Otherwise it fails at once and nothing moves. | `== '1'` (up). Otherwise it fails at once and nothing moves. |
| Robot position | at the staging waypoint, **a leg tag in camera view**, within ~0.5–1.1 m, heading ≤ ~55° off | at the drop waypoint, stopped |
| **Nav2** | **no active NavigateToPose goal.** Docking publishes `/limo2/cmd_vel` directly; a running Nav2 goal would fight it. The adapter must finish/cancel navigation before calling. | same |
| Clear space | ~1 m around the shelf for staging turns (it refuses to rotate within 0.35 m of a leg) | **0.7 m free behind the robot**: the reverse is blind, because the lidar faces forward |
| Running nodes | `jack_server`, `pallet_finder` + AprilTag pipeline, `shelf_ops` (§5) | `jack_server`, `shelf_ops` |

## 4. What happens inside (failure behaviour)

**PICK**
1. CHECK: jack `'0'`, `pallet_finder` running.
2. DOCK_STAGE: resets the finder, then runs `shelf_stage` (search → turn-drive-turn to 0.68 m in
   front → relock until stable).
3. DOCK_APPROACH: runs `docking_pid`, a PID drive-in. **Entry gate ±2 cm / ±4°**: if the robot isn't
   aligned it stops *before* the legs and the step fails.
4. JACK_UP: waits 1.5 s at standstill (`jack_server` refuses while the robot moves), calls
   `/limo2/jack_up`, which stops on the TOP limit switch, then confirms `jack_state == '1'`.

**If the docking steps fail, the jack never moves.** The robot is left wherever it stopped: in front
of the shelf, or partly in. Recovery: `shelf_stop` if needed, then either retry `shelf_pick` (it
re-searches from where it is, if it is still within range) or fail the task to a human.

**DROP**
1. CHECK: jack `'1'`.
2. JACK_DOWN: `/limo2/jack_down`, which stops on the BOTTOM switch, then confirms `'0'`.
3. UNDOCK: runs `shelf_undock`, a straight reverse of 0.65 m on odometry with heading hold. It aborts
   if it drifts more than 2.5 cm sideways while still between the legs.

**If the jack fails to lower, the robot does not move.** If the undock fails, the shelf is already
down, but the robot may still be partly under it. **Never let Nav2 rotate the robot in place while it
is between the legs**: the motor's swing radius (0.26 m) is wider than the half-gap (0.195 m).

**Measured timings:** jack up ≈ 4.2 s, jack down ≈ 3.9 s (limit-switch stop, caps 5.5 / 4.7 s).
Docking from staging ≈ 15–40 s. Undock ≈ 12 s.

## 5. Starting it on limo2

`shelf_ops` uses whatever middleware it is started in. Child steps inherit the environment, so for
RMF start it in the **rmw_zenoh** robot environment like the other robot nodes:

```bash
source /opt/ros/humble/setup.bash; source ~/ws_rmw_zenoh/install/setup.bash; source ~/agilex_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0
export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/localhost:7447"];scouting/multicast/enabled=false'
ros2 run limo2_pallet_docking shelf_ops --ros-args -r __ns:=/limo2
```

Needed in the RMF launch (`robot_zenoh.sh` / `Fleet_Zenoh.sh` on the hub):
- **Bringup with the camera pipeline:** `limo_start.launch.py use_apriltag:=true tag_size:=0.039`.
  That also starts `pallet_finder` (from `limo2_apriltag.launch.py`). Today's default is `use_apriltag:=false`.
- **`jack_server`**: already supported (`PAYLOAD_SERVER=~/esp32_jack/jack_server.py`).
- **`shelf_ops`**: a new process. Start it after bringup, and add `shelf_ops|shelf_stage|docking_pid|shelf_undock|pallet_finder`
  to the kill list (`MATCH`) in `robot_zenoh.sh` so `stop` really stops them.
- The robot-side `rmf_watchdog.py` zeroes `cmd_vel` if the RMF heartbeat is lost for 3 s. That stays
  correct and also protects docking.

Manual test (any terminal in the same environment):
```bash
ros2 service call /limo2/shelf_pick std_srvs/srv/Trigger     # robot in front of a shelf, jack down
ros2 service call /limo2/shelf_drop std_srvs/srv/Trigger     # robot under the shelf, jack up
ros2 service call /limo2/shelf_stop std_srvs/srv/Trigger     # emergency stop of the operation
ros2 topic echo /limo2/shelf_ops/state
```
Standalone (no RMF, CycloneDDS): `~/limo2_dock.sh start | pick | drop | jack | estop | stop` still
works as before.

## 6. Nav graph / task needs (RMF side)

- Per shelf: one **staging waypoint** 0.6–0.9 m in front of the shelf's open side, with its
  orientation facing into the shelf. That is the pickup place (dispenser).
- Per drop location: a **drop waypoint** with enough room behind it for the 0.65 m reverse. That is
  the dropoff place (ingestor). After DROP the robot is ~0.65 m behind the drop waypoint, along its
  heading.
- After PICK the robot is ~0.6 m **ahead** of the staging waypoint (under the shelf). The adapter
  must accept that position for the next leg. With EasyFullControl, check `max_merge_waypoint_distance` /
  `max_merge_lane_distance`.

## 7. Known gaps (not done, needed before a real loaded delivery)

1. **Driving with the shelf on top (step 3): to verify, probably fine.** The shelf is a two-legged
   inverted U. When docked and lifted, its **two legs hang to the LEFT and RIGHT of the robot**
   (about 3.5 cm from the body at the motor side), not in front of the lidar. Nav2 only has a
   problem if the lidar scan reaches sideways far enough to hit them (they would show up as two
   fixed points about 0.2 m to the sides, inside `robot_radius 0.20`, i.e. lethal). Check once on
   the robot with the shelf lifted: `ros2 topic echo /limo2/scan` (or RViz) and look for returns at
   roughly ±90°, 0.15–0.25 m. If there are none, nothing is needed. If there are, add a
   `laser_filters` angular-bounds or box filter for those two spots while loaded (Nav2/robot config
   change: needs the owner's approval). Lower speed while loaded is still recommended.
2. **Loaded drive not tested at all.** The jack has lifted the shelf (owner confirmed), but no RMF
   leg has been driven with it.
3. **No rear sensing** during the undock reverse. It relies on the drop place being clear behind.
4. limo2 has been running standalone on CycloneDDS since 2026-10. It has to go back to the Zenoh
   stack for RMF. The docking nodes are middleware-agnostic, but the full Zenoh stack with the
   camera pipeline has not been run yet.
5. **Tested on limo2 on 2026-12-13 (standalone CycloneDDS, no RMF):** `shelf_pick` succeeded (staged from ~1.1 m,
   docked at 0.0 cm / 0.2°, jack up). The owner then measured it **4 cm too deep** → `drive_in_depth` 0.060 → 0.020
   (not re-tested yet). `shelf_drop`: jack down OK; the undock step failed the first time only because
   `shelf_undock` had never been deployed. After deploying it, the undock ran live: **0.645 m straight back, 0.0 cm
   drift**. With the shelf lifted, **the lidar does not see the legs** (scan is ±120°, legs at ~±126°): no laser filter
   needed for loaded driving.
6. Two `shelf_ops` instances on one service name both execute every call (it happened once: a double jack_up). The
   node now refuses to start if `/limo2/shelf_pick` is already served, and stops cleanly on SIGINT/SIGTERM.
   `limo2_dds.sh stop` kills it too.

## 8. Hardware facts (current)

- Jack ESP32 firmware **v5.2**: IBT-2 RPWM D18, LPWM D19, R_EN D2, L_EN D4. Limit switches
  **TOP D25, BOTTOM D27** (NC to the pin, COM to GND, internal pull-ups). Tool: `~/esp32_jack_v5/tools/jack.py`.
- Jack host code: `~/esp32_jack/` on limo2 (`jack_server.py` = ROS node, `jack_state.py` = rules,
  `jack_serial.py` = CLI). There is no colcon package; the scripts are run by path.
- Shelf: two-legged inverted U (2 legs only; when docked they are beside the robot, left and right), inner gap 39 cm, **robot 32 cm wide with the jack motor (3.5 cm each side)**, height clearance ~2 mm.
- **Tags (since 2026-11-25, read from limo2's live config files):** tag36h11 **ID 0 = LEFT leg, ID 1 = RIGHT leg**, black square **40 mm** (`tag_size` 0.040 in bringup `limo_start.launch.py` / `limo2_apriltag.launch.py` / `limo2_dds.sh TAG_SIZE`, and in `pallet_finder.yaml`), spacing **0.447 m**, `lateral_offset` **-0.015**, `drive_in_depth` **0.020** (0.060 docked 4 cm too deep on 2026-12-13). **The authoritative values are always `config/pallet_finder.yaml` and `config/shelf_stage.yaml` on limo2; check them, not this README.**
- Docking details and tuning: `~/limo2_handover/04_DOCKING_METHOD.md` (laptop).

## 9. Deploying changes to limo2 (done 2026-12-13; repeat after edits)

From the laptop, once limo2 answers on SSH:
```bash
scp ~/limo2_pallet_docking_copy/limo2_pallet_docking/shelf_ops.py agilex@192.168.0.141:~/agilex_ws/src/limo2_pallet_docking/limo2_pallet_docking/
scp ~/limo2_pallet_docking_copy/setup.py ~/limo2_pallet_docking_copy/package.xml ~/limo2_pallet_docking_copy/README_RMF_SHELF_OPS.md \
    agilex@192.168.0.141:~/agilex_ws/src/limo2_pallet_docking/
# on limo2 (back up first; the package is symlink-installed but the new entry point needs one build):
cd ~/agilex_ws && colcon build --symlink-install --packages-select limo2_pallet_docking
ros2 pkg executables limo2_pallet_docking      # must list shelf_ops
```
Then test on the robot in this order: DROP-check and PICK-check failures (wrong jack state, no
finder), then a real `shelf_pick`, then a real `shelf_drop`.
