# limo2: jack and shelf docking

limo2 finds a shelf by two AprilTags, drives under it, lifts it with a screw jack, and later lowers it and backs out.

## The shelf and tags

| | |
|---|---|
| Shelf | two legs, 39 cm apart on the inside |
| Robot width with jack motor | 32 cm, so only **3.5 cm free on each side** |
| Tags | family `tag36h11`, black square 40 mm |
| Left leg / right leg | ID **0** / ID **1** |
| Distance between tags | 0.447 m |

## Commands (on limo2, with its stack running)

```bash
ros2 service call /limo2/shelf_pick std_srvs/srv/Trigger    # dock under the shelf and lift: 20 to 60 s
ros2 service call /limo2/shelf_drop std_srvs/srv/Trigger    # lower and back out: about 20 s
ros2 service call /limo2/shelf_stop std_srvs/srv/Trigger    # stop the running operation
ros2 topic echo /limo2/shelf_ops/state                      # what it is doing now
ros2 topic echo /limo2/jack_state                           # 0 down, 1 up, MOVING_UP, MOVING_DOWN, UNKNOWN, OFFLINE
```

**Before a pick:** the jack is down, both tags are in view, limo2 is 0.5 to 1.1 m in front, and no navigation goal is running.
**Before a drop:** the jack is up, and at least 0.7 m behind the robot is clear. It cannot see behind itself.

## How a pick works

| Step | Program | What it does |
|---|---|---|
| 1 | Isaac ROS AprilTag | finds the tags in the camera picture, on the GPU |
| 2 | `pallet_finder` | works out where the shelf is from both tags |
| 3 | `shelf_stage` | turns and drives to 0.68 m in front, square to the shelf |
| 4 | `docking_pid` | drives in at 0.06 m/s. At the legs it must be within **2 cm and 4 degrees**, or it stops |
| 5 | `jack_server` | lifts until the top switch is pressed |

The last 0.4 m is driven without seeing the tags, using wheel and IMU position. The control equations are in
[`docs/limo2_shelf_centering_PID_equations.png`](../docs/limo2_shelf_centering_PID_equations.png).

## Settings

In `agilex_ws/src/limo2_pallet_docking/config/`. **Restart limo2's stack after changing them.** `shelf_pick` refuses to run if the
running values differ from the file.

| Setting | Value | Meaning |
|---|---|---|
| `drive_in_depth` | 0.020 m | how far past the tags to stop. **0.060 was too deep and tipped the shelf** |
| `lateral_offset` | -0.015 m | sideways correction for the jack motor |
| `tag_size`, `tag_spacing` | 0.040 m, 0.447 m | must match the real tags |
| `staging_dist` | 0.68 m | where it lines up before driving in |
| `kp`, `kd` | 1.5, 0.1 | steering strength |
| `distance` (undock) | 0.65 m | how far it backs out |

`drive_in_depth` is in three files: `pallet_finder.yaml`, `shelf_stage.yaml` and `docking_pid.yaml`. Keep all three the same.

## The jack

ESP32 → BTS7960 motor driver → 12 V motor → screw jack. The ESP32 connects to the robot by USB.
The firmware in use is `esp32_jack/firmware_v5.2/`.

| Signal | ESP32 pin |
|---|---|
| RPWM (up) / LPWM (down) | 18 / 19 |
| R_EN / L_EN | 2 / 4 |
| Top switch / bottom switch | 25 / 27 |

Going up takes about 3.6 s and down about 3.2 s. Each stops at its switch, with a time limit as backup.

```bash
cd ~/esp32_jack
python3 jack_serial.py ping          # is the ESP32 answering?
python3 jack_serial.py status        # position and switches
python3 jack_ctl.py status           # saved state
python3 jack_ctl.py history 20       # last moves
python3 jack_rezero.py               # move by hand: hold the arrow key, release to stop
```

**Safety rules**

1. **Never force a move when the state is `UNKNOWN`.** Look at the jack, bring it fully down with `jack_rezero.py`, then run
   `python3 jack_ctl.py set-state 0`.
2. Never move the jack while the robot is driving.
3. Never let limo2 turn while it is between the shelf legs. The motor sticks out further than the gap allows.

## Problems

| Problem | What to do |
|---|---|
| Jack state `OFFLINE` | ESP32 unplugged: check its USB cable. `ls /dev/ttyUSB*` should show two devices |
| Pick fails straight away | The jack is not down, or `pallet_finder` is not running |
| Tags not found | Check the distance, the light and glare on the tags |
| Pick stops at the legs | It was not centred well enough. Move it back and try again |
| The dashboard shows **HELD** | A step failed. Check the robot, move it clear of the legs, then cancel the task |

## What is tested

- **Works:** picking and dropping on the spot, recorded 3 and 2 times on 13 and 14 December 2026.
- **Not tested:** driving with the shelf lifted, and a full delivery through the fleet manager.
- **Open on Map 2:** the `pallet_1` point faces the wall. It must be moved to 0.8 to 0.9 m in front of where the shelf stands.
- Nav2 does not know the shelf is wider than the robot, so keep the route wide and the first runs supervised.

`agilex_ws/src/limo2_pallet_docking/README.md` is older and lists old tag numbers and sizes. Use the values on this page.
