# limo2_pallet_docking — AprilTag shelf docking for limo2 (2026-10-14)

Drives limo2 in under the two-legged shelf, centred between the legs. No jack yet. Standalone on
CycloneDDS (no Zenoh, no RMF).

**Use:** `~/limo2_dock.sh start | status | watch | plan | dock | estop | stop`

## Pipeline
| Stage | Node | What |
|---|---|---|
| camera | `limo_bringup/launch/limo2_apriltag.launch.py` (bringup `use_apriltag:=true`) | usb_cam → GPU rectify → GPU AprilTag (Isaac ROS 3.2), `/limo2/tag_detections`; v4l2 `backlight_compensation=2 contrast=48` after 8 s |
| shelf estimate | `pallet_finder` (started by the same launch file) | tags 22 (left) / 23 (right) → `/limo2/detected_dock_pose` (fine, PnP), `/limo2/detected_dock_pose_coarse` (pixel-based, tolerates oblique views), `/limo2/pallet_finder/status`, service `/limo2/pallet_finder/reset` |
| staging | `shelf_stage` | search (turn towards the missing tag) → stop-look → turn–drive–turn to 0.68 m in front, square → reset finder → wait for a stable fine lock |
| final approach | `docking_pid` | PID line-follow (lookahead 0.15) to the target, entry gate ±2 cm / ±4°, last ~0.4 m blind on the held pose, stop at the target |
| chain | `dock.sh [live]` | shelf_stage, then docking_pid only if staging succeeded |

## Calibrated values (tape-measured, 2026-10-14)
| Value | Where | Why |
|---|---|---|
| `tag_size` 0.039 | bringup arg | 43 mm read 10 % far at 0.4/0.6/1.0 m |
| camera at (0.085, 0, 0.175) m, pitch 2° up | URDF `limo_four_diff.xacro` | tape + tag heights |
| `tag_spacing` 0.40 | pallet_finder.yaml | camera 0.399–0.404 |
| `drive_in_depth` 0.060 | pallet_finder.yaml, docking_pid.yaml, shelf_stage.yaml | 0.035 stopped 2–3 cm short |
| `lateral_offset` 0.015 (left) | pallet_finder.yaml, shelf_stage.yaml | jack motor sticks out 9 cm right; 0.045 / 0.030 ended 1.5 cm left |
| clearance | — | 3.5 cm per side (39 cm gap, 32 cm robot), ~2 mm height |

## Envelope
Start within ~0.5–1.1 m of the shelf with at least one leg tag in view, any heading up to ~55° tested.
Detection gets marginal against bright backgrounds and with tags < ~35 px (≥ 1 m). Bigger matte tags
(8–10 cm) are the main remaining robustness improvement.

## Not done
Jack (LOAD/UNLOAD), RMF/Zenoh integration, collision monitor, Nav2 footprint for the motor
(robot_radius 0.20 < 0.205 m motor tip), tape verification of an angled-start run.
