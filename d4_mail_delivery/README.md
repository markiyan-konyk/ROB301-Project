# Deliverable 4: proof-of-concept mail delivery

## Demo day checklist

1. **Map announced** -> edit `MAP` at the top of
   `d4_mail_delivery/src/mail_robot/mail_robot/mail_robot.py` (offices 2..12, driving order).
   Save. No rebuild needed.
2. **Targets given** -> type them at the `Target offices (e.g. 3 7 10):` prompt of the PC demo
   tab (or `ros2 run mail_robot mail_robot 3 7 10`).
3. **Place the robot** on the start patch, facing the driving direction (office numbers
   increasing, offices on its left).
4. **Press Enter.** It drives, localizes, and at each target: stops on the office, turns 90° left,
   pauses 2 s, turns back, continues. After the third delivery it stops and prints a summary.

Second attempt: if the robot leaves the line, it may be put back by hand so the tape is in
camera view again (small penalty). Restart the node for a fresh attempt (the belief restarts
uniform).

### Start the robot by hand

Once bringup and the camera are running (`ros2 topic list` on the PC shows `/odom`,
`/line_idx` and `/mean_img_rgb`), in **new** [PC] terminals:

```bash
ros2 run mail_robot calibrate_colors       # once per session / lighting (robot does not move)
ros2 run mail_robot belief_plot            # live chart (own terminal)
ros2 run mail_robot mail_robot 3 7 10      # robot on the start patch first: it starts driving
```

Ctrl+C stops the robot. The node refuses to start unless it gets exactly 3 different offices
in 2..12.

## What it does

Same driving, colour classifier and office counting as D2 and the same Bayes filter as D3
(belief printed after every office, `/belief`, `belief_plot`). After each office's Bayes update:

- best office is a remaining target and p(best) >= `DELIVER_P` (0.7) -> deliver:
  1. drive straight `PATCH_CENTER_DIST` (0.10 m, measured with `/odom`) to be on the office
     (the camera sees the patch before the robot is on it);
  2. stop, rotate +90° (left) using the `/odom` yaw at `ANGULAR_SPEED` (0.4 rad/s);
  3. pause 2 s, rotate back -90°;
  4. log `Delivered to office N (k of 3)`, then continue (line following picks the tape up again).
- best office is a target but p < 0.7 -> log `Maybe at target ...: keep going`; it delivers there
  on the next lap.
- after the third delivery: stop, print the summary (office, offices passed, time), stay stopped.

While delivering the colour readings are ignored (turning shows floor and patch), and the robot
waits if `/odom` stops.

## One-shot setup

[PC] On the Remote PC (skip `git clone` if you already have the checkout; `git pull` instead):

```bash
git clone https://github.com/markiyan-konyk/ROB301-Project.git
cd ROB301-Project
bash d4_mail_delivery/setup.sh <PI_IP> --launch
```

Same script as D2/D3 (see `d2_full_route/README.md` for each step). Tabs: PI 1 bringup, PI 2
camera, PC belief plot, PC demo. The demo tab calibrates first if `~/rob301_colors.json` is
missing (`--calibrate` forces it), asks `Target offices (e.g. 3 7 10):`, then waits for Enter.
Open **new terminals afterwards** so they get the updated `~/.bashrc`.

## Manual launch

[PC] Configure and build once: `bash d4_mail_delivery/setup.sh <PI_IP>`. Then, in new terminals:

| Terminal | Exact commands |
| --- | --- |
| [PI] 1: motors, lidar, odometry | `ssh pi@<PI_IP>`<br>`ros2 launch turtlebot3_bringup robot.launch.py` |
| [PI] 2: camera | `ssh pi@<PI_IP>`<br>`ros2 launch camera camera.launch.py` |
| [PC] 3: check topics, calibrate | `ros2 topic list` (must include `/odom /line_idx /mean_img_rgb`)<br>`ros2 run mail_robot calibrate_colors` |
| [PC] 4: live chart | `ros2 run mail_robot belief_plot` |
| [PC] 3: start, robot on the start patch | `ros2 run mail_robot mail_robot 3 7 10` |

D4 needs bringup for real: `/odom` is used for the 10 cm and the 90° turns.

## Tuning knobs (top of `mail_robot.py`)

| Knob | Default | Purpose |
| --- | --- | --- |
| `MAP` | practice map | Edit on demo day |
| `MEASUREMENT_MODEL` | Table 2 | Copy the numbers measured in D3 (`d3_bayes_node/README.md`) |
| `PATCH_CENTER_DIST` | 0.10 m | Stops before the patch centre -> larger; after it -> smaller |
| `DELIVER_P` | 0.7 | Lower = delivers earlier but may deliver to the wrong office |
| `ANGULAR_SPEED` | 0.4 rad/s | Slower if the turns overshoot, faster if too slow |
| `YAW_TOL`, `PAUSE_SECONDS` | 0.03 rad, 2 s | Turn accuracy, pause at the office |
| `SPEED`, `KP`, `MAX_TURN`, ... | D2 values | Driving, identical to D2 |
| `LINE_MAX_JUMP`, `LINE_REACQUIRE` | 60 px, 5 | Ignore `/line_idx` jumps onto patches, as in D2 |
| `PATCH_MAX_DIST` | blue/green/yellow 25, orange 40 | Per-colour patch limit, as in D2 (raise a colour's number if it is missed) |

## Troubleshooting

- **Robot does not move.** In a new [PC] terminal:
  1. `ros2 node list` must show `/mail_robot` (our node) and `/turtlebot3_node` (bringup).
  2. If the demo tab prints `STOPPED: waiting for fresh /line_idx AND /mean_img_rgb`:
     `ros2 topic hz /line_idx` and `ros2 topic hz /mean_img_rgb` must both show a rate;
     if not, look at the PI 2 camera tab. `STOPPED: delivering but no fresh /odom`:
     `ros2 topic hz /odom`, look at the PI 1 bringup tab.
  3. `ros2 topic echo /cmd_vel --once` must show a velocity. If it does and the robot still
     does not move, restart the PI 1 bringup tab.
- `mail_robot: error: give exactly 3 target offices`: retype them, e.g. `3 7 10`.
- Topics missing on the PC: rerun setup (network step 3), then open new terminals.
- Robot turns away from the line: flip the sign of `KP`.
- Robot spins / leaves the tape when it reaches an office: `/line_idx` jumped onto the bright patch. The log shows `Ignored N /line_idx jumps`. Lower `LINE_MAX_JUMP` (e.g. 40) if it still swerves at patches; raise it (e.g. 90) if it now loses the tape in sharp corners.
- Turns right instead of left, or not 90°: check `ros2 topic echo /odom` yaw increases when
  turning left; lower `ANGULAR_SPEED` if it overshoots.
- Never delivers: it is not confident yet (see the printed p); check `MAP`, calibration and the
  blue/green numbers in `MEASUREMENT_MODEL` (D3 README). It keeps lapping until it is.
- Delivers at the wrong office: raise `DELIVER_P`, check `MAP` and the driving direction.
- Patches missed / extra offices: recalibrate
  (`bash d4_mail_delivery/setup.sh <PI_IP> --launch --calibrate`).

## Checks without ROS

[PC] From the repository root (plain Python, also on Windows):

```bash
python3 d4_mail_delivery/test_logic.py
```

Covers D2's and D3's tests plus target parsing and the delivery manoeuvre (10 cm, left turn
first, 90°, 2 s pause, back on heading, also across the ±180° yaw jump). Still to test on the
robot: where it really stops relative to the patch centre (`PATCH_CENTER_DIST`), the turn
accuracy with real odometry, and the full demo.
