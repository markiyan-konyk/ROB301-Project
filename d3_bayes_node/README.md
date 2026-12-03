# Deliverable 3: Bayesian localization node

The robot drives the loop exactly like D2 (same line following, colour classifier and office
counting) and runs a Bayes filter over offices 2..12. The belief starts uniform (unknown
start). At every office it reads the patch colour and updates the belief. After each office the
terminal prints the probability of every office and `Best guess: office N (p = 0.xx)`, adding
`CONFIDENT` once p > 0.8. A live bar chart (`belief_plot`) shows the same thing.

This folder is self-contained: `src/camera` (Pi camera package, sensor-data QoS, same as D2) and
`src/bayes_localization` (runs on the Remote PC). Package name differs from D2's, so both can be
built side by side in `~/ros2_ws`.

### Start the robot by hand

Once bringup and the camera are running (`ros2 topic list` on the PC shows `/odom`,
`/line_idx` and `/mean_img_rgb`), in **new** [PC] terminals:

```bash
ros2 run bayes_localization calibrate_colors   # once per session / lighting (robot does not move)
ros2 run bayes_localization belief_plot        # live chart (own terminal)
ros2 run bayes_localization localizer          # robot on any patch first: it starts driving
```

Ctrl+C stops the robot. `ros2 run bayes_localization localizer 6` stops after 6 offices.

## One-shot setup

[PC] On the Remote PC (skip `git clone` if you already have the checkout; `git pull` instead):

```bash
git clone https://github.com/markiyan-konyk/ROB301-Project.git
cd ROB301-Project
bash d3_bayes_node/setup.sh <PI_IP> --launch
```

Same script as D2 (see `d2_full_route/README.md` for what each step does). It configures the
network, copies and builds the camera package on the Pi, builds `bayes_localization` on the PC,
then opens the tabs: PI 1 bringup, PI 2 camera, PC belief plot, PC demo. The demo tab
calibrates first if `~/rob301_colors.json` is missing (add `--calibrate` to force it), then asks
you to press Enter. Open **new terminals afterwards** so they get the updated `~/.bashrc`.

## Manual launch

[PC] Configure and build once: `bash d3_bayes_node/setup.sh <PI_IP>`. Then, in new terminals:

| Terminal | Exact commands |
| --- | --- |
| [PI] 1: motors, lidar, odometry | `ssh pi@<PI_IP>`<br>`ros2 launch turtlebot3_bringup robot.launch.py` |
| [PI] 2: camera | `ssh pi@<PI_IP>`<br>`ros2 launch camera camera.launch.py` |
| [PC] 3: check topics, calibrate | `ros2 topic list` (must include `/odom /line_idx /mean_img_rgb`)<br>`ros2 run bayes_localization calibrate_colors` |
| [PC] 4: live chart | `ros2 run bayes_localization belief_plot` |
| [PC] 3: start, robot on a patch | `ros2 run bayes_localization localizer` |

## TA demo

1. Put the course map in `MAP` at the top of
   `src/bayes_localization/bayes_localization/localizer.py` (offices 2..12 in driving order).
2. Calibrate under the demo lighting (or check with `color_monitor`).
3. Place the robot on **any** patch, facing the driving direction (office numbers increasing,
   offices on its left). Note which office it really is, to tell the TA afterwards.
4. Start `localizer` (or press Enter in the PC demo tab), with `belief_plot` on screen.
5. Show the TA after each office (terminal + chart):
   - start patch: the belief is spread over all offices of that colour (e.g. orange: 5, 6, 9);
   - the next offices narrow it down; the best guess is usually right after 3 to 4 offices;
   - with the course tables one office goes above 0.8 (`CONFIDENT`) after 4 to 6 offices.
6. Tell the TA where it started; the best guess should be the office it is on now.
   Ctrl+C stops it.

What it prints per office (example):

```
=== Patch 3: z = blue  (predict(u=+1) + update) ===
  office  2: 0.02 #
  ...
  office  8: 0.62 #########################
  ...
Best guess: office 8 (p = 0.62)
```

How the filter runs: the start patch is an update only (the robot has not moved). At every later
office: `predict(u=+1)` (Table 1: 85 % moved one office, 10 % did not, 5 % went back), then
`update(z)` (Table 2: multiply by p(z | colour of each office), normalize). The measurement z of a
patch is the majority colour of its first 8 patch frames; if no colour has 60 %, z = `nothing`,
which changes nothing. `/belief` (`std_msgs/Float64MultiArray`, 11 values, offices 2..12) is
published after every office and once a second.

## Measure blue/green confusion (Table 2)

On our robot blue and green read almost the same, so the classifier swaps them sometimes. The
filter copes if Table 2 says how often. To measure it, with bringup + camera running:

1. [PC] `ros2 run bayes_localization color_monitor` (prints a class twice a second).
2. Put the robot fully on a **blue** patch. Count 20 lines: how many say `blue`, `green`, other.
3. Same on a **green** patch. Repeat on 2-3 different patches of each colour.
4. In `localizer.py`, `MEASUREMENT_MODEL`: the **blue column** (first number of each row) is
   what a real blue patch reads. Keep `'nothing'` at 0.10 and share the other 0.90 by your
   counts. Example: blue read blue 13/20, green 6/20, other 1/20 -> first numbers of the rows
   `'blue'` 0.60, `'green'` 0.25, `'yellow'` 0.025, `'orange'` 0.025, `'nothing'` 0.10
   (the column adds up to 1). Same for the green column (second number).
5. Restart `localizer`. If blue and green are 50/50, set both entries to 0.40/0.40: the filter
   then localizes on yellow/orange alone, which is enough on the practice map.

## Tuning knobs (top of `localizer.py`)

| Knob | Default | Purpose |
| --- | --- | --- |
| `MAP` | practice map | Offices 2..12 colours, driving order. Edit on demo day |
| `MEASUREMENT_MODEL` | Table 2 | p(z \| true colour); retune from `color_monitor` (above) |
| `VOTE_FRAMES`, `VOTE_MIN_SHARE` | 8, 0.6 | z = majority of the first 8 patch frames, `nothing` below 60 % |
| `CONFIDENT_P` | 0.8 | When `CONFIDENT` is printed |
| `SPEED`, `KP`, `MAX_TURN`, ... | D2 values | Driving: identical to D2, tune there first (see D2 README) |
| `PATCH_MAX_DIST` | blue/green/yellow 25, orange 40 | Per-colour patch limit, as in D2 (raise a colour's number if it is missed) |
| `LINE_MAX_JUMP`, `LINE_REACQUIRE` | 60 px, 5 | Ignore `/line_idx` jumps onto patches, as in D2 |

Python edits need no rebuild (symlink install): just restart the node.

## Troubleshooting

- **Robot does not move.** In a new [PC] terminal:
  1. `ros2 node list` must show `/localizer` (our node) and `/turtlebot3_node` (bringup).
  2. If the demo tab prints `STOPPED: waiting for fresh /line_idx AND /mean_img_rgb`:
     `ros2 topic hz /line_idx` and `ros2 topic hz /mean_img_rgb` must both show a rate;
     if not, look at the PI 2 camera tab.
  3. `ros2 topic echo /cmd_vel --once` must show `linear.x` around 0.05. If it does and the
     robot still does not move, restart the PI 1 bringup tab.
- Topics missing on the PC: rerun setup (network step 3), then open new terminals.
- Robot turns away from the line: flip the sign of `KP`.
- Robot spins / leaves the tape when it reaches an office: `/line_idx` jumped onto the bright patch. The log shows `Ignored N /line_idx jumps`. Lower `LINE_MAX_JUMP` (e.g. 40) if it still swerves at patches; raise it (e.g. 90) if it now loses the tape in sharp corners.
- Offices missed or extra offices counted: recalibrate
  (`bash d3_bayes_node/setup.sh <PI_IP> --launch --calibrate`) or check `color_monitor`.
  One missed office is tolerated by the motion model, but many will mislead the filter.
- Belief converges to the wrong office: check `MAP` (driving order, office 2 first) and that
  the robot drives with offices on its **left**; then measure blue/green confusion (above).
- `belief_plot` prints `no screen available`: run it in a terminal on the PC desktop, not over ssh.
- `Package 'turtlebot3_bringup' not found` on the Pi, `no job control` messages: see D2 README.

## Checks without ROS

[PC] From the repository root (plain Python, also on Windows):

```bash
python3 d3_bayes_node/test_logic.py
```

Covers all of D2's tests plus: the D1 Table 3 scenario (office 8, p = 0.87), predict/update,
the 8-frame vote, the start-patch rule, convergence from every start office, and convergence
when blue and green are always swapped. Still to test on the robot: the real blue/green
confusion, how many offices it really needs, and everything D2 lists.
