# Deliverable 4: mail delivery

From an unknown starting patch, localize and deliver to three distinct requested
offices. At each confident target, drive forward 0.10 m using odometry, stop,
turn left 90 degrees, pause 2 seconds, turn back, and resume. After delivery
three, keep publishing zero velocity until Ctrl+C. Targets are visited in
encounter order, not the order entered.

## Demo day checklist

1. Edit `MAP` at the top of `src/mail_robot/mail_robot/mail_robot.py` to match the announced map.
2. Enter the three target offices at the setup prompt (each 2..12, no repeats).
3. Place the robot on its assigned starting patch, facing increasing office numbers, offices on its left.
4. Press Enter to start. On the second attempt, the course permits placing the robot back on the line by hand with a small penalty.

## Start the robot by hand

With bringup and camera already running, open a **new [PC] terminal**. Calibration
is stationary; run it once per lighting setup. Close the other driving demo first.

```bash
ros2 run mail_robot calibrate_colors
ros2 run mail_robot mail_robot 3 7 10
```

In another **[PC] terminal**, show the live belief:

```bash
ros2 run mail_robot belief_plot
```

Ctrl+C in the driving terminal publishes zero velocity five times before exiting.
Never run D2, D3, and D4 driving nodes together: they share `/cmd_vel`.

## One-shot path

**[PC]** On the lab Remote PC (Ubuntu 24.04, ROS 2 Jazzy), clone once; skip cloning
if this checkout is already present:

```bash
git clone https://github.com/markiyan-konyk/ROB301-Project.git
cd ROB301-Project
bash d4_mail_delivery/setup.sh <PI_IP> --launch --calibrate
```

Replace `<PI_IP>` with the robot's IPv4 address. Close old robot tabs before rerunning.
The Pi password is `turtlebot`. Setup configures SSH and ROS networking, builds the
camera in `~/turtlebot3_ws` on the Pi and this package in `~/ros2_ws` on the PC,
then opens bringup, camera, belief plot and demo tabs. It polls for topics for up
to 90 seconds; a missing-topic warning does not prevent the waiting demo from opening.
The demo asks you to position the robot before starting. It also asks for three target offices.

Omit `--calibrate` to reuse `~/rob301_colors.json`; a missing file automatically
triggers calibration during launch. Omit `--launch` to configure/build only.
Open **new terminals afterwards** to load the changed networking and workspace.
Do not move the checkout: the PC installation links back to it. No dependencies
are installed by this script; use the lab environment.

## Manual launch

**[PC]**, from the repository root, configure once:

```bash
bash d4_mail_delivery/setup.sh <PI_IP>
```

Open new terminals, then run these in order. Keep driver terminals open.

| Terminal | Commands |
| --- | --- |
| [PI] 1: motors, lidar, odometry | `ssh pi@<PI_IP>` then `ros2 launch turtlebot3_bringup robot.launch.py` |
| [PI] 2: camera | `ssh pi@<PI_IP>` then `ros2 launch camera camera.launch.py` |
| [PC] 3: check and calibrate | `ros2 topic list` then `ros2 run mail_robot calibrate_colors` |
| [PC] 4: stationary colour check | `ros2 run mail_robot color_monitor` |
| [PC] 5: plot | `ros2 run mail_robot belief_plot` |
| [PC] 3: start demo | `ros2 run mail_robot mail_robot 3 7 10` |

The Pi's normal shell loads its lab environment. The camera launch already starts
the camera driver; do not start another one. Check `/line_idx`, `/mean_img_rgb`,
and `/odom` are visible on the PC before beginning.

## How localization works

`MAP` at the top of the demo node lists the colours of offices 2..12 in driving
order, wrapping 12 to 2. Start with equal probability for all offices. The starting
patch causes an **update only**; each later detected patch causes one +1 prediction
and one update. `logic.py` contains the D1 Table 1 motion probabilities and Table 2
measurement probabilities. These are course defaults, not measured robot accuracy.

A measurement is taken as soon as D2 confirms the arrival (at least 4 frames over
0.5 s), from the patch frames seen so far (at most eight): the majority colour if it has
at least 60 % of them, otherwise `nothing`. (Waiting for eight frames gave `nothing` on
short patches, after the robot had already left them, and D4 then skipped deliveries:
lab-observed.) The start patch is measured after eight frames or when the robot leaves it. A short false glimpse
that never confirms produces no office event. Sensor outages discard partial votes.

Every update prints all office probabilities with text bars and the best office;
`CONFIDENT` means probability strictly above 0.8. `/belief` contains 11 values in
office order and is republished every 0.5 seconds so a late plot can display it.
The plot highlights the best office and exits quietly on a headless Linux session.

## Delivery behavior

After a patch update, deliver only if the most probable office is an undelivered
target and its probability is at least `DELIVER_P` (0.7). If uncertain, continue
around the loop and try on a later pass. This threshold is separate from the 0.8
terminal `CONFIDENT` label. Each target is delivered once.

`PATCH_CENTER_DIST` is measured from the odometry position when delivery begins.
The turn uses wrap-safe yaw error relative to the original heading; returning
uses that same heading. Camera views during centering/turning/pausing do not count
as new offices. After returning, line following resumes at once (an earlier version drove
straight until a clean line gap was seen, and drove off the tape when the office was on a
curve: lab-observed). The patch was already measured, so it is not counted twice. If a target
is passed without delivering, the terminal says why (`NOT delivering to target office N: ...`). The third delivery stops immediately
after returning to the route heading and prints the delivered-office summary.

Both camera topics **and odometry** must be fresh (within 1 second), including
during a delivery maneuver. Otherwise publish zero velocity; resume when fresh.
Arrival detection is camera-based, not a physical patch-center measurement: tune
the 0.10 m approach on the actual course, especially near curves.

## Calibration and blue/green confusion

The camera averages the top 200 image rows. Calibration takes 30 RGB samples per
class and saves `~/rob301_colors.json`. The copied D2 rules compare normalized
channel shares using calibrated thresholds, retaining the raw RGB patch-distance
gate. An uncertain colour is not evidence that the robot has left an office.
A new arrival needs four frames spanning 0.5 seconds; another arrival requires
four confirmed tape/floor frames spanning 1.0 second first. These recent D2 fixes
still require course validation. Uniform brightness changes affect channel shares
less, but the raw distance gate and camera white balance still make recalibration
necessary. Blue and green were close in the recorded lab readings.

To retune the measurement model:

1. **[PC]** Run `ros2 run mail_robot color_monitor` after calibration.
2. Hold the robot fully over each known colour in turn under demo lighting. Record
   many displayed labels, especially how often blue reads green and vice versa.
   Move between representative viewing positions and repeat. An `unknown`/`line`
   on a full patch indicates a detection problem to fix before relying on Bayes.
3. Edit `MEASUREMENT_MODEL` in `src/mail_robot/mail_robot/logic.py`.
   Rows are measured blue, green, yellow, orange, nothing; columns are **true**
   blue, green, yellow, orange. Each true-colour column must sum to 1. For example,
   the true-blue column's green entry is the fraction of blue observations that
   were labelled green. Do not transpose these meanings.
4. The filter consumes eight-frame votes, so also compare the driving node's
   `measurement=` logs against known patches over repeated passes. Use these
   per-patch frequencies for the final model (including `nothing`); stationary
   monitor frequencies are only an initial estimate. Missed/double offices need
   detection fixes, not just a new colour confusion table.
5. Restart the node after editing; the symlink Python install needs no rebuild.

No empirical confusion values are invented here. Confidence can be wrong if the
map, office counting, or measurement model is wrong.

## TA demo

1. Enter the actual map in the node's `MAP`, calibrate, and check stationary colours.
2. Place the robot on any office patch, facing increasing office numbers, offices
   on the left. Tell the TA the true starting office.
3. Start the demo and show the initial belief, then the terminal probabilities and
   live plot after successive offices. Same-colour offices initially remain ambiguous.
4. Look for convergence over the next few offices (the spec suggests 3-5); compare
   the best guess against the true office. This is a demo objective, not a guarantee
   with the default model or ambiguous colour readings.
5. Show all three delivery turns and the final stopped summary.

## Tuning

Edit the marked constants at the top of `src/mail_robot/mail_robot/mail_robot.py`:

| Constant | Starting value | Purpose |
| --- | --- | --- |
| `MAP` | 11 course colours | Office colours in driving order |
| `SPEED`, `KP`, `KI`, `KD` | 0.05, 0.003, 0, 0 | D2 line following |
| `MAX_TURN`, `TURN_SLOWDOWN` | 0.8, 0.6 | Limit turns and slow down in corners |
| `LINE_MAX_JUMP` | 60 px | `/line_idx` is the brightest image column; near an office it can jump from the tape onto the bright patch (robot spun). Bigger jumps are ignored and the robot keeps its recent turn rate. Same as D2 |
| `PATCH_LINE_MAX_JUMP` | 20 px | Same while a patch is in view (stops the steering creeping onto the patch on straight tape). Lower to 10 if it still turns entering a colour; raise to 30 if it loses the tape on curves near offices |
| `LINE_REACQUIRE`, `HOLD_SMOOTHING` | 5, 0.2 | Steady readings to accept a new tape position; smoothing of the held turn |
| `PATCH_REACQUIRE_WINDOW` | 120 px | With a patch in view, a new steady tape position is accepted only this close to the image centre (the bright spot on a patch is at the edge). Lets it find the tape between close patches and after a delivery turn. Raise to 160 if it still drives straight off the tape there; lower to 80 if it swerves towards patches |
| `PATCH_MAX_DIST` | blue/green/yellow 25, orange 40 | Per-colour RGB distance to count as that patch. Orange is far from the floor colour and was never detected at 25. Raise a colour's number if it is missed |
| `LINE_MAX_DIST` | 25 | RGB distance to the calibrated line colour to confirm a real gap between offices |
| `DEBOUNCE` | 4 | Minimum consecutive frames per transition |
| `PATCH_CONFIRM_SECONDS`, `LINE_CONFIRM_SECONDS` | 0.5, 1.0 | Reject brief detections and gaps; long settings can miss short patches/gaps |
| `VOTE_FRAMES`, `VOTE_SHARE` | 8, 0.6 | Colour vote length and minimum agreement |
| `CONFIDENT_P` | 0.8 | Terminal confidence label |
| `DELIVER_P` | 0.7 | Minimum probability for delivery |
| `PATCH_CENTER_DIST` | 0.10 m | Approach distance; adjust if before/after patch center |
| `ANGULAR_SPEED`, `YAW_TOLERANCE` | 0.4 rad/s, 0.04 rad | Delivery turn control |
| `DELIVERY_PAUSE` | 2 s | Pause facing the office |

## Robot does not move

In a new **[PC]** terminal:

1. `ros2 node list`: check `/mail_robot` and `/turtlebot3_node` exist.
2. `ros2 topic hz /line_idx` and `ros2 topic hz /mean_img_rgb`: both must show
   a rate. Also check `ros2 topic hz /odom`.
3. `ros2 topic echo /cmd_vel --once`: examine the stamped linear/angular command.
   Zero may mean waiting for sensors, completion or a delivery pause.
   Nonzero commands with no movement indicate a bringup/network issue.

- Topics missing on the PC: rerun setup network step 3; the machines must list
  each other's IP in `ROS_STATIC_PEERS` and share `ROS_DOMAIN_ID`. Open new terminals.
- Robot turns away from the tape: flip the sign of `KP`; if it wobbles, reduce gain/speed.
- Patches missed or colours wrong: recalibrate and inspect `color_monitor` output.
- Offices counted twice: inspect unknown versus confirmed line readings and test
  the D2 confirmation timings. Do not compensate by changing the map.
- No plot: check `/belief`; headless sessions intentionally have no window.
- Package missing on Pi: inspect the Pi's ROS environment; setup step 4 checks
  bringup, camera, v4l2_camera, model and lidar variables through its normal shell.

## Local checks and remaining hardware tests

**[PC]**, from the repository root (no ROS needed; use `python` on Windows):

```bash
python3 d4_mail_delivery/test_logic.py
python3 d4_mail_delivery/test_bayes.py
python3 d4_mail_delivery/test_node.py
python3 d4_mail_delivery/test_delivery.py
```

Checks cover copied D2 logic, D1 table math, office wraparound, vote ambiguity,
one measurement per office, all starting offices with synthetic clean observations,
and callback stopping behavior with ROS stubs. Delivery tests also simulate yaw wraparound, all three targets, and completion. Python files are compiled and shell scripts syntax-checked locally.
ROS stubs do not test ROS transport. SSH/colcon/terminal launching, live plot GUI,
real colour confusion, missed/double patch detection, steering, stale-topic and
Ctrl+C stopping still require lab hardware. Also verify odometry freshness, approach distance, turn directions, tape reacquisition, and all three delivery stops.

Each deliverable includes its own camera package and helper copies, with no
cross-folder imports. Future D2 fixes must be copied into these folders and the
integration tests rerun; they do not propagate automatically. The camera copies
retain sensor-data QoS on both image subscriptions.
