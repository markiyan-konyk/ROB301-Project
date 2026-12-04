# Deliverable 4: mail delivery

From an unknown starting office, localize and deliver to three distinct requested
offices. At each confident target, drive forward 0.10 m using odometry, stop,
turn left 90 degrees, pause 2 seconds, turn back, and resume. After delivery
three, keep publishing zero velocity until Ctrl+C. Targets are visited in
encounter order, not the order entered.

**Start position:** on an office patch (PDF 4.2 and 4.4: "start at any office location";
the TA picks a random starting office). Put it on the patch facing the driving direction
(office numbers increasing, offices on its left). It also works if it is put on the tape
just before an office: then the first measurement is the next office.

## Demo day checklist

1. Edit `MAP` at the top of `src/mail_robot/mail_robot/mail_robot.py` to match the announced map.
2. Enter the three target offices at the setup prompt (each 1..11, no repeats).
3. Place the robot on its assigned starting patch, facing increasing office numbers, offices on its left.
4. Press Enter to start. On the second attempt, the course permits placing the robot back on the line by hand with a small penalty.

## Start the robot by hand

With bringup and camera already running, open a **new [PC] terminal**. Calibration
is stationary; run it once per lighting setup. Close the other driving demo first.

```bash
ros2 run mail_robot calibrate_colors      # [PC] colours: robot on each colour + tape, Enter
ros2 run mail_robot drive_test            # [PC] driving only: same node, never delivers
ros2 run mail_robot mail_robot 3 7 10     # [PC] the demo: three target offices, each 1..11
```

`drive_test` follows the tape, crosses patches straight, counts offices and prints the belief,
so you can check driving and localization before trying deliveries. `drive_test` is a new
executable: after pulling, rebuild once (`bash d4_mail_delivery/setup.sh <PI_IP>`, or
[PC] `cd ~/ros2_ws && colcon build --symlink-install --packages-select mail_robot`), then
open a new terminal.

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

`MAP` at the top of the demo node lists the colours of offices 1..11 in driving
order, wrapping 11 to 1 (our course: blue, blue, yellow, green, green, orange, yellow,
orange, blue, orange, yellow). Start with equal probability for all offices. The starting
patch causes an **update only**; each later detected patch causes one +1 prediction
and one update. `logic.py` contains the D1 Table 1 motion probabilities and Table 2
measurement probabilities. These are course defaults, not measured robot accuracy.

The node is in one of three modes, and every switch is logged:

| Mode | Robot | Ends when |
| --- | --- | --- |
| `START` | stopped, reads 10 colour frames: the start office's colour, if it is on one | 10 frames read -> `CROSS` |
| `CROSS` | on a patch: **straight on**, holding the `/odom` heading; `/line_idx` is ignored | the camera sees the tape colour for 1 s -> `LINE` |
| `LINE` | D2's PID line following on `/line_idx` (unchanged) | a colour is seen for 4 frames over 0.5 s -> one office -> `CROSS` |

Why `CROSS` ignores `/line_idx`: it is the brightest image column, and every patch is
brighter than the floor (lab calibration: patches ~185, floor ~140). Once the tape ends at
a patch, the brightest column is wherever the light hits the patch hardest, often far to
one side, and steady. Steering on it is what made the robot turn hard right at colours.
Worse, the old line guard could lock onto that spot: the real tape then looked like a
"jump" and was ignored, while the robot kept turning (lab: after the first delivery it
never followed the line or saw a colour again). `test_node.py` reproduces both on a
simulated course and checks they are gone.

Each office is counted once (D2's switching): its measurement is the majority colour of the
frames up to the confirmation. A short false glimpse is not an office, and a mixed/unknown
colour is not the tape. Safety: if the tape colour is still not seen 0.60 m after a patch
(`CROSS_MAX_DIST`), it goes back to line following anyway and warns (recalibrate `line`).

Every update prints all office probabilities with text bars and the best office;
`CONFIDENT` means probability strictly above 0.8. `/belief` contains 11 values in
office order and is republished every 0.5 seconds so a late plot can display it.
The plot highlights the best office and exits quietly on a headless Linux session.

## Delivery behavior

After a patch update, deliver only if the most probable office is an undelivered
target and its probability is at least `DELIVER_P` (0.7). If uncertain, continue
around the loop and try on a later pass. This threshold is separate from the 0.8
terminal `CONFIDENT` label. Each target is delivered once.

The delivery starts at the moment the office is counted (the robot is in `CROSS`):
drive `PATCH_CENTER_DIST` straight on (heading held), stop, turn +90 deg, pause, turn back
to the same heading, log `Delivered to office N (k of 3)`, then carry on in `CROSS`
(straight on) until the tape is seen, then `LINE`. Turns slow down near the target angle
(0.4 -> 0.15 rad/s) so they do not overshoot, and a turn that takes over 10 s is ended
with a warning so the demo can never hang there. Camera views during the manoeuvre do not
count as offices. If a target is passed without delivering, the terminal says why
(`NOT delivering to target office N: ...`). The third delivery stops immediately after
turning back and prints the delivered-office summary.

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
4. The filter uses one majority colour per office, so also compare the driving node's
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
| `SPEED`, `KP`, `KI`, `KD` | 0.05, 0.003, 0.001, 0.0003 | PID line following, updated once per `/line_idx` reading. KI removes the lag in corners; set KI = KD = 0 for D2's lab-tested P control if it wobbles |
| `BLUE_GREEN_SAME` | True | Blue and green readings count as "blue or green" (they read alike on our robot). With the course table, green read as blue kept office 5 (green after green) near the threshold every lap |
| `MISSED_PATCH_P` | 0.10 | Chance a patch was driven over uncounted; lets localization recover from a missed office instead of tracking the wrong one |
| `MAX_TURN`, `TURN_SLOWDOWN` | 0.8, 0.6 | Limit turns and slow down in corners |
| `LINE_MAX_JUMP`, `PATCH_LINE_MAX_JUMP`, `LINE_REACQUIRE`, `HOLD_SMOOTHING` | 60 px, 20 px, 5, 0.2 | D2's guard against `/line_idx` jumps in `LINE` mode, unchanged (only matters while a patch is coming into view; on the patch `CROSS` ignores `/line_idx`) |
| `HEADING_GAIN`, `HEADING_MAX_TURN` | 1.0, 0.3 rad/s | Holding the heading in `CROSS` and while driving onto an office |
| `CROSS_MAX_DIST` | 0.60 m | Safety: back to line following if no tape colour is seen this far after a patch |
| `PATCH_MAX_DIST` | blue/green/yellow 25, orange 40 | Per-colour RGB distance to count as that patch. Orange is far from the floor colour and was never detected at 25. Raise a colour's number if it is missed |
| `LINE_MAX_DIST` | 25 | RGB distance to the calibrated line colour to confirm a real gap between offices |
| `DEBOUNCE` | 4 | Minimum consecutive frames per transition |
| `PATCH_CONFIRM_SECONDS`, `LINE_CONFIRM_SECONDS` | 0.5, 1.0 | Reject brief detections and gaps. `LINE_CONFIRM_SECONDS` is also how long `CROSS` drives straight after the colour view shows tape again: raise it (1.5) if the robot swerves just after leaving a patch |
| `CONFIDENT_P` | 0.8 | Terminal confidence label |
| `DELIVER_P` | 0.6 | Minimum probability for delivery (lower delivers sooner but to the wrong office more often) |
| `PATCH_CENTER_DIST` | 0.10 m | Approach distance; adjust if before/after patch center |
| `ANGULAR_SPEED`, `MIN_ANGULAR_SPEED`, `TURN_GAIN` | 0.4, 0.15 rad/s, 1.0 | Delivery turns: fast far from the target angle, slower close to it |
| `YAW_TOLERANCE`, `TURN_TIMEOUT` | 0.04 rad, 10 s | Delivery turn accuracy; a longer turn is ended with a warning |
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
- Read the mode switches in the terminal (`CROSS`, `LINE`, `Office seen`, `Tape seen again`):
  they say what the robot thinks it is on. `No tape colour 0.60 m after the patch` means the
  floor after that patch does not match the calibrated `line` colour: recalibrate `line`.
- Robot swerves just after leaving a patch: raise `LINE_CONFIRM_SECONDS` to 1.5.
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

Checks cover copied D2 logic, D1 table math, office wraparound, D2 patch/line switching,
one measurement per office, delivery turns (yaw wraparound, timeout) and sensor gating.
`test_node.py` drives the real node through its callbacks on a simulated straight course
from every start office (patch colours from our lab calibration, a camera that turns
`/line_idx` into a steady bright spot on bare patches): every run must stay on the tape,
count each office once and deliver to the right three offices. Yesterday's node fails
this test (spins at patches). Python files are compiled and shell scripts syntax-checked locally.
ROS stubs do not test ROS transport. SSH/colcon/terminal launching, live plot GUI,
real colour confusion, missed/double patch detection, steering, stale-topic and
Ctrl+C stopping still require lab hardware. Also verify odometry freshness, approach distance, turn directions, tape reacquisition, and all three delivery stops.

Each deliverable includes its own camera package and helper copies, with no
cross-folder imports. Future D2 fixes must be copied into these folders and the
integration tests rerun; they do not propagate automatically. The camera copies
retain sensor-data QoS on both image subscriptions.
