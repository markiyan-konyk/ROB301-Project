# Deliverable 4: mail delivery

From an unknown starting patch, localize and deliver to three distinct requested
offices. At every detected office, try to square up with its near/bottom edge.
If the best-guess office is an undelivered target, drive forward 0.10 m using odometry, stop,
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

Patch/line switching is exactly D2's: when the robot **sees a colour** for at least
4 frames over 0.5 s, that is one office and its measurement is the majority colour of
those frames (taken right away, while the robot is still on the patch); when it **sees
the tape** again for 1 s, it is ready for the next office. The starting patch is the
first measurement. A short false glimpse is not an office, and a mixed/unknown colour
is not the tape. The robot follows the tape the whole time.

Every update prints all office probabilities with text bars and the best office;
`CONFIDENT` means probability strictly above 0.8. `/belief` contains 11 values in
office order and is republished every 0.5 seconds so a late plot can display it.
The plot highlights the best office and exits quietly on a headless Linux session.

## Delivery behavior

At **every detected patch**, including non-target offices, stop forward motion
and try to make the patch's near/bottom edge horizontal in the camera image.
This aims the robot straight into the patch before crossing. The existing
colour classifier, patch counting and Bayes update are unchanged. Alignment
runs once per detected office, not repeatedly while still viewing that patch.

The node reads `/image_raw` from the existing Pi camera driver on the Remote PC;
do not launch another driver. It uses the calibrated patch and floor references
only to find a broad patch boundary in the image, then fits the bottom edge.
It accepts `rgb8`, `bgr8`, `rgba8`, or `bgra8` images. An edge cut off by the image
bottom, too narrow, too noisy, or without visible floor beneath it is rejected.
Neither the colour-average topic nor `/line_idx` alone provides this edge angle.

Corrections are in place, at most 0.15 rad/s and 15 degrees from the approach
heading. Three consecutive images must show the edge within 2 image degrees of
level. No fresh usable edge means no alignment rotation. After 3 seconds without
success, restore the original approach heading and continue without alignment.
If restoration itself fails for 4 seconds, stop and log the problem. Thus a missing
image topic or invisible edge adds a brief pause rather than an arbitrary turn.
Fallback also restores the previous tape steering, including the turn needed on curves.
On the starting patch, the near edge may already be behind the camera and unavailable.

This is approximate visual alignment: the camera must be mounted upright, looking
forward/down at a flat floor. Image angle is not calibrated world yaw. Validate the
correction direction and camera mounting on the robot. If correction makes the edge
more tilted, stop and flip `ALIGN_GAIN`; `ALIGN_ENABLED = False` disables this step.
The raw image subscription also adds Wi-Fi traffic; check that the existing input
topics remain fresh on the lab network.

After a patch update, deliver if the most probable office across **all 11 offices**
is an undelivered target, regardless of its probability. There is no minimum
confidence requirement. Exact ties use the lowest office number, as in the existing
best-guess display. The 0.8 terminal `CONFIDENT` label is informational only.
Each target is delivered once. A low-confidence best guess can therefore trigger
delivery, including on the starting patch.

`PATCH_CENTER_DIST` is measured from the odometry position after alignment finishes.
A successful alignment sets the new approach heading for the 90-degree delivery
turn and return. Non-target offices resume tape following after alignment, so
the robot can still follow curves. Camera views during alignment/centering/turning/pausing do not count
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
   At non-target offices, also check the brief square-up attempt before it continues.

## Tuning

Edit the marked constants at the top of `src/mail_robot/mail_robot/mail_robot.py`:

| Constant | Starting value | Purpose |
| --- | --- | --- |
| `MAP` | 11 course colours | Office colours in driving order |
| `SPEED`, `KP`, `KI`, `KD` | 0.05, 0.003, 0, 0 | D2 line following |
| `MAX_TURN`, `TURN_SLOWDOWN` | 0.8, 0.6 | Limit turns and slow down in corners |
| `LINE_MAX_JUMP` | 60 px | `/line_idx` is the brightest image column; near an office it can jump from the tape onto the bright patch (robot spun). Bigger jumps are ignored and the robot keeps its recent turn rate. Same as D2 |
| `PATCH_LINE_MAX_JUMP` | 20 px | Same while a patch is in view (stops the steering creeping onto the patch on straight tape). Lower to 10 if it still turns entering a colour; raise to 30 if it loses the tape on curves near offices |
| `LINE_REACQUIRE`, `HOLD_SMOOTHING` | 5, 0.2 | With no patch in view, steady readings to accept a new tape position; smoothing of the held turn |
| `PATCH_MAX_DIST` | blue/green/yellow 25, orange 40 | Per-colour RGB distance to count as that patch. Orange is far from the floor colour and was never detected at 25. Raise a colour's number if it is missed |
| `LINE_MAX_DIST` | 25 | RGB distance to the calibrated line colour to confirm a real gap between offices |
| `DEBOUNCE` | 4 | Minimum consecutive frames per transition |
| `PATCH_CONFIRM_SECONDS`, `LINE_CONFIRM_SECONDS` | 0.5, 1.0 | Reject brief detections and gaps; long settings can miss short patches/gaps |
| `CONFIDENT_P` | 0.8 | Terminal confidence label |
| `ALIGN_ENABLED`, `ALIGN_IMAGE_TOPIC` | `True`, `/image_raw` | Try alignment at every office using the existing camera |
| `ALIGN_GAIN`, `ALIGN_MAX_TURN` | -1.2, 0.15 rad/s | Small edge-angle corrections; verify direction on the robot |
| `ALIGN_MAX_YAW`, `ALIGN_TIMEOUT` | 15 degrees, 3 s | Limit each attempt; restore original heading on failure |
| `ALIGN_EDGE_TOLERANCE`, `ALIGN_FRAMES` | 2 image degrees, 3 | Consecutive level-edge images before proceeding |
| `ALIGN_EDGE_LEVEL` | 0 rad | Image level target; assumes upright camera |
| `ALIGN_IMAGE_STALE`, `ALIGN_RESTORE_TIMEOUT` | 0.4 s, 4 s | Stop correcting on stale images; bound heading restoration |
| `ALIGN_STRIDE`, `ALIGN_MIN_SPAN`, `ALIGN_MAX_RESIDUAL` | 8 px, 0.25 image width, 1.5 px | Image sampling and edge-fit quality limits |
| `PATCH_CENTER_DIST` | 0.10 m | Approach distance; adjust if before/after patch center |
| `ANGULAR_SPEED`, `YAW_TOLERANCE` | 0.4 rad/s, 0.04 rad | Delivery turn control |
| `DELIVERY_PAUSE` | 2 s | Pause facing the office |

## Robot does not move

In a new **[PC]** terminal:

1. `ros2 node list`: check `/mail_robot` and `/turtlebot3_node` exist.
2. `ros2 topic hz /line_idx` and `ros2 topic hz /mean_img_rgb`: both must show
   a rate. Also check `ros2 topic hz /odom`.
3. `ros2 topic echo /cmd_vel --once`: examine the stamped linear/angular command.
   Zero may mean waiting for sensors, patch alignment, completion or a delivery pause.
   Nonzero commands with no movement indicate a bringup/network issue.

- Topics missing on the PC: rerun setup network step 3; the machines must list
  each other's IP in `ROS_STATIC_PEERS` and share `ROS_DOMAIN_ID`. Open new terminals.
- Robot turns away from the tape: flip the sign of `KP`; if it wobbles, reduce gain/speed.
- Patches missed or colours wrong: recalibrate and inspect `color_monitor` output.
- Offices counted twice: inspect unknown versus confirmed line readings and test
  the D2 confirmation timings. Do not compensate by changing the map.
- No plot: check `/belief`; headless sessions intentionally have no window.
- Alignment always skipped: **[PC]** `ros2 topic hz /image_raw`; check the patch's
  near edge and floor beneath it are visible, image encoding is supported, and
  camera is upright. Existing colour identification can work even with no visible edge.
  Capture timestamps must be recent: check the Pi and PC clocks agree if images
  arrive but alignment is always skipped. Old or future-dated images are rejected.
- Package missing on Pi: inspect the Pi's ROS environment; setup step 4 checks
  bringup, camera, v4l2_camera, model and lidar variables through its normal shell.

## Local checks and remaining hardware tests

**[PC]**, from the repository root (no ROS needed; use `python` on Windows):

```bash
python3 d4_mail_delivery/test_logic.py
python3 d4_mail_delivery/test_bayes.py
python3 d4_mail_delivery/test_node.py
python3 d4_mail_delivery/test_delivery.py
python3 d4_mail_delivery/test_alignment.py
```

Checks cover copied D2 logic, D1 table math, office wraparound, D2 patch/line switching,
one measurement per office, all starting offices with synthetic clean observations,
and callback stopping behavior with ROS stubs. Delivery tests also simulate yaw wraparound, all three targets, and completion.
Alignment tests cover synthetic tilted edges, colour-channel layouts, padding,
unusable/cropped edges, both target and non-target offices, duplicate/stale frames,
missing images, correction limits, restoration, and no duplicate office updates.
Python files are compiled and shell scripts syntax-checked locally.
ROS stubs do not test ROS transport. SSH/colcon/terminal launching, live plot GUI,
real colour confusion, missed/double patch detection, steering, stale-topic and
Ctrl+C stopping still require lab hardware. Also verify odometry freshness, approach distance, turn directions, tape reacquisition, and all three delivery stops.
The new edge alignment has only been tested with synthetic images and ROS stubs;
real patch images, camera mounting, alignment gain/sign and raw-image network load
must be checked on the robot before relying on it in the demo.

Each deliverable includes its own camera package and helper copies, with no
cross-folder imports. Future D2 fixes must be copied into these folders and the
integration tests rerun; they do not propagate automatically. The camera copies
retain sensor-data QoS on both image subscriptions.
