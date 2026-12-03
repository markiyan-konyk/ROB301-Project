# Deliverable 2: full route execution

The robot starts on any office patch, drives straight until it detects the white
line, then follows the line from patch to patch. After 11 arrivals it stops at the
starting office and prints `Full route done`. This counts arrivals, not map office
numbers: `Office #1 reached: blue` means the first patch after the starting patch.
There is no localization in D2.

This folder is self-contained. `src/camera` is the teammate's camera package for the
Pi, with one change: both nodes subscribe to the camera with sensor-data QoS (with the
default reliable QoS a best-effort camera driver delivers no images, so no `/line_idx`). `src/route_follower` runs on the Remote PC, using ROS 2
Jazzy / Ubuntu 24.04 / Python 3.12. The camera and robot dependencies supplied in the
lab must already be installed; setup does not install software.

## One-shot setup

[PC] Clone on the Remote PC (skip cloning if you already have this checkout):

```bash
git clone https://github.com/markiyan-konyk/ROB301-Project.git
cd ROB301-Project
bash d2_full_route/setup.sh <PI_IP> --launch
```

### Start the robot by hand

Once bringup and the camera are running (`ros2 topic list` on the PC shows `/odom`,
`/line_idx` and `/mean_img_rgb`), open a **new** [PC] terminal:

```bash
ros2 run route_follower calibrate_colors     # once per session / lighting (robot does not move)
ros2 run route_follower route_follower       # place the robot on a patch first: it starts driving
```

Ctrl+C stops the robot. `ros2 run route_follower route_follower 1` stops after one office.

Replace `<PI_IP>` with the robot's IPv4 address. The Pi password is `turtlebot`;
setup asks for it at most once (it installs your `~/.ssh/id_ed25519` key, so plain
`ssh pi@<PI_IP>` needs no password afterwards). Keep the checkout in place: the PC
package is symlinked from it. Setup is safe to rerun; close the old robot tabs first.

What it does:

1. Pings the Pi and finds this PC's IP towards it.
2. Sets up the ssh key.
3. Writes `ROS_STATIC_PEERS` (the other machine's IP) and the same `ROS_DOMAIN_ID` into
   `~/.bashrc` on both machines (the Pi's original is kept as `~/.bashrc.rob301.bak`).
4. Pi: makes sure its `~/.bashrc` sources `~/turtlebot3_ws` and stops sourcing any
   broken workspace in the Pi home folder (`~/install`); copies `src/camera` to
   `~/turtlebot3_ws/src/camera` and builds it; then checks, in the same shell an ssh
   terminal gets, that `turtlebot3_bringup`, `camera` and `v4l2_camera` are found and
   `TURTLEBOT3_MODEL` / `LDS_MODEL` are set. If not, it prints the Pi's `~/.bashrc` ROS
   lines and stops.
5. PC: links `src/route_follower` into `~/ros2_ws/src` and builds it.
6. Restarts the ROS 2 daemon on both machines.
7. With `--launch`: opens the [PI] bringup and camera tabs (through the Pi's own
   `~/.bashrc`, like a normal ssh terminal), waits up to 90 s for `/odom`, `/line_idx`,
   `/mean_img_rgb` to appear on the PC, then opens the demo tab. If a topic is still
   missing it prints a warning and opens the demo tab anyway: the robot waits there until
   both camera topics arrive.

The PC demo tab calibrates if `~/rob301_colors.json` is absent. For each of blue,
green, yellow, orange, and line, place the robot on that surface, press Enter,
and hold it still while 30 new readings are averaged. For `line`, use the actual
white tape and surrounding floor between offices. After saving, move it between
surfaces during the 10-second live classification check. These tools do not move
the robot. Place the robot back on a patch before accepting the start prompt.

Open **new terminals afterwards** so they inherit the updated networking and
workspace environment. Setup cannot change the environment of your existing shell.
Without `--launch`, setup only configures/builds; `--calibrate` applies when launching.

[PC] Force recalibration on the next launch:

```bash
bash d2_full_route/setup.sh <PI_IP> --launch --calibrate
```

## Manual launch

[PC] Configure and build once, without launching:

```bash
bash d2_full_route/setup.sh <PI_IP>
```

Open **new** terminals (they load the updated `~/.bashrc`, nothing else needs
sourcing). A [PI] terminal is a PC terminal in which you first ran `ssh pi@<PI_IP>`.
Run these in order, keeping the driver terminals open:

| Terminal | Exact commands |
| --- | --- |
| [PI] 1: motors, lidar, odometry | `ssh pi@<PI_IP>`<br>`ros2 launch turtlebot3_bringup robot.launch.py` |
| [PI] 2: camera | `ssh pi@<PI_IP>`<br>`ros2 launch camera camera.launch.py` |
| [PC] 3: check topics, then calibrate | `ros2 topic list` (must include `/odom /line_idx /mean_img_rgb`)<br>`ros2 run route_follower calibrate_colors` |
| [PC] 4: optional stationary sensor check | `ros2 run route_follower color_monitor` |
| [PC] 3: start when robot is in place | `ros2 run route_follower route_follower` |

Do not add `source` / `export` lines in the [PI] terminals: the Pi's `~/.bashrc`
already sets the workspace, `TURTLEBOT3_MODEL` and `LDS_MODEL`, and bringup needs all
of them.

The camera launch already starts the camera driver. `/odom` is checked as evidence
that bringup is running; D2 itself needs only the two camera topics.

[PC] For a short test, stop after one arrival:

```bash
ros2 run route_follower route_follower 1
```

Any positive integer `N` may replace `1`. Omit it for 11 arrivals. Ctrl+C in the
demo terminal sends five zero velocity messages before shutdown. On completion,
the node keeps publishing zero velocity until you exit.

## TA demonstration

1. Start bringup/camera, calibrate, and check classifications under the demo lighting.
2. Place the robot on any patch, facing increasing office numbers, with the offices
   on its left (counter-clockwise on the course map).
3. Run the default demo or press Enter at the setup start prompt. It waits for both
   camera topics before moving, leaves the starting patch straight, and follows
   the tape between offices.
4. Show the TA the numbered arrival/color logs. The starting patch is not counted
   until the robot returns. After arrival 11 it prints `Full route done` and stops.
   Detection is based on the camera's view, so the stopping pose needs verification
   on the physical course.
5. End the demo with Ctrl+C. For the patch detector demonstration, use the stationary
   color monitor in terminal [PC] 4; it prints RGB and class twice per second.

## Tuning and troubleshooting

Edit the marked constants at the top of
`src/route_follower/route_follower/route_follower.py`, then restart the node. With
the symlink install, Python edits need no rebuild.

| Knob | Default | Purpose |
| --- | --- | --- |
| `SPEED` | 0.05 m/s | Forward speed on straight tape |
| `KP`, `KI`, `KD` | 0.003, 0, 0 | PID gains for `CENTER - line_idx`. Raise `KP` if it still leaves the tape in corners, lower it if it wobbles on straights |
| `MAX_TURN` | 0.8 rad/s | Absolute turn-rate limit |
| `TURN_SLOWDOWN` | 0.6 | In the sharpest turn the speed drops to 40% of `SPEED` |
| `LINE_MAX_JUMP` | 60 px | `/line_idx` is only the brightest image column, and a colour patch is brighter than the floor, so near an office it can jump from the tape onto the patch (that made the robot spin). A jump bigger than this is ignored and the robot keeps the turn rate it had. Lower it if it still swerves at patches, raise it if it loses the tape in sharp corners |
| `PATCH_LINE_MAX_JUMP` | 20 px | The same limit while a patch is in view: on the patch the brightest column is noise and bigger steps let the steering creep onto it (robot turned on straight tape when entering a colour). Lower it (e.g. 10) if it still turns when entering a colour on straight tape; raise it (e.g. 30) if it loses the tape on curves near offices |
| `LINE_REACQUIRE` | 5 | A new tape position is accepted after 5 steady readings (tape found again) |
| `PATCH_REACQUIRE_WINDOW` | 120 px | With a patch in view, only if it is this close to the image centre (the bright spot on a patch is at the edge). Lets it find the tape between close patches. Raise to 160 if it drives straight off the tape between close patches; lower to 80 if it swerves towards patches |
| `HOLD_SMOOTHING` | 0.2 | The held turn rate is a running average of the recent good turns |
| `CENTER` | 320 | Center of the 640-pixel camera image |
| `DEBOUNCE` | 4 frames | Consecutive patch-vs-line readings required to switch state |
| `PATCH_CONFIRM_SECONDS` | 0.5 s | Minimum continuous patch-reading duration before counting; also requires four frames |
| `LINE_CONFIRM_SECONDS` | 1.0 s | Minimum continuous confirmed tape/floor duration before allowing the next arrival; also requires four frames |
| `LINE_MAX_DIST` | 25 | Maximum RGB distance to the line reference to confirm a real gap between offices |
| `PATCH_MAX_DIST` | blue/green/yellow 25, orange 40 | A reading counts as a patch only within this RGB distance of that patch's calibrated colour. Half-visible patches mix with the floor and otherwise read as yellow (extra offices), so keep blue/green/yellow at 25. Orange is far from the floor colour and needed ~80 % of the view at 25 (never detected): 40. Raise a colour's number if it is missed, lower it if extra offices appear |
| `NUM_OFFICES` | 11 | Default arrival count; overridden by positional `N` |
| `MAP` | Offices 2..12 | Editable course map for reference; not used for localization |
| `CONTROL_HZ`, `STALE_SECONDS` | 20 Hz, 1 s | Control frequency and sensor timeout |

### Colour identification

D2 uses calibrated if/else comparisons to identify patch colours. Divide R, G,
and B by R+G+B to obtain channel shares r, g, b, then:

1. Compare r with a threshold between the blue/green and yellow/orange references.
2. In the yellow/orange branch, compare r-g with the midpoint of their calibrated
   r-g values to choose yellow or orange.
3. In the blue/green branch, compare b-g with the midpoint of their calibrated
   b-g values to choose blue or green.

The comparison direction comes from calibration, so blue need not have B as its
largest raw channel. Existing `~/rob301_colors.json` files still work. Calibration
and node startup warn when reference colours are too similar or fail these rules.
If the warm/cool reference ranges overlap, the rules return `line`; recalibrate.

These channel shares are unchanged by uniform brightness scaling. However, the
lab-tested raw RGB gate still applies: the nearest reference must be a patch, and
the reading must be within `PATCH_MAX_DIST` of both that reference and the colour
chosen by the rules. This preserves rejection of partially visible patch/floor
mixtures, but large brightness changes can still make a real patch read `line`.
Coloured lighting, camera white balance changes, and nearly identical blue/green
readings are not solved by normalization. Recalibrate under the demo lighting.

An arrival needs at least four consecutive patch readings spanning 0.5 seconds.
The logged colour is the majority of those confirmation readings; later frames
do not revise the log. Before another arrival is allowed, at least four consecutive
readings spanning 1.0 second must have `line` as their nearest reference and be
within `LINE_MAX_DIST` of it. A rejected patch/floor mixture is labelled `unknown`
in the colour monitor; it breaks pending confirmation but does not
allow another office count. Sensor timeouts also clear pending confirmation.
Consecutive offices of the same colour still count separately after a real line gap.
These durations are starting values requiring a course trial: too long can miss
short patches/gaps, too short can allow flicker. The camera still sees ahead, so
confirmation does not establish the robot's physical position on the patch.

`color_monitor` prints the final rule classification, the raw gate's nearest colour
and distance, and the normalized comparison values r, b-g, r-g. Use the distance to set
`PATCH_MAX_DIST` (robot fully on a patch: distance well below 25; half on: above).
Known issue: on our robot blue and green patches read almost the same (about 8 RGB
units apart, versus 60+ between any patch and the tape). That is fine for D2 (it only
counts patches) but matters for D3. Both transitions require four frames and the
confirmation durations above. If either sensor stops arriving for over one second, the
controller stops and warns; it resumes when both are fresh. Pending debounce and
PID history reset during a stale-data stop.

- **Robot does not move.** Check in this order, in a new [PC] terminal:
  1. `ros2 node list` must show `/route_follower` (our node; if missing, no demo tab is
     running: start it with `ros2 run route_follower route_follower`) and `/turtlebot3_node`
     (bringup; if missing, look at the PI 1 tab).
  2. The demo tab must not be printing `STOPPED: waiting for fresh /line_idx AND /mean_img_rgb`.
     If it is: `ros2 topic hz /line_idx` and `ros2 topic hz /mean_img_rgb` must both show a
     rate (several Hz). No rate means look at the PI 2 camera tab.
  3. `ros2 topic echo /cmd_vel --once` must show `linear.x: 0.05`. If it does and the robot
     still does not move, bringup is not receiving it: restart the PI 1 tab.
- `Package 'turtlebot3_bringup' not found` or `not found: .../install/...local_setup.bash`
  on the Pi: its `~/.bashrc` sources a wrong or broken workspace. Rerun setup: step 4
  repairs the usual case and otherwise prints the Pi's `~/.bashrc` ROS lines. It must
  source `/opt/ros/jazzy/setup.bash` and `~/turtlebot3_ws/install/setup.bash` and export
  `TURTLEBOT3_MODEL=waffle_pi` and `LDS_MODEL`; ask the TA if those are missing.
- `bash: cannot set terminal process group` / `no job control`: harmless (a Pi shell
  started without a terminal), ignore it.
- Topics missing on the PC: rerun setup's network configuration (step 3), check both
  machines point `ROS_STATIC_PEERS` at each other and share `ROS_DOMAIN_ID`, and open
  new terminals. Look at the Pi tabs for bringup/camera failures.
- Robot turns away from the tape: flip the sign of `KP`.
- Robot spins / leaves the tape when it reaches an office: `/line_idx` jumped onto the bright patch. The log shows `Ignored N /line_idx jumps`. Lower `LINE_MAX_JUMP` (e.g. 40) if it still swerves at patches; raise it (e.g. 90) if it now loses the tape in sharp corners.
- Wobbling: lower `KP` and/or `SPEED` before adding integral/derivative gains.
- One colour never detected (orange was): put the robot fully on that patch, run
  [PC] `ros2 run route_follower color_monitor`, and slowly push it off the patch. If the
  `distance` is above that colour's `PATCH_MAX_DIST` while the patch still fills most of the view,
  raise that colour's number (in steps of 5) in `PATCH_MAX_DIST`.
- Missed patches: recalibrate with the command above or inspect
  [PC] `ros2 run route_follower color_monitor`. Missing or invalid calibration gives
  a loud warning and uses rough defaults; calibrate before the TA demonstration.
- Line index does not track the tape: run [PC] `ros2 topic echo /line_idx` while
  sliding the stationary robot across the tape; inspect camera alignment/lighting.
- Calibration timeout: fix `/mean_img_rgb` and retry. Incomplete calibration is not
  saved, and the automatic demo does not proceed after a calibration failure.

## Checks without ROS

[PC] From the repository root (also works with plain Python on Windows):

```bash
python3 d2_full_route/test_logic.py
```

Logic assertions cover calibrated comparisons, brightness scaling, ambiguous
references, patch/floor mixture rejection, bad calibration files, noise/debounce,
timed arrival confirmation, unknown gaps, duplicate suppression and stale resets,
consecutive same-color offices, a complete lap, custom counts, permanent completion,
PID math/clipping/reset, and missing/stale inputs. Python compilation and Bash
syntax are checked locally. ROS/colcon, SSH setup and GNOME terminal launching,
actual camera classification, steering sign/gain, the full-lap stopping pose,
sensor-dropout stopping/recovery, and Ctrl+C stopping still require the lab hardware.
