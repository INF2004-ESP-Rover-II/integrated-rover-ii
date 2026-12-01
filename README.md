# Rover II (integrated-rover-ii)

Firmware, vision code and dashboard for the INF2004 Rover II project (group P1-SE10). The rover explores a grid of ArUco markers on its own and can drive to a chosen marker. See the [organisation page](https://github.com/INF2004-ESP-Rover-II) for the overview, requirements and owners.

## Videos

Demo videos (unlisted on YouTube):
- [Rover II: Full Exploration](https://www.youtube.com/watch?v=IGObCUIDfkk): a full DFS run over the marker map.
- [Rover II: OSPF Node 11 to Node 15](https://www.youtube.com/watch?v=0WtjwFHTiYs): the go-to, driving the shortest path from node 11 to node 15.

The captioned test case videos, matched to their test IDs, are listed in [`test_evidence/README.md`](test_evidence/README.md).

## Repository layout

| Path | What it is |
|---|---|
| `firmware/robo_pico/` | Robo Pico: mission control, DFS, route planner (go-to), speed calibration, motion control, MQTT. Builds `mecanum_robot` |
| `firmware/robo_pico/motor_bench/` | Separate motor bench app with serial commands (needs the FreeRTOS kernel) |
| `firmware/robo_pico/test/` | Host tests for motion control (run on a laptop) |
| `firmware/sensor_pico/` | Sensor Pico: ToF sensors (with automatic recovery) and gyro. Builds `sensor_pico` |
| `firmware/esp32_s3_vision/` | ESP32-S3 ArUco detector (ESP-IDF project) |
| `firmware/common/` | Headers shared by the Picos (including `obstacle_threshold.h`) |
| `firmware/barr_c.cmake`, `firmware/BARR_C_2018.md` | BARR-C warning flags for the firmware builds, and the notes on how BARR-C was applied |
| `dashboard/` | Laptop dashboard (`robot_dashboard.py`) and a fake rover for offline testing |
| `vision/` | Laptop-side camera publisher and calibration |
| `rover_mapping/` | Mapping and route-planning reference code and tests |
| `tests/` | Python and C tests for the dashboard, DFS, go-to and sensor code |
| `tools/` | `check_barr_c.py` (BARR-C style checker), `bench_logger.py` (timestamped motor bench serial log), `heading_watch.py` (prints the heading from the Sensor Pico), `rover_cam_view.py` |
| `test_evidence/` | Logs, host-test output and videos for the Rover II test cases (see its `README.md`) |
| `mosquitto-rover.conf` | MQTT broker config for the rover network |
| `start_rover_mapping.ps1` | Windows script that starts the vision publisher and dashboard together |

## What you need

- Raspberry Pi Pico SDK 2.3.1 with the ARM toolchain 15_2_Rel1. The easiest way is the Raspberry Pi Pico extension for VS Code, which `CMakeLists.txt` is set up for.
- CMake and Ninja.
- Python 3 with `paho-mqtt`, `matplotlib` and `numpy` for the dashboard, plus `opencv-python` for the vision publisher, and `pyserial` for the bench logger and heading watch in `tools/`.
- Mosquitto (MQTT broker) on the laptop.
- ESP-IDF for the ESP32-S3 vision firmware (the component versions in `firmware/esp32_s3_vision/dependencies.lock` allow ESP-IDF 4.4.1 up to 5.5).
- A host C compiler (gcc) and `make` for the host tests.

## First-time setup

1. Clone the repository and open the top `integrated-rover-ii` folder in VS Code.
2. Set the WiFi name and password, and the broker IP, in `firmware/robo_pico/include/config.h`. The broker IP is the laptop's address on the rover network (`ipconfig` shows it). Do not commit your own WiFi password.
3. For the ESP32-S3, put the WiFi name and password in `firmware/esp32_s3_vision/main/wifi_secrets.h` (see `wifi_secrets.example.h`). Do not commit it.
4. Install the Python packages: `pip install paho-mqtt matplotlib numpy opencv-python pyserial`.

Note: `.gitignore` ignores `*.md`, so a new Markdown file needs `git add -f <file>` before it is committed.

## Build and flash the Picos

In VS Code, press Compile. Or from a terminal in the repo root:

```
cmake -S . -B build -G Ninja
cmake --build build --target mecanum_robot
cmake --build build --target sensor_pico
```

The outputs are `build/firmware/robo_pico/mecanum_robot.uf2` and `build/firmware/sensor_pico/sensor_pico.uf2`. To flash a board, hold BOOTSEL while plugging it in over USB, then copy the matching `.uf2` onto the drive that appears. If a build fails strangely after a big pull, delete the `build` folder and compile again. Flash both Picos after a pull that changes `firmware/common/`, so they share the same obstacle thresholds.

### Motor bench (optional)

The bench needs the FreeRTOS kernel (`raspberrypi/FreeRTOS-Kernel`). Set `FREERTOS_KERNEL_PATH` to it, then:

```
cmake -S firmware/robo_pico/motor_bench -B build_bench -G Ninja
cmake --build build_bench
```

Flash `build_bench/motor_bench.uf2`. Open the USB serial port at 115200 baud and type `h 0` then `ready 1`; the commands are listed at the top of `firmware/robo_pico/motor_bench/main.c`.

The bench is built with the same motion settings as the rover (`firmware/robo_pico/motor_bench/CMakeLists.txt` sets `MC_ALLOW_MANUAL_WITHOUT_HEADING=1` and a 600 ms stale-heading limit, matching `firmware/robo_pico/CMakeLists.txt`). Reflash the bench after pulling changes to either file. Useful commands: `m F S T` (hold a manual move), `d 30 0` (auto drive), `r deg` (auto rotate), `park 1`, `t` (wheel test), `kick`, `zz`, `pwm`, `q` (status), `s` (stop), and `nr`, which stops refreshing the held move so you can check that the rover stops by itself after the 300 ms command timeout. The bench refreshes a held move every 100 ms.

To capture a timestamped serial log of a bench run (it never overwrites an old log):

```
python tools/bench_logger.py COM3
```

Use your own COM port. `tools/heading_watch.py` does the same for the Sensor Pico heading.

## ESP32-S3 vision

From `firmware/esp32_s3_vision`, with ESP-IDF set up: `idf.py build flash monitor`.

## Run the system

1. Connect the laptop to the rover WiFi (the broker address is `192.168.50.11`).
2. Start the broker: `mosquitto -c mosquitto-rover.conf -v`. If it will not start, another Mosquitto may already be running; stop it first.
3. Start the dashboard: `python dashboard/robot_dashboard.py`, then click Connect.
4. Power the rover. The dashboard shows telemetry once the Robo Pico connects.
5. Set the start node, send Start DFS, or drive manually.

Manual keys: W/S forward/back, A/D turn, Q/E strafe, R/T/F/G diagonals, X or Space E-STOP. Claw and arm: O/C claw open/close, I/K arm up/down. Movement is only accepted when the mission is READY. Manual speeds (effort %): W/S 30, A/D 70, Q/E 100 (zigzag strafe), diagonals 60.

Other dashboard controls: **Target heading** (turn by a set angle), **Go to node ID** with **Go (shortest path)**, and a manual speed box for `SET_SPEED` (see below). E-STOP is no longer cleared by the dashboard on its own; use Reset Safety.

`start_rover_mapping.ps1` (Windows PowerShell) starts the vision publisher and dashboard together.

To try the dashboard without a rover, run `python dashboard/fake_rover.py` against a local broker.

### Robo Pico commands (MQTT `robot/command`)

The dashboard sends these; you can also send them with any MQTT client: `ROTATE_LEFT`, `ROTATE_RIGHT`, `TURN_BY`, `CLEAR_TARGET`, `SELECT_NEXT`, `MAP_GET`, `MAP_RESET`, `SET_START:<id>`, `MISSION_STATUS`, `START_DFS`, `START_DFS:<opening_mm>:<node_limit>`, `STOP_DFS`, `NAVIGATE_TO:<id>`, `SET_CURRENT:<id>`, `CAL_SPEED`, `SET_SPEED:<mm/s>[:<coast mm>]`, `MISSION_TEST:`, `RESET_MISSION`.

## Go to a node (shortest path)

`NAVIGATE_TO:<id>` (dashboard: **Go to node ID**, then **Go (shortest path)**) plans the shortest route from the confirmed current node to a confirmed target over traversed links (`firmware/robo_pico/include/route_planner.h`, 1000 per hop plus 1 per 90 degree turn) and drives it one hop at a time with the same onboard drive used by DFS. An unknown target or no route is refused with a reason (for example `NAV_REFUSED:EXPECTED_NAVIGATE_TO_ID1_TO_255`). Unlike DFS, navigation never gives up a hop as a dead end.

- If the rover arrives at a confirmed node other than the planned next hop, it re-plans from there, up to three times, then stops with `NAV_ARRIVAL_MISMATCH`.
- If a straight-on hop finds no marker after the reverse ladder (likely an overshoot past the node), it turns round, drives back to the node the last leg came from and re-plans from there, up to twice per navigation.
- A leg that loses its marker while aligning on the node is retried up to three times before giving up.
- `SET_CURRENT:<id>` re-localises the rover onto a visited node and keeps the map. Use it if you moved the rover by hand.

### Timed finish and speed calibration

When a hop is driven on dead reckoning, the finish is timed from the rover's measured speed. `CAL_SPEED` drives at leg power toward a wall and measures the speed with the ToF sensor. `SET_SPEED:<mm/s>[:<coast mm>]` sets the speed (and optionally the roll-on distance) by hand, and it is used exactly until the next `CAL_SPEED`. The accepted manual range is 50 to 1000 mm/s with a coast of up to 300 mm. The default is 200 mm/s. See `firmware/robo_pico/include/speed_calibration.h` and `onboard_drive.h`.

## How each subsystem works

### Mission control (Subsystem 1)

Mission control (`firmware/robo_pico/src/mission_control.c`) is a state machine in the Robo Pico main loop with no hardware calls or waits. It has six states and every change is published with a reason.

| State | Meaning | Enters when |
|---|---|---|
| IDLE | Boot state, nothing running | Power-up, or Reset Mission |
| READY | Manual driving allowed | Set to ready (test event) |
| EXPLORING | DFS or a go-to is running | Start DFS (from IDLE or READY), or `NAVIGATE_TO` (from IDLE, READY or COMPLETE) |
| PAUSED | Stopped, map and DFS progress kept | Operator stop, link lost, front stop, camera input lost, a drive or approach timeout, or the motor stopping |
| COMPLETE | Finished | DFS exhausted, node limit reached, or a go-to arrived |
| FAULT | Latched safety fault | E-STOP. The first fault is kept, and an E-STOP overrides a diagnostic fault |

Reset Mission returns to IDLE but does not clear the motor safety latch; use Reset Safety for that. A stop request is accepted from READY or EXPLORING. Reasons are the `MISSION_REASON_*` values in `mission_control.h`.

### Operator interface and communication (Subsystem 2)

The Robo Pico connects to the laptop's Mosquitto broker over WiFi and MQTT.

| Topic | Direction | Carries |
|---|---|---|
| `robot/command` | Dashboard to Robo Pico | Operator commands (JSON, or a 1 to 2 byte binary form) |
| `robot/heartbeat` | Dashboard to Robo Pico | Link heartbeat every 500 ms; no message for 1.5 s stops the rover |
| `robot/status` | Robo Pico to dashboard | Mission and DFS state, events, completion and failure reasons |
| `robot/telemetry` | Robo Pico to dashboard | Sensor data and heading |
| `robot/camera` | Robo Pico to dashboard | Camera observations (QoS 0, one publish in flight) |
| `robot/map` | Robo Pico to dashboard | Map snapshot |

Routine reports share `robot/status`, with one pending slot per report type. The dashboard only displays what the Robo Pico reports.

### Exploration and obstacle sensing (Subsystem 3)

The Sensor Pico reads three VL53L1X ToF sensors (left, front, right) on one I2C bus, each with a 50 ms timing budget, and a 10-bit distance field (1023 means no target, maximum 1000 mm). It sends ToF, heading and obstacle flags to the Robo Pico over UART0 at 115200 baud, 20 packets a second, each starting with the sync bytes 0xAA 0x55. Obstacle data older than 300 ms is treated as stale. A sensor that stops responding is recovered automatically, and until then its exit stays unknown. The front urgent threshold is 400 mm (clearing at 450 mm) and the side urgent threshold is 150 mm. DFS classifies an exit as blocked below 700 mm from two consistent fresh samples. Only the front urgent flag requests a proximity stop; a blocked exit is a navigation event.

### Mapping and path planning (Subsystem 4)

The map (`rover_map.h`) holds up to 64 nodes. Each node has a marker ID, a grid position (x, y), a visited flag and four exit states (N, E, S, W), each unknown, open, traversed or blocked. Camera estimates are display only and are never used for DFS connectivity or arrival. The route planner (`route_planner.h`) costs a route as 1000 per hop plus 1 per 90 degree turn, breaks ties by the lowest marker IDs, and only uses traversed links.

The route planner on the Robo Pico (`firmware/robo_pico/src/route_planner.c`) finds the shortest route with Bellman-Ford style relaxation: it repeatedly relaxes every traversed link until the costs stop improving, then walks forward from the start node picking the cheapest next hop. This is the planner the go-to (`NAVIGATE_TO`) uses on the rover. The `rover_mapping/` folder is the earlier laptop-side reference version of the planner, which used A*, and it is not used by the rover's go-to.

### Vision localisation (Subsystem 5)

The ESP32-S3 reads 640x480 MJPEG frames from the USB webcam. The webcam callback overwrites a single latest-frame buffer, and the vision task always processes the newest frame. Frames that arrive during processing are dropped, never queued (`app_main.c`, `camera_frame_cb` and the vision loop). It finds DICT_6X6 ArUco markers (`aruco_detect.c`, portable C with no allocation). For each marker (`aruco_pose.c`) it:

1. Undistorts the four corners with the camera calibration in `camera_calib.h` (focal length about 839 px, with lens distortion terms).
2. Finds the marker centre where the two diagonals cross.
3. Gets the depth from the marker's known size (74 mm) divided by its sideways extent in the image.
4. Gives the range as depth times the square root of (1 + cx² + cy²), and the bearing as the arctangent of the centre's x coordinate (positive to the right).
5. Rejects a detection with a shape error above 0.25 (opposite edges differ too much), a side under 20 px, or a range over 1500 mm.

Range error is typically about 1%, within FR-31's 2%. The worst case is about 5% (4.9% in the pose test), for a close, turned marker near the frame edge. The rover avoids that case because it only drives towards markers within ±10° of centre. This is a known limitation: a full planar pose would be needed to meet 2% everywhere.

Each result goes to the Robo Pico as one binary UART frame (sync byte 0xA5, sequence, status, image age, up to 4 markers, CRC-8) at 115200 baud, about 5 Hz. The Robo Pico accepts a target only after three distinct confirmation frames, with image age limits of 750 ms for driving and 1500 ms for choosing a target, and arrival is confirmed at about 600 mm. The laptop-side `vision/marker_pose.py` uses the same camera frame convention (bearing 0 ahead, positive to the right), and `vision/camera_calib.json` holds the laptop-side calibration.

## Finding the next DFS target

Set **Target nodes (0 = all)** on the dashboard before starting DFS. Values
1–64 finish mapping after that many unique confirmed (green) nodes are in the
onboard map, including the start node and any previously confirmed nodes.
Revisits and blue camera estimates do not add to the count. Zero keeps full DFS
exploration; reaching actual DFS exhaustion can also finish before a larger
requested limit is reached.

At the limit, RoboPico stays at the last confirmed node, finishes a settled exit
scan and stops with mission `COMPLETE`, reason/detail `NODE_LIMIT_REACHED`.
Still-unknown directions each get a bounded scan attempt; unavailable readings
remain unknown. It does not start another journey or backtrack to the origin.
Open unexplored exits and blue estimates are retained, so this completion means
the requested mapping limit was reached, not that the whole maze was exhausted.
Normal exhaustion still reports `DFS_COMPLETE` / `DFS_EXHAUSTED`.

The dashboard sends `START_DFS:<opening_mm>:<node_limit>` (for example,
`START_DFS:700:4`) and displays the confirmed count from RoboPico's `DFS_STATE`.
Legacy `START_DFS` and `START_DFS:<opening_mm>` retain the previous settings;
explicitly send a zero limit to return to unlimited exploration. Invalid
settings are rejected atomically; stop DFS before changing them. Re-initialising
the onboard DFS context clears the limit; the next dashboard Start sends its
current form settings again. The dashboard never marks arrivals or finishes DFS
locally from the count.

At a confirmed node, RoboPico keeps its chosen exit and waits for an eligible
camera marker. After a one-second first look without a locked target
(`DFS_TARGET_SCAN_DELAY_MS`), it scans 10 degrees left, centre, 10 degrees
right, centre, repeating around that exit. Each stop settles for 300 ms, then
looks for one second (700 ms after a reverse). A sighted but unusable marker
gets a two-second recheck. Only fresh images captured after stopping can
confirm a target; moving-image candidates are discarded. Selection, map
compatibility and arrival checks still apply.

After a full unsuccessful left/centre/right/centre pass, it can reverse for
300 ms at a 15% motor command, stop, settle and confirm new camera images before
starting another pass. Reverse is allowed only with fresh camera health, fresh
sensor/heading/link inputs and no eligible locked target. Camera outages stop
motion and wait. Accepted reverse command durations total at most 1.5 seconds
per confirmed-node visit; the budget survives retries and outages. At the cap,
scanning continues in place (`SEARCHING_TARGET_REVERSE_LIMIT`). The reverse
uses an independent short motor lease and does not renew it. Existing motor
calibration and startup boost still apply to the 15% command.

After a full run of scan cycles with no usable marker (`DFS_TARGET_SCAN_GIVE_UP_CYCLES`, two), or as soon as the front ToF reads the exit blocked on two fresh samples while facing it, DFS gives that exit up as a dead end and moves on. Backtracking and `NAVIGATE_TO` never give up a hop.

When the rover arrives at a node and no next marker is in view (an overshoot straight on, or the swing of a turn leaves it too close or off-frame), a reverse ladder runs before the normal search: reverse 1 s, look (ahead, then -10/0/+10/0), reverse 2 s, look. It runs at 15% and is not used at the start of a run.

Missing markers no longer trigger `DFS_TARGET_NOT_VISIBLE` or pause exploration.
`DFS_STATE` reports `WAIT_TARGET` with scan/wait details on the dashboard. Camera
outages stop scanning until fresh observations return. Sensor, heading, link and
lease waits retain DFS; operator Stop and E-stop remain effective. Each scan turn
still stops and retries after three seconds, with a five-second turn limit;
reaching that limit stops that scan attempt and continues searching. Ordinary DFS
heading turns have a 60-second total limit and retain the same three-second
stop/retry cycle. Searching does not mark a node visited or drive forward before
a target is locked. The confirmed node is retained as the map anchor during the
bounded positioning adjustment; no odometry-based arrival is inferred. Forward-first exit priority remains unchanged.

Reference-search driving has a 20-second budget (`ONBOARD_DRIVE_SEARCH_MAX_MS`) and each journey a 30-second wall limit (`ONBOARD_DRIVE_SEARCH_WALL_MS`), driving at 15% (`ONBOARD_DRIVE_SEARCH_PCT`). The current controller
still charges subsequent tracked approach to that same budget; the separately
agreed search-only/overall journey timer redesign remains pending.

### Stop a target scan when a marker appears

During next-target recovery, any fresh good-quality marker sighting immediately
stops the preset turn or reverse, including off-centre sightings. A moving
image is only a stop hint. After settling, new stopped images must confirm an
eligible target. While a compatible candidate remains visible, confirmation
is not interrupted by the next timed scan step.

This stopped acquisition allows candidates within 45 degrees of camera centre,
then uses the existing alignment controller to get within 10 degrees before
forward departure. Negative bearings turn left; positive bearings turn right.
Three distinct target-confirmation images and the existing fresh alignment
checks remain required. Map/exit compatibility, marker quality and arrival
checks still apply; sighting a marker never marks it explored.

An incompatible, ambiguous, lost or unusable sighting gets a bounded stationary
recheck, then scanning resumes. Camera outages freeze the accumulated recheck and
scan-dwell progress instead of restarting it. Motion stays stopped throughout
the outage; fresh observations resume the remaining wait. Overlapping sensor or
link waits are excluded once. Interrupted movement still requires a new settled
pose and post-stop images. This lets unsuccessful checks progress to the existing
bounded scan reverse without reversing on stale camera data.
A continuously visible rejected marker does not
repeatedly restart the same stop; a new sighting or newly eligible candidate can
interrupt scanning again. Stale camera data stops motion and waits as before.
Relevant DFS details: `MARKER_SEEN_STOPPING_SCAN`, `CONFIRMING_VISIBLE_MARKER`,
`CHECKING_VISIBLE_MARKER` and `MARKER_UNUSABLE_RESUMING_SCAN`.

## Recovering unresolved DFS exits

If next-leg validation reports `GRID_DIRECTION_NOT_ALIGNED`, DFS now stops,
retains the chosen exit and destination identity, and turns to that exit's grid
bearing (`RECOVERING_GRID_HEADING`). It keeps the confirmed current node, map,
stack/backtracking state and accumulated scan-reverse budget. After the turn it
settles and requires fresh target confirmation before departure; cached images
or another marker cannot replace the selected destination. Motor/input waits
retain the correction. Existing turn retries, the 60-second turn limit and
Stop/E-stop checks remain. The 15-degree grid validation is unchanged.

After arrival, exits that remain unknown no longer pause DFS with
`DFS_EXITS_UNRESOLVED`. RoboPico repeats its settled ToF measurements and cycles
retry headings through the grid directions, letting different sensors inspect
an uncertain side. The dashboard reports `RESCANNING_UNRESOLVED_EXITS` during
these retries. Each measurement window still requires two fresh, consecutive
matching classifications; unavailable, faulted or inconsistent readings remain
unknown. Existing confirmed nodes, traversed edges and the DFS stack are kept.

When readings resolve, the normal planner continues exploring, backtracks, or
finishes only if the entire map is resolved. Unvisited camera estimates still
prevent completion. Sensor/link/heading waits retain recovery; Stop/E-stop and
existing turn/motor checks remain effective. Forward-first priority is unchanged.

## Front stop while waiting for the camera

During a configured journey that has already departed, a front stop now
supersedes `WAITING_CAMERA` and enters stationary obstacle-arrival verification.
The controller clears the saved camera-resume state so camera recovery cannot
restart forward motion while it verifies the obstacle. A pending stop event is
handled even if the current range has already cleared by the next main-loop tick.

After 300 ms settling, two distinct fresh ToF samples below the 400 mm front
threshold confirm arrival. Stale/cached ranges, zero/unavailable readings, a
single transient pulse or an urgent flag without close measurements do not mark
the target explored. Camera observations are not required for this ToF arrival
path. On success RoboPico updates the current node/map and resumes DFS exit
scanning and planning. Restored sensor/link/heading inputs restart confirmation;
operator Stop/E-stop, faults, map changes and existing journey limits still apply.
Predeparture alignment and reverse recovery cannot claim obstacle arrival.

## Motor outputs during startup

RoboPico sets all wheel, arm and claw motor control pins low as its first
operation in `main`, before USB startup delays and Wi-Fi connection attempts.
They remain low while networking starts, including when Wi-Fi connection fails.
Normal motor/PWM initialisation follows later; startup does not request motion.

## Motion control states and stops

All Motion Control logic runs on the Robo Pico (`firmware/robo_pico/src/motor_control.c`), in a task that runs every 20 ms. The dashboard and the onboard DFS/go-to only send commands; the Sensor Pico supplies the gyro heading at 20 Hz. There are eight states (`motor_types.h`):

| State | What it does | Leaves when |
|---|---|---|
| ZERO GYRO | No motion; waits for the first fresh heading | First fresh heading, then IDLE. Our rover and bench builds skip it and start in IDLE (`MC_ALLOW_MANUAL_WITHOUT_HEADING=1`) |
| IDLE | All PWM 0; checks the command queue | A command arrives, then VALIDATE |
| VALIDATE | Checks the command type, range and sender | Accepted: MANUAL or AUTO. Rejected: IDLE with result `REJECTED` |
| MANUAL | Dashboard drive: forward/back, diagonal, strafe, rotate (arc and park on the bench) | STOP, finished park or mission leaving READY: RAMP DOWN. Operator stop or fault: IDLE |
| AUTO DRIVE | Forward/back at 30% with gyro heading hold | STOP or marker reached: RAMP DOWN |
| AUTO ROTATE | Rotates on the spot to a heading | Within 3 degrees: brakes at once, IDLE, result `HEADING_REACHED` |
| RAMP DOWN | Eases PWM to 0 at 5% every 20 ms | PWM 0: IDLE with result `DONE` |
| SAFE STOP | PWM 0 at once, L298N brake 300 ms, commands ignored | Fault cleared and operator reset: IDLE |

Manual commands are accepted only from the dashboard while the mission is READY. Autonomous commands are accepted only from the onboard DFS or go-to, and only forward/back, rotate and stop. The sender must resend the active command about every 100 ms to keep a move alive.

What stops the rover, from gentlest to hardest:

- **Normal STOP, finished park, marker reached, mission leaving READY (manual):** ramp down (up to 400 ms from full power), then IDLE.
- **Operator stop:** PWM 0 at once, 300 ms active brake, IDLE.
- **Faults:** no command for 300 ms, or a heading older than 600 ms during an autonomous move, cut PWM at once with a 300 ms brake and go to IDLE with a fault flag.
- **E-STOP while moving:** PWM 0 at once and SAFE STOP, latched until the fault is cleared and the operator resets. If the rover is already still, the outputs are forced off and nothing latches.

## Motion control settings

Motion Control (`mc_t`, `firmware/robo_pico/include/motor_config.h`) uses effort percentages. Manual dashboard speeds are listed under "Run the system". In autonomous mode only forward/back with heading hold and rotate on the spot are used. Autonomous approach and cruise run at 30%. Rotation runs at 75% and slows to 60% within 25 degrees of the target, and a rotation is braked once within ±3° of the requested heading. Parallel park defaults to 60% and ends by itself after 20 s. Other settings: start boost (kick) 90% for 150 ms, deadband 40, ramp 5% per 20 ms, command timeout 300 ms, and a stale-heading limit of 150 ms in the header default and 600 ms in the Robo Pico and bench builds. Reverse during search, correction and reverse recovery runs at 15% (`ONBOARD_DRIVE_BACKUP_PCT`, `ONBOARD_DRIVE_SEARCH_PCT`, `ONBOARD_DRIVE_CORRECTION_PCT`), with the backup capped at one second in total (`ONBOARD_DRIVE_BACKUP_MAX_MS`).

### Manual versus autonomous settings

| Setting | Manual (dashboard) | Autonomous (onboard DFS / go-to) |
|---|---|---|
| Moves allowed | Forward/back, diagonal, strafe, rotate (arc and park on the bench only) | Forward/back with heading hold, rotate to a heading, stop only |
| Forward/back speed | 30% (`MC_DASH_STRAIGHT_PCT`) | 30% cruise and approach (`MC_AUTO_CRUISE_PCT`, `MC_AUTO_APPROACH_PCT`); search, correction and backup moves 15% |
| Rotation | 70% fixed, turn-rate command (`MC_DASH_ROTATE_PCT`) | To a target heading: 75% far, 60% within 25 degrees, braked within ±3 degrees |
| Strafe and diagonals | 100% zigzag strafe, 60% diagonals | Not allowed |
| Heading hold | Only while no turn is commanded | Always while driving |
| Heading needed | No, in our builds (`MC_ALLOW_MANUAL_WITHOUT_HEADING=1`) | Yes; a heading older than 600 ms stops the move |
| Who may send | The dashboard, only while the mission is READY | The onboard DFS or go-to only |
| Command timeout | 300 ms, resend about every 100 ms | 300 ms, resent by a short motor lease |
| Wheel settings (deadband 40, trims, start boost, ramp 5% per 20 ms) | Same | Same |

Manual speeds are set in `firmware/robo_pico/include/motor_config.h` (`MC_DASH_*`). Autonomous speeds are in the same file (`MC_AUTO_*`, `MC_ROT_*`) and `onboard_drive.h` (`ONBOARD_DRIVE_*_PCT`).

### Per-wheel calibration, start boost and zigzag strafe

The four motors are not identical, so the final step for every move (`motor_control.c`) adjusts each wheel. Wheel order is 0 front-left, 1 front-right, 2 back-left, 3 back-right, and the values are in `motor_config.h`.

| Setting | Value | Why |
|---|---|---|
| Deadband (`MC_DEADBAND_PCT`) | 40% on all four wheels | The smallest duty that makes a wheel turn, measured one wheel at a time with the bench wheel test (`t 40`). A requested effort of 1–100% is mapped to 40–100% so the wheel always starts turning |
| Forward trim (`MC_TRIM_FWD_PCT`) | 90, 100, 90, 100 | The rover curved right going forward, so the two left wheels are scaled to 90% |
| Reverse trim (`MC_TRIM_REV_PCT`) | 100, 90, 100, 90 | It curved left going backward, so the two right wheels are scaled to 90% |
| Start boost (`MC_KICK_PCT`, `MC_KICK_MS`) | 90% for 150 ms | A wheel needs more power to start than to keep turning (static friction, mecanum rollers sliding). A wheel starting from 0 or reversing gets the boost, then drops to the requested speed |
| Heading hold (`MC_HOLD_*`) | PI controller: Kp 0.2, Ki 1/500, correction clamped to 20% | Keeps a straight course on the gyro heading; the integral part removes the steady pull from a weaker wheel |

Trim is a software correction, and deadband, trim, start boost and the zigzag time can be changed on the bench without recompiling (`db`, `trim W FWD REV`, `kick PCT MS`, `zz MS`).

**Zigzag strafe.** A plain four-wheel strafe stalled on the floor, while two-wheel diagonals moved easily. Strafe (and parallel park) therefore alternates the two diagonals every 200 ms (`MC_STRAFE_ZIGZAG_MS`; 150–300 ms worked in floor tests, 100 ms did not). Strafing right at 100% runs front-left and back-right forward in one half, then front-right and back-left backward in the other; each half uses two wheels at full effort and there is no ramp. The forward push of one half cancels the backward push of the other, so the rover moves sideways with a slight forward and back wobble. `zz 0` on the bench turns zigzag off.

### Known issue: front-left wheel does not spin backward

On the bench the front-left wheel does not turn backward. In the wheel test (`t 40`) it only buzzes in reverse, and at `t 90` it still does not spin back, while the other three wheels spin both ways. Because of this a plain backward move (`m -30 0 0`) and the back diagonals that use the front-left wheel (back-left, `m -30 -30 0`) leave the front-left wheel still. The motor code is not the cause: running `motor_control.c` on a laptop shows it commands the front-left wheel correctly (for back-left, front-left -90 then -76, back-right -90 then -72), and the other three diagonals drive the correct two wheels. The fault is on the front-left reverse path in the hardware. The buzzing means the motor is being driven but cannot start turning in reverse. The cause is not yet isolated; the candidates are the front-left motor, its connection, or the front L298N channel A.

## Front obstacle stopping distance

DFS exit classification defaults to 700 mm in both firmware and dashboard:
valid ranges below 700 mm are blocked; 700 mm or farther are open. The dashboard
can configure this separately when starting DFS. Zero/faulted returns remain
unknown. This classification applies to settled node scans, not motor stopping.

The shared front stopping threshold is 400 mm (FR-18): valid readings below
400 mm flag an urgent front obstacle and stop forward movement, and the flag
clears at 450 mm (`FRONT_STOP_DISTANCE_MM` in `firmware/common/obstacle_threshold.h`
plus the 50 mm `OBSTACLE_HYSTERESIS_MM`). Flash both RoboPico and Sensor Pico builds to keep their
obstacle handling consistent. Side urgency remains 150 mm; map exit thresholds
are separate. The dashboard uses the threshold reported by the rover, with a
400 mm fallback.

Starting or resuming reference search no longer requires 600 mm front clearance.
A healthy reading of 400 mm or farther permits slow search, including after a
camera wait or alignment correction. No usable return still permits bounded
search when the sensor is healthy. Existing camera, sensor, heading, motor and
journey-budget checks remain. Below 400 mm the front guard stops forward motion;
an eligible departed journey must settle and receive two fresh close samples
before confirming obstacle arrival. Removing the clearance gate does not mark
the target visited or reset the accumulated search time. The 600 mm visual
reference-arrival range is unchanged.

## Sensor Pico ToF recovery

If a supply dip resets a VL53L1X to its default 0x29 address, the Sensor Pico now recovers it at runtime instead of leaving the sensor dead (`firmware/sensor_pico/src/tof.c`). While a sensor is down, its exit stays unknown, never open.

## Tests

- Motion control host tests: `cd firmware/robo_pico/test` then `make`. It should end with `96 passed, 0 failed` and a front-stop test that reports OK.
- Go-to and DFS host tests in `tests/` (for example `tests/test_onboard_navigation.c`, which checks the route planner and the navigation mode of the onboard DFS with stubbed motors).
- Python tests: from the repo root, `python -m unittest discover -s tests -p "test_*.py"`. Some dashboard tests (ToF, manual turn, heading zero, DFS mission) are out of date with the current dashboard and are being updated, so a full run currently reports failures (243 tests run: 27 failures and 14 errors on the latest `main`).
- Test evidence for the Rover II test cases (logs, host-test output, videos) is in `test_evidence/`; its `README.md` lists every test ID and where its evidence is.

## Code style and known deviations from BARR-C

The project-owned firmware (`firmware/common`, `firmware/robo_pico` including the motor bench, `firmware/sensor_pico`, and the `main` folder of `firmware/esp32_s3_vision`) follows the BARR-C:2018 conventions as the team applies them: Allman braces, braces on every `if`/`else`/loop, four-space indent, LF line endings, 80 columns, fixed-width types, no `//` comments in the motor code, explicit `void` parameter lists, a `default` in every `switch`, and `volatile` on state shared with interrupts. Third-party code (the Pico and ESP-IDF SDKs, FatFs, VL53L1X), generated files, and the local `config.h` and `wifi_secrets.h` are excluded. Python is outside the C standard.

This is **not a claim of complete, independently audited conformance**. `firmware/BARR_C_2018.md` records what was changed, the checks, the exceptions and the items still needing manual review. It is the reference for the whole firmware, while the motor code (`firmware/robo_pico/src/motor_*.c`, `include/motor_*.h`, `motor_bench/`) was also checked by hand. Magic numbers and function complexity have not been audited.

### Checking it

From the repo root, with Python 3.10+ (and clang-format 19+ for the formatting check):

```
python tools/check_barr_c.py            # mechanical rules
python tools/check_barr_c.py --format   # also checks the clang-format layout
```

The checker covers encoding and control characters (UTF-8, no tabs or carriage returns), final newline and the `/* End of file. */` comment, 80-column lines, include guards, lowercase module names, and the banned keywords `auto`, `register`, `short` and `long`. It is a subset of BARR-C, not a BARR-C or MISRA tool. `--fix-format` applies the shared formatting instead of only checking it. `firmware/barr_c.cmake` also turns on extra compiler warnings for the firmware targets and adds a `barr_c_check` build target that runs the same checker.

The shared clang-format config is `firmware/.clang-format`; the ESP32-S3 project inherits it from `firmware/esp32_s3_vision/.clang-format`.

### Known deviations

Motor code:

1. **Plain `unsigned` bit-fields in `mc_t` and `mc_out_t`** (`include/motor_control.h`). BARR-C asks for fixed-width types, but a bit-field cannot portably be declared as `uint8_t` or `uint32_t`. These fields pack the private Motion Control state, which only one task writes. They are never sent over a wire or stored: the command word, heading word, direction byte, result byte and fault mask are built with explicit unsigned shifts and masks (BARR-C 5.3.b), so their layout does not depend on the compiler. The order of the bit-fields inside `mc_t` is compiler-defined, and no code depends on it.
2. **Four files are not formatted with clang-format:** `include/motor_config.h`, `include/motor_types.h`, `include/motor_control.h` and `motor_bench/FreeRTOSConfig.h`. Their aligned defines and multi-line macros stay within 80 columns, but clang-format rewrites them into backslash-continued lines that are harder to read. Do not run format-on-save or clang-format on these four files; edit them by hand and keep lines within 80 columns. Every other motor file is clang-formatted.

Whole firmware (details in `firmware/BARR_C_2018.md`): the C11 dialect and `_Static_assert` are kept; SDK entry points and configuration names (`app_main`, FreeRTOS callbacks, FatFs hooks) keep their required spelling; existing public names such as `onboard_dfs`/`onboard_drive` and `motor_config`/`motor_control` share their first eight characters and were not renamed; mathematical and protocol members such as `x`, `y` and `id` stay short; some startup, command-dispatch, calibration, serialisation and image-processing functions are still longer than a printed page; early returns and a few cleanup `goto` paths remain; some exact-zero float checks remain; and some disabled diagnostic code in the Sensor Pico still produces compiler warnings. These are recorded as review items, not as rules that have been satisfied.
