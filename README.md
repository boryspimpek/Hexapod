# S9-404 - QUADRUPED ROBOT

This repository contains the S9-404 quadruped robot project, with inverse kinematics, gait generation, and a browser-based visualization. The robot is controlled with a gamepad, and servo commands are sent to the ESP over UDP. The code separates the robot logic from the simulator interface, allowing movement, servo calibration, and gait parameters to be tested without physical hardware.

<p>
  <img src="media/robot_front.png" alt="S9-404, front left view" width="49%">
  <img src="media/robot_side.png" alt="S9-404, side view" width="49%">
</p>

![sim](<media/sim.png>)

## HTML Simulator

Run `python simulator.py` from the project directory, then open
http://127.0.0.1:8000. To use a different port: `python simulator.py --port 8080`.
The server requires only the Python standard library; the browser loads
Three.js from a CDN, so opening the simulator for the first time requires Internet access.

Layout: the top bar holds the mode switch (**Drive**: walking with the pad or keyboard;
**Pose**: servo sliders, poses and sequences) and the status of the server,
the pad and the robot link. The **Robot** switch makes the real robot do what the screen
shows (see [Driving the real robot](#driving-the-real-robot)). The left panel is the library: **Quick poses** are slots,
each showing one pose picked from the whole library (the choice is stored in the
browser), followed by saved **Sequences**, the **Sequence editor** and the **Pose library**.
Clicking the pad in the top bar opens **Controls**: a drawing of the pad that shows what
every control does and where the buttons get their actions (see [Pad buttons](#pad-buttons)).
Playing a quick pose, a library pose or a sequence from its list in Drive switches to Pose;
pad buttons do not. The right panel holds the settings of the current mode. Panels can be hidden with the buttons at both ends of the
top bar, and cards can be collapsed; both are remembered. The view options are above the 3D
view, together with **Reset position** and **■ Stop** (amber while there is a movement to stop),
and the pad/keyboard input is in its bottom-right corner. **Lite** is for a slow computer or a
tablet: no shadows, one canvas pixel per screen point and at most 30 frames a second; it is
remembered on each device. The views are drawn only when something changed, and the numbers,
the chart and the joint angles five times a second, only while they can be seen.

The line under the view is the telemetry: gait, phase, the step in use, the CoM margin, the
feet on the ground, joints at a servo limit, height, roll, pitch, heading, position and the
time between frames (20 ms when the computer keeps up; a slower one shows fewer frames, but
the robot keeps its real pace). In a narrow window the last fields drop out. Green, amber and red always mean a state (good, close to a limit, past it); blue
marks what is chosen or can be moved. While LIVE is on, the view has a red frame.

The robot is the CAD model from Fusion 360 (`simulator/model/robot.json`). After a change in
the design, `tools/fusion_export.py` writes this file again; the dimensions used in the
calculations stay in `robot/config.py`. The warning stripes on the body are not in the design:
`simulator/js/robot-model.js` paints them.
A part turns red when its servo is at a limit; the small blue cross is where the foot should be.

### On a tablet or phone

The simulator also runs on Android in Termux (`pkg install python git`, clone the repository,
`python simulator.py`), viewed in Chrome on the same device at http://127.0.0.1:8000. Pair
the pad in the Bluetooth settings of Android: Chrome reads it as on a computer. Turn on
**Lite**, and run `termux-wake-lock` first if the simulator stops while Chrome is in front.
One finger rotates the view, two fingers pinch to zoom and move together to pan.

### Driving the real robot

The simulator can fully replace `main.py`: run `python simulator.py`, open the page and
turn on **Robot** in the top bar. Off (**Preview**) nothing is sent. On (**LIVE**) the
robot follows the current mode: in Drive it walks with the pad or keyboard, in Pose it
follows the sliders, poses and sequences. Changing the mode always turns the switch off.

In Drive the server runs the same motion as in the preview in its own 50 Hz loop
(`robot/live_drive.py`) and sends every frame both to the ESP and to the screen. The
browser only supplies the sticks and settings, so:

- On start the robot moves slowly from the last position sent by this server (or, if there
  is none, from the configured start pose) to the stance on the screen; the sticks work
  once the label changes from **Starting…** to **LIVE**.
- Gait sliders act on the robot live. Height, foot offsets and step height change at most
  `LiveDrive.RATE` mm/s. A stance that the legs cannot reach is refused with a message; if
  a movement is still out of reach (e.g. turning on the spot with the feet far out), the
  robot waits until the sticks are released.
- When the pad disconnects or the tab is hidden or closed, the robot finishes its step and
  stands. After 2 seconds without any answer from the page LIVE turns itself off.
- Turning the switch off (or Ctrl+C in the terminal) finishes the step first. During
  **Starting…** it stops the robot where it is.

The screen shows commanded positions: the servos report nothing back, so slipping, a
blocked leg or a robot that is switched off are not visible. Only one program or browser
tab can drive the robot at a time; close `main.py` and the `tools/` first.

### Pad buttons

The **Controls** panel drops down from the pad in the top bar (click it again, ✕ or Esc to
close); the robot can be driven while it is open. The drawing follows the pad or keyboard
live: pressed controls light up together with their callouts, holding R1 changes what the
sticks are described as doing, controls that do nothing at the moment are dimmed, and the
button that would stop the robot has an amber ring. With a pad connected the light bar is green.

There □ ✕ ○ △ (keys **E**, **X**, **Q**, **T**) get their actions: any saved pose or
sequence, a gait change, or nothing. By default □ is `home`, ○ is `zero`, ✕ changes the
gait and △ is free. The ▶ button next to an action does the same as the pad button. The
choice is stored in the browser; poses and sequences come from `poses.json`.

- In Drive, both in the preview and LIVE, the robot finishes its step, goes to the pose or
  through the steps of the sequence, and holds the last pose.
- Until the last pose is reached, all other controls that move the robot are locked: the
  sticks, the D-pad and the other buttons on the pad, and the sliders, the stances, the
  gait and every ▶ on the page (greyed out). This holds in Pose too, also for playback
  started from the library.
- **Pressing the same button again, or ■ Stop, freezes the robot where it is** and unlocks
  the controls. Turning LIVE off does the same for the real robot, while the preview plays
  on. Switching between Drive and Pose also ends the playback.
- **After a stop, whatever is pressed next only moves the robot back to the start pose**
  (the Normal stance) and does nothing else; the press after that works as usual. In Drive
  this means any stick, button, the D-pad, R1 or a stance slider; the sliders keep their
  values. In Pose it means the four buttons, while the sliders and the library still act at
  once, so a stopped pose can be adjusted and saved. The controls are locked on the way
  back too; any of the four buttons or ■ Stop stops it.
- When a pose or sequence has ended by itself, a stick, the D-pad, a height or foot-offset
  slider or another stance takes over: all legs move smoothly back to the stance from the
  sliders, and then the robot walks. A stick held since before the end must be released
  first. The sliders themselves are not changed by a pose.
- In Pose the button plays the pose or sequence like ▶ in the library; the sticks do nothing.
- A single pose takes the **Transition** time from Quick poses, a sequence its own step
  times; both take longer if a servo would otherwise exceed `SERVO_PANEL_MAX_SPEED`.
- A single pose and the return to walking move all legs at once. After lying down, play
  `get up` before using the sticks. Drive accepts sequences of up to 100 steps.

### Stances

The **Stance** card in Drive has three stances, each with its own body height and foot
offsets: **Low**, **Normal** and **High**. Choose one there, with D-pad left / right or with
the keys **Z** / **C** (the next lower / higher one, without going round).

- The robot finishes its step and moves its legs one at a time, so the feet do not scrape
  the floor; the body leans away from the leg that is in the air. This takes 4 seconds
  (`STANCE_CHANGE_SECONDS`), then it walks on if the stick is still held. When only the
  height differs, it changes without any steps.
- On the way the controls are locked, as while playing a pose; □ ✕ ○ △ or ■ Stop stops it.
- The sliders below show the stance and can be moved as before. Choosing the same stance
  again undoes that; **Save to …** keeps it. Saved stances are in `stances.json`, the
  original ones in `robot/config.py` (`STANCES`).
- A change that the legs cannot make is refused with a message and the robot stays.
- From a held pose all legs move to the stance at once.

The page always opens with Normal, and Normal is the start pose everywhere in the simulator.
`main.py` uses the start stance from `robot/config.py`.

### Controls and preview

Controls: WASD or the left gamepad stick for movement, the mouse to rotate the view,
and the scroll wheel to zoom (on a touch screen: one finger, and two to pinch).
The right gamepad stick's horizontal axis turns the robot left/right by stepping
along arcs around the body's center. Its vertical axis is ignored in this mode.
Turning works in place or together with walking from the left stick.
`turn_step_angle` sets the yaw stride in degrees at full deflection (10 degrees
by default); smaller deflections reduce the rotation. Start/stop uses the gait ramp.
Hold **R1** while moving the right stick to shift the body forward/backward and
left/right relative to the feet instead. Deflection sets the body position
directly; releasing the stick or R1 returns the body to center.
In the simulator, left/right arrows turn; **Shift + arrows** shifts the body.
After moving a slider the arrows adjust that slider until you click the 3D view;
WASD and the other letter keys keep working.
Hold **R1 + left stick** to tilt the body: right lowers its right side (roll),
forward lowers its front (pitch). Deflection sets the angle directly, up to
`BODY_TILT_MAX` degrees per axis (default 8°). Releasing the stick or R1 levels
the body. In the simulator use **Shift + WASD**. While R1 is held, the left stick
controls tilt instead of walking; an existing gait ramps down. Both sticks can
be used together to combine tilt and body translation. The inverse body pose
compensates all three foot coordinates, keeping stationary foot targets fixed
on the ground. During gait ramp-down, feet finish their gait motion.
The simulator shows servo-limit clipping in red; fixed foot targets are
achieved by the physical legs only within their mechanical and servo limits.

The simulator also tracks the robot's position and heading on the ground.
Consecutive targets of legs in stance determine a planar translation and
rotation, so walking moves the robot across the grid and turning changes its
heading. Subsequent joystick directions follow the robot's current heading.
Each new support pair establishes fresh ground contacts. This is kinematic
odometry based on commanded targets; it does not model friction, slipping,
collisions, or balance, and servo clipping can make the displayed feet diverge
from their targets. Body shifts and tilts under R1 retain the ground targets.
When the body is lowered or tilted until its underside touches the ground, the robot rests
on it in both modes, instead of the floor cutting through the body. A lowered robot lies on
the bottom plate (`BODY_BOTTOM_*` in `robot/config.py`), a tilted one leans on the coxa
brackets (`COXA_BOTTOM_*`). Legs of a robot lying on its belly do not move it.
The 3D view starts from behind the robot, so forward is away from you.
**Follow robot** toggles camera tracking while preserving camera rotation,
zoom, and pan. **Reset position** returns the robot's world position and heading
to their starting values. Each browser tab has its own travel state; reloading
the page resets it. This visualization does not change physical robot commands.

### Choosing a gait

`robot/config.py` defines named profiles in `GAITS`:

- `trot`: diagonal pairs, each leg in swing for half the cycle.
- `crawl`: one leg at a time, in the order LF → LR → RF → RR, with swing
  lasting one quarter of the cycle and stance lasting three quarters.

Set `DEFAULT_GAIT = "crawl"` to start with crawl, or `"trot"` for trot.
Each profile has `swing_ratio` (strictly between 0 and 1) and `phase_offsets`
for all four legs (values from 0 inclusive to 1 exclusive). Local phase is
`(phase + offset) % 1`; it is in swing when below `swing_ratio`.
Offsets spaced by 0.25 and `swing_ratio <= 0.25` avoid overlapping leg lifts.
`LEG_PHASE_OFFSET` is retained as the phase-offset table for the trot profile.
With `"mirror_backward": True` (crawl), walking backward swaps the front and
rear phases (`lf<->lr`, `rf<->rr`), so the step order relative to the direction
of travel matches forward walking: forward LR→LF→RR→RF, backward LF→LR→RF→RR.
The order flips once the forward/backward part of the stick direction exceeds
`BACKWARD_SWITCH`; while walking, the robot first ramps down to a stop, like a
gait switch.
With `"max_servo_speed"` (crawl: 200 °/s), the cycle slows down for the moments in
which a servo would have to turn faster, mostly just before a far-reaching foot lands.
The cycle then takes a little longer than `crawl_gait_speed` says. Remove the entry to
turn this off. `"max_step_length"` (trot: 150 mm) is the longest step of that gait, also
when `step_length` is set higher.
Walking, turning, and simulator support detection all use the selected profile.

Press **PS4 X (cross)** to cycle through `GAIT_CYCLE = ("trot", "crawl")`.
Holding the button does not repeat. `GAIT_BUTTON = 0` sets its pygame index;
verify it on your controller using `python -m robot.joystick` and adjust if needed.
The console prints the requested gait. Switching during motion first ramps the
old gait down to the configured resting pose, then changes phases and ramps the
new gait up if the stick is still deflected. This uses the existing `ramp_time`.
The selection lasts for the current session; it does not edit the config file.

In the simulator use the **Gait** selector, keyboard **X**, or the pad's bottom
face button (standard browser button 0: PS4 cross / Xbox A), unless **Controls**
assigns another action to it. The status shows
the active gait and, while switching, the requested gait. Browser gamepad indices
use the standard mapping independently of the pygame configuration.
Three feet on the ground do not guarantee balance; the simulator shows
kinematics without modeling the center of mass or stability.

Both gaits shift the body to keep the center of mass (CoM) over the support
(`"com_shift": True` in `GAITS`, planner in `robot/com_planner.py`). Foot
trajectories are known in advance, so for every swing the planner computes
where the CoM may stand: in crawl, the support triangle of the three stance
feet over the whole swing, shrunk by `COM_MARGIN`; in trot, the diagonal
support line, which the CoM follows. In crawl the body sways continuously
through the whole cycle: the shift is a periodic C1 curve of cubic Bézier
segments (each swing and each four-foot phase split into short pieces), every
control point inside its piece's allowed region, so the whole curve stays
there too; the control points minimize acceleration, with `SMOOTH_VELOCITY`
limiting overshoot. In trot the CoM follows the support line during a swing and
moves to the next window's target while all four feet are on the ground
(minimum-jerk profile). Both need such a phase between swings.
`COM_SHIFT_MAX` limits the shift. The shape is set mostly by `COM_MARGIN`
(larger margin, larger sway) and, in crawl, `SMOOTH_VELOCITY`. The shift adapts to
step length, direction, turning and foot offsets, ramps in/out with walking,
and manual R1 body translation adds to it. The plan of a cycle is made for the step rounded
to 2 mm and for turns every 5°, blended in between (`PLAN_STRIDE_GRID`, `PLAN_TURN_GRID` in
`robot/motion.py`), so a stick that trembles or turns reuses a few plans instead of computing
a new one every frame. Inverse body compensation keeps the
ground foot targets fixed. The CoM is the geometric body center; there is no
dynamics or feedback. The 2D view of the simulator shows the planned region
(dashed) and target.

With `step_length = 0`, the legs lift without forward travel. Set a positive
stride in the config or simulator to test walking.

### Height and live parameters

D-pad up/down (or up/down arrows without Shift in the simulator) changes
`z_height` by `HEIGHT_STEP` per press within `HEIGHT_LIMITS`, like on the robot.
Holding a direction does not repeat the change; release and press again.
In `main.py` the circle button (`REST_BUTTON`) sets `z_height` to `REST_HEIGHT` on each
new press, and the square button (`WALK_BUTTON`) returns the robot to its startup pose and
restores the default gait state; holding them does not repeat the action. Both moves use
a smooth transition lasting `POSE_TRANSITION_SECONDS` (1 second by default, in
`robot/config.py`). In the simulator these buttons play saved poses or sequences instead
(see [Pad buttons](#pad-buttons)).
`BODY_SHIFT_MAX` sets the maximum translation per axis in millimeters (20 mm
by default). This translation is added independently of the baseline foot
offsets and can also be used while walking.
With R1 held, `body_shift` and `body_tilt` follow the sticks
through an exponential smoothing filter. `BODY_POSE_SMOOTHING_SECONDS` in
`robot/config.py` sets its time constant; a larger value gives a smoother,
slower response.
All hardware stick axis indices are in `robot/config.py`:
`LEFT_STICK_X_AXIS` and `LEFT_STICK_Y_AXIS` (0 and 1 by default), and
`RIGHT_STICK_X_AXIS` and `RIGHT_STICK_Y_AXIS` (2 and 3 by default).
The browser uses the standard gamepad mapping (left axes 0/1, right axes 2/3).
`R1_BUTTON` sets the hardware button index (10, verified on this controller). If your driver uses
a different mapping, identify R1 using `python -m robot.joystick` and change
this setting. The browser uses standard gamepad button 5 for R1.
The **Stance** and **Gait** cards let you adjust `trot_gait_speed` and `crawl_gait_speed`,
`step_length`, `step_height`, `turn_step_angle`, and `z_height` live.
`z_height` sets a shared baseline. `step_length` is the longest step: where a leg cannot
reach that far (mostly sideways and while turning), the robot shortens it by itself, down to
20 mm where the servo limits leave no room at all, and **Step** under the view shows the one
in use, or while standing the one the robot would make straight ahead. Helper processes (`robot/step_limits.py`) work out how far the legs reach, the saved
stances in advance; in a new stance the robot may start or change direction about 0.1 s later,
until the result is ready. The results are kept in `step_limits.json` (not in git), so the next
start does not compute them again; after any change in `robot/*.py` the file is ignored and
written anew. Pointing at a slider's label shows its name in `robot/config.py`.
**Reset gait** brings gait speeds, `step_length` and `step_height` back to the config,
while the selected gait and the stance stay.
The simulator has two foot-offset sliders: `x_offset_front` mirrors its value
to the rear pair with the opposite sign, and `y_offset_front` applies the same
value to both pairs. The rear coordinates are derived automatically.
Configuration changes require restarting the server. JavaScript
only draws the received points and has no IK solver or gait generator of its own.

The body is represented by an approximate solid shape, and the mounting positions
come from `LEG_ORIGINS`. These positions also determine the turning center and
each foot's rotation radius, so they should match the robot's geometry.

## Inverse Kinematics

The `robot/kinematics.py` module determines the angles of three joints based on the target foot position `(x, y, z)`:

- **Coxa** rotates the leg in the X-Y plane.
- **Femur** and **Tibia** determine the leg position in the leg's vertical plane, with `r`
  the horizontal distance from the Coxa axis and `z` the height.

The segment lengths are defined in `robot/config.py`. Each one is measured between joint
axes in the Fusion 360 model; Tibia ends at the end of the printed part:

```python
l_coxa, l_femur, l_tibia = 40.0, 80.0, 121.25
```

## How Does Inverse Kinematics Work?

IK answers the question: **how should the three leg servos be positioned to place
the foot at a specified point?** For each leg separately (`LF` – left front,
`RF` – right front, `LR` – left rear, `RR` – right rear), the function receives
the foot position `(x, y, z)` in millimeters relative to the Coxa joint. It returns
the Coxa, Femur, and Tibia joint angles.

Coxa rotates the leg horizontally to point it toward the target (`X` and `Y`).
Femur and Tibia set its reach and height (`Y` and `Z`): Femur moves the upper
segment, while Tibia bends or straightens the lower segment. The axis directions
and angles are shown in the [top view](media/top_view_1.png),
[front view](media/front_view_3.png) and [rear view](media/rear_view_1.png).
If the point lies beyond the segments' reach, IK raises an error instead of
returning an unreachable configuration. The foot position is expressed in the
local coordinate system of each leg:

- `X` – direction along the robot's front-to-back axis,
- `Y` – direction outward from the robot; positive `Y` points outward for every leg,
- `Z` – vertical direction; positive `Z` points upward.

The foot position is the underside of the rubber foot, which is `FOOT_HEIGHT` (9.5 mm) below
the end of the Tibia segment. So with `z_height = -60` the Coxa joints are 60 mm above the
ground. Below, `z` is the height of the end of the Tibia: the target `Z` plus `FOOT_HEIGHT`.

### Calculations

#### COXA

The COXA angle is calculated first, shown as `θ1` in the
[top view](media/top_view_1.png). The `atan2(x, y)` function determines the angle
of the foot position relative to the `+Y` axis using the target coordinates.
Since the servo takes an angle measured from its own zero position, the
`COXA_ZERO` offset (90° by default) is added to the result, and the mounting
angle from `robot/config.py` (`COXA_MOUNT_ANGLES`) is subtracted. Front mounts
point 45° forward and rear mounts 45° backward from the outward direction.
Forward kinematics adds this mounting angle back when drawing the leg.
Foot targets and gait directions remain in body-aligned axes (+X forward,
local +Y outward), so the same foot position now requires a different servo
angle. This configuration is shared by the simulator and hardware control.
In the top view every leg points along its mount, so each Coxa joint is at 90°;
for RF `θ1` is 45° and the foot is at `x = y = 100` mm, the Normal stance.

#### Maximum Reach

The leg's reach is checked next. First, we calculate the horizontal distance `r`
from the Coxa joint to the target, then subtract the Coxa segment length. This
gives `r'`, the horizontal distance from the end of Coxa to the target. Together
with the height `z`, it forms the segment `R` shown in the
[front view](media/front_view_3.png):

```text
r  = sqrt(x^2 + y^2)
r' = r - l_coxa
R  = sqrt(r'^2 + z^2)
```

The point is reachable when `R` lies between the difference and the sum of the
Femur and Tibia lengths: `abs(l_femur - l_tibia) <= R <= l_femur + l_tibia`.
Otherwise, the function raises an error.

#### TIBIA

The triangle's interior angle at the Tibia joint, labeled `θ3` in the
[front view](media/front_view_3.png), is calculated using the law of cosines.
The side lengths are `l_femur`, `l_tibia`, and `R`:

```text
theta_tibia = acos((l_femur^2 + l_tibia^2 - R^2)
                   / (2 * l_femur * l_tibia))
```

This is not yet the Tibia joint angle. The code converts it to the Tibia mounting
convention and expresses it in degrees:

```text
tibia_angle = 180° - (degrees(theta_tibia) - TIBIA_OFFSET)
```

The joint angle grows as the knee bends, the opposite way to `θ3`, hence `180° - θ3`:
the Tibia servo body is fixed to the Tibia and turns around a horn fixed to the Femur.
`TIBIA_OFFSET` (-20°) comes from how the servo sits in the Tibia: with the whole leg
straight, the Tibia servo is turned 20° to the leg line, and only then does the foot tip
lie on that line, as the [tibia offset diagram](media/tibia_offset.png) shows. So at 0°
the Tibia line is 20° below the Femur line, like the 0° arrow in the
[front view](media/front_view_3.png).

#### FEMUR

The Femur angle consists of two parts. `α` describes the direction from the `-Z`
axis to the segment `R`, and `β` is the angle between `R` and Femur. Both are
shown in the [front view](media/front_view_3.png). We calculate `α` from the
target coordinates and `β` using the law of cosines:

```text
alpha = atan2(r', -z)
beta  = acos((l_femur^2 + R^2 - l_tibia^2)
             / (2 * l_femur * R))
theta_femur = degrees(alpha + beta)
```

The results of `atan2` and `acos` are in radians, so their sum is converted to
degrees. This sum is `θ2` in the [front view](media/front_view_3.png), measured from
the `-Z` axis. The Femur joint angle is `θ2 - FEMUR_OFFSET`: at 0° the Femur line is
15° from `-Z`, like the 0° arrow in the [front view](media/front_view_3.png), and at
180° it leans 15° past vertical toward the body, as the
[femur offset diagram](media/femur_offset.png) shows.

Both offsets were measured on the robot. Besides the shape of the segments they hold how
the horns sit on the servo splines, so they cannot be read from the 3D model alone.

#### From Joint Angles to Servo Commands

IK returns joint angles, and their convention is the same for every leg: the 0°, 90°
and 180° arrows in the [top](media/top_view_1.png), [front](media/front_view_3.png) and
[rear](media/rear_view_1.png) views show where each joint points at that angle. The
servo command is made from the joint angle in `robot/servos.py`:

```text
command = (180° - angle if inverted else angle) + trim
```

`inverted` and `trim` are set per servo in `LEGS` in `robot/config.py`, so the
diagrams do not depend on which way a servo is mounted. Inversion leaves 90° where it
is, so a joint at 90° is in the same place for every leg and every servo. To assemble a
leg, set its servos to 90° and attach the segments so that each joint points along its
90° arrow.

## Axis Convention

- `X` - forward/backward direction; affects the coxa joint rotation,
- `Y` - leg extension direction; in the resting position, the leg points along `+Y`,
- `Z` - vertical direction, where positive values point upward.

Coordinates and lengths are given in millimeters, and angles are returned in degrees.

## Calculation Diagrams

The pictures are Fusion 360 screenshots with the labels drawn by the scripts in [diagrams/](diagrams/).

### Coxa Angle and Radial Distance

![Diagram of the coxa angle and radial distance](<media/top_view_1.png>)

### Front View

RF shows the Femur and Tibia joint angles, LF the IK construction: `R`, `r'`, `r`, `z`,
`α`, `β`, `θ2`, `θ3` and `FOOT_HEIGHT`.

![Front view: joint angles on RF, IK construction on LF](<media/front_view_3.png>)

### Rear View

![Rear view: joint angles on LR and RR](<media/rear_view_1.png>)

### Femur Offset

![Femur offset: the raised Femur leans past vertical toward the body](<media/femur_offset.png>)

### Tibia Offset

![Tibia offset: the servo is turned 20° to the straight leg](<media/tibia_offset.png>)

## Robot Configuration and Communication

The robot settings are in `robot/config.py`. The main groups are:

- **Geometry and gait:** `l_coxa`, `l_femur`, and `l_tibia` define the segment
lengths in millimeters. `trot_gait_speed` and `crawl_gait_speed` set gait cycle
rates in Hz for their respective gaits. `step_length` sets the maximum stride;
joystick deflection scales it down to `MIN_STEP_LENGTH` (20 mm by default).
`step_height` and
  `ramp_time` control the step speed and shape. `LEG_PHASE_OFFSET` sets phase
  offsets between the legs, while `LEG_ORIGINS` defines their mounting positions
  used by the visualization.
- **Foot positions:** `p_start` contains the initial foot positions in each leg's
  local coordinate system. `x_offset_front`, `y_offset_front`, `x_offset_rear`,
  `y_offset_rear`, and `z_height` let you set these for the front and rear pairs.
- **Servos:** `LEGS` specifies each joint's servo ID, rotation direction
  (`inverted`), allowed angle range (`limits`), and mounting correction (`trim`).
  `robot/servos.py` applies inversion and trim, then clamps the angle to the
  specified range. Limits should match the measured mechanical range of the particular
  servo; the femurs are narrowed automatically to the range all four legs share with their
  trims, so a changed trim needs no other edits. `COXA_ZERO`, `FEMUR_OFFSET` and
  `TIBIA_OFFSET` correct angles according to the chosen convention and the way these
  joints are mounted.
- **Controls:** `stick_deadzone` sets the stick dead zone, while
  `CONTROLLER_DEADZONE` sets the movement control dead zone. `HEIGHT_STEP` and
  `HEIGHT_LIMITS` define the body height increment and range; `DPAD_UP_BUTTON`
  and `DPAD_DOWN_BUTTON` are fallback D-pad button indices.
- **Communication:** `ESP` contains the receiver's IP address and port, while
  `ACTIVE_SERVO_IDS` selects the servos that receive commands.
  `LOOP_INTERVAL` defines the interval between control loop iterations.

`main.py` sends commands to the ESP over UDP. `robot/transport.py` encodes them
as JSON, for example `{"set_servo": {"1": 90.0}}`; the robot program rounds angles
to 0.1 degrees. The ESP receiver must be configured to listen at the address
specified in `ESP` and understand this format. The HTML simulator sends the same
commands when its **Robot** switch is on. Configuration changes take effect after restarting the
robot program or the simulator server.
When a servo angle is clipped by its configured limit, the hardware loop prints
the requested angle, clipped angle, and limit in the terminal at most once per second.

## Code Organization

- `main.py`: hardware startup and the robot control loop.
- `robot/config.py`: geometry, gait parameters, calibration, ESP address, and active servos.
- `robot/gait.py`: foot trajectories and direction normalization.
- `robot/kinematics.py`: IK and FK using the same angle convention.
- `robot/servos.py`: inversion, trim, angle limiting, and angle reconstruction for FK.
- `robot/motion.py`: frame calculation and the shared motion step for the robot and simulator.
- `robot/joystick.py`: functions for opening, reading, and closing the gamepad.
- `robot/transport.py`: UDP socket and the shared ESP command format.
- `robot/drive.py`: Drive mode, from the sticks, buttons and slider settings to servo commands.
- `robot/preview.py`: what the screen shows: leg points, underside, floor and support (both modes).
- `robot/live_drive.py`: walking the real robot from the simulator (Drive, LIVE).
- `robot/stances.py`: the stances Low / Normal / High and the change between them leg by leg.
- `robot/servo_driver.py`: servo sliders, poses and sequences of the simulator (Pose).
- `robot/full_speed.py`: keeps Windows from slowing the simulator down in the background.
- `simulator.py`: the HTTP server and its API.
- `simulator/`: HTML and CSS for the preview; `simulator/js/` holds its JavaScript
  modules (`main.js` entry point, `scene.js` 3D view, `topview.js` 2D view,
  `stability.js`, `input.js` pad/keyboard, `hud.js`, `drive.js`, `stances.js`, `servos.js`,
  `servo-queue.js`, `library.js` poses and sequences, `robot-link.js` robot switch,
  `ui.js` panels and cards).
- `tools/`: helper tools.
- `archive/`: older versions.

The motion state is a plain dictionary with the fields `phase`, `ramp`,
`direction`, `turn`, `gait`, `requested_gait`, and `reverse` (leg order for
walking backward).
`step_motion(state, x, y, elapsed, turn=0, gait=None)` returns a new state and a frame
without modifying the input dictionary. Importing modules does not open the
gamepad or a socket. Resources are closed when the program exits. The only
custom class in the application code is the handler required by the standard
HTTP server.

Run these commands from the project's root directory:

```sh
python main.py
python simulator.py
python -m tools.manual_servos
python -m tools.calibrate_servos
python tools/print_angles.py
python -m tools.max_step --x 100 --y 100 --z -60 --height 60 --gait crawl
python -m tools.max_step_window
python -m robot.joystick
```

Robot control and gamepad diagnostics require `pygame`.
Manual control accepts final servo angles: it applies limits without reapplying
inversion or trim. The robot program rounds angles to 0.1 degrees; the manual
tool preserves the supplied precision.

`tools.max_step` prints the longest `step_length` for a stance, step height and gait in
eight directions, and what limits it, then the longest one that is safe in every direction,
also between those eight. It checks the reach of the legs and the servo limits
over the whole cycle, including the automatic CoM shift, without turning. It does not check
servo speed and sends nothing to the robot. Omitted options come from `robot/config.py`.
`tools.max_step_window` shows the same table in a small window with sliders and updates it
while they move; gray values still belong to the previous settings.

### Servo trim calibration

Run `python -m tools.calibrate_servos` from the project root. The tool immediately
sends the configured starting pose, using the same IK, inversion, trims, and
limits as the robot control program. Only IDs in `ACTIVE_SERVO_IDS` are moved.
Use it while the main robot control program is stopped.

Enter one servo ID and its final command angle, for example `12 97` or `4 135`.
Angles are absolute, accept decimals, and are clamped to the configured limits;
inversion and trim are not applied again to these manual commands.
Finish with `q`, Ctrl+C, or end of input to print the complete replacement trim
for every configured servo (1–12 by default). Copy each value into the last
field of its tuple in `LEGS` in `robot/config.py`; the file is not edited automatically.
The next run loads those trims and includes them in the initial pose.

The replacement trim is the final command minus the initial IK angle after
inversion but before trim and limits. For example, a baseline of 90°, an existing
trim of +3°, and a final command of 97° give a replacement trim of +7°.
This also accounts for an initial pose clipped by limits. Servos left untouched
(including inactive IDs) retain their existing trims. Startup displays any
initial limit clipping. UDP commands provide no position feedback; the report
records commands sent, not measured servo positions.


## Two PCA9685 boards (ESP32)

`esp32.ino` supports two boards on the same I2C bus. Keep the first at
`0x40`; bridge the **A0 address pads** on the second to select `0x41`.

The default wiring is:

| Servo IDs | PCA9685 address | Channels, in ID order |
| --- | --- | --- |
| 1-6 | 0x40 | 1-6 |
| 7-12 | 0x41 | 7-12 |

Each row in `legServos` contains `{id, board, channel, calibration, startAngle}`.
Board `0` selects `PCA_ADDRS[0]`, board `1` selects `PCA_ADDRS[1]`.
Change this table to match your wiring; the existing per-servo pulse calibration
and starting angles are preserved. Startup prints which boards were found.

Python keeps sending logical IDs, for example
`{"set_servo":{"1":90,"7":120}}` selects channel 0 on each board.
No Python protocol changes are needed. Set `ESP` in `robot/config.py` to the
IP printed by the ESP32. Run `python -m tools.manual_servos` to test one ID
at a time within its configured limits. With `SEND_REPLY` set to `false`,
the manual tool reports no reply even when the command was executed;
set it to `true` for OK/ERR replies during manual tests.
