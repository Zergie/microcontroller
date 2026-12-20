# Scout RP2040 arm webserver

Standalone native Pico firmware following `rp2040_usb-webserver`. Reuses
`shared/rp2040-usb-web` for USB-NCM, DHCP, mDNS, HTTP, embedded assets and
BOOTSEL. No Wi-Fi is required.

## Fusion model

Inspected on November 13, 2026 through `FusionHeadless/cli/fusion_cli.cmd`:
**Scout - SG90 Druckgepruefter Feingreifer** (original CAD document name).
`model.json` preserves original joint names and servo occurrences;
`model.png` is the captured view. `inspect_model.py` is a read-only expression
for `fusion_cli.cmd eval --file ... --output ...`.

Four independent channels control J1 base (turntable and pinion), J2 shoulder,
J3 elbow and J4 gripper drive. J5â€“J11 are mechanically coupled gripper joints
with follower links, jaws and a counter-drive; they need no separate outputs.
The original joint names specify base Â±90Â°, shoulder 65Â° from home and elbow
âˆ’90Â° from home. These are not verified servo pulse limits. Reading joint
angles failed with `InternalValidationError : jointV`; reading parameters
from the direct design also failed.

Calibrate gear ratio, horn alignment, direction and safe travel on the actual
arm. Servo mode uses microseconds. Position mode uses measured CAD geometry
and inverse kinematics after pulse-to-angle calibration. There is no automatic homing.

## Position control

Choose **Control → Position** for a 270-degree top-down workspace and a
vertical height slider on its right. Drag to select direction and reach;
adjust height independently. Arrow keys move the selected point in 5 mm steps.
The original pulse sliders remain available under **Servos**.
**Position** also includes a separate gripper slider, expressed as 0–100% of
its saved pulse range (not a measured jaw width). It sends only channel 3
commands; XYZ targets and gripper targets can be queued independently.
Position commands leave gripper opening unchanged.

Green dots mark reachable targets at the selected height; gray dots are
unreachable. The loaded CAD base joint explicitly limits rotation to -90 to
+90 degrees. The requested 270-degree display therefore includes a gray
region beyond that 180-degree mechanical limit. Targets there are rejected.
Shoulder and elbow joint limits could not be read from the recovered design;
calibrated pulse limits constrain their reachable angles instead.

Open **Config → Manual calibration**. There is no wizard, required sequence,
Next button or automatic repositioning. Activate Shoulder or Elbow,
adjust its slider, and capture each reference independently in any order.
Activating a servo atomically turns off all other servo outputs. Those joints
lose holding force: support the arm and physically support the upper arm
upright when calibrating the elbow. The base is never activated by calibration.

Shoulder references are upper arm upright (90 degrees) and horizontal forward
(0 degrees). Elbow references are both links in line (0 degrees relative angle)
and a forward right-angle bend (-90 degrees). A reference button records the
current settled output and never changes positions or advances a sequence.
The calibration panel contains neither gripper controls nor Min/Max/Reset.
Set persistent safe limits separately in Control. The gripper needs safe
open/closed travel limits, but no XYZ angle calibration.

Two pulse/reference-angle pairs per joint determine both offset and slope,
including reversed servo direction. A single position would not determine
both without assuming the servo's pulse-to-angle ratio. Pairs less than
10 microseconds apart and implausible mappings are rejected. The mapping is
linear, so accuracy depends on physical alignment and the actual servo.

The base has no calibration step: its saved pulse interval maps to the CAD
range -90 to +90 degrees, with its midpoint pointing forward. This is a fixed
preset; it assumes matching base direction and mounting. Positive yaw turns
left in top view. Shoulder zero is horizontal; elbow zero aligns both links
in the same direction. Existing shoulder/elbow calibration is preserved when
upgrading from the old three-axis guide; the base uses the preset instead.

Calibration is stored on the RP2040, bound to the shoulder/elbow
servo pins and pulse limits. Changing that mapping
requires calibration again. **All off** disables outputs. Then the existing
**Save configuration** button activates completed angle pairs and stores them
on the device. Partial pairs cannot be saved. A completed new pair can replace
one joint while preserving the other joint's existing saved calibration.
Connection loss retains recorded references in the open page; outputs are
never automatically re-enabled. Reloading discards unsaved references. Changed
shoulder/elbow limits or pins invalidate recorded and saved measurements.
Base-only changes do not require recalibrating shoulder and elbow.
Without matching calibration, the position UI is a geometry preview and sends
no movement commands. It never sends a target merely because servos are enabled.

### Geometry provenance

Read from the active **Scout - SG90 Druckgepruefter Feingreifer (~recovered)**
document through the requested FusionHeadless CLI on November 14, 2026.
No document geometry, joints or parameters were modified.

- `inspect_geometry.py` / `geometry-source.json`: occurrence transforms,
  joint errors and the readable J1 limits. Fusion native cm are converted to mm.
- `inspect_links.py` / `link-source.json`: native body bounds and cylindrical
  bores. The shoulder/elbow pivot spacing is **55 mm**; shoulder height is
  **36.4 mm** (turntable translation Z 10.4 mm plus bore Z 26 mm).
- `jaw-source.json` records the jaw transforms. Jaw tips move with opening,
  so the controller deliberately uses a fixed gripper-base reference instead.
- `web/arm-geometry.js`: reference point in the common forearm/gripper-base
  frame is **(92.5, 0.6, 11.65) mm** from the elbow. X comes from the front
  body bound, Y from the midpoint of mounting rows -12/+13.2, and Z from the
  midpoint of body bounds 2.6/20.7. The effective second link is about 93.23 mm
  with a fixed tool angle offset; the lateral offset is retained in the solver.

The selected point is a gripper-base reference, not a sensed fingertip position.
The UI solves both elbow branches and picks the valid branch nearest the
current commanded joint angles. `POST /api/arm/pose/base/shoulder/elbow` sets
three pulse targets together, validating all limits before changing any target.
The existing speed limits still apply independently to each servo. Motion
between points is not a straight Cartesian path and has no collision detection.
CAD dimensions and linear pulse calibration do not replace hardware verification.

Run `node tests/kinematics_test.mjs` from this project to check 75 forward/inverse
round trips, unreachable targets and pulse conversion including reversed axes.
Native arm tests also check that invalid pose commands cannot partially apply.
`node tests/calibration_test.mjs` checks independent reference capture in any
order, linear mapping, reversed direction, close pulse rejection and exclusive
servo activation before recording.
`node tests/calibration_connection_test.mjs` exercises the position-controller
and manual-calibration integration: exclusive activation requests, no movement
when recording a reference, retained measurements after disconnect, no automatic
enable on reconnect, and no gripper or limit controls in the calibration panel.
`node tests/preview-server.mjs` serves the frontend with a local API fixture at
`http://127.0.0.1:5178/`; it never forwards commands to hardware.

## Wiring and commissioning

| Channel | Pico GPIO | Physical Pico pin |
| --- | --- | --- |
| Base | GP16 | 21 |
| Shoulder | GP17 | 22 |
| Elbow | GP18 | 24 |
| Gripper | GP19 | 25 |

Connect servo signals to these pins. Use a separate supply suitable for four
servos and connect its ground to Pico ground. Do not power servos from Pico
3V3. Support the arm and disconnect the servo horns before first enabling:
enabling immediately outputs the last commanded pulse (1500 Âµs after reset).
Even that value may cause collisions with incorrectly aligned horns.

`board_config.h` defines pins and extended servo pulse limits of 500–2500 microseconds per
channel. Verify neutral alignment, direction and collision-free limits
individually, then adjust the configuration and rebuild. Firmware starts
without servo pulses. Each servo has a saved movement speed, initially
2500 microseconds/second (50 microseconds every 20 ms).

**Stop motion** freezes the output setpoint; **Disable pulses** removes servo
pulses. There is no automatic inactivity shutdown or motion deadline.
Enabled servos finish their requested movement and hold the target during idle
periods, browser suspension and network loss. Only an explicit disable, switching the calibration servo,
BOOTSEL preparation or a board reset removes the corresponding outputs.
Multiple simultaneous controlling browsers are not supported.
There is no position feedback, collision detection or hardware emergency stop.
Disconnect the supply physically when required.

Browser status polling only reads state and never changes servo power.
`node tests/arm_poll_test.mjs` checks read-only polling, transient response loss
and disconnection without changing the enable state. The status API reports
`off_reason` and `uptime_ms` to distinguish explicit OFF and initialization.

## Build and flash

Requires PowerShell 7, Docker Desktop with Linux containers and the shared
pinned RP2040 toolchain. Run from this project directory:

```powershell
./Build-Project.ps1
./Flash-Project.ps1 -EnterBootsel
```

The flash script uses `POST /api/system/bootsel`, waits for the bootloader
drive, and copies `build/pico/robot_arm_webserver.uf2`. Use `-BaseUri` to
override the default `http://192.168.7.1`.
The BOOTSEL request disables servo pulses immediately and prevents re-enabling
until reset. The arm may lose holding force: support it before flashing.

For first installation or recovery, disconnect USB, hold BOOTSEL while
reconnecting a USB data cable, then release it when `RPI-RP2` appears. Run
`./Flash-Project.ps1` without `-EnterBootsel` to copy the built UF2, or copy
it manually. Reconnect normally and open <http://192.168.7.1/> or
<http://rp2040.local/>. Connect only one board using this subnet at a time.

The frontend has no external dependencies. Sliders send targets directly
while servos are enabled. Control cards show servo names; GPIO assignments
are shown in **Config**. Updates are coalesced
across axes and sent together at most once every 80 ms; the latest target is retained
while a request is in flight. Displayed pulse values are commanded values, not
measured positions.

Control supports simultaneous touch input: each servo slider, the position
pad, height and gripper tracks its own pointer. A second finger cannot steal
another control's drag. Scrolling and zoom gestures are suppressed on these
surfaces; keyboard input remains available. When all servos are enabled, each
movement frame sends all four targets atomically, so continuous position
input cannot delay the gripper. New input arriving during a request is retained
for the next frame. Stop, Disable, view changes and connection loss cancel
active drags. `node tests/pointer_control_test.mjs` and
`node tests/enable_position_test.mjs` verify pointer ownership, batching,
in-flight updates and Stop handling. Physical multi-touch verification
requires a touchscreen.

The layout uses four mode tabs that fit a 320 px viewport. Servo cards keep a
minimum content height and scroll within their panel on short screens. In
both orientations, the compact 32 px header shares a row with connection
status. Navigation and action rows use reduced spacing. In landscape, Position
and Joysticks use side columns to keep their interactive surfaces visible.
The Position workspace scales to its available height while preserving a
square canvas and accurate pointer coordinates. Padding respects safe areas
and dynamic viewport height.
`tests/iphone-layout-check.js` is a Playwright CLI `run-code` function for the
isolated `tests/preview-server.mjs` fixture. It checks all five views across
eight portrait/landscape viewport sizes, with and without simulated notch and
home-indicator insets, including long saved-position names. It asserts no
horizontal overflow, clipped Servo card contents or clipped joystick pads.
It also requires the complete Position and Joysticks panels to fit without
scrolling and checks that the Position canvas remains square.
The 80 WebKit checks pass; this is emulation, not a physical Safari/iPhone test.

**Enable** restores the targets displayed in Control, including the gripper,
using the configured movement speeds. Disabling pulses and subsequent status
polls preserve the displayed targets. In Position mode, Enable uses the
displayed reach, height and gripper value; valid joint calibration is required.
All four targets are validated together before any outputs are enabled.

A freshly loaded UI starts with the base centered, shoulder at 90 degrees and
elbow bent forward 90 degrees (-90 in the calibrated joint convention), using
the saved calibration to calculate pulses.
The gripper keeps its existing target. This initializes displayed targets only:
loading the page never enables or moves a servo. Press Enable to move to this pose
at the configured speeds. An already enabled arm keeps its live targets.
The upright default requires a matching calibration and must fit the saved
limits; otherwise the device targets remain available until calibration is
corrected. Polling and switching views while disabled preserve the displayed
starting pose. Inverse kinematics also supports the signed radial branch needed
by the CAD tool offset when moving through a fully straight upright pose.

**Control → Positions** saves named positions including the gripper. Enable all
four servos and wait for movement to finish, enter a name and select **Save
position**. Each entry has **Move**, **Update** and **Delete** buttons. Move
starts all four targets together using the configured servo speeds. Current
limits and GPIO assignments are checked before a position can be recalled.
Saved pulses are output setpoints; there is no physical position feedback.
Up to 32 entries persist on the RP2040 across board power cycles and
firmware updates. All browsers and both device addresses read the same data.
Browser storage is no longer used for positions or calibration.

**Control → Joysticks** provides simultaneous velocity control with two sticks.
The left stick turns the base horizontally and changes reach vertically; the
right stick controls height vertically and the gripper horizontally (left to
close, right to open). Diagonal movement adjusts both together. Deflection sets
speed, with a central dead zone.
Full deflection uses the configured servo PWM speed range, with no fixed
angular, Cartesian or gripper speed cap. Coordinated arm movement follows the
requested direction until a participating joint reaches its configured rate
or a movement boundary; every joint stays within its own rate and travel
limits. The gripper uses its configured speed directly. Deflection scales
these rates proportionally; **Precision** reduces them to one quarter.
Calibrate shoulder and elbow in Config and
enable all servos before use. Movement uses the existing kinematics and saved
servo limits. Gripper opening is displayed below the sticks.

Releasing a stick recenters it and removes that velocity component. Releasing
both stops the positioning axes at their current output pulses without
stopping an active gripper input. Centering or releasing the right stick's
horizontal axis stops the gripper without stopping the left stick.
Pointer cancellation, leaving the view, hiding the page
or losing window focus also releases the sticks. Stop and Disable cancel all
joystick input. Arrow keys work while a stick is focused; Escape releases both.
Targets advance using the configured pulse rates, with a bounded reference
ahead of the latest output estimate so repeated responses do not halve the
requested speed. Delayed frames cannot build an unbounded target backlog.
No physical position feedback is
available. Real iPhone multi-touch verification remains a hardware check.

## HTTP API

### LAN access through the connected PC

The shared HTTP proxy forwards both firmware assets and API requests to the
USB-connected board. From the repository root, run:

```powershell
node ./shared/rp2040-usb-web/tools/lan-proxy.mjs --host 10.0.0.20 --port 8080
```

Replace the host with the PC's LAN IPv4 address. Devices on that LAN can open
`http://10.0.0.20:8080/`. The PC and its USB connection must remain available;
the proxy runs until its Node process stops. For a background launch, the
process identity and logs are recorded in this project's `build/lan-proxy-*`
files. Windows Firewall must allow inbound TCP connections on the selected
address and port. The proxy binds only the specified interface, forwards to
the fixed device address, and rejects commands carrying another website's
Origin. It does not provide authentication: clients with LAN access can
control the arm. Positions and calibration remain stored on the RP2040.

### Device routes

GET `/api/arm.json` returns the enable state and all four pulse setpoints.
Commands use POST with an empty body:

| Path | Effect |
| --- | --- |
| `/api/arm/enable` | Enable pulses |
| `/api/arm/enable-pose/1600/1700/1800/1900` | Validate all four targets, enable pulses and move to those targets |
| `/api/arm/enable/1` | Enable only the shoulder and turn off all other outputs |
| `/api/arm/disable` | Disable pulses and discard pending targets |
| `/api/arm/stop` | Stop setpoint motion; pulses remain enabled |
| `/api/arm/stop-position` | Stop base, shoulder and elbow while preserving the gripper target |
| `/api/arm/stop-gripper` | Stop the gripper while preserving the other joint targets |
| `/api/arm/pose/1500/1500/1500/1800` | Set all four servo targets atomically, including the gripper |
| `/api/arm/move/0/1520` | Move channel 0 to 1520 Âµs |
| `/api/system/bootsel` | Disable pulses and schedule USB BOOTSEL; HTTP 202 |

Invalid numbers or limits return 400; disabled moves and commands
during a pending reboot return 409; unknown routes return 404.
GET does not change outputs. Shared system routes remain available.
Each axis in the status JSON includes `enabled`. Move commands for disabled
axes return 409. Position commands require all three positioning axes to be
enabled, so they cannot drive other joints during single-servo calibration.
Pulse targets and enable state are volatile. Servo pin assignments are saved to flash.

## Verification

Native tests with SDK fakes (Linux/WSL, from this project directory):

```sh
mkdir -p build
gcc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -Itests/fakes -I../shared/rp2040-usb-web -I. tests/arm_test.c arm.c ../shared/rp2040-usb-web/system_control.c -o build/arm_test
./build/arm_test
node tests/saved_positions_test.mjs
node tests/enable_position_test.mjs
```

Tests cover startup without pulses, invalid syntax and limits, enabling,
motion ramps, stopping, continued movement without browser contact, holding
position after an hour of inactivity, JSON
buffer limits, and BOOTSEL preparation with re-enable prevention.
Saved-position tests cover device persistence, storage failures, capturing
settled outputs, all-four-axis recall, changed pins and limits, and offline
or calibration states. Native tests reject invalid four-axis targets without
partially changing any joint target.
On November 14, 2026, the UF2 build, sanitizer-enabled native tests,
JavaScript syntax check and asset generation passed. Both existing RP2040
projects' native and frontend regression suites also passed after the shared
BOOTSEL change. Physical flashing and hardware commissioning remain unverified.


## Persistent servo configuration

In **Control → Servos**, move a servo to a desired boundary and press its small
**Min** or **Max** button. This immediately captures the current output pulse
(not a queued target or a measured physical position), saves the boundary to
flash, and holds that axis at the captured pulse. No separate save is needed.
The other limits, pins and speeds are preserved. Identical captures do not
write flash. A maximum must remain greater than its minimum.
The adjacent **Reset** button immediately restores and saves the full
500–2500 microsecond range for that servo, preserving its current output,
pin and speed and holding any ongoing movement at its current setpoint.
Reset does not reset other servos or move to neutral. Changing these limits
also invalidates Position-mode angle calibration for the affected mapping.

**Config** contains GPIO selection, speed sliders and manual calibration;
there are no minimum/maximum fields there. Disable pulses before saving pins
or speeds. One **Save configuration** button saves those settings for all
four servos, preserving the already captured limits. The configuration is stored
in the last flash sector and restored after power cycling. Identical saves do
not write flash. Invalid or interrupted records fall back to board defaults.
A save resets pulse targets to 1500 microseconds clamped to each servo's saved
limits, leaving outputs disabled. The control sliders immediately use the saved
limits. Keep the arm supported when re-enabling after a configuration change.

Available GPIOs are GP16–GP21 only. Each servo requires a distinct GPIO. All servo channels use 50 Hz.
`POST /api/arm/config/16/500/2500/17/500/2500/18/500/2500/19/500/2500`
saves four `pin/min/max` triples together. The legacy
`POST /api/arm/pins/16/17/18/19` endpoint preserves saved pulse limits.
Flash power loss can reset the mapping to defaults. Firmware builds reserve
the last 4096 bytes for this record.


Saved mappings containing pins outside GP16–GP21 are rejected at boot; the defaults GP16, GP17, GP18 and GP19 are used instead.
Existing pin-only records are read with 500–2500 microsecond limits and upgraded
on the next save. Invalid configuration records fall back to board defaults.
New configurations and older records without a stored speed default to
2500 microseconds/second. Explicitly saved speeds up to 7500 are preserved;
older values above that ceiling are clamped on load without discarding limits
or pins. Speeds are independently adjustable from 50 to 7500
microseconds/second in increments of 50. For example,
1250 microseconds/second moves across 500–2500 microseconds in about 1.6 seconds.
The physical servo may move more slowly under load. Speed changes require
disabled outputs and use the same single **Save configuration** button.
Changing a captured limit invalidates the saved angle calibration; repeat
manual angle calibration before using Position mode again.

The UI saves through `POST /api/arm/config-speed/` followed by four
`pin/min/max/step` groups. `step` is an integer pulse increment per 20 ms
(1–150), so displayed speed is `step * 50`. The older `/config/` and `/pins/`
routes preserve saved speeds. GET `/api/arm.json` includes `step_us` per axis.

`POST /api/arm/limit/0/min` or `/api/arm/limit/0/max` captures channel 0's
current commanded pulse. `POST /api/arm/limit/0/reset` restores the full range
for channel 0. Successful replies include the saved limits. A flash failure
returns 503 and does not apply the limit in RAM. Settings survive
normal power cycling after the save is acknowledged. The last 4096-byte flash
sector has a stable address outside the application image. The linker rejects
overlap, and the UF2 post-build check rejects any block touching this sector.
Normal project UF2 updates therefore preserve the saved limits, pins and speeds.
Mass erase, a flash-nuke image or unrelated firmware that writes that sector
will erase them. A power interruption during a servo configuration save can invalidate its record.

Positions and calibration use two alternating 12 KiB flash banks immediately
before the existing servo settings sector. Each bank has a revision and CRC32;
only a complete verified bank replaces the previous one. Interrupted writes
leave the previous bank available. Identical saves do not erase flash. The
linker and UF2 checker protect the final 28 KiB, including all three regions.
The position and calibration payload limits are 11000 and 1000 UTF-8 bytes.
Mass erase or unrelated firmware using these regions still removes the data.

`GET /api/arm/storage.json` returns a revision and two hex-encoded UTF-8 JSON
values (positions, calibration), with null for absent records. Empty-body POST
uploads use `/api/arm/storage/begin/key/length/revision/token`, followed by
`/part/token/offset/hex` chunks of up to 80 bytes and `/save/token`.
Writes use an upload token, exact offsets and revision checks to reject stale
or interleaved saves. The save response is read back before the UI reports
success. This extends the existing command transport without changing shared
HTTP handling. `tests/device_storage_test.c` covers interrupted writes and
firmware replacement; `node tests/device_storage_test.mjs` covers the frontend
transport, UTF-8 and acknowledged saves.

`python tests/uf2_settings_test.py` checks allowed application addresses and
rejection of protected-sector overlap. The storage tests simulate application
firmware replacement while retaining the settings sector. Physical power-cycle
and reflash verification still require the board.

The flash-record tests cover round trips, unchanged-save write avoidance,
pin-only updates preserving limits, invalid values, write failures, corrupt
records and migration from the earlier pin-only format:

```sh
gcc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -Itests/fakes -I. tests/storage_test.c pin_storage.c -o build/storage_test
./build/storage_test
```
