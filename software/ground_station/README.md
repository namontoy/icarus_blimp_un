# Ground station

One window for the blimp in a single PyQt6 process: a Flight page (motors, sensors, the
camera), a Control page (flying by hand from the keyboard or a gamepad, with a PC and a Steam
Deck input mode; `control.py`, 2026-10-28), a Bench page (captures of the control loop's
records, with their traces; `bench.py`, 2026-10-27) and the console under all three. It talks to the S3 firmware over its Wi-Fi access
point and to nothing else. The
cameras are wired to the S3, which relays what they extract. Since 2026-11-01 the forward camera's
detection rows arrive as `LINK_PKT_CAMERA` and fill the camera panel (rows only, no pictures; run
against `mock_blimp.py` and in `--demo`, not yet against the blimp); the downward camera's optical
flow has no packet yet. Design: `docs/ground-station-native-plan.md`; signals and the safety chain:
`docs/ground-station-plan.md`.

```
pip install -r software/ground_station/requirements.txt   # once, on any OS

python -m software.ground_station --demo       # no hardware: mock blimp with its camera rows, from the repo root
python -m software.ground_station              # the real blimp; "Join blimp Wi-Fi" is in the header
```

The full-screen button in the header (four corner brackets) or F11 toggles full screen. In
`--demo` the blimp is `mock_blimp.py` on localhost and the camera's frame is drawn, and the header says
so with an orange DEMO DATA pill. Ctrl-C in the terminal closes the window, which stops the
motors first. Window size, dock height, tab and collapsed state are kept by Qt's QSettings
(`~/.config/Icarus/GroundStation.conf` on Linux, the registry on Windows).

## Installing

Python 3.9 or newer (3.12 on the Windows laptop, 3.13 on the Steam Deck) and the repo
cloned. Everything the ground station needs is pinned in
`software/ground_station/requirements.txt`; `software/requirements.txt` includes it, so one
`pip install -r` of either file covers it. Install into the Python you will
run with: inside a virtual environment, `python` is that environment's interpreter. The PyQt6
wheel carries Qt itself, so there is nothing to install from the system on any OS, and the
fonts (Titillium Web, IBM Plex Mono, both OFL) ship in `fonts/`.

### Windows 10 and 11

```
cd C:\path\to\icarus_blimp_un
python -m pip install -r software\ground_station\requirements.txt
python -m software.ground_station
```

- The Wi-Fi button needs no administrator rights. Windows 11 withholds the list of networks
  from console programs unless location services are on, so the button joins by name: the
  profile Windows kept from a manual join, or `--wifi-ssid ICARUS-XXXXXX` (the suffix is in the
  blimp's boot log and its `wifi` command). The profile the station creates is manual-connect,
  so Windows never jumps to the blimp by itself.

### Linux (Debian 12, Ubuntu 22.04 or newer)

```
cd ~/icarus_blimp_un
python3 -m pip install -r software/ground_station/requirements.txt
python3 -m software.ground_station
```

- The Wi-Fi button needs NetworkManager (`nmcli`) managing the Wi-Fi interface, which a
  desktop install has. It scans for the strongest `ICARUS-…`, joins with the key, then turns
  autoconnect off so the laptop does not keep going back to the blimp. A local session is
  normally allowed to do this without a password.

### macOS

`pip install -r` works the same way, but the Wi-Fi button is disabled: join `ICARUS-…` from
the menu bar. Not tried.

### Steam Deck (SteamOS)

The Deck is a Linux computer with a gamepad built in, so the Linux lines above apply, with one
rule learned on 2026-10-29: **run the station from Gaming mode, as a non-Steam game**. The Deck's
controls only reach a program through Steam Input, which presents them as a virtual "Microsoft
X-Box 360 pad" that `gamepad.py` reads. In Desktop mode Steam Input keeps its Desktop Layout
(sticks as mouse and arrow keys, A and B as Enter and Escape) whatever layout the shortcut is
given, and the virtual pad stays silent: five minutes of stick and button input were watched on
it and nothing arrived, while the arrow keys moved the page's yaw and heave and Escape sent a
STOP, which looks like a half-working pad and is not one. In Gaming mode the shortcut's own
layout applies and both sticks, A, B and the D-pad arrive as analogue axes and buttons.

Setup, once, in Desktop mode from a Konsole terminal (SteamOS's root filesystem is read-only,
hence the virtual environment):

```
cd $HOME
git clone -b s3-wireless-link https://github.com/namontoy/icarus_blimp_un.git
cd icarus_blimp_un
python3 -m venv .venv
.venv/bin/python -m pip install -r software/ground_station/requirements.txt
```

Then in the Steam client on the desktop: Games, "Add a Non-Steam Game to My Library…", Browse
with the file type set to All Files, pick `software/ground_station/steamdeck.sh` inside the
clone, Add. On the entry's library page, the controller icon next to Play, templates,
**Gamepad**, apply; and `--demo` under Properties, Launch Options, for a look without the blimp
(remove it for the real thing). Return to Gaming Mode (the desktop icon, or
`steamos-session-select gamescope` from a terminal) and launch the entry from the Library's
Non-Steam tab. `steamdeck.sh` runs the station with `--mode deck` from the repo's `.venv` and
writes its output to `/tmp/ground_station.log`, the place to look when Play shows nothing.

Checked on a Deck on 2026-10-29 (SteamOS 3.8.16, Python 3.13, PyQt6 6.11): the window at
1280 × 800, both sticks on the Control page, A arms, B stops (once from the pad reader's thread
and once from the window, as designed), the D-pad steps the limit. Not yet tried there: joining
the blimp's Wi-Fi from the header (NetworkManager through `wifi.py`), and a flight. From Konsole
in Desktop mode the window runs too, for the keyboard, with the gamepad caveat above.
`python software/ground_station/gamepad.py` prints what the reader sees; permission denied on
`/dev/input` means the user needs the `input` group or a udev rule, which the Deck's own user
does not need (the seat's ACL covers its pad).

### Windows and Linux side by side

| | Windows | Linux |
|---|---|---|
| Window | PyQt6 from pip | PyQt6 from pip |
| Wi-Fi join | `netsh wlan connect` by profile name; a profile is created from the key if none exists | `nmcli dev wifi connect`, the strongest `ICARUS-…` in range |
| Finding the SSID | stored profile or `--wifi-ssid`; a scan only with location services on | a scan |
| Leaving | `netsh wlan disconnect` | `nmcli connection down`; autoconnect was turned off |
| Rights | none | NetworkManager's rules; a local desktop session normally passes |
| Full screen | header button or F11 | header button or F11 |
| Wi-Fi join tested | 2026-10-24, this laptop (web version; `wifi.py` is unchanged) | not yet; written from `drone_gui.py`'s nmcli flow |

## Joining the blimp's Wi-Fi from the window

**Join blimp Wi-Fi** in the header makes this computer join the `ICARUS-…` access point and
the WI-FI pill shows its address on that network (192.168.4.x); the button then reads
**Leave**. The join is done by the station (`wifi.py`, on its own thread): `netsh wlan` on Windows, `nmcli` on
Linux as `software/drone_gui.py` does it, and the pill is judged from the computer's own
address toward the blimp, so a network joined by hand shows as joined too.

- **Windows 11** no longer lets a console list networks or report the current SSID unless
  location services are on for console apps, so the station never relies on a scan. It joins
  by profile name: a profile left by a manual join, or `--wifi-ssid ICARUS-XXXXXX` (the suffix
  is in the blimp's boot log and in its `wifi` command). With neither, the window says so. The
  profile it creates is set to manual connection, so Windows never jumps to the blimp on its
  own; `--wifi-password` must match the key in the firmware's menuconfig.
- **Linux**: scans for the strongest `ICARUS-…`, connects, then turns autoconnect off.
- Anything else: the button is disabled and the window asks you to join by hand.
- Leaving the blimp's network means leaving the internet with it, on a laptop with one
  radio; the station does not reconnect the previous network.

## Looking at it without hardware

`--demo` runs the mock blimp, which sends the camera rows too, in-process, so every page carries live-looking
data on any computer. `--geometry WxH` opens the window at a size instead of the remembered
one, and `--page` on a page, so the Steam Deck's view can be checked on a laptop:

```
python -m software.ground_station --demo                                          # as on a laptop
python -m software.ground_station --demo --mode deck --geometry 1280x800 --page control
python -m software.ground_station.screens                                         # PNGs of every page, both sets
```

`screens.py` renders the window offscreen (no display needed) at 1680 × 1000 with PC input and
at 1280 × 800 with Steam Deck input, three pages each, into `build/screens/`; the pixels are
what Qt draws with the bundled fonts, so they are honest pictures for a report. It uses a
throwaway settings file, so it never changes the remembered window.

## Using it

- **STOP**: the orange button, Space or Esc. Coasts all four motors and switches the motor
  controls off. Always available, even while the console is busy. Esc works from any field;
  Space is left to the console line and the limit box while one has the focus.
- **Drive** (the first pill in the header): who drives the motors, OFF, FLIGHT or CONTROL; what
  the link is doing to them, LINK LOST or RESUMING; or RACE.
- **Race mode** (`--race`): the race allows no manual control, so the window only watches.
  *Motors enabled* and *Manual control* are disabled, the console refuses `motor`, the bridge
  refuses any motor command, and STOP is the one that still goes out. Captures and the other
  console commands work.
- **Motors**: tick *Motors enabled*, then move a slider or step it with its − and + buttons (1 % of
  the limit per click; hold to repeat). Each slider drives its own motor unless *Move pairs
  together* (above the sliders, off at start) is on: then FL moves FR and RL moves RR. The limit (30 % by default) clamps every slider. The segmented bars and the
  arrows on the top view are the blimp's readback, not the slider. A setpoint stands until you
  change it or STOP: the bridge's thread sends a change at once and repeats it to the blimp at
  20 Hz; a window that stops responding for 3 s releases the motors. If the Wi-Fi drops, the
  blimp coasts on its own timer and the bridge sends zero; if the link returns within 3 s the
  setpoint comes back, ramped over 1 s, otherwise it is released and the window switches the
  motors off. A blimp that restarts is released the same way, and joining or leaving the Wi-Fi
  is refused while a setpoint stands (`docs/link-robustness-review.md`). Closing the window stops
  the motors. Remove the propellers on the bench.
- **Sensors**: live numbers, 10 s plots of the accelerometer and gyroscope (hover for values; every
  packet the blimp sends is plotted, up to 20 a second),
  roll and pitch from the accelerometer, the magnetic heading, the range below with the
  1.85–2.25 m hover band, the barometer and the magnetometer. The firmware streams them from boot (`sensors` in
  the console shows what it found). A console sensor command (`imu`, `mag`, `baro`, `tof`)
  borrows the chips while it runs, so the panel shows a "paused" notice after 1.5 s without a
  packet and resumes when the command returns. The barometer's altitude is relative to its
  first reading since the blimp booted.
- **Camera**: the verdict tile, bearing, elevation, range, confidence, the blob table and the
  field-of-view plot come from the forward camera's detection rows (target_cam's CSV columns).
  They arrive from the S3 as `CAMERA` packets (12.5 rows a second), and the panel draws the target
  from the row alone, on an empty 160 x 120 area, each blob a red balloon where the camera saw
  it. `az` is the camera's own, + to the right; the counters line's tip shows the sign the S3
  applies for `core/`. The range is the camera's uncalibrated figure (`—` when unknown or
  clipped). Since 2026-11-02 the pictures follow every row and the text refreshes four times a
  second: the verdict by majority over the rows in between, blob 1's figures as their median (a
  value the camera measured, a one-frame outlier dropped), blobs 2-4 kept in their rows while they
  move (`camera.BlobTracker`; the camera lists them in its own order every frame), and all four
  table rows always shown, so nothing moves. When there is nothing to show, the panel says why: no
  `CAMERA` packets (a firmware before the relay), the camera UART not running, nothing heard
  from the camera, bytes but no rows (baud rate, or not target_cam), or rows stopped. The header's
  Cam pill reads NONE, UP, NO ROWS or DOWN to match. The picture view with Grab frame, Live and
  Rotate 180° (display only) is kept for the occasional calibration frame the S3 may relay later
  (`docs/inter-board-link-plan.md`); the link carries no frames, so the two buttons work in
  `--demo` only, where a painted frame stands in. Built 2026-11-01; not yet run against the blimp.
- **Control** (the second tab under the header): fly by hand, assisted, or the course (both below). Pick the input, *PC* (the
  keyboard, plus a gamepad if one is plugged in) or *Steam Deck* (the Deck's own controls; the
  page's notes are behind its info icons, on the Deck's 1280 × 800 too), and the stick layout
  (mode 2: left stick heave and yaw, right stick surge; mode 1 swaps surge and heave). Switch *Manual control* on, or press A
  on the pad: arming needs telemetry and the sticks at rest, and it switches the Flight page's
  *Motors enabled* off (one source drives at a time). Then W/S is surge, A/D or ←/→ yaw, ↑/↓
  heave (half a stick; hold Shift for the whole), or the sticks. The page mixes surge, yaw and
  heave into the four motors the way `core/`'s mixer is laid out (front pair sum and
  difference, rear pair heave; open loop, per motor, which is what the firmware's MANUAL mode
  takes), ramped over 0.4 s so nothing jumps, and the bridge repeats the last command to the
  blimp while armed; the limit (30 % by default; D-pad ↑/↓ on the pad) scales everything. Let go
  and the command ramps to zero. *Roll* (off by default, since 2026-11-03) adds a fourth axis on
  the right stick's free ↔ or Q/E: the rear pair's difference, RL harder to roll right, mixed like
  the front pair's yaw. It is an experiment the team asked for, to see whether the heave pair
  apart does anything when a gust rocks the blimp; on paper the pair at ±5.5 cm makes a torque
  about the fore-aft axis that the gondola's pendulum pulls back, not a turn, and at hover the
  difference comes out of the lift (both rear motors sit near the ceiling), so each rear motor is
  clamped on its own and the roll never pulls the other one down too. STOP (button, Space, Esc, B on the pad, which also reaches the
  bridge straight from the pad reader's thread) disarms and coasts; so does a gamepad that
  disappears while driving, and the bridge's 3 s watchdog runs underneath. B latches the bridge
  from the pad's thread, so a frozen window cannot drive again when it thaws. Leaving the page
  does not disarm: the pad keeps driving while another page is in view, and the Drive pill says
  so on every page. `--mode
  pc|deck` sets the input from the command line; the input, the layout, the limit, *Roll* and
  the way to fly are remembered.

  *Fly: Assisted* (2026-11-04, not yet flown; `docs/assisted-control.md`) hands height and heading
  to `core/`'s loops: nothing to flash, the station sends the firmware's `hold` setpoints. Set the
  height, the full-stick push and the battery's trim, then *Take off* or A: it sets the bench
  parameters, waits for 60 s of stillness, checks the ToF and climbs. The height stick and the
  D-pad ↑/↓ move the height setpoint, the turn stick swings the nose and it stops when let go, the
  surge stick pushes on top of the trim (D-pad ←/→) up to the Surge box (L1/R1 ∓0.5 gf), and *Land*, X, Y or L brings the blimp down
  and stops the motors. Every end but two is a landing: Land, the ToF high or silent, a frozen
  window, a lost pad, a link back after more than 3 s. STOP and the spin and tilt kills coast the
  motors in the air. It starts from the floor only, and Land is greyed out in manual, because a
  hold cannot start in the air.

  *Fly: Autonomous* (2026-11-05, race day, not yet flown; `docs/race-day.md`) flies the course on
  the race sheet: the Course panel takes the sticks' place and draws the sheet
  (`software/race_course.json`: the balloons' floor points and heights, the field from the start,
  the close patch, the loops) to scale, with the boxes to edit it, saved as you type. *Fly the
  course* or A prepares as Take off does (plus a row from the forward camera), climbs to the first
  balloon's height and runs `course_test.py`'s sequence from the station's flight thread: find,
  follow, pulses, touch, move away, turn to the next, each balloon's own height, the landing; a
  capture of the plan's length starts by itself. The sticks do nothing; Land, X, Y, L, STOP and B
  work as in Assisted, the Drive pill reads AUTO, and the panel's line and sketch follow the phase.
  The *Go autonomous* placeholder that waited for the firmware's `MODE_SET` was replaced by this
  mode: what is autonomous is the sequencing, on the ground, as in every flight test so far.
- **Bench** (the third tab under the header): the blimp's capture. Set a length (the box is
  bounded by the blimp's own buffer, 400 s by default, once the page has asked it) and press
  *Start*; the blimp records one 72-byte record per 20 ms of its control loop into PSRAM (IMU,
  magnetometer and barometer, the range, the motor readback, the loop's execution time, which
  sensors were fresh). *Download* fetches it over the link in chunks (the ones that are lost
  are asked for again), saves `captures/capture-<date>.bin` with a `.json` beside it (the
  header, your notes, the summary figures) and shows the traces: pick a group and a time
  window, hover for the values at a sample; *Export CSV…* writes every record in units.
  `python software/blimp_log.py <file>` reads the same files. In `--demo` the mock records
  its toy airframe, so the page can be tried without a blimp.
- **Console** and **Events** share the dock under the three panels, as two tabs. Drag the
  handle on the dock's top edge to set its height (double-click resets it), and the ▾ button
  collapses it to the tab bar and gives the panels the room (until 2026-11-02 it left the room
  empty). It starts at about a sixth of the window, 160 px at 1080p (a quarter until then).
  Height, tab and collapsed state are remembered between runs. The three panels above take
  whatever height is left; on a short screen, collapse the dock or let a panel scroll.
- **Notes behind an i**: what each panel, the dock, a heading or a greyed-out button is for sits
  behind the small circled i beside it (hover, click or tap); the Wi-Fi join's state sits behind
  the one by its button, amber when it is an error. The header's pills keep their width while
  their digits change, and the Link pill shows the longest wait for a packet over the last
  second, once a second (a wait past 250 ms at once).
- **Console**: any firmware command; Enter sends, ↑/↓ recall history, the chips are the usual
  ones. One command runs at a time, on the air and on the blimp.
- **Events**: link up and down, failsafe trips, stale setpoints, camera link changes, and any
  pause of 200 ms or more in the motor stream (something held the program; the blimp coasts at
  500 ms, so these are worth reading after a session). The tab
  shows the crit and warn counts, and a papaya dot while there is something unread.

## Files

| File | What |
|---|---|
| `app.py` | `main()`, the options, the header, the window: panels, dock splitter, keys, settings |
| `station.py` | the back end in the GUI process: bridges, camera, Wi-Fi and console as Qt signals |
| `panels.py` | the Motors, Camera and Sensors panels and the Console/Events dock |
| `control.py` | the Control page: input modes, arming, the stick-to-motor mix, the keys, the pad's buttons |
| `assist.py` | the assisted flight: the sticks as `hold` setpoints over the console, the take-off checks, the guards and the landing, on a thread of its own (`docs/assisted-control.md`) |
| `gamepad.py` | the gamepad reader: XInput on Windows, the kernel's event devices on Linux and the Steam Deck; `python gamepad.py` prints what it sees |
| `bench.py` | the Bench page: the capture panel and the trace viewer |
| `screens.py` | renders every page to PNG offscreen, PC and Steam Deck sets, for a look without hardware |
| `steamdeck.sh` | the Steam Deck launcher: the target of Steam's "Add a Non-Steam Game", runs the station with `--mode deck` from the repo's `.venv`, output in `/tmp/ground_station.log` |
| `widgets.py` | the painted pieces: top view, compass, ToF gauge, plots (the sparklines and the capture's trace plot), camera view, pills, STOP, the stick pads |
| `theme.py` | the palette's tokens, fonts and the Qt style sheet; new UI keeps to these |
| `fonts/` | Titillium Web and IBM Plex Mono with their OFL licences |
| `blimp_bridge.py` | `blimp_link.BlimpLink` and `BlimpConsole`; owns the standing motor command: a change at once, the 20 Hz repeat, the 3 s watchdog on the GUI thread, the Wi-Fi drop and reboot rules, race mode (`docs/link-robustness-review.md`); `DemoBlimp` runs `mock_blimp.py` in-process |
| `tests/` | offscreen tests against the in-process mock: the bridge's rules, the window with its GUI thread blocked, the Control page, the assisted flight; `python tools/verify.py --gui` runs them (about 5 min) |
| `camera.py` | `LinkCamera`, fed by the station with each decoded `CAMERA` packet (rows and the S3's counters; in `--demo` it also paints a frame); `paint_demo_frame` |
| `wifi.py` | joins the blimp's access point: `netsh wlan` on Windows, `nmcli` on Linux; `python wifi.py status` from the command line |

The web version (Tornado, an HTML/CSS/JS page, pywebview) it replaced is in git history up to
commit 57eebe9. Both versions also had `--cam PORT`, a reader for an ESP32-CAM plugged into this
computer over USB serial (pyserial and the target_cam viewer's parser); it was removed on
2026-10-27 because the cameras talk only to the S3, and it is in the same history.
