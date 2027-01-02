# MarlinSimUI Agent Interface

An HTTP/JSON control endpoint that lets a script, CI job, or AI agent drive the
simulator and observe machine state without a human at the window. It is the
canonical reference for the interface; firmware-side usage notes live in
Marlin's `Marlin/src/HAL/NATIVE_SIM/AGENTS.md`.

The three things it provides that the serial port cannot:

- **Ground truth.** Simulated stepper positions, heater physics, endstop pin
  levels, and touch/calibration state, reported next to what Marlin believes.
- **Stimulus beyond G-code.** Touchscreen taps now; pin and component fault
  injection are planned.
- **Time control.** Freeze, run at wall-clock, or fast-forward the simulation.

---

## 1. Quick start

```bash
# In the Marlin repo, with a Simulator config (see "Configuration" below)
pio run -e simulator_macos_debug           # or simulator_linux_debug, etc.
./.pio/build/simulator_macos_debug/debug/MarlinSimulator --agent-port 8100 --no-audio &

curl -s -m 5 http://127.0.0.1:8100/ping
curl -s -m 5 -X POST http://127.0.0.1:8100/gcode -d '{"command":"G28"}'
curl -s -m 5 http://127.0.0.1:8100/idle                    # repeat until "idle":true
curl -s -m 5 -X POST http://127.0.0.1:8100/screenshot -d '{"path":"/tmp/lcd.png"}'
```

Command-line options:

| Option | Meaning |
| --- | --- |
| `--agent-port <n>` | Enable the agent interface on `127.0.0.1:<n>` (or `MARLIN_SIM_AGENT_PORT`). Off by default. |
| `--serial-port <n>` | TCP port for the raw G-code socket (default 8099, or `MARLIN_SIM_SERIAL_PORT`). |
| `--no-audio` | Disable buzzer/audio emulation (useful for unattended runs). |
| `--bit-level-spi` | Toggle the ST7920 display's clock and data pins for every bit, as on real hardware (or `MARLIN_SIM_BIT_LEVEL_SPI=1`, or the display panel's "Bit-level SPI" checkbox). By default the display takes whole bytes from Marlin, which is several times faster, and its pins don't show the transfer in the Pin List or signal log. Needs a Marlin whose simulator HAL uses `soft_spi_bytes.h`; an older Marlin always toggles the pins. |
| `--machine <type>` | Viewport printer model: `bedslinger`, `cube`, `delta`, `rotarydelta`, `scara`, `tpara`, `belt`, `toolchanger`, `plotter`, `polargraph` or `polar`. Default follows the build's kinematics. DELTA builds accept only `delta`, ROTARY_DELTA builds only `rotarydelta`, SCARA builds only `scara`, AXEL_TPARA builds only `tpara`, BELTPRINTER builds only `belt`, MAGNETIC_SWITCHING_TOOLHEAD builds only `toolchanger`, POLARGRAPH builds only `polargraph`, POLAR builds only `polar`, builds with a pen only `plotter`; other builds accept `bedslinger` and `cube`. |
| `--bed-mount <rods\|pillar>` | Toolchanger bed support: Z rods, or one central pillar and threaded rod. Default: pillar for rear docks, rods for front docks. Ignored by other models. |
| `--belt-angle <deg>` | Belt printer gantry tilt from the belt, 1 to 89 degrees (default 45). Ignored by other models. |
| `--help` | Usage. |

The simulator does not exit on its own. Stop it with `POST /kernel/control
{"quit":true}` or by killing the process. The working directory holds
`eeprom.dat` and `imgui.ini`, so launch from a directory whose state you intend
to use.

### Watchdog

When Marlin enables its watchdog (`USE_WATCHDOG`) the simulator watches Marlin's clock like a board would:
if `hal.watchdog_refresh()` is not called for 4 s (8 s with `WATCHDOG_DURATION_8S`) it prints
`WATCHDOG RESET: no watchdog_refresh() for N ms` and stops Marlin the way a reboot does. The agent may
not answer after that, so read the process output. `GET /kernel` reports the longest gap so far in
`watchdog.max_gap_ms`, which shows how close a code path comes to the limit. Set
`MARLIN_SIM_WATCHDOG=0` to turn the emulation off.

### Configuration

- `POST /gcode` writes into serial stream 3, which Marlin only reads if a serial
  port maps to it. Enable `SERIAL_PORT_2 3` (commented out in the Simulator
  example config). Without it commands are accepted and silently ignored.
- `M111 S3` makes Marlin echo each command back on the port it arrived on, so
  agent-issued G-code is visible in the Serial Monitor(3) panel.
- Display screenshots and touch need the corresponding display enabled in the
  config (e.g. `TFT_COLOR_UI` for the ST7796 + XPT2046 pair).

---

## 2. Endpoints

All bodies are flat JSON objects. Every response is JSON; errors are
`{"error": "...", "status": N}` with the matching 4xx/5xx HTTP status.
Simulation-thread requests time out with 503 after 5 s of wall-clock time.

| Route | Thread | Purpose |
| --- | --- | --- |
| `GET /ping` | sim | Liveness. Proves the simulation thread is servicing requests. |
| `GET /kernel` | sim | Ticks, sim time, realtime scale, ISR timing error, timers, and `watchdog` (`enabled`, `resets`, `max_gap_ms`, `reset_gap_ms`). |
| `POST /kernel/control` | direct | `{"realtime_scale":N}` (0 freezes, 1 = wall clock, max 1000), `{"break":true}`, `{"quit":true}`. |
| `GET /components` | sim | Registry names usable with `/state/<name>`. |
| `GET /state` | sim | Kernel plus every component, one snapshot. |
| `GET /state/<name>` | sim | One component. Percent-encode names (`Endstop(X%20Min)`). |
| `GET /serial` | direct | Captured serial output (see 2.2). |
| `POST /serial` | direct | `{"clear":true}` / `{"max_lines":N}`. |
| `POST /gcode` | sim | `{"command":"G1 X10"}`. One line. Never blocks. |
| `GET /idle` | sim | `{"idle":bool, "rx_pending", "commands_queued", "blocks_queued", "planner_busy", "moves_queued"}`. |
| `GET /pins` | sim | Every pin Marlin names (the table M43 prints) with `dir` (`in`/`out`, as the firmware set it) and `value`. Filters: `?name=<substring>`, `?pin=<n>`, `?dir=in\|out` (see 2.8). |
| `POST /pins` | sim | `{"name":"E2_DIR_PIN"\|"pin":N, "value":0\|1}`. Drives an input pin, like the Pin List checkbox. Refuses outputs (409) (see 2.8). |
| `GET /displays` | sim | Components that can be captured. |
| `POST /screenshot` | sim | `{"path":"/abs/file.png"[, "display":"<name>"]}`. Writes a PNG. |
| `POST /touch` | sim | `{"x":0..1, "y":0..1[, "hold_ms":N]}`. Taps or holds the touchscreen. |
| `POST /touch/rects` | sim | `{"show":bool}` or `{}` to toggle. Overlays Marlin's touch control rects on the TFT. |
| `POST /encoder` | sim | `{"steps":N[, "interval_ms":M]}`. Turns the LCD panel's encoder (see 2.9). |
| `POST /button` | sim | `{"button":"enc"\|"back"\|"kill"[, "hold_ms":N]}`. Presses an LCD panel button (see 2.9). |
| `GET /encoder` | sim | What the agent is doing to the panel's encoder and buttons (see 2.9). |
| `POST /capture/<panel>` | varies | Capture a visual panel to PNG by short name, case-insensitive (see 2.7). |
| `GET /view` | direct | Current Viewport camera and printer model (see 2.6). |
| `POST /view` | direct | Set the Viewport camera and/or printer model. Applied on the next UI frame. |

**Thread** is the route's affinity. `sim` routes are queued and executed on the
simulation thread (safe to read Marlin and component state); if the simulation
does not service them within the budget the server answers 503. `direct` routes
run on the server thread and touch only atomics or their own mutex, so they keep
working while the simulation is frozen or wedged. That is how you unfreeze a
simulation that was set to `realtime_scale: 0`.

### 2.1 Waiting for work: the poll contract

`POST /gcode` returns immediately with `serial_from`, the serial-log sequence
number before the command was submitted. To wait for completion, poll
`GET /idle` until `idle` is true, then read `GET /serial?since=<serial_from>`.

Handlers never block by design. They run inside the simulation loop, which
cannot re-enter itself, so a handler that waited for the G-code queue to drain
would deadlock the simulation and, through the single accept loop, every route.

`rx_pending` is part of `idle` because right after `POST /gcode` the bytes are
still in the receive buffer while the queue and planner are empty.

### 2.2 Reading serial output

`GET /serial?since=<seq>&limit=<n>&stream=<0-3>` returns whole lines, each with
`seq`, `stream`, `sim_seconds`, `text`. Resume from the returned `next_seq`
(one past the last line returned) — not from `head_seq`, or a filtered or
limit-capped page silently skips lines. `oldest_seq` and `dropped` reveal
eviction from the bounded ring (default 10,000 lines). Clearing does not reset
sequence numbers.

### 2.3 Screenshots

`POST /screenshot` reads the device's own pixel buffer, not the GL texture, so
it works whether or not the panel is visible. RGB565 panels are expanded with
bit replication so full-scale white is 255. Always look at the image: a
well-formed PNG of the wrong screen passes every structural check.

### 2.4 Touch

`POST /touch` presses the first touch device at panel ratios `x`,`y`
(0,0 = top-left) and releases it after `hold_ms` of simulated time. The device
keeps the press until Marlin has polled it enough times to act on it (the TFT
touch code needs two consecutive polls), so a 0 ms tap is a reliable single
click. Hold longer than Marlin's repeat pre-delay to trigger key-repeat on
+/- controls, and longer than `TOUCH_SCREEN_HOLD_TO_CALIBRATE_MS` (2500 ms by
default) on an empty area of the status screen to open touch calibration.

To address a control, convert from the panel's pixel layout:
`x = px / TFT_WIDTH`, `y = py / TFT_HEIGHT`. Screenshot first to find it.

`GET /state/Touch` reports the raw coordinates, poll count, and the calibration
Marlin is currently applying (`cal_x`, `cal_y`, `offset_x`, `offset_y`,
`orientation`). A calibration of all zeros means every touch maps to (0,0) and
normal controls cannot fire.

`POST /touch/rects` shows (`{"show": true}`), hides (`{"show": false}`) or
toggles (`{}`) an overlay of Marlin's touch control rectangles on the SPI TFT:
a 2px white outline with a 10% white interior. The response gives the current
`count`. Marlin's simulator build sends the rectangles to the panel with the
custom command `0xF5` as the last stage of drawing each screen, so the overlay
always matches the controls Marlin will hit-test. It is composited over the
panel image (window and screenshots) without changing the panel's memory, so
it can be toggled at any time. The display's "Touch Rects" checkbox and
`POST /component/ST7796Device Display {"touch_rects": true}` do the same.
Use it to check that touch zones line up with what is drawn.

### 2.5 Component state

Components opt in by overriding `Component::serialize()`. Implemented:

| Component | Fields |
| --- | --- |
| Kinematic systems | Commanded position; per-effector position and stepper-derived position, in Marlin's native coordinates. On SCARA the shoulder is fixed in the viewport (centered behind the bed) and `SCARA_OFFSET` only sets how Marlin's coordinates map onto it, so `probe_tip` and the effectors are reported in Marlin's frame, and `joints` gives the ground-truth shoulder (`theta`, degrees from +X) and elbow (`psi`, degrees from the upper arm) angles, and a config whose offsets don't match the hardware puts the reach rings, limits and mesh off the plate instead of moving the arm. On TPARA `joints` gives the ground-truth base, shoulder and elbow-link angles (`theta`, `phi`, `psi`, degrees, as Marlin's `scara.cpp` names them). On a Rotary Delta `arms` gives the ground-truth angle of each arm (`a`, `b`, `c`, degrees above horizontal). |
| `Heater` | Temperature, ambient, energy, sensor mode (`Normal`/`ForceMin`/`ForceMax`/`ForcePause`/`Fixed`), PWM duty/period, volts, resistance, pins; the thermal model in MPC units (`heater_power`, `heat_capacity`, `ambient_xfer`, `fan_xfer`, `fan_heater_loss`, `filament_heat_capacity_permm`, `sensor_responsiveness`), `sensor_reading`, `fan_pin`, `fan_fraction` and the live power terms `power_heater`/`power_ambient`/`power_fan`/`power_filament` (W), fan-coupled sensor error (`fan_sensor_offset`, `fan_sensor_ripple`, `fan_sensor_ripple_period`, `fan_sensor_noise`, last `sensor_error`). Settable: all model and sensor-error terms, `sensor_mode`, `sensor_temperature`, `element_ok`, `temperature`, `ambient_temperature`. With Marlin's `BED_ZONES`, zone 0 is the `Bed Heater` and each further zone is a `Bed Zone <n> Heater`. |
| `BDPressure` | Marlin's `BD_PRESSURE` strain gauge ("BD Pressure"): `connected`, `mode` (`endstop`/`pa`), `threshold`, `tare`, `reading`, `baseline`, `triggered`, `nozzle_height`, `measure` (the last PA result), counts of `tares`, `pa_results` and `i2c_transfers`. Settable: `connected` (false unplugs it, true is a power-on), `drift` (counts added to the reading), `gain` (counts per mm the nozzle is pressed into the bed), `pa_ideal` (the K at which the PA result is flat). |
| `Extruder Colors` | `colors` (`#rrggbb` per extruder, or per mixing stepper), `mixing`; on a `MIXING_EXTRUDER` also `mixed_color`, `mix` (proportions of the last 0.2 mm of extrusion, adding up to 1) and `total_mm` (filament pushed forward by each E stepper). These come from the E steppers' step counts, not from Marlin's mix, so a mix that Marlin plans wrongly or steps wrongly shows here. Settable: `{"slot": N, "color": "#rrggbb"}`. Present only when there is no filament changer (the `Filament Changer` component has the same `slot`/`color` setter). |
| `EndStop` | Effective trigger, geometric trigger, manual override, pin level, pin. |
| `FilamentRunoutSensor` | `filament_present`, `motion_sensor`, `mm_per_toggle`, `filament_mm` (extruder E position), pin, pin level. Settable: `filament_present`, `motion_sensor`, `mm_per_toggle`. As a motion sensor the pin toggles every `mm_per_toggle` of filament moved and holds its level when the filament stops; `filament_present: false` stops it (runout or jam). Defaults to a motion sensor when Marlin has `FILAMENT_MOTION_SENSOR`. |
| `Accelerometer` | A simulated USB accelerometer (`--accel-port`): `port` (0 = off), `connected`, `sample_rate`, `samples_sent`, `samples_dropped`, `noise_mg`, and `x_hz`, `x_damping` (also y, z), the resonance of each axis. Settable: `x_hz` (0 = rigid), `x_damping` (also y, z), `noise_mg`, `sample_rate` (3200 or 1600). |
| `Touch` (XPT2046) | Raw x/y, dirty, held, polls, injected touches, calibration. |
| `ST7796Device Display` | Width, height, `touch_rects` (overlay shown), `touch_rect_count`. Settable: `touch_rects`. |
| `ST7565Device Display` | `display_on`, `inverted`, `all_pixels_on`, `page`, `column`, `start_line`, `command_bytes`, `data_bytes` (ST7565/ST7567/UC1701/LM6059 128x64 panels), and `backlight` `[r, g, b]` (0-255) on panels with an RGB backlight. |
| `NeoPixelDevice` | `pin`, `led_count`, and `leds`: the last frame Marlin sent, as `[[r, g, b], ...]` (0-255), LED 0 first. |
| `Laser` / `Spindle` / `Fan Laser` (Cutter) | The cutter as seen on its pins (`LASER_FEATURE`, `SPINDLE_FEATURE`, or `LASER_SYNCHRONOUS_M106_M107` for a laser on a fan header): `output` (0-1), `power` (in the configured range), `power_unit` (`CUTTER_POWER_UNIT`), `duty`, `enabled`, `enable_pin_driven`, `reverse`, `pins`, `aux` (air assist, air evacuation, coolant mist/flood on/off), `position` (where the tool works), `speed_mm_s`. Ground truth: `segments` (power, start/end, length, times), `dwells` (laser firing in one place longer than `dwell_threshold_ms`), numbered `events`, `on_ms`, `on_still_ms`, `cut_mm`, `energy`. Laser: `laser_watts`, `kerf_mm`, `joules_per_mm3`, `line_j_mm` (energy per mm of path, which sets the burn depth), `offset` (laser point from the nozzle; Marlin has no laser offset), `laser_fan` (fan laser). Spindle: `rpm` (with a run-up at `spin_rate_rpm_s`), `target_rpm`, `below_speed_mm` (cut before reaching speed), `tool_diameter_mm`, `tool_length_mm`. Work: `sheet`, `sheet_thickness_mm`. Settable: `reset`, `sheet`, `sheet_thickness_mm`, `dwell_threshold_ms`, `laser_watts`, `kerf_mm`, `joules_per_mm3`, `offset_x/y/z`, `laser_fan`, `spin_rate_rpm_s`, `tool_diameter_mm` (0.5-10), `tool_length_mm`. |
| `Pen` | A plotter's pen: `lift` (`servo`, `solenoid` or `z`), `down`, `height_mm`, `moving`, `pen` (the one in use), `pen_from_tool` (it follows Marlin's active tool), `pens` (color, `width_mm`, `drawn_mm` of each), `paper` and its size and center. Servo: `angle`, `target_angle`, `up_angle`, `down_angle`, `servo_deg_s`. Solenoid: `energized`, `solenoid_lowers`. Z: `touch_z`. Ground truth: `landings`, `drawn_mm`, `stroke_count`, and the last 200 `strokes` (pen, width, length, start/end, min/max, times), in Marlin's native XY from the stepper positions. Settable: `clear` (a new sheet), `svg` (a path to save the whole drawing to), `pen` (swap the pen, on a machine with one tool), `color` and `width_mm` (of the pen in use, or of `slot`), `up_angle`, `down_angle`, `servo_deg_s`, `lift_mm`, `solenoid_lowers`, `touch_z`, `paper`, `paper_width`, `paper_height`, `paper_x`, `paper_y`. |
| `Polargraph Kinematic System` | As the other kinematic systems, plus `belts`: `left` and `right` (belt from each motor to the pen, mm), `home_left` and `home_right` (where the limit switches trip), `span` (between the motors), `slack_left` and `slack_right`. Settable: `span`, `home_left`, `home_right` (the machine as built, whatever Marlin's `M665` says), and `left` / `right` (slip a belt to this length without the stepper knowing). |
| `Polar Kinematic System` | As the other kinematic systems, with the position on the table (Marlin's XY), plus `joints`: `radius` (mm) and `theta` (table angle, degrees). |

Others report `{}`. Prefer reporting simulated ground truth over Marlin's
belief — the difference between the two is usually the bug.

### 2.6 Viewport camera and printer model

`GET /view` returns `{"ok", "mode": "turntable"|"fly", "machine", "yaw",
"pitch", "distance", "x", "y", "z", "follow", "markings", "volume"}`. `x`,`y`,`z` is the camera
target.

On the Toolchanger model it also returns `"colliding"` and `"collisions"` (a held tool overlapping a parked one now, and how many times it began to), `"docks"` (`"rear"` or `"front"`, from `SWITCHING_TOOLHEAD_Y_POS`), `"bed_mount"`
(`"pillar"` or `"rods"`) and `"tool_held"`: the tool on the carriage, or -1 while the carriage is empty
between dropping one tool and grabbing the next. It is decided from the carriage position on the simulation thread
(grab on mating with a dock at `SWITCHING_TOOLHEAD_X_POS[t]` / `SWITCHING_TOOLHEAD_Y_POS`, left behind on backing off by
`SWITCHING_TOOLHEAD_Y_RELEASE`), so a script can assert the order of a tool change: `T1` from T0 reads 0, -1, 1.

`POST /view` switches to the Turntable camera and applies any of these keys
(all optional):

| Key | Meaning |
| --- | --- |
| `preset` | `front`, `right`, `back`, `left` (15° pitch), `top` or `iso` change the angle and keep the distance and target. `home` resets the whole view. |
| `yaw`, `pitch` | Degrees. |
| `distance` | mm from the target, > 0. |
| `x`, `y`, `z` | Camera target in Marlin coordinates (mm). All three or none. |
| `follow` | `true` keeps the nozzle at the view center. |
| `machine` | `bedslinger`, `cube`, `delta`, `rotarydelta`, `scara`, `tpara`, `belt`, `toolchanger`, `plotter`, `polargraph` or `polar`; same availability rule as `--machine`. |
| `markings` | `true`/`false` shows or hides the bed markings (origin, safe homing point, probeable area, tool reach, mesh grid), like Printer > Bed Markings. |
| `volume` | `true`/`false` shows or hides the translucent printable volume of the active tool, like Printer > Printable Volume. DELTA builds only; always `false` otherwise. |

The request is queued and applied on the next UI frame (the agent thread never
touches the camera), so it works while the simulation is frozen; poll
`GET /view` to confirm. Errors: 400 for bad JSON, a partial target,
`distance <= 0`, or an unknown/unavailable machine.

The Viewport is captured with `POST /capture/viewport` (2.7).

### 2.7 Panel capture by name

`POST /capture/<panel>` with `{"path":"/abs/file.png"}` writes a PNG of a panel
that renders visuals. The panel name is case-insensitive.

| Panel | Aliases | Captures | Thread |
| --- | --- | --- | --- |
| `lcd` | | Same as `POST /screenshot`, including the optional `"display"` key. Only in builds with a simulated display | sim |
| `viewport` | `vp` | The 3D Viewport at its current panel size, as last rendered | UI (the handler waits up to 3 s for the next frame; works while the simulation is frozen) |

The response matches `/screenshot`:
`{"ok", "path", "display", "width", "height", "bytes"}`.

Errors:
- 404 for any other panel name. Captures are added case by case, and only for
  panels that render visuals.
- 503 if no frame was rendered in time, or the Viewport has no image yet.
- 409 if a newer Viewport capture replaced this one.

Set up the shot first with `POST /view`. It's applied on the next frame, so it
lands before, or in the same frame as, the capture.

### 2.8 Pins and M43

`GET /pins` lists the same named pins as the Pin List window and `M43`. Direction is
what the firmware configured (`pinMode` / `SET_OUTPUT`), so `M43` and `/pins` agree.
`POST /pins` sets an INPUT pin's level; an output belongs to the firmware, so setting
one returns 409. Unknown `name` gives 404.

Some inputs are owned by a simulated device, which overwrites what you write: the
display component drives the encoder, Back, and Kill pins from its buttons. Those are
also in the protected set below, so use a free input (e.g. `E2_DIR_PIN` on a
single-extruder build) to drive `M43`.

Protected pins (`M43` skips them unless given `I`) are Marlin's own sensitive pins
(steppers, heaters, fans, temperature sensors) plus the pins the simulator hardware owns,
listed in `Marlin/src/HAL/NATIVE_SIM/inc/Conditionals_post.h` (`HAL_SENSITIVE_PINS`):
encoder and buttons (incl. Back), SD detect, the LCD and SD buses, and `KILL_PIN`.

`M43 W` runs until `M108`, a click, or a reset. Enable `EMERGENCY_PARSER` so `M108`
sent over a serial stream can end it; host bytes are fed to the parser by
`HalSerial::rx_write()`.

Regression test: `scripts/m43_test.py <agent-port>` in the `marlin-simui-contributor`
skill (needs `PINS_DEBUGGING`, `EMERGENCY_PARSER`, `SERIAL_PORT_2 3`).

### 2.9 Encoder and buttons

The LCD panels with an encoder (HD44780, ST7920, ST7565 and the ST7796 TFT)
take input from the agent as well as from the keyboard and mouse:

- `POST /encoder {"steps": N}` turns the knob N steps. Positive is clockwise:
  with Marlin's default encoder direction, down a menu or up a value. A step is
  `ENCODER_PULSES_PER_STEP` encoder states, and the panel moves one state every
  `interval_ms` of simulated time (default 15). That is slow enough that
  `ENCODER_RATE_MULTIPLIER` stays at 1x, so N steps change a value by N. A short
  interval such as 2 turns fast enough to trigger the multiplier.
- `POST /button {"button": "enc"}` presses the encoder button, and `"back"` or
  `"kill"` the other buttons. The press lasts `hold_ms` of simulated time
  (default 100) and until Marlin has read it. Marlin ignores the buttons for
  500 ms after a click, so a press held longer than that clicks again. Kill
  only acts once it has been held for Marlin's `KILL_DELAY` loops: 100 ms is
  ignored, 2000 ms halts the printer.
- `GET /encoder` reports the `device`, `pulses_per_step`, `rotating`,
  `remaining_ms`, and whether `enc`, `back` or `kill` is still held. Poll it
  until the last request has finished. A new rotation or press of the same
  button while the last one is running gets 409.

Marlin ignores input until its boot screen is gone, so wait for the status
screen. It also remembers the highlighted row when you go back into a menu, so
take a screenshot before counting steps.

```sh
curl -s -X POST http://127.0.0.1:8100/button  -d '{"button":"enc"}'   # open the menu
curl -s -X POST http://127.0.0.1:8100/encoder -d '{"steps":2}'        # two rows down
curl -s http://127.0.0.1:8100/encoder                                 # until "rotating": false
curl -s -X POST http://127.0.0.1:8100/button  -d '{"button":"enc"}'   # select
```

The panels drive the kill pin themselves, so the separate "Kill Button"
component is only added when there is no panel.

---

## 3. Using it for debugging

Typical loop for a firmware or UI change:

1. Build the simulator env and launch with `--agent-port`.
2. Put the machine in the state under test with `POST /gcode`, `POST /touch`,
   and `realtime_scale` to skip long heat-ups or moves.
3. Observe with `GET /state/<component>`, `GET /serial`, and `POST /screenshot`.
4. Compare ground truth with Marlin's reports (`M114`, `M105`, `M119`).
5. Rebuild and repeat with the same script so before and after are comparable.

Guidelines:

- **Script it.** A short Python or shell script that replays the scenario is
  the regression test for the fix. Keep it with the change.
- **Check what is actually loaded.** Delete or back up `eeprom.dat` to separate
  "stored settings" bugs from code bugs, and confirm settings after boot rather
  than trusting a decode of the file: init code can overwrite loaded values.
- **Verify the code path is linked.** Display and touch devices only link when
  the config selects them. `nm MarlinSimulator | grep <Device>` before trusting
  a green build.
- **Use wall-clock timeouts.** Simulation seconds scale with `realtime_scale`.
- **Leave a human's session alone.** A running simulator may be someone's
  interactive test. Launch your own instance on another port.

---

## 4. Extending the interface

- **New read-out:** override `serialize(agent::JsonWriter&)` on the component.
  Called on the simulation thread; keep it allocation-light and never block.
- **New display capture:** override `capture(rgb, width, height)` returning
  RGB888, row-major, top row first.
- **New input device:** override `inject_touch()` (or add a sibling virtual for
  other input kinds) on the component, and route it in `agent_interface.cpp`.
  A panel with an encoder returns its `AgentEncoderInput` from `agent_encoder()`
  and combines it with its own state when Marlin reads a pin.
- **New route:** `server.route("METHOD /path", handler[, Affinity, timeout_ms])`
  in `register_routes()`. Use `Affinity::Direct` only for handlers that touch
  nothing but atomics or their own lock.

The server binds 127.0.0.1 only. Keep it that way: it executes G-code and will
eventually override pins.

---

## 5. Design notes and roadmap

**Why HTTP/JSON.** It works with `curl` and every language without a client
library, matches request/response agent work, is stateless, and reuses the
socket code already in the simulator. A hand-rolled JSON writer/parser avoids
adding a vendored dependency to an already slow native build. Newline-delimited
JSON over a raw socket would suit server-pushed events better but loses `curl`;
embedded scripting and log scraping were rejected as too heavy and too brittle
respectively.

**Threading contract.** The server thread parses HTTP and never touches Marlin
or component state. Simulation-affinity requests are queued with a promise and
drained by `Kernel::execute_loop()` at the same point as the TCP serial buffer,
at most `max_requests_per_service` per pass so a chatty client cannot starve the
stepper ISR. `execute_loop()` is re-entrant (`yield()`/`delayCycles()` call it
from inside ISRs), which is another reason handlers must not block.

**Planned, roughly in order:**

1. Fault injection: `POST /pin` (override a pin level) and
   `POST /component/<name>` (heater sensor fault, endstop force, runout).
2. `GET /events?since=<seq>` long-poll for endstop hits, target temperature
   reached, `kill()`/thermal runaway, print finished, status messages — so an
   agent can tell "still working" from "firmware halted" without polling state.
3. `--headless`: run the simulation thread and agent server without a window or
   GL context, for CI. Serial capture is currently gated on the Serial Monitor UI
   elements existing and must be decoupled first.

Informed by prior art (Zephyr emul, MK404, Wokwi, QEMU qtest, Renode):

4. Per-device transport vs backend split: each device implements its bus face
   (SPI/I2C/UART) plus a backend face exposed as `GET/POST /component/<name>/...`.
5. Self-describing actions: `GET /actions` lists each component's named actions
   and faults with typed arguments.
6. Deterministic stepping: `POST /kernel/step {"ns":N}` or `{"until":"next_deadline"}`.
7. Touch press/move/release, optionally in raw controller coordinates so
   Marlin's calibration and rotation paths are exercised.
8. `POST /wait` on a serial line, component value threshold, or LCD text, with a
   sim-time timeout.
9. Named snapshots (EEPROM, SD, component state, sim time) and scenario files
    run by a CLI with CI exit codes.
