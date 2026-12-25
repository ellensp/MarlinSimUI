# Marlin Simulator

**This is the `cutting-edge` branch, used for new development.** It adds features on
top of `master` that are still being refined, so expect changes and the occasional
rough edge. For a stable simulator use `master`.

MarlinSimUI runs Marlin firmware as a native desktop application, with simulated
steppers, heaters, endstops, displays and SD card, plus a 3D view of the printer.

## Building Marlin with the Simulator

### The easy way: Auto Build Marlin

1. Install [Visual Studio Code](https://code.visualstudio.com/) and the
   [Auto Build Marlin](https://marketplace.visualstudio.com/items?itemName=MarlinFirmware.auto-build)
   extension (it installs PlatformIO for you).
2. Get Marlin (`bugfix-2.1.x`) from [GitHub](https://github.com/MarlinFirmware/Marlin)
   and open the Marlin folder in VS Code.
3. Open Auto Build Marlin and click **Download** to open the Configuration
   Downloader. It backs up your current configuration first.
4. Select the **Simulator** example (type "Simulator" to search). Its
   `MOTHERBOARD` is `BOARD_SIMULATED`.
5. Click **Build** on the `simulator_…` environment for your OS, then **Run**.

### From the command line

Install the system libraries (SDL2, SDL2_net, OpenGL, GLM) listed at the top of
Marlin's `ini/native.ini`. For example:

```bash
sudo apt-get install build-essential libsdl2-dev libsdl2-net-dev libglm-dev   # Debian/Ubuntu
brew install gcc@14 glm mesa sdl2 sdl2_net                                     # macOS (Homebrew)
```

Copy the Simulator example from
[Configurations](https://github.com/MarlinFirmware/Configurations/tree/bugfix-2.1.x/config/examples/Simulator)
into `Marlin/`, then:

```bash
pio run -e simulator_linux_debug      # or simulator_macos_debug, simulator_windows
./.pio/build/simulator_linux_debug/debug/MarlinSimulator
```

Marlin's `ini/native.ini` fetches this branch
(`MarlinSimUI/archive/cutting-edge.zip`). To build against a local checkout,
point that `lib_deps` line at it:

```ini
MarlinSimUI=symlink:///path/to/MarlinSimUI
```

The simulator saves `eeprom.dat` and `imgui.ini` (window layout) in the directory
it starts from.

## What's new on cutting-edge

### Agent interface (HTTP/JSON)

A local HTTP endpoint lets a script, CI job or AI agent drive the simulator and
read its state. It reports the simulated hardware alongside what Marlin believes,
takes G-code, touches and camera moves, captures screenshots, and can freeze or
speed up simulated time.

```bash
MarlinSimulator --agent-port 8100 --no-audio &

curl -s http://127.0.0.1:8100/ping
curl -s -X POST http://127.0.0.1:8100/gcode -d '{"command":"G28"}'
curl -s http://127.0.0.1:8100/idle                        # repeat until "idle":true
curl -s http://127.0.0.1:8100/state/Bed%20Heater
curl -s -X POST http://127.0.0.1:8100/screenshot -d '{"path":"/tmp/lcd.png"}'
curl -s -X POST http://127.0.0.1:8100/capture/viewport -d '{"path":"/tmp/view.png"}'
curl -s -X POST http://127.0.0.1:8100/kernel/control -d '{"realtime_scale":10}'
```

- `POST /gcode` sends to serial stream 3, which Marlin only reads with
  `#define SERIAL_PORT_2 3` enabled in `Configuration.h` (commented out in the
  Simulator example). Without it, commands are accepted and ignored.
- The interface listens on 127.0.0.1 only, and is off unless `--agent-port` is
  given (or `MARLIN_SIM_AGENT_PORT` is set).
- Full reference: [docs/agent-interface.md](docs/agent-interface.md).

Command-line options:

| Option | Meaning |
| --- | --- |
| `--agent-port <n>` | Enable the agent interface on `127.0.0.1:<n>` (or `MARLIN_SIM_AGENT_PORT`). |
| `--serial-port <n>` | TCP port for the raw G-code socket (default 8099, or `MARLIN_SIM_SERIAL_PORT`). |
| `--no-audio` | Disable buzzer emulation. |
| `--bit-level-spi` | Toggle the ST7920 display's clock and data pins for every bit, as on real hardware (or `MARLIN_SIM_BIT_LEVEL_SPI=1`, or the display panel's "Bit-level SPI" checkbox). By default the display takes whole bytes from Marlin, which is several times faster, and its pins don't show the transfer in the Pin List or signal log. Needs a Marlin whose simulator HAL uses `soft_spi_bytes.h`; an older Marlin always toggles the pins. |
| `--machine <type>` | Viewport printer model: `bedslinger`, `cube`, `delta`, `rotarydelta`, `scara`, `tpara`, `belt`, `toolchanger`, `plotter`, `polargraph` or `polar`. |
| `--belt-angle <deg>` | Belt printer gantry tilt from the belt, 1 to 89 degrees (default 45). |

### 3D printer models in the Viewport

The Viewport draws a whole printer that moves with the simulation, sized from
your configuration (bed size, Z height, delta geometry).

- **Bedslinger** (i3 style), **Cube** (head on top, bed moves in Z), **Delta**, **Rotary Delta** (three arms turning under a top plate), **SCARA** (one arm over a Z bed), **TPARA** (`AXEL_TPARA`: a parallelogram robot arm beside a fixed bed)
  **Belt Printer** (`BELTPRINTER`: a cube frame without bottom or back, tilted over two rollers and a belt)
  and **Toolchanger** (`SWITCHING_TOOLHEAD`, `MAGNETIC_SWITCHING_TOOLHEAD` or `ELECTROMAGNETIC_SWITCHING_TOOLHEAD`: a shallow Cube whose bed rides a single central pillar and threaded rod, with tools parked in rear docks).
  DELTA builds show the Delta, ROTARY_DELTA builds the Rotary Delta, SCARA builds the SCARA, AXEL_TPARA builds the TPARA, BELTPRINTER builds the Belt Printer, switching-toolhead builds the Toolchanger; other builds offer the Bedslinger and the Cube.
- **Plotters** draw with a pen, and the ink stays on the paper in the color and line width of the pen that drew it:
  - **Plotter**: an XY gantry (Cartesian or Core) over a table.
  - **Hanging Plotter** (`POLARGRAPH`, like the Makelangelo): the pen hangs on two belts from motors at the top corners
    of a wall board, with a D battery on the end of each belt as its counterweight.
  - **Polar** (`POLAR`): a turning table under a tool on a rail, with a pen or with hotends.
- **The pen** is lifted by the first free servo (`M280 P0 S90` up, `S50` down), a solenoid on `SOL0_PIN` (`M380 S0` / `M381 S0`,
  with `MANUAL_SOLENOID_CONTROL`) or the Z axis. A build has a pen when it has `POLARGRAPH`, `PEN_UP_DOWN_MENU`, or no
  extruder, laser or spindle; `#define SIM_PLOTTER` gives one to any other. A servo takes time to swing, as a real one does.
  With `EXTRUDERS` over 1, `T0`, `T1`... choose the pen. Otherwise swap pens in the **Pen** panel, where the colors, line widths, paper
  and lift are also set, and the drawing can be saved as an SVG.
- **Hanging plotter calibration:** the **Polargraph Kinematic System** panel changes the machine as built: the motor spacing, and
  the belt let out when each limit switch trips. Marlin's own idea of it is `M665`. Where they differ, the drawing is distorted as
  it would be on the wall. The belt sliders slip a belt without the stepper knowing.
- Ready-made configurations and a test are in [test/plotters](test/plotters/README.md).
- **Toolchanger:** the docks sit at `SWITCHING_TOOLHEAD_X_POS[]` and `SWITCHING_TOOLHEAD_Y_POS`. Docks in the front half of the bed
  (`Y_POS` below the bed's Y center) are at the front, otherwise at the rear. Rear docks hold hotend-only tools and carry the bed on a
  central pillar (E3D Toolchanger style); front docks hold whole toolheads with motor and fan (Prusa XL style) and carry the bed on Z
  rods. `--bed-mount rods|pillar` overrides the bed support. Marlin infers the dock side the same way (`SWITCHING_TOOLHEAD_DOCK_DIR`), and all three variants work with either side.
  Each tool is a tinted heater block and nozzle with a coupling block (or, at the front, a whole toolhead). It rides the carriage while it is the tool grabbed, and sits in its dock otherwise. The model follows the carriage position,
  so it shows whatever the firmware's tool change actually does.
- **Belt printer:** Marlin Y moves the nozzle up the tilted gantry (Y=0 is the tip on the belt) and Z feeds the belt
  toward the open front. The simulator draws the physical result of the G-code it receives, so G-code sliced for
  a belt printer (for example by OrcaSlicer's belt mode) prints upright. The print rides the belt away from the nozzle.
  X is mirrored, as in the slicer's belt profiles. The tilt is `--belt-angle`.
  Choose one in the **Printer** menu, with `--machine`, or with `POST /view`.
- **Multiple hotends:** one hotend per `HOTENDS`, placed at its tool offset. The
  model follows `M218`, `M501` and anything else that changes the offsets.
- **Extruder colors:** every extruder has a color you pick in its **Extruder Colors**
  panel (or set with the agent interface), and the extrusion is drawn in it. A
  `MIXING_EXTRUDER` is simulated as one nozzle fed by `MIXING_STEPPERS` steppers,
  and its extrusion takes the blend of the filament each stepper actually
  delivered, so a wrong mix (including one made by Fixed-Time Motion) shows in the
  viewport and in the delivered proportions.
- **Temperature colors:** hotends go from light blue (cold) to pink (at target),
  and the bed from dark blue to dark red. The active hotend glows.
- **Bed markings:** the 0,0 origin (white circle with a cross), the
  `Z_SAFE_HOMING` point (yellow circle with an X), the probeable area (white
  dashed outline, following `M851`), the active tool's reach (light orange
  dashed outline of the software endstops, following the tool and `M218`;
  darker orange when `M211` turns them off) and the leveling mesh grid (light blue).
  Toggle with **Printer > Bed Markings**. On a Delta the reach also includes
  the physical limit of the arms: a solid light orange rounded triangle with its
  corners toward the towers.
  On a SCARA the software endstops are a box, solid light orange rings show the reach of the arms
  and the dead zone around the shoulder where they cross the bed, and dashed rings show the
  probe's own reach (it hangs from the forearm at the `M851` offset).
- **Printable volume (Delta):** **Printer > Printable Volume** shows a translucent
  volume of where the active tool can print, from the live `M665`/`M666`/`M218`
  geometry. The top is scooped toward each tower, where the carriages reach their
  endstops first.
- **Printer > Show Printer** hides the model, leaving the bed and the print.

### Camera

- **Turntable** (default) orbits a target point. **Fly** is a free camera.
  Switch in **Camera > Mode**.
- Turntable: left-drag to orbit, right-drag, middle-drag or Shift-drag to pan,
  mouse wheel or `+`/`-` to zoom, arrow keys to turn.
- Keys: `1` front, `3` right, `7` top, `0` three-quarter, `F` follow the nozzle,
  `R` reset. In either camera mode, `P` shows/hides the printer, `M` the bed
  markings and `V` the printable volume (Delta).
- Agents can set the view with `POST /view`
  (`{"preset":"iso"}`, `{"yaw":30,"pitch":20,"distance":400}`, `{"machine":"cube"}`,
  `{"markings":false}`).

### Webcam

The Viewport can act as a printer webcam, so a host such as OctoPrint or Mainsail can show it. It is
off by default. Turn it on from the Viewport's **Webcam** menu, or start the simulator with
`--webcam-port <n>` (or `MARLIN_SIM_WEBCAM_PORT`). The Viewport menu uses the serial port + 2 (8101 for the default
8099), so two simulators started with different `--serial-port` values never collide.

| URL | Serves |
| --- | --- |
| `http://<host>:<port>/stream` | MJPEG stream, up to 5 frames per second |
| `http://<host>:<port>/snapshot` | One JPEG |

`/?action=stream` and `/?action=snapshot` work too, since hosts default to that form. Frames are only
read back and encoded while a client is asking for them, and only while the Viewport is visible.
Unlike the agent interface, the webcam listens on all interfaces, so a host in a Docker container can
reach it as `host.docker.internal`. It only serves images and can't send G-code or change anything.

### USB accelerometer

Start the simulator with `--accel-port <n>` (or `MARLIN_SIM_ACCEL_PORT`) for a simulated accelerometer
on the toolhead. It sends the same data as the board of the
[Marlin USB Resonance Tester](https://github.com/dbuezas/usb-Input-shaper-calibrator), on a TCP port
that pyserial opens as `socket://<host>:<port>`. Each axis rings at its own frequency (55 Hz on X and
42 Hz on Y to start), so a resonance test (`M495`) has something to find. Set the frequency, damping
and noise in the **Accelerometer** component, or with `POST /component/Accelerometer`.

### Other improvements

- The window opens maximized.
- Better touchscreen tap and drag handling.
- Fixes for building with no LCD, and with `CYRILLIC` characters.
- Panel capture by name: `POST /capture/<panel>` (`lcd`, `viewport`).

## Branches

- `master`: stable.
- `cutting-edge`: new development (this branch).
- `cutting-edge-more-printers`: `cutting-edge` plus a Prusa i3 demo model built
  from STL parts (`--machine i3`).
