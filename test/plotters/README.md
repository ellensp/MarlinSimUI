# Plotter test and demo

`run.py` draws with a simulated plotter and checks the ink: size, place and length of each stroke, and which pen drew it. The ink
comes from the simulated steppers and the servo or solenoid pin, so it shows what the machine did rather than what Marlin believes.
On a hanging plotter it also builds the machine wrong, watches the drawing distort, and puts it right with `M665`.

## Build

Each file in `configs` is a complete machine. In the Marlin repository:

```bash
cp <MarlinSimUI>/test/plotters/configs/hanging.ini Marlin/config.ini
pio run -e simulator_macos_debug      # or simulator_linux_debug, simulator_windows
git checkout -- Marlin                # afterward: the build applies config.ini to Configuration.h and Configuration_adv.h
```

| File | Machine |
| --- | --- |
| `hanging.ini` | Hanging plotter: the Polargraph example, on the simulated board |
| `xy.ini` | XY plotter, the pen on a servo |
| `xy_tools.ini` | XY plotter with a pen for each of `T0` to `T3` |
| `polar.ini` | Polar plotter |

For a solenoid, take `xy.ini` without `num_servos`, and add `#define MANUAL_SOLENOID_CONTROL` and `#define SOL0_PIN 40` at the end of
`Configuration_adv.h` by hand. (`config.ini` finds the option inside a parking extruder's settings and enables it there, where it does nothing.)

## Run

```bash
test/plotters/run.py --sim <Marlin>/.pio/build/simulator_macos_debug/debug/MarlinSimulator --demo
test/plotters/run.py --attach --agent-port 8100 --demo-only      # with a simulator you already have open
```

Pictures and SVG drawings go to the output folder (`--out`).

## Writing G-code for a pen

- `M280`, `M380` and `M381` act at once, while earlier moves are still waiting in the planner. Put `M400` before each pen move.
  (`M280` does this itself on a `POLARGRAPH` build, but not on others.)
- Give the pen time to arrive before moving off: `G4 P200`, or `SERVO_DELAY`.
- Time runs fast in a test, so motors can time out between commands. `M84 S0` prevents it.
