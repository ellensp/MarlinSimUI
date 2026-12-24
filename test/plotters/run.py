#!/usr/bin/env python3
"""
Pen plotters: draw with a real Marlin and check the ink against the geometry the G-code asked for.

Works on any build with a pen: a plotter (Cartesian or Core), a hanging plotter (POLARGRAPH) or a polar one (POLAR),
with the pen on a servo, a solenoid or the Z axis. The machine and its pen are found from the simulator.
The ink is recorded from the simulated steppers and the servo or solenoid pin, not from Marlin's own position.

What is checked:
  - after G28 the machine is where Marlin says it is
  - squares, a circle and a dot: size, place, length, and that every stroke starts and ends where it should
  - pen colors: with several tools (EXTRUDERS > 1) T<n> changes the pen, otherwise the simulator's "pen" setting does
  - hanging plotter: a machine built wider than configured draws distorted, M665 and the true home position correct it,
    a slipped belt shifts the drawing, and G28 cures that
  - (--demo) a drawing in several colors and line widths, for a person to look at
The drawing (SVG) and pictures of the machine are written to the output folder.

Usage:
  test/plotters/run.py --sim <MarlinSimulator binary> [--demo]    # starts its own sim on its own ports
  test/plotters/run.py --attach --agent-port 8100 [--demo]        # use a sim that is already running
See README.md for the Marlin configurations. Needs only the Python 3 standard library.
"""
import argparse, json, math, os, subprocess, sys, tempfile, time, urllib.error, urllib.parse, urllib.request

class Sim:
  def __init__(self, port):
    self.base, self.failures = f"http://127.0.0.1:{port}", 0

  def req(self, method, path, body=None, timeout=30):
    data = json.dumps(body).encode() if body is not None else None
    r = urllib.request.Request(self.base + path, data=data, method=method, headers={"Content-Type": "application/json"})
    try:
      with urllib.request.urlopen(r, timeout=timeout) as f: return json.loads(f.read() or b"{}")
    except urllib.error.HTTPError as e:
      raise RuntimeError(f"{method} {path} -> {e.code}: {e.read().decode(errors='replace')}")

  def wait_up(self, secs=60):
    end = time.monotonic() + secs
    while time.monotonic() < end:
      try: return self.req("GET", "/ping", timeout=2)
      except Exception: time.sleep(0.5)
    raise TimeoutError("agent port not answering (start the sim with --agent-port)")

  # Send G-code and wait until it's all done. Marlin refusing any of it is a failure.
  def gcode(self, *lines, secs=600):
    since = self.req("GET", "/serial")["head_seq"]
    for l in lines: self.req("POST", "/gcode", {"command": l})
    end = time.monotonic() + secs
    while not self.req("GET", "/idle").get("idle"):
      if time.monotonic() > end: raise TimeoutError(f"not idle after {lines[-1]!r}")
      time.sleep(0.05)
    time.sleep(0.1)
    out = [l["text"] for l in self.req("GET", f"/serial?since={since}&limit=1000")["lines"]]
    for l in out:
      if any(bad in l for bad in ("Unknown command", "Error:", "First", "halted")): self.check(f"Marlin accepts {lines[0]}...", False, l)
    return out

  def state(self, name): return self.req("GET", "/state/" + urllib.parse.quote(name))["state"]
  def set(self, name, **kw): return self.req("POST", "/component/" + urllib.parse.quote(name), kw)

  def check(self, what, ok, info=""):
    print(("PASS  " if ok else "FAIL  ") + what, info)
    self.failures += not ok


class Plotter(Sim):
  def setup(self, scale):
    self.wait_up()
    self.req("POST", "/kernel/control", {"realtime_scale": scale})
    names = list(self.req("GET", "/state")["components"])
    if "Pen" not in names: sys.exit("This build has no pen (see README.md)")
    self.kin = next(n for n in names if n.endswith("Kinematic System"))
    self.hanging, self.polar = self.kin.startswith("Polargraph"), self.kin.startswith("Polar ")
    pen = self.pen()
    self.lift, self.tools = pen["lift"], pen["pen_from_tool"]
    self.pens = len(pen["pens"])
    # Pen moves wait for the queued moves to finish (M400), and give the lift time to get there
    down, up = {"servo": ("M280 P0 S50", "M280 P0 S90"), "solenoid": ("M380 S0", "M381 S0"), "z": ("G0 Z0 F600", "G0 Z4 F600")}[self.lift]
    self.down, self.up = ("M400", down, "G4 P200"), ("M400", up, "G4 P200")
    while not self.req("GET", "/view")["machine"]: time.sleep(0.2)   # Until the first frame is drawn
    print(f"{self.req('GET', '/view')['machine']}: {self.kin}, pen on a {self.lift}, {self.pens} pens" + (" (tools)" if self.tools else ""))

  def pen(self): return self.state("Pen")
  def strokes(self): return self.pen()["strokes"]
  def position(self):
    p = self.state(self.kin)["effectors"][0]["position"]
    return p["x"], p["y"]

  def home(self):
    self.gcode("M84 S0", *self.up[1:] if self.lift != "z" else (), "G28")   # M84 S0: no motor timeout while time runs fast
    self.gcode(*self.up)

  def use_pen(self, n, width=None):
    n %= self.pens
    if self.tools: self.gcode(f"T{n}")
    else: self.set("Pen", pen=n)
    if width: self.set("Pen", slot=n, width_mm=width)
    return n

  def draw(self, points, f=3000):
    go = [f"X{x:.3f} Y{y:.3f}" for x, y in points]
    self.gcode(f"G0 {go[0]} F6000", *self.down)
    for i in range(1, len(go), 40): self.gcode(*(f"G1 {p} F{f}" for p in go[i:i + 40]))
    self.gcode(*self.up)

  def shape(self, name, points, tolerance):
    before = self.pen()["stroke_count"]
    self.draw(points)
    count = self.pen()["stroke_count"] - before
    if count != 1: return self.check(name, False, f"{count} strokes, expected 1")
    s = self.strokes()[-1]
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    want = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
    error = max(abs(s["min"]["x"] - min(xs)), abs(s["max"]["x"] - max(xs)), abs(s["min"]["y"] - min(ys)), abs(s["max"]["y"] - max(ys)))
    ends = max(math.dist((s["start"]["x"], s["start"]["y"]), points[0]), math.dist((s["end"]["x"], s["end"]["y"]), points[-1]))
    self.check(name, error < tolerance and ends < 0.1 and abs(s["length_mm"] - want) < max(0.5, want * 0.005),
               f"{s['length_mm']:.2f} of {want:.2f} mm, edges within {error:.3f}, ends within {ends:.3f}")


def square(cx, cy, h): return [(cx - h, cy - h), (cx + h, cy - h), (cx + h, cy + h), (cx - h, cy + h), (cx - h, cy - h)]
def circle(cx, cy, r, n=72): return [(cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n)) for i in range(n + 1)]


def test_drawing(s):
  p = s.pen()
  cx, cy, w = p["paper_x"], p["paper_y"], min(p["paper_width"], p["paper_height"])
  tolerance = 0.2 if s.hanging or s.polar else 0.05     # Kinematic machines draw a line in segments
  s.home()
  x, y = s.position()
  report = [l for l in s.gcode("M114") if l.startswith("X:")][-1].replace(":", " ").split()
  s.check("G28: the pen is where Marlin says", math.dist((x, y), (float(report[1]), float(report[3]))) < 0.1, f"sim {x:.2f},{y:.2f} Marlin {report[1]},{report[3]}")

  s.set("Pen", clear=True)
  first = s.use_pen(0, 0.7)
  s.shape("square in the middle", square(cx, cy, w * 0.2), tolerance)
  off = w * (0.2 if s.polar else 0.3)
  s.shape("square off to one side", square(cx - off, cy + off * 0.5, w * 0.1), tolerance)
  second = s.use_pen(1, 2)
  s.shape("circle", circle(cx, cy, w * 0.35), tolerance)
  third = s.use_pen(2)
  s.gcode(f"G0 X{cx + 5} Y{cy} F3000", *s.down, *s.up)
  dot = s.strokes()[-1]
  s.check("a dot", dot["length_mm"] < 0.05 and math.dist((dot["start"]["x"], dot["start"]["y"]), (cx + 5, cy)) < 0.1, dot["start"])
  got = [k["pen"] for k in s.strokes()]
  s.check("each stroke in its pen", got == [first, first, second, third], got)
  s.check("the pen is up", not s.pen()["down"])


# How a hanging plotter goes wrong, and how it's put right
def test_hanging(s):
  def drawn(n, h=120):
    s.use_pen(n)
    s.draw(square(0, 0, h))
    k = s.strokes()[-1]
    return k["max"]["x"] - k["min"]["x"], k["max"]["y"] - k["min"]["y"]
  belts = s.state(s.kin)["belts"]
  span, home = belts["span"], belts["home_left"]
  fmt = lambda wh: f"{wh[0]:.2f} x {wh[1]:.2f}"
  s.set("Pen", clear=True)
  true = drawn(0)
  s.check("true machine: a 240mm square", max(abs(v - 240) for v in true) < 0.3, fmt(true))

  s.set(s.kin, span=span + 20)
  s.home()
  wrong = drawn(1)
  s.check("motors 20mm further apart than configured: distorted", max(abs(v - 240) for v in wrong) > 2, fmt(wrong))
  half = span / 2 + 10
  area = next(l for l in s.gcode("M665") if "M665 S" in l).split()
  top = next(float(v[1:]) for v in area if v[0] == "T")
  s.gcode(f"M665 L{-half} R{half}")
  s.home()
  s.gcode(f"G92 X0 Y{top - math.sqrt(home ** 2 - half ** 2):.3f}")   # With the motors apart, the full belts reach less far down
  fixed = drawn(2)
  s.check("M665 L R and the true home position: square again", max(abs(v - 240) for v in fixed) < 0.3, fmt(fixed))
  s.set(s.kin, span=span)
  s.gcode(f"M665 L{-span / 2} R{span / 2}")
  s.home()

  s.gcode("G0 X0 Y0 F6000", "M400")
  s.set(s.kin, left=s.state(s.kin)["belts"]["left"] + 15)
  x, y = s.position()
  s.check("the left belt slips 15mm: the pen drops to the right", x > 5 and y < -3, f"{x:.2f},{y:.2f}")
  s.home()
  s.gcode("G0 X0 Y0 F6000", "M400")
  s.check("G28 cures it", math.dist(s.position(), (0, 0)) < 0.1, "%.3f,%.3f" % s.position())


def demo(s):
  p = s.pen()
  cx, cy, size = p["paper_x"], p["paper_y"], min(p["paper_width"], p["paper_height"]) * 0.45
  s.home()
  s.set("Pen", clear=True)
  for i, (r, d) in enumerate(((5, 1.5), (4, 2), (2, 1.2), (5, 2.5), (4, 6.5))):   # Spirographs, the lines getting bolder outward
    s.use_pen(i, 0.5 + 0.5 * i)
    R = 9
    k = size * (0.45 + 0.13 * i) / (R - r + d)
    turns = r
    s.draw([(cx + k * ((R - r) * math.cos(t) + d * math.cos((R - r) / r * t)), cy + k * ((R - r) * math.sin(t) - d * math.sin((R - r) / r * t)))
            for t in (2 * math.pi * turns * j / 320 for j in range(321))], 6000)
    print(f"      pen {i}: {s.strokes()[-1]['length_mm']:.0f} mm")
  s.gcode("G28 X Y" if s.hanging else f"G0 X{cx + size} Y{cy + size} F6000" if not s.polar else f"G0 X{size} Y0 F6000")   # Out of the picture


def main():
  ap = argparse.ArgumentParser(description="Draw with a simulated plotter and check the ink")
  ap.add_argument("--sim", help="MarlinSimulator binary to start")
  ap.add_argument("--attach", action="store_true", help="use a running simulator")
  ap.add_argument("--agent-port", type=int, default=8150)
  ap.add_argument("--serial-port", type=int, default=8250)
  ap.add_argument("--scale", type=float, default=30, help="simulated seconds per second")
  ap.add_argument("--demo", action="store_true", help="draw the demo after the checks")
  ap.add_argument("--demo-only", action="store_true", help="draw the demo and skip the checks")
  ap.add_argument("--out", default=None, help="output folder (default: a new temporary one)")
  a = ap.parse_args()
  if bool(a.sim) == a.attach: ap.error("give either --sim or --attach")
  out = os.path.abspath(a.out or tempfile.mkdtemp(prefix="plotter-"))
  os.makedirs(out, exist_ok=True)

  proc = None
  if a.sim:
    proc = subprocess.Popen([os.path.abspath(a.sim), "--agent-port", str(a.agent_port), "--serial-port", str(a.serial_port), "--no-audio"],
                            cwd=out, stdout=open(os.path.join(out, "sim.log"), "w"), stderr=subprocess.STDOUT)
  s = Plotter(a.agent_port)
  def picture(name, **view):
    s.req("POST", "/view", view)
    time.sleep(1)
    s.req("POST", "/capture/viewport", {"path": os.path.join(out, name + ".png")})
  try:
    s.setup(a.scale)
    if not a.demo_only:
      test_drawing(s)
      picture("test", preset="home")
      s.set("Pen", svg=os.path.join(out, "test.svg"))
      if s.hanging: test_hanging(s)
    if a.demo or a.demo_only:
      demo(s)
      picture("demo", preset="home")
      s.set("Pen", svg=os.path.join(out, "demo.svg"))
  finally:
    if proc: proc.kill()
  print(f"{'FAILED: ' + str(s.failures) if s.failures else 'All good.'}  Output in {out}")
  return 1 if s.failures else 0

if __name__ == "__main__": sys.exit(main())
