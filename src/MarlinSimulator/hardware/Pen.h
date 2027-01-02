#pragma once

//
// The pen of a plotter: what lifts it, which pen is in the holder, and the ink it leaves on the paper.
//
// Marlin has no pen object. A plotter's pen is moved by whatever the G-code drives:
//   Servo:    M280 P0 S<angle>, as in Marlin's PEN_UP_DOWN_MENU (S90 up, S50 down)
//   Solenoid: M380 / M381 (MANUAL_SOLENOID_CONTROL)
//   Z axis:   G0 / G1 Z
// The simulator reads the servo or solenoid pin (or the Z steppers) and moves the pen the way the hardware
// would, which takes time: a servo swings at so many degrees per second. So ink starts late if Marlin moves off
// before the pen is down, and a line trails off if the pen is lifted while queued moves are still running.
//
// The ink is the ground truth: strokes in Marlin's XY, from the stepper positions, each with its pen's color
// and line width. The pen in use is Marlin's active tool when it has more than one (T0, T1...). With a single
// tool the user swaps pens, here with the "pen" setting.
//
// A pen changer (Marlin's PEN_CHANGER) keeps the pens in a dock. It is modelled from the hardware, not from what
// Marlin believes: with the carriage seated at a holder, lowering the lift latches the pen there, and raising it
// all the way lets the carried pen go. Moving along the holders while in among them is a collision.
//
// Times are Marlin's clock (Kernel::TimeControl), positions are Marlin's native frame in mm.
//

#include <array>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include "Gpio.h"
#include "../virtual_printer.h"

class Pen : public VirtualPrinter::Component {
public:
  enum Lift { SERVO, SOLENOID, Z_AXIS };
  static constexpr size_t max_pens = 16;

  // The dock of a pen changer, in Marlin's frame
  struct Dock {
    size_t count = 0;                       // No holders: no changer
    int axis = 1;                           // The axis that moves into the dock: 0 = X, 1 = Y
    float pos = 0, clearance = 30;          // Carriage position when seated, and the distance that clears the pens
    float away = 1;                         // Direction on 'axis' from the dock toward the paper
    float engage_angle = 0, release_angle = 0;
    std::array<float, max_pens> slot {};    // Holder positions on the other axis
  };

  // tool: Marlin's active tool, or nullptr when it has only one
  Pen(Lift lift, pin_type pin, size_t pen_count, std::function<int()> tool, glm::vec2 paper_center, glm::vec2 paper_size);
  void set_angles(const float up, const float down);
  void set_dock(const Dock& d);
  ~Pen() override;

  // From the kinematic update: the pen holder's position (Marlin's native frame, mm)
  static void observe(const glm::vec3& position);

  // For the viewport
  struct Look {
    Lift lift = SERVO;
    float height = 0;       // Pen tip above the paper (mm)
    float raise = 1;        // 0 = down, 1 = up
    glm::vec3 color {};
    bool paper = false;
    glm::vec2 paper_center {}, paper_size {};
    int held = 0;           // Pen changer: the pen on the carriage, or -1
    uint32_t docked = 0;    // Pen changer: a bit for each occupied holder
    std::array<glm::vec3, max_pens> colors {};
  };
  static bool present();
  static Dock docking();
  static Look look();

  // The ink not yet drawn. A cursor from an older drawing restarts. 'open' is the line being drawn right now, from
  // the last corner to the pen: it is not final, so it is given again (longer, or as part of 'done') the next time.
  struct Segment { glm::vec2 a, b; glm::vec3 color; float width; int pen; };
  struct Cursor { uint64_t drawing = 0; size_t stroke = 0, point = 0; };
  static bool ink(Cursor& cursor, std::vector<Segment>& done, std::vector<Segment>& open); // true: a new drawing, discard the old
  static void clear();

  void ui_widget() override;
  void serialize(agent::JsonWriter& writer) const override;
  bool apply(const agent::JsonValue& body, std::string& error) override;

private:
  struct Slot { glm::vec3 color; float width; glm::vec2 error; };  // error: where this tip is, from the carriage's

  struct Stroke {
    int pen;
    glm::vec3 color;
    float width;
    std::vector<glm::vec2> points;  // Corners, simplified to 'tolerance'
    glm::vec2 tip;                  // Where the pen is (the last point once the stroke has ended)
    double length;                  // Of the finished part, up to the last corner
    double t_start, t_end;
  };

  static Pen* instance;
  static double now_ms();

  void pin_changed(GpioEvent& ev);
  void read_pin();
  void advance(double now);                 // Move the actuator for the time that has passed
  float raise() const;                      // 0 = down, 1 = up (a servo can go past either)
  float height() const;                     // Tip above the paper (mm)
  bool touching() const;
  int active_pen() const;
  void follow_pen();                        // Begin or end a stroke as the pen lands, lifts or is swapped
  void work_latch();                        // Pick up or drop a pen at the dock
  glm::vec2 tip() const;                    // Where the active pen's tip is
  void begin_stroke();
  void extend_stroke(const glm::vec2 p);
  void end_stroke();
  void clear_ink();
  double drawn_mm(const Stroke& s) const;
  bool save_svg(const std::string& path) const;

  const Lift lift;
  const pin_type pin;
  const size_t pen_count;
  const std::function<int()> tool;
  mutable std::mutex mutex;

  // The actuator: servo degrees, or how far the solenoid has pulled in (0..1)
  bool driven = false;                      // Marlin has set the pin. Until then the pen is parked up.
  float actuator = 0, target = 0;
  double last_ms = 0;

  // Pen changer
  Dock dock;
  int held = -1;
  uint32_t docked = 0;
  uint32_t pickups = 0, drops = 0, collisions = 0;
  bool colliding = true;                   // Where the carriage starts is not a collision it made

  // Settings (UI / agent)
  std::array<Slot, max_pens> slots;
  int selected = 0;                         // The pen in the holder, with a single tool
  float up_angle = 90, down_angle = 50;     // As in Marlin's Pen Up / Pen Down menu items
  float servo_speed = 600;                  // Degrees per second (a hobby servo: 60 degrees in 0.1s)
  bool pull_lowers = true;                  // Solenoid: energized (M380) puts the pen down
  float lift_height = 5;                    // Servo or solenoid: tip above the paper when up (mm)
  float touch_z = 0;                        // Z axis: the tip meets the paper here
  bool paper = true;
  glm::vec2 paper_center, paper_size;

  // Ink
  bool have_position = false;
  glm::vec3 position {};
  bool in_stroke = false;
  std::vector<Stroke> strokes;
  uint64_t drawing = 1;                     // Counts up when the paper is cleared
  uint64_t landings = 0;
  std::string svg_path = "drawing.svg", svg_note;

  // Simplification: the directions from the last corner that pass within 'tolerance' of every point since
  static constexpr float tolerance = 0.03f; // mm: over the staircase of single steps, under anything visible
  bool have_sleeve = false;
  glm::vec2 sleeve_dir {};
  float sleeve_lo = 0, sleeve_hi = 0, sleeve_reach = 0;
};
