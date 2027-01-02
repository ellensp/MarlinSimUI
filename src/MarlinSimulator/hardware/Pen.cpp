#include "Gpio.h"   // Before Arduino.h, whose LOW/HIGH macros break pin_data::State

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <imgui.h>

#include "Pen.h"
#include "color_picker.h"
#include "../agent/json.h"

Pen* Pen::instance = nullptr;

// Inks that show on white paper
static constexpr struct { float r, g, b; } inks[Pen::max_pens] = {
  { 0.08f, 0.08f, 0.10f },  // T0 black
  { 0.86f, 0.10f, 0.12f },  // T1 red
  { 0.05f, 0.28f, 0.80f },  // T2 blue
  { 0.02f, 0.55f, 0.22f },  // T3 green
  { 0.95f, 0.45f, 0.02f },  // T4 orange
  { 0.50f, 0.15f, 0.65f },  // T5 purple
  { 0.00f, 0.60f, 0.65f },  // T6 teal
  { 0.45f, 0.26f, 0.12f },  // T7 brown
  { 0.93f, 0.33f, 0.62f },  // T8 pink
  { 0.35f, 0.70f, 0.95f },  // T9 sky blue
  { 0.55f, 0.80f, 0.10f },  // T10 lime
  { 0.95f, 0.75f, 0.05f },  // T11 yellow
  { 0.45f, 0.45f, 0.48f },  // T12 gray
  { 0.55f, 0.05f, 0.15f },  // T13 maroon
  { 0.05f, 0.10f, 0.35f },  // T14 navy
  { 0.45f, 0.50f, 0.05f }   // T15 olive
};

static const char* lift_name(const Pen::Lift lift) {
  return lift == Pen::SERVO ? "servo" : lift == Pen::SOLENOID ? "solenoid" : "z";
}

Pen::Pen(Lift lift, pin_type pin, size_t pen_count, std::function<int()> tool, glm::vec2 paper_center, glm::vec2 paper_size)
  : VirtualPrinter::Component("Pen"), lift(lift), pin(pin), pen_count(std::clamp(pen_count, size_t(1), max_pens)), tool(std::move(tool)),
    paper_center(paper_center), paper_size(paper_size)
{
  for (size_t i = 0; i < max_pens; ++i) slots[i] = { { inks[i].r, inks[i].g, inks[i].b }, 0.7f, {} };
  actuator = target = lift == SERVO ? up_angle : 0.0f;
  if (lift != Z_AXIS) Gpio::attach(pin, [this](GpioEvent& ev) { this->pin_changed(ev); });
  instance = this;
}

Pen::~Pen() {
  if (instance == this) instance = nullptr;
}

void Pen::set_angles(const float up, const float down) {
  std::scoped_lock lock(mutex);
  up_angle = up;
  down_angle = down;
  if (!driven) actuator = target = up;
}

void Pen::set_dock(const Dock& d) {
  std::scoped_lock lock(mutex);
  dock = d;
  held = -1;                                // The carriage starts empty, with every pen in its holder
  docked = (1u << dock.count) - 1;
}

Pen::Dock Pen::docking() {
  if (!instance) return {};
  std::scoped_lock lock(instance->mutex);
  return instance->dock;
}

double Pen::now_ms() {
  return Kernel::TimeControl::nanos() / double(Kernel::TimeControl::ONE_MILLION);
}

//
// The actuator
//

void Pen::pin_changed(GpioEvent& ev) {
  if (ev.event == GpioEvent::GET_VALUE || ev.event == GpioEvent::SETM) return;
  std::scoped_lock lock(mutex);
  advance(now_ms());   // Up to now it was still going to the old target
  follow_pen();
  read_pin();
}

void Pen::read_pin() {
  const uint16_t value = Gpio::get_pin_value(pin);
  if (lift == SOLENOID) {
    driven = true;
    target = value ? 1.0f : 0.0f;
    return;
  }
  // The servo signal is a 20ms period and a pulse of 544us (0 degrees) to 2400us (180 degrees).
  // No pulse (a detached servo) leaves the servo where it is.
  const float us = value / 65535.0f * 20000.0f;
  if (us < 400.0f) return;
  const float angle = std::clamp((us - 544.0f) * 180.0f / (2400.0f - 544.0f), 0.0f, 180.0f);
  if (!driven) actuator = angle;   // Where the servo was at power-up isn't known. It is at its first position at once.
  driven = true;
  target = angle;
}

void Pen::advance(const double now) {
  const double dt = std::max(0.0, now - last_ms);
  last_ms = std::max(last_ms, now);
  if (lift == Z_AXIS || actuator == target) return;
  const float step = float(dt / 1000.0) * (lift == SERVO ? servo_speed : 50.0f);   // A solenoid pulls in within 20ms
  actuator = actuator < target ? std::min(target, actuator + step) : std::max(target, actuator - step);
}

float Pen::raise() const {
  switch (lift) {
    case Z_AXIS:   return have_position ? (position.z - touch_z) / lift_height : 1.0f;
    case SOLENOID: return pull_lowers ? 1.0f - actuator : actuator;
    default:       return up_angle != down_angle ? (actuator - down_angle) / (up_angle - down_angle) : 0.0f;
  }
}

float Pen::height() const {
  const float r = raise();
  return lift == Z_AXIS ? r * lift_height : std::clamp(r, 0.0f, 1.5f) * lift_height;
}

// A pen tip has a little give (and a spring in most holders), so it writes just before it is all the way down
bool Pen::touching() const {
  // A changer's carriage has no paper under it while it is in among the pens
  if (dock.count && (held < 0 || (position[dock.axis] - dock.pos) * dock.away < dock.clearance - 0.5f)) return false;
  return lift == Z_AXIS ? position.z - touch_z <= 0.02f : driven && raise() <= 0.05f;
}

int Pen::active_pen() const {
  if (dock.count) return std::max(held, 0);
  return std::clamp(tool ? tool() : selected, 0, int(pen_count) - 1);
}

glm::vec2 Pen::tip() const { return glm::vec2(position) + slots[active_pen()].error; }

//
// The dock
//
void Pen::work_latch() {
  if (!dock.count || !driven || !have_position) return;
  const int row = 1 - dock.axis;
  const float depth = (position[dock.axis] - dock.pos) * dock.away;
  const bool among_pens = depth < dock.clearance - 0.5f;

  int seated = -1;
  bool hit = false;
  for (size_t i = 0; i < dock.count; ++i) {
    const float off = std::abs(position[row] - dock.slot[i]);
    const bool occupied = docked & (1u << i);
    if (off < 1.0f && std::abs(depth) < 1.0f) seated = int(i);
    if (!occupied || !among_pens) continue;
    if (off < 1.0f) { if (held >= 0) hit = true; }    // Carrying a pen into a holder that has one
    else if (off < 12.0f) hit = true;                 // Coming at a docked pen from the side
  }
  if (hit && !colliding) ++collisions;
  colliding = hit;

  if (seated < 0) return;
  const float down = dock.engage_angle > dock.release_angle ? 1.0f : -1.0f;  // The way the servo lowers
  const uint32_t bit = 1u << seated;
  if (held < 0 && (docked & bit) && (actuator - dock.engage_angle) * down >= -2.0f) {
    held = seated;
    docked &= ~bit;
    ++pickups;
  }
  else if (held >= 0 && !(docked & bit) && (actuator - dock.release_angle) * down <= 2.0f) {
    docked |= bit;
    held = -1;
    ++drops;
  }
}

//
// The ink
//

void Pen::follow_pen() {
  if (!have_position) return;
  work_latch();
  const bool down = touching();
  if (in_stroke && (!down || strokes.back().pen != active_pen())) end_stroke();
  if (down && !in_stroke) begin_stroke();
}

void Pen::begin_stroke() {
  const int p = active_pen();
  const glm::vec2 at = tip();
  strokes.push_back({ p, slots[p].color, slots[p].width, { at }, at, 0.0, last_ms, last_ms });
  in_stroke = true;
  have_sleeve = false;
  ++landings;
}

// Follow the pen, keeping only the corners. Single steps of two motors draw a tiny staircase, so points are dropped
// while one straight line from the last corner passes within 'tolerance' of all of them.
void Pen::extend_stroke(const glm::vec2 p) {
  Stroke& s = strokes.back();
  s.t_end = last_ms;
  for (;;) {
    const glm::vec2 d = p - s.points.back();
    const float len = glm::length(d);
    if (!have_sleeve) {
      if (len > 4 * tolerance) {
        const float half = std::asin(tolerance / len);
        have_sleeve = true;
        sleeve_dir = d / len;
        sleeve_lo = -half; sleeve_hi = half; sleeve_reach = len;
      }
      break;
    }
    const float angle = std::atan2(sleeve_dir.x * d.y - sleeve_dir.y * d.x, glm::dot(sleeve_dir, d));
    if (len > 0 && angle >= sleeve_lo && angle <= sleeve_hi && len >= sleeve_reach - 2 * tolerance) {
      const float half = std::asin(std::min(1.0f, tolerance / len));
      sleeve_lo = std::max(sleeve_lo, angle - half);
      sleeve_hi = std::min(sleeve_hi, angle + half);
      sleeve_reach = std::max(sleeve_reach, len);
      break;
    }
    // A corner, at the last point that fit. Go again from there.
    s.length += glm::length(s.tip - s.points.back());
    s.points.push_back(s.tip);
    have_sleeve = false;
  }
  s.tip = p;
}

void Pen::end_stroke() {
  if (!in_stroke) return;
  in_stroke = false;
  Stroke& s = strokes.back();
  if (s.tip != s.points.back()) {
    s.length += glm::length(s.tip - s.points.back());
    s.points.push_back(s.tip);
  }
  s.t_end = last_ms;
}

void Pen::clear_ink() {
  strokes.clear();
  in_stroke = false;
  landings = 0;
  ++drawing;
  follow_pen();   // A pen still down starts again on the new sheet
}

double Pen::drawn_mm(const Stroke& s) const {
  return s.length + (in_stroke && &s == &strokes.back() ? glm::length(s.tip - s.points.back()) : 0.0f);
}

void Pen::observe(const glm::vec3& p) {
  if (!instance) return;
  Pen& pen = *instance;
  std::scoped_lock lock(pen.mutex);
  pen.advance(now_ms());
  if (!pen.have_position) { pen.have_position = true; pen.position = p; return; }
  pen.follow_pen();                          // It may have landed or lifted before this step
  pen.position = p;
  if (pen.lift == Z_AXIS) pen.follow_pen();  // ...or the step itself did it
  pen.work_latch();                            // The step may have seated the carriage
  if (pen.in_stroke) pen.extend_stroke(pen.tip());
}

bool Pen::present() { return instance != nullptr; }

Pen::Look Pen::look() {
  if (!instance) return {};
  Pen& p = *instance;
  std::scoped_lock lock(p.mutex);
  p.advance(now_ms());     // Swing on while nothing else happens
  p.follow_pen();
  Look l { p.lift, p.height(), std::clamp(p.raise(), 0.0f, 1.0f), p.slots[p.active_pen()].color, p.paper, p.paper_center, p.paper_size };
  l.held = p.dock.count ? p.held : p.active_pen();
  l.docked = p.docked;
  for (size_t i = 0; i < max_pens; ++i) l.colors[i] = p.slots[i].color;
  return l;
}

bool Pen::ink(Cursor& c, std::vector<Segment>& done, std::vector<Segment>& open) {
  if (!instance) return false;
  const Pen& p = *instance;
  std::scoped_lock lock(p.mutex);
  const bool restart = c.drawing != p.drawing;
  if (restart) c = { p.drawing, 0, 0 };
  for (; c.stroke < p.strokes.size(); ++c.stroke, c.point = 0) {
    const Stroke& s = p.strokes[c.stroke];
    for (; c.point + 1 < s.points.size(); ++c.point)
      done.push_back({ s.points[c.point], s.points[c.point + 1], s.color, s.width, s.pen });
    if (p.in_stroke && c.stroke + 1 == p.strokes.size()) {
      open.push_back({ s.points.back(), s.tip, s.color, s.width, s.pen });
      break;
    }
    if (s.points.size() == 1) done.push_back({ s.points[0], s.points[0], s.color, s.width, s.pen });   // A dot
  }
  return restart;
}

void Pen::clear() {
  if (!instance) return;
  std::scoped_lock lock(instance->mutex);
  instance->clear_ink();
}

// The drawing as an SVG in mm, Y up like Marlin's, one path per stroke
bool Pen::save_svg(const std::string& path) const {
  FILE* f = fopen(path.c_str(), "w");
  if (!f) return false;
  glm::vec2 lo = paper_center - paper_size * 0.5f, hi = paper_center + paper_size * 0.5f;
  for (auto const& s : strokes) {
    for (auto const& p : s.points) { lo = glm::min(lo, p - s.width); hi = glm::max(hi, p + s.width); }
    lo = glm::min(lo, s.tip - s.width); hi = glm::max(hi, s.tip + s.width);
  }
  const glm::vec2 size = hi - lo;
  fprintf(f, "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"%.2fmm\" height=\"%.2fmm\" viewBox=\"%.3f %.3f %.3f %.3f\">\n", size.x, size.y, lo.x, -hi.y, size.x, size.y);
  if (paper)
    fprintf(f, "<rect x=\"%.3f\" y=\"%.3f\" width=\"%.3f\" height=\"%.3f\" fill=\"#fff\"/>\n",
      paper_center.x - paper_size.x * 0.5f, -paper_center.y - paper_size.y * 0.5f, paper_size.x, paper_size.y);
  fprintf(f, "<g fill=\"none\" stroke-linecap=\"round\" stroke-linejoin=\"round\">\n");
  for (auto const& s : strokes) {
    fprintf(f, "<path data-pen=\"%d\" stroke=\"%s\" stroke-width=\"%.2f\" d=\"M%.3f %.3f", s.pen, color_picker::to_hex(s.color).c_str(), s.width, s.points[0].x, -s.points[0].y);
    for (size_t i = 1; i < s.points.size(); ++i) fprintf(f, "L%.3f %.3f", s.points[i].x, -s.points[i].y);
    if (s.points.size() == 1 || s.tip != s.points.back()) fprintf(f, "L%.3f %.3f", s.tip.x, -s.tip.y);
    fprintf(f, "\"/>\n");
  }
  fprintf(f, "</g>\n</svg>\n");
  return fclose(f) == 0;
}

//
// UI and agent interface
//

void Pen::ui_widget() {
  std::scoped_lock lock(mutex);
  advance(now_ms());
  const int active = active_pen();
  if (dock.count && held < 0) ImGui::Text("No pen  (%.1f mm)", std::max(0.0f, height()));
  else ImGui::Text("Pen %d  %s  (%.1f mm)", active, touching() ? "DOWN" : "up", std::max(0.0f, height()));
  if (dock.count) ImGui::Text("%u picked up, %u dropped off, %u collisions", pickups, drops, collisions);
  if (lift == SERVO) ImGui::Text("Servo %.0f deg%s", actuator, driven ? "" : " (no signal yet)");
  else if (lift == SOLENOID) ImGui::Text("Solenoid %s", target > 0 ? "ON" : "off");

  for (size_t i = 0; i < pen_count; ++i) {
    ImGui::PushID(int(i));
    if (i % 4) ImGui::SameLine();
    char caption[8];
    snprintf(caption, sizeof(caption), "%s%d", tool ? "T" : "P", int(i));
    if (color_picker::swatch(caption, slots[i].color, int(i) == active ? color_picker::Mark::Active : color_picker::Mark::None, 30.0f)) end_stroke();
    ImGui::PopID();
  }
  if (!tool && !dock.count && ImGui::SliderInt("Pen in Holder", &selected, 0, int(pen_count) - 1)) follow_pen();
  if (ImGui::SliderFloat("Line Width", &slots[active].width, 0.1f, 10.0f, "%.1f mm")) end_stroke();

  ImGui::Separator();
  if (lift == SERVO) {
    ImGui::SliderFloat("Up Angle", &up_angle, 0, 180, "%.0f");
    ImGui::SliderFloat("Down Angle", &down_angle, 0, 180, "%.0f");
    ImGui::SliderFloat("Servo Speed", &servo_speed, 50, 2000, "%.0f deg/s");
  }
  if (lift == SOLENOID) ImGui::Checkbox("Energized = Down", &pull_lowers);
  if (lift == Z_AXIS) ImGui::DragFloat("Paper Z", &touch_z, 0.05f, -10, 50, "%.2f mm");
  else ImGui::SliderFloat("Lift Height", &lift_height, 1, 20, "%.1f mm");

  ImGui::Separator();
  ImGui::Checkbox("Paper", &paper);
  if (paper) {
    ImGui::DragFloat2("Paper Size", &paper_size.x, 1.0f, 10, 5000, "%.0f mm");
    ImGui::DragFloat2("Paper Center", &paper_center.x, 1.0f, -5000, 5000, "%.0f mm");
  }

  double total = 0;
  for (auto const& s : strokes) total += drawn_mm(s);
  ImGui::Text("%zu strokes, %.0f mm drawn", strokes.size(), total);
  if (ImGui::Button("New Sheet")) clear_ink();
  ImGui::SameLine();
  if (ImGui::Button("Save SVG")) svg_note = save_svg(svg_path) ? "Saved " + svg_path : "Couldn't write " + svg_path;
  if (!svg_note.empty()) ImGui::TextUnformatted(svg_note.c_str());
}

void Pen::serialize(agent::JsonWriter& w) const {
  std::scoped_lock lock(mutex);
  auto point = [&w](const char* k, const glm::vec2 p) {
    w.key(k); w.begin_object(); w.member("x", p.x); w.member("y", p.y); w.end_object();
  };

  w.begin_object();
  w.member("lift", lift_name(lift));
  w.member("down", have_position && touching());
  w.member("height_mm", std::max(0.0f, height()));
  w.member("moving", actuator != target);
  w.member("pen", active_pen());
  w.member("pen_from_tool", bool(tool));
  if (dock.count) {
    w.key("changer"); w.begin_object();
    w.member("held", held);
    w.member("pickups", pickups); w.member("drops", drops); w.member("collisions", collisions);
    w.key("docked"); w.begin_array();
    for (size_t i = 0; i < dock.count; ++i) w.value(bool(docked & (1u << i)));
    w.end_array();
    w.end_object();
  }
  if (lift == SERVO) {
    w.member("angle", actuator); w.member("target_angle", target);
    w.member("up_angle", up_angle); w.member("down_angle", down_angle);
    w.member("servo_deg_s", servo_speed);
  }
  if (lift == SOLENOID) { w.member("energized", target > 0); w.member("solenoid_lowers", pull_lowers); }
  if (lift == Z_AXIS) w.member("touch_z", touch_z);
  else w.member("lift_mm", lift_height);
  w.member("paper", paper);
  w.member("paper_width", paper_size.x); w.member("paper_height", paper_size.y);
  w.member("paper_x", paper_center.x); w.member("paper_y", paper_center.y);

  std::array<double, max_pens> drawn {};
  double total = 0;
  for (auto const& s : strokes) { const double mm = drawn_mm(s); drawn[s.pen] += mm; total += mm; }
  w.member("landings", landings);
  w.member("drawn_mm", total);
  w.key("pens"); w.begin_array();
  for (size_t i = 0; i < pen_count; ++i) {
    w.begin_object();
    w.member("color", color_picker::to_hex(slots[i].color));
    w.member("width_mm", slots[i].width);
    w.member("drawn_mm", drawn[i]);
    w.end_object();
  }
  w.end_array();

  // The last 200 strokes. The whole drawing, with every point, is in the SVG.
  w.member("stroke_count", uint64_t(strokes.size()));
  w.key("strokes"); w.begin_array();
  for (size_t i = strokes.size() > 200 ? strokes.size() - 200 : 0; i < strokes.size(); ++i) {
    const Stroke& s = strokes[i];
    glm::vec2 lo = s.tip, hi = s.tip;
    for (auto const& p : s.points) { lo = glm::min(lo, p); hi = glm::max(hi, p); }
    w.begin_object();
    w.member("pen", s.pen);
    w.member("width_mm", s.width);
    w.member("length_mm", drawn_mm(s));
    w.member("points", uint64_t(s.points.size()));
    w.member("open", in_stroke && i + 1 == strokes.size());
    point("start", s.points[0]); point("end", s.tip);
    point("min", lo); point("max", hi);
    w.member("t_start_ms", s.t_start); w.member("t_end_ms", s.t_end);
    w.end_object();
  }
  w.end_array();
  w.end_object();
}

// {"clear": true} puts in a new sheet. {"svg": "/path"} saves the drawing. {"pen": n} swaps the pen in the holder (single tool).
// {"color": "#rrggbb"} and {"width_mm": mm} change the pen given by {"slot": n}, else the one in use.
// See docs/agent-interface.md for the others.
bool Pen::apply(const agent::JsonValue& body, std::string& error) {
  std::scoped_lock lock(mutex);
  advance(now_ms());
  bool applied = false, flag;
  double v;
  std::string text;

  int slot = active_pen();
  if (dock.count && body.get_double("held", v)) {   // Move a pen by hand: -1 puts the carried one back
    if (!(v >= -1 && v < dock.count)) { error = "'held' must be -1 to " + std::to_string(dock.count - 1); return false; }
    end_stroke();
    if (held >= 0) docked |= 1u << held;
    held = int(v);
    if (held >= 0) docked &= ~(1u << held);
    applied = true;
  }
  if (body.get_double("pen", v)) {
    if (dock.count) { error = "'pen' is set by the dock on this machine: send T<n>, or use 'held'"; return false; }
    if (tool) { error = "'pen' follows Marlin's active tool on this machine: send T<n>"; return false; }
    if (!(v >= 0 && v < pen_count)) { error = "'pen' must be 0 to " + std::to_string(pen_count - 1); return false; }
    selected = slot = int(v); applied = true;
  }
  if (body.get_double("slot", v)) {
    if (!(v >= 0 && v < pen_count)) { error = "'slot' must be 0 to " + std::to_string(pen_count - 1); return false; }
    slot = int(v);
  }
  if (body.get_string("color", text)) {
    if (!color_picker::parse_hex(text, slots[slot].color)) { error = "'color' must be \"#rrggbb\""; return false; }
    end_stroke(); applied = true;   // The rest of a line being drawn is in the new color
  }
  auto number = [&](const char* key, float& out, const float lo, const float hi) {
    if (!body.get_double(key, v)) return true;
    if (!(v >= lo && v <= hi)) { error = std::string("'") + key + "' must be " + std::to_string(lo) + " to " + std::to_string(hi); return false; }
    out = float(v); applied = true; return true;
  };
  if (body.has("width_mm")) end_stroke();
  if (!number("width_mm", slots[slot].width, 0.05f, 50)) return false;
  if (body.has("offset_x") || body.has("offset_y")) end_stroke();
  if (!number("offset_x", slots[slot].error.x, -20, 20) || !number("offset_y", slots[slot].error.y, -20, 20)) return false;
  if (!number("up_angle", up_angle, 0, 180) || !number("down_angle", down_angle, 0, 180)) return false;
  if (!number("servo_deg_s", servo_speed, 1, 100000) || !number("lift_mm", lift_height, 0.5f, 50)) return false;
  if (!number("touch_z", touch_z, -100, 1000)) return false;
  if (!number("paper_width", paper_size.x, 1, 10000) || !number("paper_height", paper_size.y, 1, 10000)) return false;
  if (!number("paper_x", paper_center.x, -10000, 10000) || !number("paper_y", paper_center.y, -10000, 10000)) return false;
  if (body.get_bool("solenoid_lowers", flag)) { pull_lowers = flag; applied = true; }
  if (body.get_bool("paper", flag)) { paper = flag; applied = true; }
  if (body.get_string("svg", text)) {
    if (!save_svg(text)) { error = "couldn't write '" + text + "'"; return false; }
    applied = true;
  }
  if (body.get_bool("clear", flag) && flag) { clear_ink(); applied = true; }
  if (applied) follow_pen();
  else error = "expected 'clear', 'svg', 'pen', 'slot' with 'color' or 'width_mm', 'up_angle', 'down_angle', 'servo_deg_s', 'solenoid_lowers', 'lift_mm', 'touch_z', 'paper', 'paper_width/height' or 'paper_x/y'";
  return applied;
}
