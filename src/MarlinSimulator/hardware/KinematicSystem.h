#pragma once

#include <memory>
#include <atomic>
#include <glm/glm.hpp>

#include <imgui.h>

#include "Gpio.h"
#include "../virtual_printer.h"
#include "StepperDriver.h"

struct extruder_state {
  glm::vec3 stepper_position {};
  glm::vec4 position {};
  glm::vec3 color{};
};

struct kinematic_state {
  std::vector<extruder_state> effector_position {};
  glm::vec3 position {};
};

// One effector (tool tip) per extruder. A machine with no extruder (a laser engraver or CNC router) still has its one tool.
constexpr size_t effector_count = EXTRUDERS > 0 ? EXTRUDERS : 1;

// Nozzle offset of hotend h in Marlin XYZ mm (motion.hotend_offset, so M218 / EEPROM apply)
glm::vec3 hotend_offset_mm(const size_t h);

#if ENABLED(DUAL_X_CARRIAGE)
  // IDEX: X position of the X2 carriage's (X max) endstop. Marlin homes X2 there and
  // calls it hotend_offset[1].x, which defaults to the larger of X2_HOME_POS and X2_MAX_POS.
  constexpr float dxc_x2_endstop() { return (X2_HOME_POS) > (X2_MAX_POS) ? (X2_HOME_POS) : (X2_MAX_POS); }
#endif

class KinematicSystem : public VirtualPrinter::Component {
public:
  KinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update) :  VirtualPrinter::Component("Kinematic System"), on_kinematic_update(on_kinematic_update) {};

  virtual void kinematic_update() = 0;
  void collect_steppers();
  void collect_extruders();   // Fill e_stepper_mm and extruder from the E stepper counts
  void notify_update();
  virtual void serialize(agent::JsonWriter& writer) const override;
  virtual void serialize_machine(agent::JsonWriter&) const {}   // More about the machine's build, where it can be changed

  // Added to a native (Marlin) position to get the simulator's world position, for kinematics whose world is not
  // Marlin's coordinates (SCARA). The agent interface reports positions in Marlin's frame, so this is taken out there.
  glm::vec3 world_from_native {};

  // The joint angles in degrees, when the kinematics have them (SCARA: the shoulder from +X, and the elbow from the upper arm.
  // Polar: the radius in mm, and the table)
  bool has_joints = false;
  glm::vec2 joint_angles_deg {};

  // Hanging plotter: the belt from each motor to the pen (left, right), in mm
  bool has_belts = false;
  glm::vec2 belt_mm {};
  // The arm angles in degrees above horizontal, when the kinematics have them (Rotary Delta: arms A, B, C)
  bool has_arms = false;
  glm::vec3 arm_angles_deg {};

  // TPARA: the base, shoulder and elbow-motor angles in degrees (theta, phi, psi), as Marlin's scara.cpp names them
  bool has_arm_joints = false;
  glm::vec3 arm_joints_deg {};

  // Where the bed probe's tip is, when the kinematics know (SCARA, whose probe turns with the arm)
  bool has_probe_tip = false;
  glm::vec3 probe_tip {};

  // Signed filament moved so far by each E stepper (mm). A mixing extruder has several steppers for its one extruder.
  std::vector<double> e_stepper_mm {};
  std::vector<double> extruder {};   // Travel of each extruder (mm)

  std::vector<glm::vec3> hardware_offset {};
  std::vector<std::shared_ptr<VirtualPrinter::Component>> steppers;
  kinematic_state state{};
  std::function<void(kinematic_state&)> on_kinematic_update;
};

class CartesianKinematicSystem : public KinematicSystem {
public:
  CartesianKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update);
  virtual void ui_widget() override;
  virtual void kinematic_update() override;
};

class CoreXYKinematicSystem : public KinematicSystem {
public:
  CoreXYKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update);
  virtual void ui_widget() override;
  virtual void kinematic_update() override;
};

class CoreXZKinematicSystem : public KinematicSystem {
public:
  CoreXZKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update);
  virtual void ui_widget() override;
  virtual void kinematic_update() override;
};

class CoreYZKinematicSystem : public KinematicSystem {
public:
  CoreYZKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update);
  virtual void ui_widget() override;
  virtual void kinematic_update() override;
};

class CoreYXKinematicSystem : public KinematicSystem {
public:
  CoreYXKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update);
  virtual void ui_widget() override;
  virtual void kinematic_update() override;
};

class CoreZXKinematicSystem : public KinematicSystem {
public:
  CoreZXKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update);
  virtual void ui_widget() override;
  virtual void kinematic_update() override;
};

class CoreZYKinematicSystem : public KinematicSystem {
public:
  CoreZYKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update);
  virtual void ui_widget() override;
  virtual void kinematic_update() override;
};

class DeltaKinematicSystem : public KinematicSystem {
public:
  DeltaKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update);
  virtual void ui_widget() override;
  virtual void kinematic_update() override;

  double delta_height = 200.0;
  double delta_radius = 124.0;
  double delta_diagonal_rod = 250.0;
  glm::vec2 delta_tower[3]{};
  glm::vec3 delta_tower_angle_trim{};
  glm::vec3 delta_radius_trim_tower{};
  glm::vec3 delta_diagonal_rod_trim{};
  glm::vec3 delta_diagonal_rod_2_tower{};

  glm::vec3 forward_kinematics(const double z1, const double z2, const double z3);
  void recalc_delta_settings();
};

// SCARA (Morgan / MP SCARA): the X and Y steppers turn the shoulder and elbow in degrees,
// the arm assembly rides Z. Same math as Marlin's module/scara.cpp.
class ScaraKinematicSystem : public KinematicSystem {
public:
  ScaraKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update);
  virtual void ui_widget() override;
  virtual void kinematic_update() override;

  // Joint angles in degrees from the stepper positions: shoulder (theta) and elbow (psi, relative to the proximal arm)
  glm::vec2 joint_angles() const;
};

// Hanging plotter (POLARGRAPH): the X and Y steppers let out the left and right belts, and the pen hangs where the
// two meet. The machine is what's built and measured (motor spacing, belt let out when the limit switch trips), which
// starts out matching the Marlin configuration. Marlin's idea of it (M665) can differ, and then the drawing is
// distorted as it would be on the wall.
class PolargraphKinematicSystem : public KinematicSystem {
public:
  PolargraphKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update);
  virtual void ui_widget() override;
  virtual void kinematic_update() override;
  virtual bool apply(const agent::JsonValue& body, std::string& error) override;
  virtual void serialize_machine(agent::JsonWriter& writer) const override;

  // Where the pen hangs with these belt lengths: X from the left motor, Y below the motors
  static glm::dvec2 hang(const double left, const double right, const double span);

  float span;                 // Between the motors (mm)
  glm::vec2 home_belt;        // Belt let out on each side where its limit switch trips (mm)
  float slack[2] {};          // Belt let out but not pulled straight (mm): the pen hangs from the other one
  glm::vec2 center, motors;   // Marlin XY midway between the motors, and the left motor

  bool switch_hit(const int side) const;
  float weight_drop(const int side) const;  // The counterweight's distance below its motor (mm)
};

// Polar (POLAR): the X stepper moves the tool along a radius, the Y stepper turns the table (degrees)
class PolarKinematicSystem : public KinematicSystem {
public:
  PolarKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update);
  virtual void ui_widget() override;
  virtual void kinematic_update() override;
  glm::vec2 joints() const;   // Radius (mm) and table angle (degrees)
  static glm::vec2 home();    // ...where Marlin's home position is
  bool index_hit() const;     // The table's index mark is at its switch. It comes around on every turn.
};
// Rotary Delta ("delta robot"): the X, Y and Z steppers turn arms A, B and C in degrees, positive upward.
// A pair of rods joins each arm's elbow to the effector. Same math as Marlin's module/rotary_delta.cpp,
// with the geometry of the configuration: this is the machine as built, so M665 changes (what Marlin
// believes) don't alter it.
#if ENABLED(ROTARY_DELTA)
  class RotaryDeltaKinematicSystem : public KinematicSystem {
  public:
    RotaryDeltaKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update);
    virtual void ui_widget() override;
    virtual void kinematic_update() override;

    // Arm angles in degrees from the stepper positions
    glm::vec3 arm_angles() const;

    // The angle of each arm at its endstop: ROTARY_DELTA_HOME_ANGLE plus ROTARY_DELTA_ANGLE_TRIM
    static glm::vec3 endstop_angles();

    // Nozzle position (Marlin native XYZ) for the given arm angles
    static glm::vec3 forward_kinematics(const glm::vec3 angles_deg);
  };
#endif

// TPARA (AXEL_TPARA): a parallelogram robot arm. The X stepper turns the base (theta), the Y stepper the
// shoulder (phi, the upper arm above horizontal), and the Z stepper the elbow's parallelogram link (psi,
// which is phi plus the angle between the arms). The tool flange stays level. Same geometry as Marlin's
// module/scara.cpp, with the arm lengths and offsets of the configuration: this is the machine as built.
#if ENABLED(AXEL_TPARA)
  class TparaKinematicSystem : public KinematicSystem {
  public:
    TparaKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update);
    virtual void ui_widget() override;
    virtual void kinematic_update() override;

    // Joint angles (theta, phi, psi) in degrees from the stepper positions
    glm::vec3 joints() const;

    // The joint angles with the tool at Marlin's home position, where the endstops are
    static glm::vec3 home_joints();

    // Tool point (Marlin native XYZ) for the given joint angles
    static glm::vec3 tool_point(const glm::vec3 joints_deg);
  };
#endif
