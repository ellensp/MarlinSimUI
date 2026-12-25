#include <cmath>

#include <imgui.h>

#include "KinematicSystem.h"
#include "../agent/json.h"

#include <src/inc/MarlinConfig.h>
#include "../scara_frame.h"
#include "FilamentChanger.h"
#include "ExtruderColors.h"
#include "ExternalInterrupts.h"
#include "Cutter.h"
#include "Pen.h"
#include <src/module/motion.h> // motion.hotend_offset
#if HAS_BED_PROBE
  #include <src/module/probe.h> // probe.offset (M851)
#endif

// How far up an unhomed machine's Z may start. Normally anywhere in the lower eighth of its travel. A belt
// printer's Z is endless (the CR-30 example sets Z_MAX_POS 20000000), which would start the belt millions of
// mm from its endstop and make G28 effectively never finish.
#if ENABLED(BELTPRINTER)
  constexpr int z_start_span = 100;
#else
  constexpr int z_start_span = (int)((Z_MAX_POS / 8) - Z_MIN_POS);
#endif

constexpr float steps_per_unit[] = DEFAULT_AXIS_STEPS_PER_UNIT;

static glm::vec3 extruder_color(const size_t i) { return ExtruderColors::color_of(i); }

// Effectors placed from a hotend: a machine with no hotend (a laser or spindle) places its one tool like hotend 0
constexpr size_t effector_hotends = HOTENDS > 0 ? HOTENDS : 1;

// One simulated E stepper per EXTRUDER, except a MIXING_EXTRUDER, which is one extruder driving MIXING_STEPPERS steppers
#if ENABLED(MIXING_EXTRUDER)
  constexpr size_t e_stepper_count = MIXING_STEPPERS;
#else
  constexpr size_t e_stepper_count = EXTRUDERS;
#endif

constexpr bool extruder_invert_dir[e_stepper_count] = {
#ifdef INVERT_E0_DIR
  INVERT_E0_DIR,
#endif
#ifdef INVERT_E1_DIR
  INVERT_E1_DIR,
#endif
#ifdef INVERT_E2_DIR
  INVERT_E2_DIR,
#endif
#ifdef INVERT_E3_DIR
  INVERT_E3_DIR,
#endif
#ifdef INVERT_E4_DIR
  INVERT_E4_DIR,
#endif
#ifdef INVERT_E5_DIR
  INVERT_E5_DIR,
#endif
#ifdef INVERT_E6_DIR
  INVERT_E6_DIR,
#endif
#ifdef INVERT_E7_DIR
  INVERT_E7_DIR,
#endif
};

constexpr bool distinct_e_factors =
#ifdef DISTINCT_E_FACTORS
true;
#else
false;
#endif

#if ENABLED(MIXING_EXTRUDER)
  #define SIM_E_STEPPERS MIXING_STEPPERS
#else
  #define SIM_E_STEPPERS EXTRUDERS
#endif

enum AxisIndex {
  X,
  #if HAS_X2_STEPPER
    X2,
  #endif
  Y,
  #if HAS_Y2_STEPPER
    Y2,
  #endif
  #if NUM_Z_STEPPERS > 0
    Z,
  #endif
  #if NUM_Z_STEPPERS > 1
    Z2,
  #endif
  #if NUM_Z_STEPPERS > 2
    Z3,
  #endif
  #if NUM_Z_STEPPERS > 3
    Z4,
  #endif
  #if SIM_E_STEPPERS > 0
    E0,
  #endif
  #if SIM_E_STEPPERS > 1
    E1,
  #endif
  #if SIM_E_STEPPERS > 2
    E2,
  #endif
  #if SIM_E_STEPPERS > 3
    E3,
  #endif
  #if SIM_E_STEPPERS > 4
    E4,
  #endif
  #if SIM_E_STEPPERS > 5
    E5,
  #endif
  #if SIM_E_STEPPERS > 6
    E6,
  #endif
  #if SIM_E_STEPPERS > 7
    E7,
  #endif
  COUNT
};

// Let the filament changer see the button axis and color the extrusion, the cutter follow the tool, then tell the visualisation
void KinematicSystem::notify_update() {
  FilamentChanger::observe(state.position - world_from_native);
  ExtruderColors::observe(e_stepper_mm);
  FilamentChanger::apply_colors(state);
  Cutter::observe(state.position - world_from_native);   // Where the laser or spindle is cutting
  Pen::observe(state.position - world_from_native);      // ...or the pen drawing
  on_kinematic_update(state);
  ExternalInterrupts::sample();   // The move may have tripped an endstop or probe
}

void KinematicSystem::serialize(agent::JsonWriter& writer) const {
  // Ground truth: the simulated effector position derived from actual stepper
  // counts, not Marlin's belief about where it is. This is the distinction that
  // makes the agent interface useful for bug hunting.
  writer.begin_object();

  const glm::vec3 w = world_from_native;   // Reported in Marlin's frame

  writer.key("position");
  writer.begin_object();
  writer.member("x", state.position.x - w.x);
  writer.member("y", state.position.y - w.y);
  writer.member("z", state.position.z - w.z);
  writer.end_object();

  writer.key("effectors");
  writer.begin_array();
  for (auto const& effector : state.effector_position) {
    writer.begin_object();
    writer.key("position");
    writer.begin_object();
    writer.member("x", effector.position.x - w.x);
    writer.member("y", effector.position.y - w.y);
    writer.member("z", effector.position.z - w.z);
    writer.member("e", effector.position.w);
    writer.end_object();
    writer.key("stepper_position");
    writer.begin_object();
    writer.member("x", effector.stepper_position.x);
    writer.member("y", effector.stepper_position.y);
    writer.member("z", effector.stepper_position.z);
    writer.end_object();
    writer.end_object();
  }
  writer.end_array();

  if (has_joints) {
    writer.key("joints");
    writer.begin_object();
    #if ENABLED(POLAR)
      writer.member("radius", joint_angles_deg.x);
      writer.member("theta", joint_angles_deg.y);
    #else
      writer.member("theta", joint_angles_deg.x);
      writer.member("psi", joint_angles_deg.y);
    #endif
    writer.end_object();
  }

  if (has_belts) {
    writer.key("belts");
    writer.begin_object();
    writer.member("left", belt_mm.x);
    writer.member("right", belt_mm.y);
    serialize_machine(writer);
    writer.end_object();
  }

  if (has_arms) {
    writer.key("arms");
    writer.begin_object();
    writer.member("a", arm_angles_deg.x);
    writer.member("b", arm_angles_deg.y);
    writer.member("c", arm_angles_deg.z);
    writer.end_object();
  }

  if (has_arm_joints) {
    writer.key("joints");
    writer.begin_object();
    writer.member("theta", arm_joints_deg.x);
    writer.member("phi", arm_joints_deg.y);
    writer.member("psi", arm_joints_deg.z);
    writer.end_object();
  }

  if (has_probe_tip) {
    writer.key("probe_tip");
    writer.begin_object();
    writer.member("x", probe_tip.x - w.x);
    writer.member("y", probe_tip.y - w.y);
    writer.member("z", probe_tip.z - w.z);
    writer.end_object();
  }

  writer.key("steppers");
  writer.begin_array();
  for (auto const& stepper : steppers)
    if (stepper) writer.value(stepper->name);
  writer.end_array();

  writer.end_object();
}

void KinematicSystem::collect_steppers() {
  steppers.push_back(add_component<StepperDriver>("StepperX", X_ENABLE_PIN, X_DIR_PIN, X_STEP_PIN, [this](){ this->kinematic_update(); }));
  #if HAS_X2_STEPPER
    steppers.push_back(add_component<StepperDriver>("StepperX2", X2_ENABLE_PIN, X2_DIR_PIN, X2_STEP_PIN, [this](){ this->kinematic_update(); }));
  #endif
  steppers.push_back(add_component<StepperDriver>("StepperY", Y_ENABLE_PIN, Y_DIR_PIN, Y_STEP_PIN, [this](){ this->kinematic_update(); }));
  #if HAS_Y2_STEPPER
    steppers.push_back(add_component<StepperDriver>("StepperY2", Y2_ENABLE_PIN, Y2_DIR_PIN, Y2_STEP_PIN, [this](){ this->kinematic_update(); }));
  #endif
  #if NUM_Z_STEPPERS > 0
    steppers.push_back(add_component<StepperDriver>("StepperZ", Z_ENABLE_PIN, Z_DIR_PIN, Z_STEP_PIN, [this](){ this->kinematic_update(); }));
  #endif
  #if NUM_Z_STEPPERS > 1
    steppers.push_back(add_component<StepperDriver>("StepperZ2", Z2_ENABLE_PIN, Z2_DIR_PIN, Z2_STEP_PIN, [this](){ this->kinematic_update(); }));
  #endif
  #if NUM_Z_STEPPERS > 2
    steppers.push_back(add_component<StepperDriver>("StepperZ3", Z3_ENABLE_PIN, Z3_DIR_PIN, Z3_STEP_PIN, [this](){ this->kinematic_update(); }));
  #endif
  #if NUM_Z_STEPPERS > 3
    steppers.push_back(add_component<StepperDriver>("StepperZ4", Z4_ENABLE_PIN, Z4_DIR_PIN, Z4_STEP_PIN, [this](){ this->kinematic_update(); }));
  #endif
  #if SIM_E_STEPPERS > 0
    steppers.push_back(add_component<StepperDriver>("StepperE0", E0_ENABLE_PIN, E0_DIR_PIN, E0_STEP_PIN, [this](){ this->kinematic_update(); }));
  #endif
  #if SIM_E_STEPPERS > 1
    steppers.push_back(add_component<StepperDriver>("StepperE1", E1_ENABLE_PIN, E1_DIR_PIN, E1_STEP_PIN, [this](){ this->kinematic_update(); }));
  #endif
  #if SIM_E_STEPPERS > 2
    steppers.push_back(add_component<StepperDriver>("StepperE2", E2_ENABLE_PIN, E2_DIR_PIN, E2_STEP_PIN, [this](){ this->kinematic_update(); }));
  #endif
  #if SIM_E_STEPPERS > 3
    steppers.push_back(add_component<StepperDriver>("StepperE3", E3_ENABLE_PIN, E3_DIR_PIN, E3_STEP_PIN, [this](){ this->kinematic_update(); }));
  #endif
  #if SIM_E_STEPPERS > 4
    steppers.push_back(add_component<StepperDriver>("StepperE4", E4_ENABLE_PIN, E4_DIR_PIN, E4_STEP_PIN, [this](){ this->kinematic_update(); }));
  #endif
  #if SIM_E_STEPPERS > 5
    steppers.push_back(add_component<StepperDriver>("StepperE5", E5_ENABLE_PIN, E5_DIR_PIN, E5_STEP_PIN, [this](){ this->kinematic_update(); }));
  #endif
  #if SIM_E_STEPPERS > 6
    steppers.push_back(add_component<StepperDriver>("StepperE6", E6_ENABLE_PIN, E6_DIR_PIN, E6_STEP_PIN, [this](){ this->kinematic_update(); }));
  #endif
  #if SIM_E_STEPPERS > 7
    steppers.push_back(add_component<StepperDriver>("StepperE7", E7_ENABLE_PIN, E7_DIR_PIN, E7_STEP_PIN, [this](){ this->kinematic_update(); }));
  #endif
  // One effector (nozzle) per extruder. A mixing extruder has many steppers but one nozzle.
  for (size_t i = 0; i < effector_count; ++i) state.effector_position.push_back({});
}

// Filament pushed by each E stepper (mm), and from that the travel of each extruder (a mixing extruder's travel
// is the sum of its steppers, since the mix proportions add up to the whole move).
void KinematicSystem::collect_extruders() {
  e_stepper_mm.clear();
  #if SIM_E_STEPPERS > 0
    for (size_t i = 0; i < e_stepper_count; ++i)
      e_stepper_mm.push_back(std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::E0 + i])->steps() / steps_per_unit[3 + (i * distinct_e_factors)] * (((extruder_invert_dir[i] * 2) - 1) * -1.0));
  #endif
  extruder.clear();
  #if ENABLED(MIXING_EXTRUDER)
    double total = 0;
    for (const double mm : e_stepper_mm) total += mm;
    extruder.push_back(total);
  #else
    extruder = e_stepper_mm;
  #endif
  if (extruder.empty()) extruder.push_back(0.0);   // No extruder: the one tool never extrudes
}

CartesianKinematicSystem::CartesianKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update) : KinematicSystem(on_kinematic_update) {
  collect_steppers();

  srand(time(0));
  hardware_offset.push_back(glm::vec3{
    (rand() % (int)((X_MAX_POS / 4) - X_MIN_POS)) + X_MIN_POS,
    (rand() % (int)((Y_MAX_POS / 4) - Y_MIN_POS)) + Y_MIN_POS,
    (rand() % z_start_span) + Z_MIN_POS
  });

  #if ENABLED(DUAL_X_CARRIAGE)
    // The second carriage powers up somewhere short of its (X max) endstop.
    // It shares Y and Z with the first carriage, so only X is used.
    hardware_offset.push_back(glm::vec3{ dxc_x2_endstop() - 10 - rand() % 40, 0, 0 });
  #endif

}

// Physical offset of hotend h's nozzle, live from Marlin's motion.hotend_offset so M218,
// M501 (EEPROM), G425 and the LCD all move the simulated nozzle and the rendered hotend.
glm::vec3 hotend_offset_mm(const size_t h) {
  #if HOTENDS > 1
    if (h < HOTENDS) {
      const xyz_pos_t& o = motion.hotend_offset[h];
      return { float(o.x), float(o.y), float(o.z) };
    }
  #else
    UNUSED(h);
  #endif
  return {};
}

void CartesianKinematicSystem::kinematic_update() {
  auto carriage = glm::vec3{
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::X])->steps() / steps_per_unit[0] * (((INVERT_X_DIR * 2) - 1) * -1.0),
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Y])->steps() / steps_per_unit[1] * (((INVERT_Y_DIR * 2) - 1) * -1.0),
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Z])->steps() / steps_per_unit[2] * (((INVERT_Z_DIR * 2) - 1) * -1.0)
  };

  collect_extruders();

#ifdef SINGLENOZZLE
  for (size_t i = 0; i < EXTRUDERS; ++i) {
    state.effector_position[i] = {carriage, glm::vec4(hardware_offset[0] + hotend_offset_mm(0), 0.0f) + glm::vec4(carriage, extruder[i]), extruder_color(i)};
  }
#elif ENABLED(DUAL_X_CARRIAGE)
  // IDEX: T0 rides the X carriage, and every other tool rides the X2 carriage, as in Marlin
  // (X_APPLY_STEP drives X2 for any extruder but 0). Both carriages share Y and Z. Marlin uses
  // hotend_offset[1].x as the X2 home position, not an offset, so X2 tools only take Y/Z offsets.
  const glm::vec3 carriage2 {
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::X2])->steps() / steps_per_unit[0] * (((INVERT_X2_DIR * 2) - 1) * -1.0),
    carriage.y,
    carriage.z
  };
  const glm::vec3 base2 { hardware_offset[1].x, hardware_offset[0].y, hardware_offset[0].z };
  state.effector_position[0] = {carriage, glm::vec4(hardware_offset[0], 0.0f) + glm::vec4(carriage, extruder[0]), extruder_color(0)};
  for (size_t i = 1; i < EXTRUDERS; ++i) {
    const glm::vec3 yz { 0, i < HOTENDS ? hotend_offset_mm(i).y : 0.0f, i < HOTENDS ? hotend_offset_mm(i).z : 0.0f };
    state.effector_position[i] = {carriage2, glm::vec4(base2 + yz, 0.0f) + glm::vec4(carriage2, extruder[i]), extruder_color(i)};
  }
#else
  for (size_t i = 0; i < effector_hotends; ++i) {
    state.effector_position[i] = {carriage, glm::vec4(hardware_offset[0], 0.0f) + glm::vec4(hotend_offset_mm(i), 0.0f) + glm::vec4(carriage, extruder[i]), extruder_color(i)};
  }
#endif

  state.position = state.effector_position[0].position;
  notify_update();
}

void CartesianKinematicSystem::ui_widget() {
  if (state.effector_position.size() > 0) {
    auto value = state.effector_position[0].position.x;
    if (ImGui::SliderFloat("X Position(mm)", &value, X_MIN_POS, X_MAX_POS)) {
      hardware_offset[0].x = value - state.effector_position[0].stepper_position.x;
      kinematic_update();
    }

    #if ENABLED(DUAL_X_CARRIAGE)
      value = state.effector_position[1].position.x;
      if (ImGui::SliderFloat("X2 Position(mm)", &value, X2_MIN_POS, dxc_x2_endstop())) {
        hardware_offset[1].x = value - state.effector_position[1].stepper_position.x;
        kinematic_update();
      }
    #endif

    value = state.effector_position[0].position.y;
    if (ImGui::SliderFloat("Y Position(mm)",  &value, Y_MIN_POS, Y_MAX_POS)) {
      hardware_offset[0].y = value - state.effector_position[0].stepper_position.y;
      kinematic_update();
          }
    value = state.effector_position[0].position.z;
    if (ImGui::SliderFloat("Z Position(mm)",  &value, Z_MIN_POS, Z_MAX_POS)) {
      hardware_offset[0].z = value - state.effector_position[0].stepper_position.z;
      kinematic_update();
    }
  }
}

CoreXYKinematicSystem::CoreXYKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update) : KinematicSystem(on_kinematic_update) {
  collect_steppers();

  srand(time(0));
  hardware_offset.push_back(glm::vec3{
    (rand() % (int)((X_MAX_POS / 4) - X_MIN_POS)) + X_MIN_POS,
    (rand() % (int)((Y_MAX_POS / 4) - Y_MIN_POS)) + Y_MIN_POS,
    (rand() % z_start_span) + Z_MIN_POS
  });
}

void CoreXYKinematicSystem::kinematic_update() {
  // In CoreXY:
  // X motor moves: +X+Y (A motor)
  // Y motor moves: +X-Y (B motor)
  // Therefore: X = (A + B) / 2, Y = (A - B) / 2

  auto stepperA = std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::X])->steps() / steps_per_unit[0] * (((INVERT_X_DIR * 2) - 1) * -1.0);
  auto stepperB = std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Y])->steps() / steps_per_unit[1] * (((INVERT_Y_DIR * 2) - 1) * -1.0);

  auto carriage = glm::vec3{
    (stepperA + stepperB) / 2.0,  // X position
    (stepperA - stepperB) / 2.0,  // Y position
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Z])->steps() / steps_per_unit[2] * (((INVERT_Z_DIR * 2) - 1) * -1.0)
  };

  collect_extruders();

  for (size_t i = 0; i < effector_hotends; ++i) {
    state.effector_position[i] = {carriage, glm::vec4(hardware_offset[0], 0.0f) + glm::vec4(hotend_offset_mm(i), 0.0f) + glm::vec4(carriage, extruder[i]), extruder_color(i)};
  }

  state.position = state.effector_position[0].position;
  notify_update();
}

void CoreXYKinematicSystem::ui_widget() {
  if (state.effector_position.size() > 0) {
    auto value = state.effector_position[0].position.x;
    if (ImGui::SliderFloat("X Position(mm)", &value, X_MIN_POS, X_MAX_POS)) {
      hardware_offset[0].x = value - state.effector_position[0].stepper_position.x;
      kinematic_update();
    }

    value = state.effector_position[0].position.y;
    if (ImGui::SliderFloat("Y Position(mm)",  &value, Y_MIN_POS, Y_MAX_POS)) {
      hardware_offset[0].y = value - state.effector_position[0].stepper_position.y;
      kinematic_update();
          }
    value = state.effector_position[0].position.z;
    if (ImGui::SliderFloat("Z Position(mm)",  &value, Z_MIN_POS, Z_MAX_POS)) {
      hardware_offset[0].z = value - state.effector_position[0].stepper_position.z;
      kinematic_update();
    }
  }
}

// CoreXZ: X motor = X+Z, Z motor = X-Z
CoreXZKinematicSystem::CoreXZKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update) : KinematicSystem(on_kinematic_update) {
  collect_steppers();

  srand(time(0));
  hardware_offset.push_back(glm::vec3{
    (rand() % (int)((X_MAX_POS / 4) - X_MIN_POS)) + X_MIN_POS,
    (rand() % (int)((Y_MAX_POS / 4) - Y_MIN_POS)) + Y_MIN_POS,
    (rand() % z_start_span) + Z_MIN_POS
  });
}

void CoreXZKinematicSystem::kinematic_update() {
  // In CoreXZ: X motor moves X+Z, Z motor moves X-Z
  // Therefore: X = (A + C) / 2, Z = (A - C) / 2

  auto stepperA = std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::X])->steps() / steps_per_unit[0] * (((INVERT_X_DIR * 2) - 1) * -1.0);
  auto stepperC = std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Z])->steps() / steps_per_unit[2] * (((INVERT_Z_DIR * 2) - 1) * -1.0);

  auto carriage = glm::vec3{
    (stepperA + stepperC) / 2.0,  // X position
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Y])->steps() / steps_per_unit[1] * (((INVERT_Y_DIR * 2) - 1) * -1.0),
    (stepperA - stepperC) / 2.0   // Z position
  };

  collect_extruders();

  for (size_t i = 0; i < effector_hotends; ++i) {
    state.effector_position[i] = {carriage, glm::vec4(hardware_offset[0], 0.0f) + glm::vec4(hotend_offset_mm(i), 0.0f) + glm::vec4(carriage, extruder[i]), extruder_color(i)};
  }

  state.position = state.effector_position[0].position;
  notify_update();
}

void CoreXZKinematicSystem::ui_widget() {
  if (state.effector_position.size() > 0) {
    auto value = state.effector_position[0].position.x;
    if (ImGui::SliderFloat("X Position(mm)", &value, X_MIN_POS, X_MAX_POS)) {
      hardware_offset[0].x = value - state.effector_position[0].stepper_position.x;
      kinematic_update();
    }
    value = state.effector_position[0].position.y;
    if (ImGui::SliderFloat("Y Position(mm)",  &value, Y_MIN_POS, Y_MAX_POS)) {
      hardware_offset[0].y = value - state.effector_position[0].stepper_position.y;
      kinematic_update();
    }
    value = state.effector_position[0].position.z;
    if (ImGui::SliderFloat("Z Position(mm)",  &value, Z_MIN_POS, Z_MAX_POS)) {
      hardware_offset[0].z = value - state.effector_position[0].stepper_position.z;
      kinematic_update();
    }
  }
}

// CoreYZ: Y motor = Y+Z, Z motor = Y-Z
CoreYZKinematicSystem::CoreYZKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update) : KinematicSystem(on_kinematic_update) {
  collect_steppers();

  srand(time(0));
  hardware_offset.push_back(glm::vec3{
    (rand() % (int)((X_MAX_POS / 4) - X_MIN_POS)) + X_MIN_POS,
    (rand() % (int)((Y_MAX_POS / 4) - Y_MIN_POS)) + Y_MIN_POS,
    (rand() % z_start_span) + Z_MIN_POS
  });
}

void CoreYZKinematicSystem::kinematic_update() {
  // In CoreYZ: Y motor moves Y+Z, Z motor moves Y-Z
  // Therefore: Y = (B + C) / 2, Z = (B - C) / 2

  auto stepperB = std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Y])->steps() / steps_per_unit[1] * (((INVERT_Y_DIR * 2) - 1) * -1.0);
  auto stepperC = std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Z])->steps() / steps_per_unit[2] * (((INVERT_Z_DIR * 2) - 1) * -1.0);

  auto carriage = glm::vec3{
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::X])->steps() / steps_per_unit[0] * (((INVERT_X_DIR * 2) - 1) * -1.0),
    (stepperB + stepperC) / 2.0,  // Y position
    (stepperB - stepperC) / 2.0   // Z position
  };

  collect_extruders();

  for (size_t i = 0; i < effector_hotends; ++i) {
    state.effector_position[i] = {carriage, glm::vec4(hardware_offset[0], 0.0f) + glm::vec4(hotend_offset_mm(i), 0.0f) + glm::vec4(carriage, extruder[i]), extruder_color(i)};
  }

  state.position = state.effector_position[0].position;
  notify_update();
}

void CoreYZKinematicSystem::ui_widget() {
  if (state.effector_position.size() > 0) {
    auto value = state.effector_position[0].position.x;
    if (ImGui::SliderFloat("X Position(mm)", &value, X_MIN_POS, X_MAX_POS)) {
      hardware_offset[0].x = value - state.effector_position[0].stepper_position.x;
      kinematic_update();
    }
    value = state.effector_position[0].position.y;
    if (ImGui::SliderFloat("Y Position(mm)",  &value, Y_MIN_POS, Y_MAX_POS)) {
      hardware_offset[0].y = value - state.effector_position[0].stepper_position.y;
      kinematic_update();
    }
    value = state.effector_position[0].position.z;
    if (ImGui::SliderFloat("Z Position(mm)",  &value, Z_MIN_POS, Z_MAX_POS)) {
      hardware_offset[0].z = value - state.effector_position[0].stepper_position.z;
      kinematic_update();
    }
  }
}

// CoreYX: Y motor = Y+X, X motor = Y-X (reversed CoreXY)
CoreYXKinematicSystem::CoreYXKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update) : KinematicSystem(on_kinematic_update) {
  collect_steppers();

  srand(time(0));
  hardware_offset.push_back(glm::vec3{
    (rand() % (int)((X_MAX_POS / 4) - X_MIN_POS)) + X_MIN_POS,
    (rand() % (int)((Y_MAX_POS / 4) - Y_MIN_POS)) + Y_MIN_POS,
    (rand() % z_start_span) + Z_MIN_POS
  });
}

void CoreYXKinematicSystem::kinematic_update() {
  // In CoreYX: Y motor moves Y+X, X motor moves Y-X
  // Therefore: Y = (B + A) / 2, X = (B - A) / 2

  auto stepperA = std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::X])->steps() / steps_per_unit[0] * (((INVERT_X_DIR * 2) - 1) * -1.0);
  auto stepperB = std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Y])->steps() / steps_per_unit[1] * (((INVERT_Y_DIR * 2) - 1) * -1.0);

  auto carriage = glm::vec3{
    (stepperB - stepperA) / 2.0,  // X position
    (stepperB + stepperA) / 2.0,  // Y position
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Z])->steps() / steps_per_unit[2] * (((INVERT_Z_DIR * 2) - 1) * -1.0)
  };

  collect_extruders();

  for (size_t i = 0; i < effector_hotends; ++i) {
    state.effector_position[i] = {carriage, glm::vec4(hardware_offset[0], 0.0f) + glm::vec4(hotend_offset_mm(i), 0.0f) + glm::vec4(carriage, extruder[i]), extruder_color(i)};
  }

  state.position = state.effector_position[0].position;
  notify_update();
}

void CoreYXKinematicSystem::ui_widget() {
  if (state.effector_position.size() > 0) {
    auto value = state.effector_position[0].position.x;
    if (ImGui::SliderFloat("X Position(mm)", &value, X_MIN_POS, X_MAX_POS)) {
      hardware_offset[0].x = value - state.effector_position[0].stepper_position.x;
      kinematic_update();
    }
    value = state.effector_position[0].position.y;
    if (ImGui::SliderFloat("Y Position(mm)",  &value, Y_MIN_POS, Y_MAX_POS)) {
      hardware_offset[0].y = value - state.effector_position[0].stepper_position.y;
      kinematic_update();
    }
    value = state.effector_position[0].position.z;
    if (ImGui::SliderFloat("Z Position(mm)",  &value, Z_MIN_POS, Z_MAX_POS)) {
      hardware_offset[0].z = value - state.effector_position[0].stepper_position.z;
      kinematic_update();
    }
  }
}

// CoreZX: Z motor = Z+X, X motor = Z-X (reversed CoreXZ)
CoreZXKinematicSystem::CoreZXKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update) : KinematicSystem(on_kinematic_update) {
  collect_steppers();

  srand(time(0));
  hardware_offset.push_back(glm::vec3{
    (rand() % (int)((X_MAX_POS / 4) - X_MIN_POS)) + X_MIN_POS,
    (rand() % (int)((Y_MAX_POS / 4) - Y_MIN_POS)) + Y_MIN_POS,
    (rand() % z_start_span) + Z_MIN_POS
  });
}

void CoreZXKinematicSystem::kinematic_update() {
  // In CoreZX: Z motor moves Z+X, X motor moves Z-X
  // Therefore: Z = (C + A) / 2, X = (C - A) / 2

  auto stepperA = std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::X])->steps() / steps_per_unit[0] * (((INVERT_X_DIR * 2) - 1) * -1.0);
  auto stepperC = std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Z])->steps() / steps_per_unit[2] * (((INVERT_Z_DIR * 2) - 1) * -1.0);

  auto carriage = glm::vec3{
    (stepperC - stepperA) / 2.0,  // X position
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Y])->steps() / steps_per_unit[1] * (((INVERT_Y_DIR * 2) - 1) * -1.0),
    (stepperC + stepperA) / 2.0   // Z position
  };

  collect_extruders();

  for (size_t i = 0; i < effector_hotends; ++i) {
    state.effector_position[i] = {carriage, glm::vec4(hardware_offset[0], 0.0f) + glm::vec4(hotend_offset_mm(i), 0.0f) + glm::vec4(carriage, extruder[i]), extruder_color(i)};
  }

  state.position = state.effector_position[0].position;
  notify_update();
}

void CoreZXKinematicSystem::ui_widget() {
  if (state.effector_position.size() > 0) {
    auto value = state.effector_position[0].position.x;
    if (ImGui::SliderFloat("X Position(mm)", &value, X_MIN_POS, X_MAX_POS)) {
      hardware_offset[0].x = value - state.effector_position[0].stepper_position.x;
      kinematic_update();
    }
    value = state.effector_position[0].position.y;
    if (ImGui::SliderFloat("Y Position(mm)",  &value, Y_MIN_POS, Y_MAX_POS)) {
      hardware_offset[0].y = value - state.effector_position[0].stepper_position.y;
      kinematic_update();
    }
    value = state.effector_position[0].position.z;
    if (ImGui::SliderFloat("Z Position(mm)",  &value, Z_MIN_POS, Z_MAX_POS)) {
      hardware_offset[0].z = value - state.effector_position[0].stepper_position.z;
      kinematic_update();
    }
  }
}

// CoreZY: Z motor = Z+Y, Y motor = Z-Y (reversed CoreYZ)
CoreZYKinematicSystem::CoreZYKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update) : KinematicSystem(on_kinematic_update) {
  collect_steppers();

  srand(time(0));
  hardware_offset.push_back(glm::vec3{
    (rand() % (int)((X_MAX_POS / 4) - X_MIN_POS)) + X_MIN_POS,
    (rand() % (int)((Y_MAX_POS / 4) - Y_MIN_POS)) + Y_MIN_POS,
    (rand() % z_start_span) + Z_MIN_POS
  });
}

void CoreZYKinematicSystem::kinematic_update() {
  // In CoreZY: Z motor moves Z+Y, Y motor moves Z-Y
  // Therefore: Z = (C + B) / 2, Y = (C - B) / 2

  auto stepperB = std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Y])->steps() / steps_per_unit[1] * (((INVERT_Y_DIR * 2) - 1) * -1.0);
  auto stepperC = std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Z])->steps() / steps_per_unit[2] * (((INVERT_Z_DIR * 2) - 1) * -1.0);

  auto carriage = glm::vec3{
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::X])->steps() / steps_per_unit[0] * (((INVERT_X_DIR * 2) - 1) * -1.0),
    (stepperC - stepperB) / 2.0,  // Y position
    (stepperC + stepperB) / 2.0   // Z position
  };

  collect_extruders();

  for (size_t i = 0; i < effector_hotends; ++i) {
    state.effector_position[i] = {carriage, glm::vec4(hardware_offset[0], 0.0f) + glm::vec4(hotend_offset_mm(i), 0.0f) + glm::vec4(carriage, extruder[i]), extruder_color(i)};
  }

  state.position = state.effector_position[0].position;
  notify_update();
}

void CoreZYKinematicSystem::ui_widget() {
  if (state.effector_position.size() > 0) {
    auto value = state.effector_position[0].position.x;
    if (ImGui::SliderFloat("X Position(mm)", &value, X_MIN_POS, X_MAX_POS)) {
      hardware_offset[0].x = value - state.effector_position[0].stepper_position.x;
      kinematic_update();
    }
    value = state.effector_position[0].position.y;
    if (ImGui::SliderFloat("Y Position(mm)",  &value, Y_MIN_POS, Y_MAX_POS)) {
      hardware_offset[0].y = value - state.effector_position[0].stepper_position.y;
      kinematic_update();
    }
    value = state.effector_position[0].position.z;
    if (ImGui::SliderFloat("Z Position(mm)",  &value, Z_MIN_POS, Z_MAX_POS)) {
      hardware_offset[0].z = value - state.effector_position[0].stepper_position.z;
      kinematic_update();
    }
  }
}

enum DeltaAxis {
  A_AXIS_IDX,
  B_AXIS_IDX,
  C_AXIS_IDX
};

// Stolen from Marlin Firmware delta.cpp
void DeltaKinematicSystem::recalc_delta_settings() {
  //constexpr abc_float_t trt = DELTA_RADIUS_TRIM_TOWER;
  delta_tower[A_AXIS_IDX] = { std::cos(glm::radians(210.0 + delta_tower_angle_trim.x)) * (delta_radius + delta_radius_trim_tower.x), // front left tower
                          std::sin(glm::radians(210.0 + delta_tower_angle_trim.x)) * (delta_radius + delta_radius_trim_tower.x) };
  delta_tower[B_AXIS_IDX] = { std::cos(glm::radians(330.0 + delta_tower_angle_trim.y)) * (delta_radius + delta_radius_trim_tower.y), // front right tower
                          std::sin(glm::radians(330.0 + delta_tower_angle_trim.y)) * (delta_radius + delta_radius_trim_tower.y) };
  delta_tower[C_AXIS_IDX] = { std::cos(glm::radians( 90.0 + delta_tower_angle_trim.z)) * (delta_radius + delta_radius_trim_tower.z), // back middle tower
                          std::sin(glm::radians( 90.0 + delta_tower_angle_trim.z)) * (delta_radius + delta_radius_trim_tower.z) };
  delta_diagonal_rod_2_tower = { std::pow(delta_diagonal_rod + delta_diagonal_rod_trim.x, 2),
                                 std::pow(delta_diagonal_rod + delta_diagonal_rod_trim.y, 2),
                                 std::pow(delta_diagonal_rod + delta_diagonal_rod_trim.z, 2) };
}

glm::vec3 DeltaKinematicSystem::forward_kinematics(const double z1, const double z2, const double z3) {

  // Create a vector in old coordinates along x axis of new coordinate
  const double p12[3] = { delta_tower[B_AXIS_IDX].x - delta_tower[A_AXIS_IDX].x,
                          delta_tower[B_AXIS_IDX].y - delta_tower[A_AXIS_IDX].y,
                          z2 - z1 };

  // Get the reciprocal of Magnitude of vector.
  const double d2 = std::pow(p12[0], 2) + std::pow(p12[1], 2) + std::pow(p12[2], 2), inv_d = 1.0 / std::sqrt(d2);

  // Create unit vector by multiplying by the inverse of the magnitude.
  const double ex[3] = { p12[0] * inv_d,
                         p12[1] * inv_d,
                         p12[2] * inv_d };

  // Get the vector from the origin of the new system to the third point.
  const double p13[3] = { delta_tower[C_AXIS_IDX].x - delta_tower[A_AXIS_IDX].x,
                          delta_tower[C_AXIS_IDX].y - delta_tower[A_AXIS_IDX].y,
                          z3 - z1 };

  // Use the dot product to find the component of this vector on the X axis.
  const double i = ex[0] * p13[0] + ex[1] * p13[1] + ex[2] * p13[2];

  // Create a vector along the x axis that represents the x component of p13.
  const double iex[3] = { ex[0] * i,
                          ex[1] * i,
                          ex[2] * i };

  // Subtract the X component from the original vector leaving only Y. We use the
  // variable that will be the unit vector after we scale it.
  double ey[3] = { p13[0] - iex[0],
                   p13[1] - iex[1],
                   p13[2] - iex[2] };

  // The magnitude and the inverse of the magnitude of Y component
  const double j2 = std::pow(ey[0], 2) + std::pow(ey[1], 2) + std::pow(ey[2], 2), inv_j = 1.0 / std::sqrt(j2);

  // Convert to a unit vector
  ey[0] *= inv_j;
  ey[1] *= inv_j;
  ey[2] *= inv_j;

  // The cross product of the unit x and y is the unit z
  // double[] ez = vectorCrossProd(ex, ey);
  const double ez[3] = {
    ex[1] * ey[2] - ex[2] * ey[1],
    ex[2] * ey[0] - ex[0] * ey[2],
    ex[0] * ey[1] - ex[1] * ey[0]
  };

  // We now have the d, i and j values defined in Wikipedia.
  // Plug them into the equations defined in Wikipedia for Xnew, Ynew and Znew
  const double Xnew = (delta_diagonal_rod_2_tower.x - delta_diagonal_rod_2_tower.y + d2) * inv_d * 0.5;
  const double Ynew = ((delta_diagonal_rod_2_tower.x - delta_diagonal_rod_2_tower.z + std::pow(i, 2) + j2) * 0.5 - i * Xnew) * inv_j;
  const double Znew = std::sqrt(delta_diagonal_rod_2_tower.x - (std::pow(Xnew, 2) + std::pow(Ynew, 2)));

  // Start from the origin of the old coordinates and add vectors in the
  // old coords that represent the Xnew, Ynew and Znew to find the point
  // in the old system.
  return glm::vec3{ delta_tower[A_AXIS_IDX].x + ex[0] * Xnew + ey[0] * Ynew - ez[0] * Znew,
                    delta_tower[A_AXIS_IDX].y + ex[1] * Xnew + ey[1] * Ynew - ez[1] * Znew,
                    z1 + ex[2] * Xnew + ey[2] * Ynew - ez[2] * Znew
  };
}

DeltaKinematicSystem::DeltaKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update) : KinematicSystem(on_kinematic_update) {

  #ifdef DELTA_HEIGHT
    delta_height = DELTA_HEIGHT;
  #endif
  #ifdef DELTA_RADIUS
    delta_radius = DELTA_RADIUS;
  #endif
  #ifdef DELTA_DIAGONAL_ROD
    delta_diagonal_rod = DELTA_DIAGONAL_ROD;
  #endif

  collect_steppers();

  // Marlin's XY is centered on the bed and the simulator's bed starts at 0,0.
  // The agent interface, cutter, pen and filament changer take positions in Marlin's frame.
  world_from_native = { X_BED_SIZE * 0.5f - (X_CENTER), Y_BED_SIZE * 0.5f - (Y_CENTER), 0 };

  recalc_delta_settings();
  // The rails' zero is the carriage height with the nozzle tip on the bed at the center,
  // where each arm spans DELTA_RADIUS horizontally: sqrt(rod^2 - radius^2) above the bed.
  const double rail_zero = std::sqrt(std::max(0.0, delta_diagonal_rod * delta_diagonal_rod - delta_radius * delta_radius));
  hardware_offset.push_back(glm::vec3(rail_zero));
}

void DeltaKinematicSystem::kinematic_update() {
  auto carriage = glm::vec3{
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::X])->steps() / steps_per_unit[0] * (((INVERT_X_DIR * 2) - 1) * -1.0),
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Y])->steps() / steps_per_unit[1] * (((INVERT_Y_DIR * 2) - 1) * -1.0),
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Z])->steps() / steps_per_unit[2] * (((INVERT_Z_DIR * 2) - 1) * -1.0),
  };

  collect_extruders();

  auto cartesian_pos = forward_kinematics(hardware_offset[0].x + carriage.x, hardware_offset[0].y + carriage.y, hardware_offset[0].z + carriage.z) + world_from_native;

#ifdef SINGLENOZZLE
  for (size_t i = 0; i < EXTRUDERS; ++i) {
    state.effector_position[i] = {carriage, glm::vec4(cartesian_pos, extruder[i]), extruder_color(i)};
  }
#else
  for (size_t i = 0; i < effector_hotends; ++i) {
    state.effector_position[i] = {carriage, glm::vec4(hotend_offset_mm(i), 0.0f) + glm::vec4(cartesian_pos, extruder[i]), extruder_color(i)};
  }
#endif

  state.position = state.effector_position[0].position;
  notify_update();
}

void DeltaKinematicSystem::ui_widget() {
  auto value = hardware_offset[0].x + state.effector_position[0].stepper_position.x;
  if (ImGui::SliderFloat("Stepper(A) Position (mm)", &value, -100, delta_height + 100)) {
    hardware_offset[0].x = value - state.effector_position[0].stepper_position.x;
    kinematic_update();
  }
  value = hardware_offset[0].y + state.effector_position[0].stepper_position.y;
  if (ImGui::SliderFloat("Stepper(B) Position (mm)",  &value, -100, delta_height + 100)) {
    hardware_offset[0].y = value - state.effector_position[0].stepper_position.y;
    kinematic_update();
  }
  value = hardware_offset[0].z + state.effector_position[0].stepper_position.z;
  if (ImGui::SliderFloat("Stepper(C) Position (mm)",  &value, -100, delta_height + 100)) {
    hardware_offset[0].z = value - state.effector_position[0].stepper_position.z;
    kinematic_update();
  }
  ImGui::Text("Stepper Position:");
  ImGui::Text("x: %f", state.effector_position[0].stepper_position.x);
  ImGui::Text("y: %f", state.effector_position[0].stepper_position.y);
  ImGui::Text("z: %f", state.effector_position[0].stepper_position.z);
  ImGui::Text("Cartesian Position:");
  ImGui::Text("x: %f", state.effector_position[0].position.x);
  ImGui::Text("y: %f", state.effector_position[0].position.y);
  ImGui::Text("z: %f", state.effector_position[0].position.z);
}

#if ENABLED(SCARA)

//
// SCARA: the A (X) stepper is the shoulder angle theta. The B (Y) stepper is
// psi + theta * SCARA_CROSSTALK_FACTOR, where psi is the elbow angle relative to the
// proximal arm (0 = straight). See forward_kinematics / inverse_kinematics in Marlin's
// module/scara.cpp. The arm is built from the shoulder, which is fixed in the world (see scara_frame.h): the
// tip is where the arms put it, whatever SCARA_OFFSET is. The agent interface reports it in Marlin's frame.
//
ScaraKinematicSystem::ScaraKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update) : KinematicSystem(on_kinematic_update) {
  collect_steppers();
  world_from_native = { scara_frame::shift_x, scara_frame::shift_y, 0 };
  // Power up with each joint 30 degrees short of its endstop (and Z low), so G28 moves every
  // joint. A real switch is at the end of travel, so a joint can't start beyond it: the
  // homing bump would find the switch already closed and latch home early.
  #ifdef SCARA_HOME_THETA
    constexpr float home_a = SCARA_HOME_THETA, home_b = SCARA_HOME_PSI + SCARA_HOME_THETA * float(SCARA_CROSSTALK_FACTOR);
  #else
    constexpr float home_a = 0, home_b = 0;
  #endif
  hardware_offset.push_back(glm::vec3{ home_a - X_HOME_DIR * 30, home_b - Y_HOME_DIR * 30, Z_MAX_POS * 0.25f });
}

glm::vec2 ScaraKinematicSystem::joint_angles() const {
  const auto& s = state.effector_position[0].stepper_position;
  const float a = hardware_offset[0].x + s.x, b = hardware_offset[0].y + s.y;
  return { a, b - a * float(SCARA_CROSSTALK_FACTOR) };
}

void ScaraKinematicSystem::kinematic_update() {
  const glm::vec3 joint {
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::X])->steps() / steps_per_unit[0] * (((INVERT_X_DIR * 2) - 1) * -1.0),
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Y])->steps() / steps_per_unit[1] * (((INVERT_Y_DIR * 2) - 1) * -1.0),
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Z])->steps() / steps_per_unit[2] * (((INVERT_Z_DIR * 2) - 1) * -1.0)
  };

  collect_extruders();

  const float a = hardware_offset[0].x + joint.x,
              psi = hardware_offset[0].y + joint.y - a * float(SCARA_CROSSTALK_FACTOR),
              t1 = glm::radians(a), t2 = glm::radians(a + psi);
  const glm::vec3 nozzle {
    scara_frame::shoulder_x + SCARA_LINKAGE_1 * std::cos(t1) + SCARA_LINKAGE_2 * std::cos(t2),
    scara_frame::shoulder_y + SCARA_LINKAGE_1 * std::sin(t1) + SCARA_LINKAGE_2 * std::sin(t2),
    hardware_offset[0].z + joint.z
  };

  has_joints = true;
  joint_angles_deg = { a, psi };

  // Every hotend is bolted to the forearm: its offset from T0 is in the forearm's frame (X to the right of the
  // arm's direction, Y toward its tip), so it turns with the arm. T0's tip is the arm's tool point.
  const float turn = t2 - 1.57079632679f, c = std::cos(turn), s = std::sin(turn);
  for (size_t i = 0; i < effector_hotends; ++i) {
    const glm::vec3 o = hotend_offset_mm(i) - hotend_offset_mm(0);
    const glm::vec3 tip { nozzle.x + o.x * c - o.y * s, nozzle.y + o.x * s + o.y * c, nozzle.z };
    state.effector_position[i] = {joint, glm::vec4(tip, extruder[i]), extruder_color(i)};
  }

  // The probe is bolted to the forearm too, at the M851 offset from T0 in the forearm's frame
  #if HAS_BED_PROBE && DISABLED(NOZZLE_AS_PROBE)
    has_probe_tip = true;
    probe_tip = { nozzle.x + float(probe.offset.x) * c - float(probe.offset.y) * s,
                  nozzle.y + float(probe.offset.x) * s + float(probe.offset.y) * c,
                  nozzle.z + float(probe.offset.z) };
  #endif

  state.position = state.effector_position[0].position;
  notify_update();
}

void ScaraKinematicSystem::ui_widget() {
  const glm::vec2 j = joint_angles();
  float value = j.x;
  if (ImGui::SliderFloat("Shoulder (theta, deg)", &value, -180, 180)) {
    hardware_offset[0].x = value - state.effector_position[0].stepper_position.x;
    kinematic_update();
  }
  value = hardware_offset[0].y + state.effector_position[0].stepper_position.y;
  if (ImGui::SliderFloat("Elbow stepper (deg)", &value, -360, 360)) {
    hardware_offset[0].y = value - state.effector_position[0].stepper_position.y;
    kinematic_update();
  }
  value = hardware_offset[0].z + state.effector_position[0].stepper_position.z;
  if (ImGui::SliderFloat("Z (mm)", &value, -10, Z_MAX_POS + 10)) {
    hardware_offset[0].z = value - state.effector_position[0].stepper_position.z;
    kinematic_update();
  }
  ImGui::Text("Theta: %.2f  Psi: %.2f", j.x, j.y);
  ImGui::Text("Cartesian Position:");
  ImGui::Text("x: %f", state.effector_position[0].position.x);
  ImGui::Text("y: %f", state.effector_position[0].position.y);
  ImGui::Text("z: %f", state.effector_position[0].position.z);
}

#endif // SCARA

#if ENABLED(POLARGRAPH)

//
// Hanging plotter: a motor at each top corner, and the pen on two belts between them. Each stepper position is the
// length of belt from its motor to the pen, so Marlin homes by letting each belt out to its limit switch. The motors
// are at the top corners of Marlin's draw area (see inverse_kinematics in Marlin's module/polargraph.cpp).
//
// The world is the bed's (0..X_BED_SIZE, 0..Y_BED_SIZE), stood up against a wall by the viewport.
//
PolargraphKinematicSystem::PolargraphKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update) : KinematicSystem(on_kinematic_update) {
  collect_steppers();
  center = { (X_MIN_POS + X_MAX_POS) * 0.5f, Y_MAX_POS };
  span = X_MAX_POS - (X_MIN_POS);
  motors = { center.x - span * 0.5f, center.y };
  world_from_native = { X_BED_SIZE * 0.5f - (X_CENTER), Y_BED_SIZE * 0.5f - (Y_CENTER), 0 };

  // A switch at the end of the belt trips with the whole belt out. Homing the other way, it's wherever Marlin says home is.
  const float dx[2] = { X_HOME_POS - motors.x, motors.x + span - (X_HOME_POS) }, dy = motors.y - (Y_HOME_POS);
  home_belt = { X_HOME_DIR > 0 ? float(POLARGRAPH_MAX_BELT_LEN) : std::hypot(dx[0], dy),
                Y_HOME_DIR > 0 ? float(POLARGRAPH_MAX_BELT_LEN) : std::hypot(dx[1], dy) };

  // Power up with the pen hanging somewhere around the middle
  srand(time(0));
  const float x = span * (0.35f + 0.3f * (rand() % 100) / 100.0f), y = Y_BED_SIZE * (0.4f + 0.2f * (rand() % 100) / 100.0f);
  hardware_offset.push_back(glm::vec3{ std::hypot(x, y), std::hypot(span - x, y), rand() % 10 });
  has_belts = true;
}

glm::dvec2 PolargraphKinematicSystem::hang(const double left, const double right, const double span) {
  if (left + right <= span)                                         // Stretched straight between the motors (they would stall)
    return { span * left / std::max(left + right, 1e-6), 0 };
  const double x = (left * left - right * right + span * span) / (2 * span);
  if (x < 0)    return { 0, left };                                 // The right belt is slack: straight down from the left motor
  if (x > span) return { span, right };                             // ...and the other way around
  return { x, std::sqrt(std::max(0.0, left * left - x * x)) };
}

void PolargraphKinematicSystem::kinematic_update() {
  const glm::dvec3 moved {
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::X])->steps() / steps_per_unit[0] * (((INVERT_X_DIR * 2) - 1) * -1.0),
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Y])->steps() / steps_per_unit[1] * (((INVERT_Y_DIR * 2) - 1) * -1.0),
    #if NUM_Z_STEPPERS > 0
      std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Z])->steps() / steps_per_unit[2] * (((INVERT_Z_DIR * 2) - 1) * -1.0)
    #else
      0.0
    #endif
  };
  collect_extruders();

  const double left = std::max(0.0, hardware_offset[0].x + moved.x), right = std::max(0.0, hardware_offset[0].y + moved.y);
  motors.x = center.x - span * 0.5f;
  const glm::dvec2 at = hang(left, right, span);
  belt_mm = { left, right };
  slack[0] = std::max(0.0, left - std::hypot(at.x, at.y));
  slack[1] = std::max(0.0, right - std::hypot(span - at.x, at.y));

  const glm::vec3 pen = glm::vec3(motors.x + at.x, motors.y - at.y, hardware_offset[0].z + moved.z) + world_from_native;
  for (size_t i = 0; i < effector_count; ++i)
    state.effector_position[i] = { glm::vec3(moved), glm::vec4(pen, extruder[i]), extruder_color(i) };

  state.position = state.effector_position[0].position;
  notify_update();
}

bool PolargraphKinematicSystem::switch_hit(const int side) const {
  const bool to_max = side ? Y_HOME_DIR > 0 : X_HOME_DIR > 0;
  return to_max ? belt_mm[side] >= home_belt[side] : belt_mm[side] <= home_belt[side];
}

// Belt let out to the pen is belt taken in from the counterweight, which reaches its motor as the belt runs out
float PolargraphKinematicSystem::weight_drop(const int side) const {
  constexpr float at_end = 45;
  const float whole = (side ? Y_HOME_DIR > 0 : X_HOME_DIR > 0) ? home_belt[side] : std::max(home_belt[side], float(POLARGRAPH_MAX_BELT_LEN));
  return std::max(0.0f, at_end + whole - belt_mm[side]);
}

void PolargraphKinematicSystem::serialize_machine(agent::JsonWriter& w) const {
  w.member("home_left", home_belt.x);
  w.member("home_right", home_belt.y);
  w.member("span", span);
  w.member("slack_left", slack[0]);
  w.member("slack_right", slack[1]);
}

// Change the machine: {"span": mm} between the motors, {"home_left"/"home_right": mm} of belt where the limit switches trip.
// {"left"/"right": mm} slips a belt to this length without the stepper knowing.
bool PolargraphKinematicSystem::apply(const agent::JsonValue& body, std::string& error) {
  bool applied = false;
  auto number = [&](const char* key, const float lo, const float hi, std::function<void(float)> set) {
    double v;
    if (!body.get_double(key, v)) return true;
    if (!(v >= lo && v <= hi)) { error = std::string("'") + key + "' must be " + std::to_string(lo) + " to " + std::to_string(hi); return false; }
    set(float(v)); applied = true; return true;
  };
  if (!number("span", 50, 10000, [&](const float v) { span = v; })) return false;
  if (!number("home_left", 1, 10000, [&](const float v) { home_belt.x = v; })) return false;
  if (!number("home_right", 1, 10000, [&](const float v) { home_belt.y = v; })) return false;
  if (!number("left", 0, 10000, [&](const float v) { hardware_offset[0].x += v - belt_mm.x; })) return false;
  if (!number("right", 0, 10000, [&](const float v) { hardware_offset[0].y += v - belt_mm.y; })) return false;
  if (applied) kinematic_update();
  else error = "expected 'span', 'home_left', 'home_right', 'left' or 'right'";
  return applied;
}

void PolargraphKinematicSystem::ui_widget() {
  const char* const names[2] = { "Left Belt", "Right Belt" };
  bool changed = false;
  for (int i = 0; i < 2; ++i) {
    float value = belt_mm[i];
    if (ImGui::SliderFloat(names[i], &value, 0, std::max(home_belt[i], float(POLARGRAPH_MAX_BELT_LEN)), "%.1f mm")) {
      hardware_offset[0][i] += value - belt_mm[i];   // The belt slips: the stepper doesn't know
      changed = true;
    }
  }
  if (slack[0] > 0.5f || slack[1] > 0.5f) ImGui::Text("Slack: left %.1f, right %.1f mm", slack[0], slack[1]);
  ImGui::Separator();
  ImGui::TextUnformatted("The machine as built (Marlin's is M665)");
  changed |= ImGui::DragFloat("Motor Spacing", &span, 0.5f, 50, 10000, "%.1f mm");
  ImGui::DragFloat("Left Belt at Switch", &home_belt.x, 0.5f, 1, 10000, "%.1f mm");
  ImGui::DragFloat("Right Belt at Switch", &home_belt.y, 0.5f, 1, 10000, "%.1f mm");
  if (changed) kinematic_update();
  const glm::vec3 p = state.position - world_from_native;
  ImGui::Text("Pen: X%.2f Y%.2f", p.x, p.y);
}

#endif // POLARGRAPH

#if ENABLED(POLAR)

//
// Polar: the tool moves on a straight rail over a turning table. It draws on the table, so its position is given in
// the table's own frame, which is Marlin's: at radius r and table angle theta, the tool is over (r, theta) of the table.
// POLAR_CENTER_OFFSET is how far the rail passes to the side of the table's center.
//
PolarKinematicSystem::PolarKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update) : KinematicSystem(on_kinematic_update) {
  collect_steppers();
  world_from_native = { X_BED_SIZE * 0.5f - (X_CENTER), Y_BED_SIZE * 0.5f - (Y_CENTER), 0 };
  // Power up short of the endstops, so G28 moves each axis
  const glm::vec2 h = home();
  hardware_offset.push_back(glm::vec3{ X_HOME_DIR > 0 ? h.x * 0.5f : h.x + 20, h.y - Y_HOME_DIR * 40, Z_MAX_POS * 0.1f });
  has_joints = true;
}

glm::vec2 PolarKinematicSystem::home() {
  return { std::hypot(float(X_HOME_POS), float(Y_HOME_POS)), glm::degrees(std::atan2(float(Y_HOME_POS), float(X_HOME_POS))) };
}

glm::vec2 PolarKinematicSystem::joints() const { return joint_angles_deg; }

// The mark is 10 degrees wide, beginning at the home angle in the homing direction
bool PolarKinematicSystem::index_hit() const {
  const float past = (joint_angles_deg.y - home().y) * (Y_HOME_DIR > 0 ? 1 : -1);
  return past - 360.0f * std::floor(past / 360.0f) <= 10.0f;
}

void PolarKinematicSystem::kinematic_update() {
  const glm::vec3 joint {
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::X])->steps() / steps_per_unit[0] * (((INVERT_X_DIR * 2) - 1) * -1.0),
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Y])->steps() / steps_per_unit[1] * (((INVERT_Y_DIR * 2) - 1) * -1.0),
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Z])->steps() / steps_per_unit[2] * (((INVERT_Z_DIR * 2) - 1) * -1.0)
  };
  collect_extruders();

  const float r = hardware_offset[0].x + joint.x, theta = hardware_offset[0].y + joint.y,
              t = glm::radians(theta), c = std::cos(t), s = std::sin(t);
  joint_angles_deg = { r, theta };

  // The rail is along the world's +X and the table is turned back by theta, so turn the tool forward onto the table
  for (size_t i = 0; i < effector_count; ++i) {
    const glm::vec3 o = hotend_offset_mm(i);
    const glm::vec2 at { r + o.x, o.y - float(POLAR_CENTER_OFFSET) };
    const glm::vec3 tip = glm::vec3(at.x * c - at.y * s, at.x * s + at.y * c, hardware_offset[0].z + joint.z + o.z) + world_from_native;
    state.effector_position[i] = { joint, glm::vec4(tip, extruder[i]), extruder_color(i) };
  }

  state.position = state.effector_position[0].position;
  notify_update();
}

void PolarKinematicSystem::ui_widget() {
  float value = joint_angles_deg.x;
  if (ImGui::SliderFloat("Radius (mm)", &value, -float(PRINTABLE_RADIUS), float(PRINTABLE_RADIUS))) {
    hardware_offset[0].x += value - joint_angles_deg.x;
    kinematic_update();
  }
  value = joint_angles_deg.y;
  if (ImGui::SliderFloat("Table (deg)", &value, -720, 720)) {
    hardware_offset[0].y += value - joint_angles_deg.y;
    kinematic_update();
  }
  value = state.position.z;
  if (ImGui::SliderFloat("Z (mm)", &value, Z_MIN_POS, Z_MAX_POS)) {
    hardware_offset[0].z += value - state.position.z;
    kinematic_update();
  }
  const glm::vec3 p = state.position - world_from_native;
  ImGui::Text("On the table: X%.2f Y%.2f", p.x, p.y);
}

#endif // POLAR

#if ENABLED(ROTARY_DELTA)

//
// Rotary Delta: each stepper turns one arm, in degrees above horizontal. The arms stand around the bed
// center like a Delta's towers: A at 210 degrees, B at 330, C at 90. The effector is where three spheres
// meet, each with the radius of a rod and centered on an elbow moved inward by the effector radius.
// See forward_kinematics in Marlin's module/rotary_delta.cpp. The simulator's bed starts at 0,0, so the
// world position is the native one plus half the bed. The agent interface reports it in Marlin's frame.
//
RotaryDeltaKinematicSystem::RotaryDeltaKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update) : KinematicSystem(on_kinematic_update) {
  collect_steppers();
  world_from_native = { X_BED_SIZE / 2, Y_BED_SIZE / 2, 0 };
  // Power up with each arm a different distance below its endstop, so G28 turns every arm
  // and the arms reach their switches one after another.
  hardware_offset.push_back(endstop_angles() - glm::vec3(30, 24, 36));
}

glm::vec3 RotaryDeltaKinematicSystem::endstop_angles() {
  constexpr float trim[3] = ROTARY_DELTA_ANGLE_TRIM;
  return glm::vec3(ROTARY_DELTA_HOME_ANGLE) + glm::vec3(trim[0], trim[1], trim[2]);
}

glm::vec3 RotaryDeltaKinematicSystem::arm_angles() const {
  return hardware_offset[0] + state.effector_position[0].stepper_position;
}

glm::vec3 RotaryDeltaKinematicSystem::forward_kinematics(const glm::vec3 angles_deg) {
  constexpr double arm_offset = double(ROTARY_DELTA_BASE_RADIUS) - double(ROTARY_DELTA_EFFECTOR_RADIUS),
                   upper = ROTARY_DELTA_UPPER_ARM, lower = ROTARY_DELTA_LOWER_ARM;
  constexpr double arm_direction[3] = { 210, 330, 90 };

  // Elbows, moved inward by the effector radius
  glm::dvec3 p[3];
  for (int i = 0; i < 3; ++i) {
    const double a = glm::radians(double(angles_deg[i])), d = glm::radians(arm_direction[i]),
                 r = arm_offset + upper * std::cos(a);
    p[i] = { r * std::cos(d), r * std::sin(d), double(ROTARY_DELTA_HEIGHT) + upper * std::sin(a) };
  }

  // Trilateration with three equal radii: the lower of the two points where the spheres meet
  const glm::dvec3 p12 = p[1] - p[0], p13 = p[2] - p[0];
  const double d = glm::length(p12);
  const glm::dvec3 ex = p12 / d;
  const double i = glm::dot(ex, p13);
  const glm::dvec3 ey_long = p13 - i * ex;
  const double j = glm::length(ey_long);
  const glm::dvec3 ey = ey_long / j, ez = glm::cross(ex, ey);
  const double x = d * 0.5,
               y = ((i * i + j * j) * 0.5 - i * x) / j,
               z = std::sqrt(std::max(0.0, lower * lower - x * x - y * y));
  return glm::vec3(p[0] + ex * x + ey * y - ez * z);
}

void RotaryDeltaKinematicSystem::kinematic_update() {
  const glm::vec3 joint {
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::X])->steps() / steps_per_unit[0] * (((INVERT_X_DIR * 2) - 1) * -1.0),
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Y])->steps() / steps_per_unit[1] * (((INVERT_Y_DIR * 2) - 1) * -1.0),
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Z])->steps() / steps_per_unit[2] * (((INVERT_Z_DIR * 2) - 1) * -1.0)
  };

  collect_extruders();

  has_arms = true;
  arm_angles_deg = hardware_offset[0] + joint;

  const glm::vec3 nozzle = forward_kinematics(arm_angles_deg) + world_from_native;

  // The effector stays level, so every hotend keeps its offset from T0
  #ifdef SINGLENOZZLE
    for (size_t i = 0; i < EXTRUDERS; ++i)
      state.effector_position[i] = {joint, glm::vec4(nozzle, extruder[i]), extruder_color(i)};
  #else
    for (size_t i = 0; i < effector_hotends; ++i)
      state.effector_position[i] = {joint, glm::vec4(hotend_offset_mm(i), 0.0f) + glm::vec4(nozzle, extruder[i]), extruder_color(i)};
  #endif

  state.position = state.effector_position[0].position;
  notify_update();
}

void RotaryDeltaKinematicSystem::ui_widget() {
  static const char* const label[3] = { "Arm A (deg)", "Arm B (deg)", "Arm C (deg)" };
  for (int i = 0; i < 3; ++i) {
    float value = hardware_offset[0][i] + state.effector_position[0].stepper_position[i];
    if (ImGui::SliderFloat(label[i], &value, -90, 90)) {
      hardware_offset[0][i] = value - state.effector_position[0].stepper_position[i];
      kinematic_update();
    }
  }
  ImGui::Text("Cartesian Position:");
  ImGui::Text("x: %f", state.effector_position[0].position.x - world_from_native.x);
  ImGui::Text("y: %f", state.effector_position[0].position.y - world_from_native.y);
  ImGui::Text("z: %f", state.effector_position[0].position.z);
}

#endif // ROTARY_DELTA

#if ENABLED(AXEL_TPARA)

//
// TPARA: the arm stands on the floor beside the bed, at -TPARA_OFFSET in Marlin's XY. Seen from the side
// the upper arm rises from the shoulder at phi and the forearm runs back down from the elbow against the
// direction of psi, so the wrist is at L1 cos(phi) - L2 cos(psi) out and L1 sin(phi) - L2 sin(psi) up
// from the shoulder. The tool hangs from the wrist, TPARA_TCP_OFFSET out along the arm's direction and
// down. See forward_kinematics and inverse_kinematics in Marlin's module/scara.cpp.
//
namespace tpara {
  constexpr double L1 = TPARA_LINKAGE_1, L2 = TPARA_LINKAGE_2, shoulder_z = TPARA_SHOULDER_AXIS_HEIGHT;

  // The tool is this far out from the wrist along the arm's direction, whatever the X and Y of the offset
  static double tool_out() { return std::hypot(double(TPARA_TCP_OFFSET_X), double(TPARA_TCP_OFFSET_Y)); }
}

TparaKinematicSystem::TparaKinematicSystem(std::function<void(kinematic_state&)> on_kinematic_update) : KinematicSystem(on_kinematic_update) {
  collect_steppers();
  world_from_native = { X_BED_SIZE * 0.5f - (X_CENTER), Y_BED_SIZE * 0.5f - (Y_CENTER), 0 };
  // Power up with each joint a different distance short of its endstop, so G28 moves every joint
  hardware_offset.push_back(home_joints() - glm::vec3(X_HOME_DIR * 20, Y_HOME_DIR * 15, Z_HOME_DIR * 25));
}

glm::vec3 TparaKinematicSystem::home_joints() {
  // Marlin's home position, less the workspace and tool offsets: the wrist, from the shoulder
  const double x = double(X_HOME_POS) + double(TPARA_OFFSET_X), y = double(Y_HOME_POS) + double(TPARA_OFFSET_Y),
               out = std::hypot(x, y) - tpara::tool_out(),
               up = double(Z_HOME_POS) + double(TPARA_OFFSET_Z) - double(TPARA_TCP_OFFSET_Z) - tpara::shoulder_z,
               rho2 = out * out + up * up,
               cg = (tpara::L1 * tpara::L1 + tpara::L2 * tpara::L2 - rho2) / (2.0 * tpara::L1 * tpara::L2),
               gamma = std::acos(glm::clamp(cg, -1.0, 1.0)),
               phi = std::atan2(up, out) + std::atan2(tpara::L2 * std::sin(gamma), tpara::L1 - tpara::L2 * cg);
  return { glm::degrees(std::atan2(y, x)), glm::degrees(phi), glm::degrees(phi + gamma) };
}

glm::vec3 TparaKinematicSystem::joints() const {
  return hardware_offset[0] + state.effector_position[0].stepper_position;
}

glm::vec3 TparaKinematicSystem::tool_point(const glm::vec3 joints_deg) {
  const double theta = glm::radians(double(joints_deg.x)), phi = glm::radians(double(joints_deg.y)), psi = glm::radians(double(joints_deg.z)),
               out = tpara::L1 * std::cos(phi) - tpara::L2 * std::cos(psi) + tpara::tool_out(),
               up = tpara::shoulder_z + tpara::L1 * std::sin(phi) - tpara::L2 * std::sin(psi) + double(TPARA_TCP_OFFSET_Z);
  return { out * std::cos(theta) - double(TPARA_OFFSET_X), out * std::sin(theta) - double(TPARA_OFFSET_Y), up - double(TPARA_OFFSET_Z) };
}

void TparaKinematicSystem::kinematic_update() {
  const glm::vec3 joint {
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::X])->steps() / steps_per_unit[0] * (((INVERT_X_DIR * 2) - 1) * -1.0),
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Y])->steps() / steps_per_unit[1] * (((INVERT_Y_DIR * 2) - 1) * -1.0),
    std::static_pointer_cast<StepperDriver>(steppers[AxisIndex::Z])->steps() / steps_per_unit[2] * (((INVERT_Z_DIR * 2) - 1) * -1.0)
  };

  collect_extruders();

  has_arm_joints = true;
  arm_joints_deg = hardware_offset[0] + joint;

  const glm::vec3 tool = tool_point(arm_joints_deg) + world_from_native;

  // Every hotend hangs from the level tool flange, at its offset from T0
  for (size_t i = 0; i < effector_hotends; ++i)
    state.effector_position[i] = {joint, glm::vec4(hotend_offset_mm(i) - hotend_offset_mm(0), 0.0f) + glm::vec4(tool, extruder[i]), extruder_color(i)};

  state.position = state.effector_position[0].position;
  notify_update();
}

void TparaKinematicSystem::ui_widget() {
  static const char* const label[3] = { "Base (theta, deg)", "Shoulder (phi, deg)", "Elbow link (psi, deg)" };
  for (int i = 0; i < 3; ++i) {
    float value = hardware_offset[0][i] + state.effector_position[0].stepper_position[i];
    if (ImGui::SliderFloat(label[i], &value, -360, 360)) {
      hardware_offset[0][i] = value - state.effector_position[0].stepper_position[i];
      kinematic_update();
    }
  }
  ImGui::Text("Cartesian Position:");
  ImGui::Text("x: %f", state.effector_position[0].position.x - world_from_native.x);
  ImGui::Text("y: %f", state.effector_position[0].position.y - world_from_native.y);
  ImGui::Text("z: %f", state.effector_position[0].position.z);
}

#endif // AXEL_TPARA
