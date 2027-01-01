#pragma once

//
// Procedural 3D printer models for the Viewport: Bedslinger, Cube (Z-bed), Delta, Rotary Delta and SCARA.
// Geometry is sized from the Marlin configuration and animated from the nozzle position.
//
// GL coordinates: X = Marlin X, Y = Marlin Z (up), Z = -Marlin Y.
//

#include <functional>
#include <memory>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/constants.hpp>
#include <glm/gtc/quaternion.hpp>

#include <atomic>
#include "renderer/renderer.h"

// Simple-geometry models size themselves from the Marlin config.
enum MachineType : uint8_t { MACHINE_BEDSLINGER, MACHINE_CUBE, MACHINE_DELTA, MACHINE_SCARA, MACHINE_BELT, MACHINE_TOOLCHANGER, MACHINE_PLOTTER, MACHINE_POLARGRAPH, MACHINE_POLAR, MACHINE_ROTARY_DELTA, MACHINE_TPARA, MACHINE_TYPE_COUNT };

// Placement of the moving parts for one frame
struct MachinePose {
  glm::vec3 nozzle {};        // Nozzle position in Marlin coordinates (mm), bed-relative
  glm::vec3 bed_offset {};    // World translation of the bed and everything printed on it (GL)
  glm::vec3 nozzle_world {};  // Nozzle position in world GL coordinates
  bool has_towers = false;    // Delta: 'towers' holds the simulated carriage heights
  glm::vec3 towers {};        // Delta: carriage heights (A, B, C) from the tower steppers
  glm::vec3 arms {};          // Rotary Delta: arm angles (A, B, C) in degrees above horizontal, from the arm steppers
  glm::vec3 tpara_joints {};  // TPARA: base, shoulder and elbow-link angles (theta, phi, psi) in degrees, from the joint steppers
  glm::vec2 scara_angles {};  // SCARA: direction of the upper arm and of the forearm (degrees CCW from Marlin +X)
  glm::vec3 x2_world {};      // IDEX: origin of the X2 carriage (its X, the X1 nozzle's height and depth)
  float probe_raise = 0;      // Bed probe lift above its deployed position (BLTouch stowed)
  glm::quat head_turn { 1, 0, 0, 0 }; // Belt printer: the tilt of the frame, applied to parts that turn with the toolhead
  glm::quat bed_turn { 1, 0, 0, 0 };  // How the bed and everything on it are turned (before bed_offset): a hanging plotter's paper
                                      // stands against the wall, and a polar machine's table turns
  float pen_height = 0;       // Plotters: pen tip above the paper (mm)
  int pen_held = 0;           // Pen changer: the pen on the carriage, or -1
  uint32_t pen_docked = 0;    // Pen changer: a bit for each occupied holder
  glm::vec2 motors[2] {};     // Hanging plotter: the left and right motors on the wall (world XY)
  glm::vec2 weight_drop {};   // Hanging plotter: how far each counterweight hangs below its motor (mm)

  // A point on the flat bed (GL: X, height, -Y) in the world
  glm::vec3 on_bed(const glm::vec3 p) const { return bed_turn * p + bed_offset; }
};

// Delta geometry, from the Marlin config (DELTA_RADIUS, DELTA_DIAGONAL_ROD,
// DELTA_HEIGHT, PRINTABLE_RADIUS). This is the simulated machine's physical
// build, so runtime M665 changes (Marlin's belief) intentionally don't alter it.
struct DeltaGeometry {
  float radius, diagonal_rod, height, printable_radius;
};

// Rotary Delta geometry, from the Marlin config (ROTARY_DELTA_BASE_RADIUS, _EFFECTOR_RADIUS, _UPPER_ARM,
// _LOWER_ARM, _HEIGHT, PRINTABLE_RADIUS). Like the Delta's, this is the machine as built.
struct RotaryDeltaGeometry {
  float base_radius, effector_radius, upper_arm, lower_arm, height, printable_radius;
};

// SCARA geometry, from the Marlin config: the two arm lengths (joint to joint, and elbow to
// tool) and the shoulder's position on the sim bed (Marlin XY, SCARA_OFFSET plus the bed center).
struct ScaraGeometry {
  float arm1, arm2;
  glm::vec2 shoulder;
};

// Set by --machine on the command line; MACHINE_TYPE_COUNT = use the Marlin config
extern MachineType machine_type_option;
// Set by --belt-angle: belt printer gantry tilt in degrees; 0 = the default (MachineModel::belt_default_tilt)
extern float belt_angle_option;
// Set by --bed-mount: how a toolchanger's bed is carried. 0 = by the layout's default, 1 = Z rods, 2 = central pillar
extern int bed_mount_option;
MachineType machine_type_from_name(const char* name); // MACHINE_TYPE_COUNT if unknown

// How the Cube-frame machines (Cube, Toolchanger) are put together. build_cube() reads only this, so each way of
// placing parts is one named field, set in one place (for_type). New variants add a field and a for_type rule.
struct CubeLayout {
  enum class Docks : uint8_t { None, Rear, Front };   // Where tools park: none (a plain Cube), or a side of the frame
  enum class BedMount : uint8_t { Rods, Pillar };     // Z rods and screws at the corners/sides, or one central pillar with a threaded rod

  Docks docks = Docks::None;
  BedMount bed_mount = BedMount::Rods;
  bool core = false;               // CoreXY/CoreYX: both XY motors in the back corners (else Cartesian: X motor at the back, Y motor on the gantry)
  bool whole_toolheads = false;    // Parked tools are whole toolheads (hotend, extruder motor, fan) rather than a hotend and its coupling block

  bool has_docks() const { return docks != Docks::None; }
  bool pillar() const { return bed_mount == BedMount::Pillar; }
  bool docks_front() const { return docks == Docks::Front; }

  // From the Marlin config. The dock side follows SWITCHING_TOOLHEAD_Y_POS: in the front half of the bed is the front.
  // Rear docks are hotend-only tools on a central pillar (E3D Toolchanger style) and front docks are whole toolheads
  // (Prusa XL style) on Z rods, unless --bed-mount says otherwise.
  static CubeLayout for_type(const MachineType type);
  static bool docks_at_front();   // The config's dock side (false without switching-toolhead options)
};

class MachineModel {
public:
  static const char* type_name(const MachineType type);
  static MachineType default_type();  // From the Marlin kinematics (DELTA, IS_CORE, ...)
  static bool is_available(const MachineType type); // DELTA builds: Delta only. ROTARY_DELTA: Rotary Delta only. SCARA: SCARA only. AXEL_TPARA: TPARA only. BELTPRINTER: Belt only. any SWITCHING_TOOLHEAD option: Toolchanger only. POLARGRAPH, POLAR and plotters (plotter.h): their own only. Otherwise: Bedslinger and Cube.
  static DeltaGeometry default_delta();
  static ScaraGeometry default_scara();
  static RotaryDeltaGeometry default_rotary_delta();

  // Belt printer (BELTPRINTER). Marlin Y moves the nozzle up a gantry tilted by belt_tilt_deg() from the belt,
  // and Marlin Z feeds the belt. Y = 0 is the tip on the belt; larger Y rises toward the exit end, so the tip is
  // Y*sin(tilt) above the belt and Y*cos(tilt) along it. Marlin +X points toward GL -x (the slicer mirrors X too).
  // This is the inverse of the slicer's machine-frame transform (OrcaSlicer MachineFrameTransform).
  static constexpr float belt_default_tilt = 45;       // Degrees between the belt and the gantry
  static float belt_tilt_deg();                        // --belt-angle, else belt_default_tilt
  static glm::mat3 belt_frame_rotation();              // Frame-local (X right, up, -Y back) to world
  static glm::vec3 belt_contact();                     // World position of the tip at X = 0, Y = 0
  static glm::vec3 belt_nozzle_world(const glm::vec3 marlin); // Tip in world GL, belt feed (Z) not applied

  // Toolchanger (SWITCHING_TOOLHEAD, MAGNETIC_ and ELECTROMAGNETIC_): a Cube whose tools park in docks at one end of Y, at the firmware's
  // SWITCHING_TOOLHEAD_X_POS[] and SWITCHING_TOOLHEAD_Y_POS. Its Z axis is one threaded rod beside a central pillar that
  // carries the bed (no smooth rods), so it is shallow, and the docks flank the middle. Each tool is a hotend (the usual
  // tinted heater block and nozzle) with a block for its coupling; it rides the carriage while it is the one grabbed, and
  // sits in its dock otherwise. The pickup and drop-off motion is followed for all three variants.
  static bool is_toolchanger();
  static glm::vec2 dock_xy(const int tool);          // Dock of a tool in bed-relative Marlin XY, in the carriage's frame
  // Tool on the carriage, or -1 while it is empty between a drop and a grab. Written on the simulation thread by
  // update_tool_holder() at every carriage position update (so a fast tool change is not missed between frames);
  // read on the UI thread.
  std::atomic<int> tool_held { 0 };
  // Tool bodies overlapping: a held tool against a parked one (footprints in Marlin XY, from the tools as built).
  // 'tool_collisions' counts each time a held tool starts overlapping a parked one; 'tool_colliding' is the current state.
  std::atomic<int> tool_collisions { 0 };
  std::atomic<bool> tool_colliding { false };
  std::atomic<float> tool_half_x { 13 }, tool_half_y { 13 };   // Half the width / depth of a tool's body
  void update_tool_holder(const glm::vec2 carriage);  // Carriage (T0 nozzle) position, bed-relative Marlin XY

  void build(const MachineType type, std::shared_ptr<renderer::ShaderProgram> program);
  void destroy();

  // Nozzle in Marlin coordinates; IDEX: X2 nozzle X; Polar: how far the table has turned (degrees)
  MachinePose pose(const glm::vec3 nozzle, const float x2 = 0, const float table_deg = 0) const;
  void update(const MachinePose& pose);
  void queue_render() const;                        // Add all parts to the render list
  void set_visible(const bool visible);

  // Hotends drawn on the carriage(s) / effector, one per HOTEND at motion.hotend_offset.
  // IDEX: T0 rides the X1 carriage and every other tool rides the X2 carriage, as in Marlin.
  static constexpr int max_hotends = 8;
  static int hotend_count();
  static int carriage_count();                       // 2 with DUAL_X_CARRIAGE, else 1
  static int carriage_of(const int h);               // Carriage carrying hotend h
  static glm::vec3 live_hotend_offset(const int h);  // GL offset of hotend h from its carriage origin, now
  glm::vec3 hotend_offset(const int h) const { return h > 0 && h < max_hotends ? hotend_layout[h] : glm::vec3(); } // As built
  bool layout_changed() const;                       // M218 / M851 / EEPROM moved a hotend or the probe: rebuild

  // Bed probe drawn on the (X1) carriage at the M851 offset (HAS_BED_PROBE, not NOZZLE_AS_PROBE).
  // A 6mm cylinder with its tip at the trigger point; a stowed BLTouch rides probe_stow_raise higher.
  static bool has_probe();
  // A laser accessory beside the hotend(s): a laser on a printer that keeps its hotend. It sits at the
  // laser offset (a sim setting, Cutter::offset) on the X1 carriage, which is sized to hold it.
  static bool has_laser_module();
  static glm::vec3 live_laser_offset();              // GL offset of the laser point from the nozzle, now
  // Laser accessory mount check, from the built geometry, once per build (see check_laser_mount)
  struct LaserMount { bool checked = false, attached = false, clear = false, aligned = false; float contact = 0, clearance = 0; };
  LaserMount laser_mount {};
  static glm::vec3 live_probe_offset();              // GL offset of the probe tip from the nozzle, now
  static constexpr float probe_radius = 3, probe_length = 36, probe_stow_raise = 7;

  // Z drives (lead screw + motor) of the Cube's bed, in Marlin XY: one per Z stepper (NUM_Z_STEPPERS).
  // With 2+ they are placed where the bed attaches, which Marlin describes with the G34 settings:
  // Z_STEPPER_ALIGN_STEPPER_XY (the screws themselves) if set, else the probe points of
  // Z_STEPPER_ALIGN_XY / Z_STEPPERS_ORIENTATION, pushed out past the nearest bed edge.
  // Independent Z steppers tilt the bed about these points.
  static std::vector<glm::vec2> z_drive_xy();

  // Per-frame look of hotend h's heater block and nozzle, applied by the lit shader:
  // tint.rgb blended in by tint.a, plus a 'glow' brightness for the active hotend.
  // dim: 1 normal, 0.5 half as bright (the dark phase of a thermal fault blink)
  void set_pen_color(const glm::vec3 color) { pen_tint = glm::vec4(color, 1.0f); }
  void set_dock_color(const int i, const glm::vec3 color) { dock_tint[i] = glm::vec4(color, 1.0f); }
  void set_hotend_look(const int h, const glm::vec4 tint, const float glow, const float dim=1);

  // World-space bounds of the machine at rest, for camera framing
  glm::vec3 bounds_min {}, bounds_max {};

  MachineType type = MACHINE_BEDSLINGER;
  DeltaGeometry delta = default_delta();
  ScaraGeometry scara = default_scara();
  RotaryDeltaGeometry rotary_delta = default_rotary_delta();
  bool visible = true;

private:
  using Animate = std::function<void(renderer::Mesh&, const MachinePose&)>;
  using Geometry = std::function<void(renderer::Buffer<renderer::vertex_data_t>&)>;
  struct Part {
    renderer::mesh_id_t mesh;
    Animate animate;
  };

  renderer::mesh_id_t add_part(Geometry geometry, Animate animate = nullptr, const bool in_bounds = true);
  // Shared by every printer type: each carriage / effector part calls add_cold_ends and
  // sizes itself with hotend_extent; add_hot_parts adds the tintable heater blocks.
  // carriage = -1 takes the extent of every hotend on every carriage.
  void hotend_extent(glm::vec3& lo, glm::vec3& hi, const int carriage = -1) const;
  void add_cold_ends(renderer::Buffer<renderer::vertex_data_t>& b, const int carriage = 0) const;
  void add_hot_parts(const bool turns = false);  // Heater block + nozzle of every hotend, each its own tintable mesh. turns: SCARA, offsets turn with the forearm
  // Bed probe (X1 carriage / effector): a bracket from the part's nearest point (carriage-local XZ)
  // at a height within [mount_lo, mount_hi], and the body, lifted by pose.probe_raise.
  // reach_down: the bracket reaches down to the top of the deployed probe, for a carriage that is higher than the probe.
  // turns: the probe is fixed to the SCARA forearm, so its M851 offset is in the forearm's frame (X to the right of the
  // arm's direction, Y toward its tip) and turns about the nozzle: it is the plain offset when the forearm points along +Y.
  void add_probe(std::function<glm::vec2(glm::vec2)> nearest, const float mount_lo, const float mount_hi, const bool reach_down = false, const bool turns = false);
  void add_laser_module(std::function<glm::vec2(glm::vec2)> nearest, const float mount_lo, const float mount_hi, const bool turns);
  void check_laser_mount();
  void x_travel(float& lo, float& hi) const;  // X range the nozzles can reach (IDEX: X1 min to the X2 endstop)
  // Carriage-local X extent of carriage c: its hotends plus 'margin' each side, and the probe on X1
  void carriage_span(const int c, const float margin, float& lo, float& hi) const;
  // World X of the carriages' outermost sides at the ends of X travel, to size the X axis around them
  void carriage_reach(const float margin, float& left, float& right) const;
  void build_bedslinger();
  void build_cube(const CubeLayout& layout);
  void build_delta();
  void build_scara();
  void build_tpara();
  void build_rotary_delta();
  void build_belt();
  void build_plotter();
  void build_polargraph();
  void build_polar();
  void add_pen_head(const float grip, const bool plate);   // Pen, holder and lift, 'grip' above the paper. plate: mounted on a carriage plate behind it
  void add_changer_head(const float grip);                 // Pen changer: the latch on the carriage, and the tool it holds
  void add_pen_dock(const float grip);                     // Pen changer: the rail and the pens waiting on it

  std::vector<Part> parts;
  std::shared_ptr<renderer::ShaderProgram> program;

  // Shader uniforms hold pointers, so these must outlive the meshes. Every part sets
  // u_tint, u_glow and u_dim: uniforms are per program, so an unset one keeps the last mesh's value.
  glm::vec4 no_tint {};
  float no_glow = 0, no_dim = 1;
  glm::vec4 hotend_tint[max_hotends] {};
  float hotend_glow[max_hotends] {};
  float hotend_dim[max_hotends] { 1, 1, 1, 1, 1, 1, 1, 1 };
  glm::vec3 hotend_layout[max_hotends] {};  // hotend_offset(h) when the parts were built
  glm::vec3 probe_layout {};                // live_probe_offset() when the parts were built
  glm::vec3 laser_layout {};                // live_laser_offset() when the parts were built
  renderer::mesh_id_t laser_part = 0;       // The laser accessory body
  glm::vec4 pen_tint {};                    // The pen's ink color
  glm::vec4 dock_tint[16] {};               // Pen changer: the color of each docked pen
  glm::quat dock_turn { 1, 0, 0, 0 };       // Pen changer: turns the gantry and head so the carriage faces the dock
  std::vector<renderer::mesh_id_t> hot_parts;  // Heater blocks + nozzles
  int tool_pending = -1;                    // Toolchanger (magnetic): the tool whose pickup slide is under way: not yet on the carriage
  bool tool_seated = false;                 // Toolchanger: the carriage is mated with the dock of the tool it holds
};
