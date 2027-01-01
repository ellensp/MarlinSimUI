#include "visualisation.h"
#include "webcam.h"

#include <glm/vec3.hpp>          // https://glm.g-truc.net/
#include <glm/vec4.hpp>
#include <glm/mat4x4.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/epsilon.hpp>

#include <vector>
#include <array>
#include <imgui_internal.h>      // https://github.com/ocornut/imgui
#include <implot.h>

#include "resources/resources.h"
#include "view_control.h"

#include <src/inc/MarlinConfig.h>
#include <src/module/motion.h>      // motion.extruder: the active tool
#include <src/module/temperature.h> // Heater targets, which set the full-pink point

#include "hardware/Heater.h"
#include "hardware/Cutter.h"
#include "thermal_fault_blink.h"
#include "plotter.h"
#if ENABLED(BLTOUCH)
  #include "hardware/print_bed.h"
  #include "hardware/bed_probe.h"
  #include "hardware/pwm_reader.h"
  #include "hardware/BLTouch.h"
#endif

// Prevent glm::abs confusion
#undef abs

Visualisation::Visualisation(VirtualPrinter& virtual_printer) : virtual_printer(virtual_printer) {
  //
  // Bind printer kinematic updates → head position
  //
  virtual_printer.on_kinematic_update = [this](kinematic_state& state){
    for (size_t i = 0; i < state.effector_position.size(); ++i) {
      this->set_head_position(i, state.effector_position[i]);
    }
  };

  //
  // Initialise extrusion containers
  //
  for (size_t i = 0; i < effector_count; ++i) {
    extrusion.push_back({});
  }

  SERIAL_ECHOLNPGM("\nCamera Controls:\nW A S D : Pan             F G : Follow Z / XY\nE Q     : Zoom In / Out   F1  : Path (Full)\nI       : Invert Pan      F2  : Path (Line)\nR       : Reset View      F4  : Path Clear\n");
}

Visualisation::~Visualisation() {
  destroy();
}

//
// Camera zoom sensitivity
//
constexpr float turntable_wheel_zoom = 0.05f;  // Turntable: fraction of the view distance per wheel notch
constexpr float turntable_key_zoom   = 1.0f;   // Turntable: fraction of the view distance per second holding +/-
constexpr float fly_wheel_zoom       = 20.0f;  // Fly: mm moved per wheel notch
constexpr float fly_key_zoom         = 100.0f; // Fly: mm per second holding E/Q

//
// Camera defaults – tweak to add new modes
//
static PerspectiveCamera initCamera = {
  { 37.0f, 121.0f, 129.0f }, // Position
  { -192.0f, -25.0, 0.0f },  // Rotation
  { 0.0f, 1.0f, 0.0f },      // Up = Y-Axis
  float(100) / float(100),   // Aspect Ratio
  glm::radians(45.0f), 2.0f, 5000.0f // FOV, Near, Far (near > 1 keeps depth precision for whole-printer views)
};

// Where the nozzle is drawn in the extrusion mesh's space (GL), from the simulated position (X, Y, Z, E).
// Most machines draw it at (X, Z, -Y) and the mesh moves with the bed. A belt printer deposits at the tilted
// nozzle and the belt carries the print away, so the trail is stored in the belt's own frame: the nozzle's
// world position less the belt feed, which pose.bed_offset = (0, 0, Z) puts back (see MachineModel::belt_nozzle_world).
static glm::vec4 trail_position(const MachineType type, const glm::vec4 sim) {
  if (type == MACHINE_BELT) {
    const glm::vec3 world = MachineModel::belt_nozzle_world({ sim.x, sim.y, sim.z });
    return { world.x, world.y, world.z - sim.z, sim.w };
  }
  return { sim.x, sim.z, sim.y * -1.0, sim.w };
}

// Cut marks: the color of a cut by how deep it goes into the sheet. Light tan (a scorch) through brown to
// black (charred deep), on a log scale so a light engraving and a deep one are easy to tell apart.
static glm::vec3 burn_color(const float depth, const float thickness) {
  constexpr float shallow = 0.01f;   // mm: the lightest mark
  const float f = glm::clamp(std::log(std::max(depth, shallow) / shallow) / std::log(std::max(thickness, 2 * shallow) / shallow), 0.0f, 1.0f);
  const glm::vec3 tan { 0.86f, 0.74f, 0.55f }, brown { 0.45f, 0.27f, 0.13f }, black { 0.08f, 0.06f, 0.05f };
  return f < 0.6f ? glm::mix(tan, brown, f / 0.6f) : glm::mix(brown, black, (f - 0.6f) / 0.4f);
}

// A cut that goes right through the sheet is an open slot: drawn the dark gray of the bed seen through it
static constexpr glm::vec3 through_color { 0.45f, 0.46f, 0.48f };

// A unit box (0..1 in X and Y, 0..-1 in Z, so a scale maps Marlin X, Z, Y) with face normals, for the lit shader
static void add_unit_box(renderer::Buffer<renderer::vertex_data_t>& b, const glm::vec4 top, const glm::vec4 side) {
  const glm::vec3 c[8] = { {0,0,0}, {1,0,0}, {1,0,-1}, {0,0,-1}, {0,1,0}, {1,1,0}, {1,1,-1}, {0,1,-1} };
  struct Face { int a, b, c, d; glm::vec3 n; bool top; };
  const Face faces[6] = { {4,5,6,7,{0,1,0},true}, {3,2,1,0,{0,-1,0},false}, {0,1,5,4,{0,0,1},false},
                          {1,2,6,5,{1,0,0},false}, {2,3,7,6,{0,0,-1},false}, {3,0,4,7,{-1,0,0},false} };
  for (auto const& f : faces)
    for (const int i : { f.a, f.b, f.c, f.a, f.c, f.d })
      b.data().push_back(renderer::vertex_data_t{ c[i], f.n, f.top ? top : side });
}

// A unit cylinder (radius 0.5, Y 0..1) with smooth side normals and flat caps
static void add_unit_cylinder(renderer::Buffer<renderer::vertex_data_t>& b, const glm::vec4 color, const int sides=24) {
  for (int i = 0; i < sides; ++i) {
    const float a0 = glm::two_pi<float>() * i / sides, a1 = glm::two_pi<float>() * (i + 1) / sides;
    const glm::vec3 n0 { std::cos(a0), 0, std::sin(a0) }, n1 { std::cos(a1), 0, std::sin(a1) };
    const glm::vec3 p0 = n0 * 0.5f, p1 = n1 * 0.5f, up { 0, 1, 0 };
    for (auto const& v : { renderer::vertex_data_t{ p0, n0, color }, { p1 + up, n1, color }, { p1, n1, color },
                           { p0, n0, color }, { p0 + up, n0, color }, { p1 + up, n1, color },
                           { up, up, color }, { p1 + up, up, color }, { p0 + up, up, color },
                           { {0,0,0}, -up, color }, { p0, -up, color }, { p1, -up, color } })
      b.data().push_back(v);
  }
}

// A lit mesh tinted from a member, for the cutter and the sheet
static renderer::mesh_id_t make_lit_mesh(std::shared_ptr<renderer::ShaderProgram> program,
                                         std::shared_ptr<renderer::Buffer<renderer::vertex_data_t>> buffer, glm::vec4* tint, float* glow, float* dim) {
  const auto id = renderer::create_mesh();
  auto mesh = renderer::get_mesh_by_id(id);
  mesh->buffer_vector<renderer::vertex_data_t>().push_back(buffer);
  mesh->set_shader_program(program);
  mesh->m_shader_instance->set_uniform("u_model", &mesh->m_transform);
  mesh->m_shader_instance->set_uniform("u_tint", tint);
  mesh->m_shader_instance->set_uniform("u_glow", glow);
  mesh->m_shader_instance->set_uniform("u_dim", dim);
  return id;
}

void Visualisation::create() {
  //
  // Load shaders (extrusion + default)
  //
  extrusion_program = renderer::ShaderProgram::create(
    "data/shaders/extrusion.vs",
    "data/shaders/extrusion.fs",
    "data/shaders/extrusion.gs"
  );
  default_program = renderer::ShaderProgram::create(
    "data/shaders/default.vs",
    "data/shaders/default.fs"
  );
  lit_program = renderer::ShaderProgram::create(
    "data/shaders/lit.vs",
    "data/shaders/lit.fs"
  );
  if (Pen::present())
    ink_program = renderer::ShaderProgram::create("data/shaders/ink.vs", "data/shaders/ink.fs", "data/shaders/ink.gs");

  //
  // Framebuffer – MSAA first, fallback to texture
  //
  framebuffer = new opengl_util::MsaaFrameBuffer();
  if (!((opengl_util::MsaaFrameBuffer*)framebuffer)->create(100, 100, 4)) {
    logger::warning("Failed to initialise MSAA Framebuffer falling back to TextureFramebuffer\n");
    delete framebuffer;
    framebuffer = new opengl_util::TextureFrameBuffer();
    if (!((opengl_util::TextureFrameBuffer*)framebuffer)->create(100,100)) {
      logger::error("Unable to initialise a Framebuffer\n");
    }
  }

  camera = initCamera;
  camera.generate();

  //
  // Printer model, chosen from the Marlin kinematics
  //
  machine.build(machine_type_option < MACHINE_TYPE_COUNT ? machine_type_option : MachineModel::default_type(), lit_program);
  machine.set_visible(show_machine);

  turntable = turntable_home();
  if (camera_mode == CAMERA_TURNTABLE) turntable_apply();

  //
  // Build the extruder “head” meshes
  //
  {
    auto mesh = renderer::create_mesh();
    auto buffer = renderer::Buffer<renderer::vertex_data_t>::create();

    buffer->data() = {
        renderer::vertex_data_t EFFECTOR_VERTEX(0.0, 0.0, 0.0, EFFECTOR_COLOR_1),
        EFFECTOR_VERTEX(-0.5, 0.5, 0.5, EFFECTOR_COLOR_2),
        EFFECTOR_VERTEX(-0.5, 0.5, -0.5, EFFECTOR_COLOR_3),
        EFFECTOR_VERTEX(0.0, 0.0, 0.0, EFFECTOR_COLOR_1),
        EFFECTOR_VERTEX(-0.5, 0.5, -0.5, EFFECTOR_COLOR_3),
        EFFECTOR_VERTEX(0.5, 0.5, -0.5, EFFECTOR_COLOR_2),
        EFFECTOR_VERTEX(0.0, 0.0, 0.0, EFFECTOR_COLOR_1),
        EFFECTOR_VERTEX(0.5, 0.5, -0.5, EFFECTOR_COLOR_2),
        EFFECTOR_VERTEX(0.5, 0.5, 0.5, EFFECTOR_COLOR_3),
        EFFECTOR_VERTEX(0.0, 0.0, 0.0, EFFECTOR_COLOR_1),
        EFFECTOR_VERTEX(0.5, 0.5, 0.5, EFFECTOR_COLOR_3),
        EFFECTOR_VERTEX(-0.5, 0.5, 0.5, EFFECTOR_COLOR_2),
        EFFECTOR_VERTEX(0.5, 0.5, -0.5, EFFECTOR_COLOR_2),
        EFFECTOR_VERTEX(-0.5, 0.5, -0.5, EFFECTOR_COLOR_3),
        EFFECTOR_VERTEX(-0.5, 0.5, 0.5, EFFECTOR_COLOR_2),
        EFFECTOR_VERTEX(0.5, 0.5, -0.5, EFFECTOR_COLOR_2),
        EFFECTOR_VERTEX(-0.5, 0.5, 0.5, EFFECTOR_COLOR_2),
        EFFECTOR_VERTEX(0.5, 0.5, 0.5, EFFECTOR_COLOR_3),
    };
    renderer::get_mesh_by_id(mesh)->buffer_vector<renderer::vertex_data_t>().push_back(buffer);

    m_extruder_mesh.push_back(mesh);
    for (size_t i = 1; i < effector_count; ++i) {
      m_extruder_mesh.push_back(mesh);
    }
  }

  for (auto& m : m_extruder_mesh) {
    auto mesh_object = renderer::get_mesh_by_id(m);
    mesh_object->set_shader_program(default_program);
    mesh_object->m_shader_instance->set_uniform("u_tint", &no_tint); // Uniforms are per program; don't inherit the bed tint
    mesh_object->m_shader_instance->set_uniform("u_dim", &no_dim);   // ...or the bed's fault blink
    mesh_object->m_scale = effector_scale;
  }

  //
  // Laser / spindle: the beam or tool (a unit cylinder sized every frame) and the sheet of work on the bed
  //
  if (Cutter::present()) {
    auto tool = renderer::Buffer<renderer::vertex_data_t>::create();
    add_unit_cylinder(*tool, { 1.0f, 1.0f, 1.0f, 1.0f });
    m_cutter_mesh = make_lit_mesh(lit_program, tool, &cutter_tint, &cutter_glow, &no_dim);
    renderer::get_mesh_by_id(m_cutter_mesh)->m_visible = false;

    // White MDF: a bright top and slightly darker edges. The margin leaves the bed showing around it.
    auto sheet = renderer::Buffer<renderer::vertex_data_t>::create();
    add_unit_box(*sheet, { 0.96f, 0.95f, 0.92f, 1.0f }, { 0.80f, 0.77f, 0.70f, 1.0f });
    m_sheet_mesh = make_lit_mesh(lit_program, sheet, &sheet_tint, &no_glow, &no_dim);

    // Spindle: the motor and the collet nut that holds the tool, above the tool
    if (!Cutter::is_laser()) {
      auto body = renderer::Buffer<renderer::vertex_data_t>::create();
      add_unit_cylinder(*body, { 0.25f, 0.26f, 0.28f, 1.0f });
      m_spindle_mesh = make_lit_mesh(lit_program, body, &no_tint, &no_glow, &no_dim);
      auto collet = renderer::Buffer<renderer::vertex_data_t>::create();
      add_unit_cylinder(*collet, { 0.78f, 0.80f, 0.82f, 1.0f });
      m_collet_mesh = make_lit_mesh(lit_program, collet, &no_tint, &no_glow, &no_dim);
    }
  }

  //
  // Plotter: the paper (a unit box or disc sized every frame) and the ink
  //
  if (Pen::present()) {
    auto sheet = renderer::Buffer<renderer::vertex_data_t>::create();
    const glm::vec4 white { 0.98f, 0.98f, 0.96f, 1.0f };
    if (machine.type == MACHINE_POLAR) add_unit_cylinder(*sheet, white, 120);
    else add_unit_box(*sheet, white, white);
    m_paper_mesh = make_lit_mesh(lit_program, sheet, &no_tint, &paper_glow, &no_dim);

    m_ink_mesh = renderer::create_mesh();
    auto ink = renderer::get_mesh_by_id(m_ink_mesh);
    ink->set_shader_program(ink_program);
    ink->m_shader_instance->set_uniform("u_min_width", &ink_min_width);
  }

  //
  // Heaters for the temperature tint
  //
  #if HOTENDS
    for (int h = 0; h < MachineModel::hotend_count(); ++h)
      hotend_heaters.push_back(virtual_printer.get_component<Heater>("Hotend" + std::to_string(h) + " Heater"));
  #endif
  #if TEMP_SENSOR_BED
    bed_heater = virtual_printer.get_component<Heater>("Bed Heater");
  #endif

  //
  // Set up the bed plane
  //
  m_bed_mesh = renderer::create_mesh();
  auto mesh_object = renderer::get_mesh_by_id(m_bed_mesh);
  mesh_object->set_shader_program(default_program);
  mesh_object->m_shader_instance->set_uniform("u_tint", &bed_tint);
  mesh_object->m_shader_instance->set_uniform("u_dim", &bed_dim);
  auto bed_mesh_buffer = renderer::Buffer<renderer::vertex_data_t>::create();
  mesh_object->buffer_vector<renderer::vertex_data_t>().push_back(bed_mesh_buffer);
  bed_mesh_buffer->data().reserve((BED_NUM_VERTEXES_PER_AXIS * BED_NUM_VERTEXES_PER_AXIS * 6));

  #if ANY(DELTA, ROTARY_DELTA, POLAR)

    // A Delta bed or a polar table is round: a disc of rings and sectors, centered on the build plate
    {
      constexpr int rings = 50, sectors = 120;
      const GLfloat cx = build_plate_dimension.x * 0.5f, cz = -build_plate_dimension.y * 0.5f,
                    radius = std::min(build_plate_dimension.x, build_plate_dimension.y) * 0.5f;
      auto point = [&](const int ring, const int sector) {
        const GLfloat r = radius * ring / rings, a = glm::two_pi<GLfloat>() * sector / sectors;
        return glm::vec2(cx + r * std::cos(a), cz + r * std::sin(a));
      };
      // Emit one triangle wound counter-clockwise seen from above (+Y), like the square bed
      auto triangle = [&](glm::vec2 p0, glm::vec2 p1, glm::vec2 p2) {
        const glm::vec2 e1 = p1 - p0, e2 = p2 - p0;
        if (e1.y * e2.x - e1.x * e2.y < 0) std::swap(p1, p2); // Y of cross((e1.x,0,e1.y), (e2.x,0,e2.y))
        bed_mesh_buffer->add_vertex(BED_VERTEX(p0.x, p0.y));
        bed_mesh_buffer->add_vertex(BED_VERTEX(p1.x, p1.y));
        bed_mesh_buffer->add_vertex(BED_VERTEX(p2.x, p2.y));
      };
      for (int ring = 0; ring < rings; ++ring)
        for (int sector = 0; sector < sectors; ++sector) {
          const glm::vec2 a = point(ring, sector), b = point(ring, sector + 1),
                          c = point(ring + 1, sector), d = point(ring + 1, sector + 1);
          if (ring) triangle(a, b, d);   // The innermost ring is a fan
          triangle(a, d, c);
        }
    }

  #else

  // Calculate the number of divisions (line segments) along each axis.
  const GLfloat x_div = GLfloat(build_plate_dimension.x) / (BED_NUM_VERTEXES_PER_AXIS - 1);
  const GLfloat y_div = GLfloat(-build_plate_dimension.y) / (BED_NUM_VERTEXES_PER_AXIS - 1);

  // Generate a subdivided plane mesh for the bed
  for (int row = 0; row < BED_NUM_VERTEXES_PER_AXIS - 1; ++row) {
    for (int col = 0; col < BED_NUM_VERTEXES_PER_AXIS - 1; ++col) {
      // For each division, calculate the coordinates of the four corners.
      GLfloat x1 = col * x_div;
      GLfloat x2 = (col + 1) * x_div;
      GLfloat y1 = row * y_div;
      GLfloat y2 = (row + 1) * y_div;

      // Create two triangles from the four corners.

      // |--/
      // | /
      // |/
      bed_mesh_buffer->add_vertex(BED_VERTEX(x2, y2));
      bed_mesh_buffer->add_vertex(BED_VERTEX(x1, y2));
      bed_mesh_buffer->add_vertex(BED_VERTEX(x1, y1));
      //    /|
      //   / |
      //  /--|
      bed_mesh_buffer->add_vertex(BED_VERTEX(x2, y2));
      bed_mesh_buffer->add_vertex(BED_VERTEX(x1, y1));
      bed_mesh_buffer->add_vertex(BED_VERTEX(x2, y1));
    }
  }

  #endif // !DELTA && !POLAR

  //
  // Optional: Load external 3‑D geometry
  //
  /*
   * Example placeholder – replace with your loader:
   *
   * auto external_mesh = renderer::create_mesh();
   * renderer::load_obj("path/to/model.obj", external_mesh);
   * renderer::get_mesh_by_id(external_mesh)->set_shader_program(default_program);
   *
   * // Store it in a list for later rendering
   * external_geometries.push_back(external_mesh);
   */

  //
  // Initialise extruder positions from the printer state
  //
  auto kin = virtual_printer.get_component<KinematicSystem>("Cartesian Kinematic System");
  if (kin == nullptr) kin = virtual_printer.get_component<KinematicSystem>("Delta Kinematic System");
  if (kin == nullptr) kin = virtual_printer.get_component<KinematicSystem>("SCARA Kinematic System");
  if (kin == nullptr) kin = virtual_printer.get_component<KinematicSystem>("TPARA Kinematic System");
  if (kin == nullptr) kin = virtual_printer.get_component<KinematicSystem>("Polargraph Kinematic System");
  if (kin == nullptr) kin = virtual_printer.get_component<KinematicSystem>("Polar Kinematic System");
  if (kin == nullptr) kin = virtual_printer.get_component<KinematicSystem>("Rotary Delta Kinematic System");
  if (kin == nullptr) kin = virtual_printer.get_component<KinematicSystem>("CoreXY Kinematic System");
  if (kin == nullptr) kin = virtual_printer.get_component<KinematicSystem>("CoreXZ Kinematic System");
  if (kin == nullptr) kin = virtual_printer.get_component<KinematicSystem>("CoreYZ Kinematic System");
  if (kin == nullptr) kin = virtual_printer.get_component<KinematicSystem>("CoreYX Kinematic System");
  if (kin == nullptr) kin = virtual_printer.get_component<KinematicSystem>("CoreZX Kinematic System");
  if (kin == nullptr) kin = virtual_printer.get_component<KinematicSystem>("CoreZY Kinematic System");
  kinematics = kin;
  if (kin != nullptr && kin->state.effector_position.size() == extrusion.size()) {
    size_t i = 0;
    for (auto state : kin->state.effector_position) {
      const glm::vec4 pos = {state.position.x, state.position.z, state.position.y * -1.0, state.position.w};
      extrusion[i].last_position = trail_position(machine.type, state.position);
      extrusion[i].position = pos;   // The raw position: update() converts it back to Marlin XYZ
      ++i;
    }
  }

  //
  // Bed markings, on the bed surface
  //
  bed_markings.create(default_program);
  reach_volume.create(lit_program);

  renderer::render_mesh(m_bed_mesh);
  renderer::render_mesh(bed_markings.mesh);
  renderer::render_mesh(reach_volume.mesh);
  for (auto mesh : m_extruder_mesh) {
    renderer::render_mesh(mesh);
  }
  machine.queue_render();
  if (m_paper_mesh) renderer::render_mesh(m_paper_mesh);
  if (m_ink_mesh) renderer::render_mesh(m_ink_mesh);
  //
  // Render any externally loaded geometry
  //
  /*
   * for (auto mesh_id : external_geometries)
   *     renderer::render_mesh(mesh_id);
   */
  renderer::render_list_is_ready();
  m_initialised = true;
}

void Visualisation::process_event(SDL_Event& e) { }
void Visualisation::gpio_event_handler(GpioEvent& event) { }
void Visualisation::on_position_update() { }

using millisec = std::chrono::duration<float, std::milli>;
void Visualisation::update() {
  // Layers stack along the normal of the plane the nozzle moves in: up on flat printers, the tilted gantry plane's normal on a belt printer
  extrude_layer_normal = machine.type == MACHINE_BELT ? glm::normalize(MachineModel::belt_frame_rotation() * glm::vec3(0.0f, 1.0f, 0.0f)) : glm::vec3(0.0f, 1.0f, 0.0f);
  std::scoped_lock extrusion_lock(extrusion_mutex);
  // auto now = clock.now();
  // float delta = std::chrono::duration_cast<std::chrono::duration<float>>(now - last_update).count();
  // last_update = now;
  auto effector_pos = extrusion[0].position;

  //
  // Printer model: place the bed and moving parts for the current nozzle position.
  // M218, M501 (EEPROM) etc. can move a hotend, so rebuild the parts to match.
  //
  if (machine.layout_changed()) {
    machine.build(machine.type, lit_program);
    machine.set_visible(show_machine);
    render_list_dirty = true;
  }
  const glm::vec3 nozzle { effector_pos.x, -effector_pos.z, effector_pos.y }; // Back to Marlin XYZ
  // IDEX: the X2 carriage's nozzle X, from the first tool it carries
  const float x2 = MachineModel::carriage_count() > 1 && extrusion.size() > 1 ? extrusion[1].position.x : 0.0f;
  #if ENABLED(POLAR)
    const float table_deg = kinematics ? kinematics->joint_angles_deg.y : 0.0f;
  #else
    constexpr float table_deg = 0;
  #endif
  MachinePose pose = machine.pose(nozzle, x2, table_deg);
  if (!show_machine) {
    // The bed keeps still and only the nozzle moves. A hanging plotter's paper is still on the wall.
    pose.bed_offset = {};
    if (machine.type != MACHINE_POLARGRAPH) pose.bed_turn = { 1, 0, 0, 0 };
    pose.nozzle_world = pose.on_bed(glm::vec3(effector_pos));
  }
  // The bed, and everything lying on it
  auto on_bed = [&pose](renderer::Mesh& m, const glm::vec3 at = {}) {
    const glm::vec3 position = pose.on_bed(at);
    if (m.m_position == position && m.m_rotation == pose.bed_turn) return;
    m.m_position = position;
    m.m_rotation = pose.bed_turn;
    m.m_transform_dirty = true;
  };
  #if ENABLED(BLTOUCH)
    // A stowed BLTouch pulls its pin up, so the probe rides higher until the servo deploys it
    if (auto bltouch = virtual_printer.get_component<BLTouchProbe>("BLTouch"); bltouch && !bltouch->deployed())
      pose.probe_raise = MachineModel::probe_stow_raise;
  #endif
  if (machine.type == MACHINE_DELTA) {
    // Delta tower steppers are linear, so they give the carriage heights directly
    if (auto delta = virtual_printer.get_component<DeltaKinematicSystem>("Delta Kinematic System")) {
      pose.has_towers = true;
      pose.towers = delta->hardware_offset[0] + delta->state.effector_position[0].stepper_position;
    }
  }
  #if ENABLED(SCARA)
    if (machine.type == MACHINE_SCARA) {
      // The arms point where the shoulder and elbow steppers say: the upper arm at theta, the forearm at theta + psi
      if (auto scara = virtual_printer.get_component<ScaraKinematicSystem>("SCARA Kinematic System")) {
        const glm::vec2 joint = scara->joint_angles();
        pose.scara_angles = { joint.x, joint.x + joint.y };
      }
    }
  #endif
  #if ENABLED(AXEL_TPARA)
    if (machine.type == MACHINE_TPARA) {
      // The base, upper arm and forearm point where their steppers say
      if (auto arm = virtual_printer.get_component<TparaKinematicSystem>("TPARA Kinematic System"))
        pose.tpara_joints = arm->joints();
    }
  #endif
  #if ENABLED(POLARGRAPH)
    if (auto hanging = std::static_pointer_cast<PolargraphKinematicSystem>(kinematics)) {
      const glm::vec2 left = hanging->motors + glm::vec2(hanging->world_from_native);
      pose.motors[0] = left;
      pose.motors[1] = left + glm::vec2(hanging->span, 0);
      pose.weight_drop = { hanging->weight_drop(0), hanging->weight_drop(1) };
    }
  #endif
  if (Pen::present()) {
    const Pen::Look pen = Pen::look();
    pose.pen_height = pen.height;
    machine.set_pen_color(pen.color);
    pose.pen_held = pen.held;
    pose.pen_docked = pen.docked;
    for (int i = 0; i < 16; ++i) machine.set_dock_color(i, pen.colors[i]);
  }
  #if ENABLED(ROTARY_DELTA)
    if (machine.type == MACHINE_ROTARY_DELTA) {
      // The arms point where their steppers say
      if (auto rdelta = virtual_printer.get_component<RotaryDeltaKinematicSystem>("Rotary Delta Kinematic System"))
        pose.arms = rdelta->arm_angles();
    }
  #endif
  if (show_machine) machine.update(pose);

  //
  // Agent camera requests (POST /view), applied on the UI thread
  //
  apply_view_request();

  //
  // Camera: Turntable aims at a target; Fly uses follow modes
  //
  if (camera_mode == CAMERA_TURNTABLE) {
    if (follow_nozzle) turntable.target = pose.nozzle_world;
    turntable_apply();
  }
  else {
    switch (follow_mode) {
      case FOLLOW_Z:  camera.position = glm::vec3(effector_pos.x, camera.position.y, effector_pos.z); break;
      case FOLLOW_XY: camera.position = glm::vec3(camera.position.x, effector_pos.y + follow_offset.y, camera.position.z); break;
      default: break;
    }
    camera.update_view();
  }

  //
  // Update bed mesh based on PrintBed component
  //
  auto print_bed = virtual_printer.get_component<PrintBed>("Print Bed");

  auto bed_mesh = renderer::get_mesh_by_id(m_bed_mesh);
  if (print_bed->dirty) {
    GLfloat max_abs_z = 0.0f;
    // todo: move vertex generation
    auto bed_mesh_buffer = bed_mesh->buffer<renderer::vertex_data_t>();

    for (auto& v : bed_mesh_buffer->data()) {
      GLfloat z = print_bed->calculate_z({v.position.x, -v.position.z});
      v.position.y = z;
      max_abs_z = std::max(max_abs_z, abs(z));
    }

    for (auto&v : bed_mesh_buffer->data()) {
      GLfloat r = 0.0, g = 0.0, b = 0.0;

      if (print_bed->gradient_enabled) {
        GLfloat z = v.position.y;
        GLfloat *dest = z < 0.0 ? &r : &b;
        GLfloat gradient_range = std::max(1.0f, max_abs_z);

        *dest = std::min(1.0f, abs(z) / gradient_range);
        g = 0.5f - *dest;
      } else {
        // default color
        r = g = b = 0.5f;
      }

      v.color.r = r;
      v.color.g = g;
      v.color.b = b;
    }
    print_bed->dirty = false;
    bed_markings_dirty = true;
  }
  update_heat_tint(print_bed->gradient_enabled);
  on_bed(*bed_mesh);
  bed_mesh->m_visible = machine.type != MACHINE_BELT && !Pen::present();   // The belt is its own surface, and so is a plotter's table

  // Bed markings follow the bed surface and Marlin's probe, mesh and homing settings
  if (bed_markings.visible) {
    bed_markings.update([&](const glm::vec2 p) { return print_bed->calculate_z(p); }, bed_markings_dirty);
    bed_markings_dirty = false;
    if (auto m = renderer::get_mesh_by_id(bed_markings.mesh)) on_bed(*m);
  }

  if (auto m = renderer::get_mesh_by_id(bed_markings.mesh))
    m->m_visible = bed_markings.visible && machine.type != MACHINE_BELT;   // They describe a flat bed

  // Delta printable volume follows the active tool and Marlin's delta settings
  reach_volume.update();

  // update the position of the extruder mesh for visualisation
  size_t mesh_id = 0;
  bool draw_list_update = false;
  for (auto& ext : extrusion ) {
    auto pos = pose.on_bed(glm::vec3(ext.position));
    auto mesh_object = renderer::get_mesh_by_id(m_extruder_mesh[mesh_id]);
    if (mesh_object->m_position != pos) {
      mesh_object->m_position = pos;
      mesh_object->m_transform_dirty = true;
    }
    // The simple pointer marks the nozzle only when the printer model is hidden
    mesh_object->m_visible = !show_machine && (camera_mode == CAMERA_TURNTABLE || follow_mode != FOLLOW_Z);

    if (ext.should_clear) {
      draw_list_update = true;
      ext.should_clear = false;
      auto obj = renderer::get_mesh_by_id(ext.mesh);
      auto old_mesh_index = ext.mesh;
      ext.mesh = renderer::create_mesh();
      auto new_mesh_object = renderer::get_mesh_by_id(ext.mesh);

      if (obj != nullptr) {
        new_mesh_object->set_shader_program(obj->m_shader_instance);
        renderer::destroy_mesh(old_mesh_index);
      } else {
        new_mesh_object->set_shader_program(extrusion_program);
        new_mesh_object->m_shader_instance->set_uniform("u_layer_thickness", &extrude_thickness);
        new_mesh_object->m_shader_instance->set_uniform("u_layer_width", &extrude_width);
        new_mesh_object->m_shader_instance->set_uniform("u_layer_normal", &extrude_layer_normal);
        new_mesh_object->m_shader_instance->set_uniform("u_brightness", &filament_brightness);
      }

    }
    auto extrusion_mesh_object = renderer::get_mesh_by_id(ext.mesh);
    if (extrusion_mesh_object != nullptr) {
      extrusion_mesh_object->m_visible = ext.is_visible;
      // The print rides on the bed
      on_bed(*extrusion_mesh_object);
    }

    mesh_id ++;
  }

  if (Cutter::present()) {
    float thickness = 0;
    const bool sheet = Cutter::sheet(thickness);
    const bool laser = Cutter::is_laser();
    const float diameter = Cutter::tool_diameter();

    // Mark and through-cut widths follow the tool (the whole trail takes a new width). A laser's kerf
    // (0.2mm) is too fine to see the color of from any distance, so it's drawn at least 0.5mm wide.
    mark_width = through_width = laser ? std::max(diameter, 0.5f) : diameter;
    mark_thickness = laser ? 0.08f : 0.1f;
    through_thickness = (sheet ? thickness : 0.0f) + 0.1f;

    // Both trails ride on the bed like the extrusion
    auto ride = [&](Extrusion& trail, float* width, float* thick) {
      if (trail.should_clear) {
        draw_list_update = true;
        trail.should_clear = false;
        if (trail.mesh) renderer::destroy_mesh(trail.mesh);
        trail.mesh = renderer::create_mesh();
        auto m = renderer::get_mesh_by_id(trail.mesh);
        m->set_shader_program(extrusion_program);
        m->m_shader_instance->set_uniform("u_layer_thickness", thick);
        m->m_shader_instance->set_uniform("u_layer_width", width);
        m->m_shader_instance->set_uniform("u_layer_normal", &extrude_layer_normal);
        m->m_shader_instance->set_uniform("u_brightness", &mark_brightness);
      }
      if (auto m = renderer::get_mesh_by_id(trail.mesh)) {
        m->m_visible = cut_trail.is_visible;
        on_bed(*m);
      }
    };
    ride(cut_trail, &mark_width, &mark_thickness);
    ride(through_trail, &through_width, &through_thickness);

    // The sheet: inset 10mm from the bed edges
    if (auto m = renderer::get_mesh_by_id(m_sheet_mesh)) {
      constexpr float inset = 10.0f;
      const glm::vec3 pos = pose.on_bed({ inset, 0.0f, -inset }),
                      scale { build_plate_dimension.x - 2 * inset, std::max(thickness, 0.01f), build_plate_dimension.y - 2 * inset };
      m->m_visible = sheet && machine.type != MACHINE_BELT && machine.type != MACHINE_DELTA && machine.type != MACHINE_ROTARY_DELTA;
      if (m->m_position != pos || m->m_scale != scale || m->m_rotation != pose.bed_turn) {
        m->m_position = pos;
        m->m_scale = scale;
        m->m_rotation = pose.bed_turn;
        m->m_transform_dirty = true;
      }
    }

    // Laser: a thin red beam from the head down to the work, brighter with power, shown while firing.
    // Spindle: the tool, its diameter and length from the sim settings, a little brighter while it turns.
    if (auto m = renderer::get_mesh_by_id(m_cutter_mesh)) {
      const float level = Cutter::level();
      const glm::vec3 tip = pose.nozzle_world;
      glm::vec3 pos, scale;
      if (laser) {
        // From the laser point (the nozzle, or the laser's offset from it) down to the work
        const glm::vec3 o = Cutter::offset(), from = tip + glm::vec3(o.x, o.z, -o.y);
        const float surface = Cutter::work_surface() + pose.bed_offset.y;
        pos = { from.x, surface, from.z };
        scale = { 0.3f, std::max(0.0f, from.y - surface), 0.3f };
        cutter_tint = glm::vec4(glm::mix(glm::vec3(0.55f, 0.0f, 0.0f), glm::vec3(1.0f, 0.1f, 0.05f), level), 1.0f);
        cutter_glow = 1.0f;
        m->m_visible = level > 0 && machine.type != MACHINE_BELT;   // The beam is drawn straight down
      }
      else {
        pos = tip;
        scale = { diameter, Cutter::tool_length(), diameter };
        // Collet nut (20mm, 12mm tall) and motor (52mm, 70mm tall) over the tool
        const float top = tip.y + Cutter::tool_length();
        auto place = [&](const renderer::mesh_id_t id, const float y, const float dia, const float h) {
          if (auto part = renderer::get_mesh_by_id(id)) {
            const glm::vec3 p { tip.x, y, tip.z }, sc { dia, h, dia };
            part->m_visible = machine.type != MACHINE_BELT;
            if (part->m_position != p || part->m_scale != sc) { part->m_position = p; part->m_scale = sc; part->m_transform_dirty = true; }
          }
        };
        place(m_collet_mesh, top, 20.0f, 12.0f);
        place(m_spindle_mesh, top + 12.0f, 52.0f, 70.0f);
        cutter_tint = glm::vec4(glm::mix(glm::vec3(0.62f, 0.64f, 0.68f), glm::vec3(0.85f, 0.90f, 0.98f), level), 1.0f);
        cutter_glow = 0.3f * level;
        m->m_visible = machine.type != MACHINE_BELT;
      }
      if (m->m_position != pos || m->m_scale != scale) {
        m->m_position = pos;
        m->m_scale = scale;
        m->m_transform_dirty = true;
      }
    }
  }

  if (Pen::present()) update_pen(pose);

  if (render_list_dirty) {
    draw_list_update = true;
    render_list_dirty = false;
  }
  if (draw_list_update) {
    renderer::render_mesh(m_bed_mesh);
    renderer::render_mesh(bed_markings.mesh);
    renderer::render_mesh(reach_volume.mesh);
    for (auto mesh : m_extruder_mesh) {
      renderer::render_mesh(mesh);
    }
    machine.queue_render();
    for (auto& ext : extrusion) {
      renderer::render_mesh(ext.mesh);
    }
    if (m_paper_mesh) renderer::render_mesh(m_paper_mesh);
    if (m_ink_mesh) renderer::render_mesh(m_ink_mesh);
    if (m_sheet_mesh) renderer::render_mesh(m_sheet_mesh);
    if (cut_trail.mesh) renderer::render_mesh(cut_trail.mesh);
    if (through_trail.mesh) renderer::render_mesh(through_trail.mesh);
    if (m_cutter_mesh) renderer::render_mesh(m_cutter_mesh);
    if (m_collet_mesh) renderer::render_mesh(m_collet_mesh);
    if (m_spindle_mesh) renderer::render_mesh(m_spindle_mesh);
    renderer::render_list_is_ready();
  }

  renderer::render(camera.proj * camera.view);
}

//
// The paper, and the ink on it, from the strokes the pen component has recorded
//
void Visualisation::update_pen(const MachinePose& pose) {
  const Pen::Look pen = Pen::look();
  const glm::vec2 shift = kinematics ? glm::vec2(kinematics->world_from_native) : glm::vec2();   // Marlin XY to the bed's

  if (auto m = renderer::get_mesh_by_id(m_paper_mesh)) {
    const bool disc = machine.type == MACHINE_POLAR;
    const float across = std::min(pen.paper_size.x, pen.paper_size.y);
    const glm::vec2 corner = pen.paper_center + shift + (disc ? glm::vec2() : pen.paper_size * -0.5f);
    const glm::vec3 pos = pose.on_bed({ corner.x, -1.0f, -corner.y }),
                    scale = disc ? glm::vec3(across, 1.0f, across) : glm::vec3(pen.paper_size.x, 1.0f, pen.paper_size.y);
    m->m_visible = pen.paper;
    if (m->m_position != pos || m->m_scale != scale || m->m_rotation != pose.bed_turn) {
      m->m_position = pos;
      m->m_scale = scale;
      m->m_rotation = pose.bed_turn;
      m->m_transform_dirty = true;
    }
  }

  auto m = renderer::get_mesh_by_id(m_ink_mesh);
  if (!m) return;
  using InkBuffer = renderer::Buffer<renderer::vertex_data_t>;
  auto& buffers = m->buffer_vector<renderer::vertex_data_t>();
  auto add_buffer = [&buffers] {
    auto b = InkBuffer::create();
    b->m_geometry_type = renderer::GeometryPrimitive::LINES;
    buffers.push_back(b);
  };

  std::vector<Pen::Segment> done, open;
  if (Pen::ink(ink_cursor, done, open)) buffers.clear();
  while (buffers.size() < 2) add_buffer();

  // Just off the paper, clear of depth fighting from across the room. Each pen has a height, so a crossing has one color on top.
  auto draw = [&](InkBuffer& b, const Pen::Segment& s) {
    const float y = 0.4f + 0.08f * s.pen;
    const glm::vec2 from = s.a + shift, to = s.b + shift;
    b.add_vertex({ { from.x, y, -from.y }, { s.width, 0, 0 }, { s.color, 1 } });
    b.add_vertex({ { to.x, y, -to.y }, { s.width, 0, 0 }, { s.color, 1 } });
  };
  constexpr size_t chunk = 16384;   // Vertices per buffer: the last one is uploaded again whenever it grows
  for (auto const& s : done) {
    if (buffers.back()->size() >= chunk) add_buffer();
    draw(*buffers.back(), s);
  }
  if (!open.empty() || buffers.front()->size()) {
    buffers.front()->data().clear();
    for (auto const& s : open) draw(*buffers.front(), s);
  }

  // At least a pixel wide at the middle of the paper, allowing for the angle it's seen at
  const glm::vec2 mid = pen.paper_center + shift;
  const glm::vec3 away = camera.position - pose.on_bed({ mid.x, 0, -mid.y });
  const float distance = std::max(1.0f, glm::length(away)),
              facing = glm::clamp(glm::abs(glm::dot(away / distance, pose.bed_turn * glm::vec3(0, 1, 0))), 0.25f, 1.0f);
  ink_min_width = 1.2f * 2.0f * distance * std::tan(camera.fov * 0.5f) / std::max(100.0f, viewport_height) / facing;

  m->m_visible = ink_visible;
  const glm::vec3 at = pose.on_bed({});
  if (m->m_position != at || m->m_rotation != pose.bed_turn) {
    m->m_position = at;
    m->m_rotation = pose.bed_turn;
    m->m_transform_dirty = true;
  }
}

//
// Temperature tint: light blue at ambient blending to pink at the heater's target
// (or 200°C hotend / 60°C bed while the heater is off, so cooling still shows).
// The active hotend glows when there's more than one. The leveling gradient, when
// enabled, owns the bed colours, so the bed tint is dropped.
//
// Tint ramps: cold (ambient) -> hot (target). Hotends are light blue -> pink; the bed is
// darker, deep blue -> deep red, so it doesn't overpower the model. Later: color themes.
struct HeatRamp { glm::vec3 cold, hot; float strength; };
static constexpr HeatRamp hotend_ramp { { 0.55f, 0.78f, 1.00f }, { 1.00f, 0.42f, 0.72f }, 0.80f },
                          bed_ramp    { { 0.12f, 0.24f, 0.55f }, { 0.55f, 0.08f, 0.12f }, 0.85f };

static glm::vec4 heat_tint(const double temp, const double target, const double fallback, const HeatRamp& ramp) {
  constexpr double ambient = 25;
  const double full = target > ambient ? target : fallback;
  const float t = float(glm::clamp((temp - ambient) / (full - ambient), 0.0, 1.0));
  return glm::vec4(glm::mix(ramp.cold, ramp.hot, t), ramp.strength);
}

void Visualisation::update_heat_tint(const bool gradient_enabled) {
  const int count = MachineModel::hotend_count();
  const int active = std::min(int(motion.extruder), count - 1);
  for (int h = 0; h < count; ++h) {
    glm::vec4 tint {};
    if (h < int(hotend_heaters.size()) && hotend_heaters[h]) {
      #if HOTENDS
        const double target = thermalManager.temp_hotend[h].target;
      #else
        const double target = 0;
      #endif
      tint = heat_tint(hotend_heaters[h]->hotend_temperature, target, 200, hotend_ramp);
    }
    machine.set_hotend_look(h, tint, count > 1 && h == active ? 0.6f : 0.0f, thermal_fault_blink::dim(h));
  }

  bed_dim = thermal_fault_blink::dim(thermal_fault_blink::bed);
  bed_tint = {};
  #if HAS_HEATED_BED
    if (bed_heater && !gradient_enabled)
      bed_tint = heat_tint(bed_heater->hotend_temperature, thermalManager.temp_bed.target, 60, bed_ramp);
  #else
    UNUSED(gradient_enabled);
  #endif
}

void Visualisation::destroy() {
  if (framebuffer != nullptr) {
    framebuffer->release();
    delete framebuffer;
  }
  machine.destroy();
  extrusion_program.reset();
  default_program.reset();
  lit_program.reset();
  renderer::destroy();
}

//
// Set the head position – called by the printer kinematic update
//
void Visualisation::set_head_position(size_t hotend_index, extruder_state& state) {
  if (!m_initialised || hotend_index >= extrusion.size()) return;
  // The toolchanger follows the carriage (the T0 nozzle) on every update, so that no dock visit is missed between frames
  if (hotend_index == 0 && machine.type == MACHINE_TOOLCHANGER) machine.update_tool_holder({ state.position.x, state.position.y });
  glm::vec4 sim_pos = state.position;
  const glm::vec4 raw = {sim_pos.x, sim_pos.z, sim_pos.y * -1.0, sim_pos.w}; // correct for opengl coordinate system
  const glm::vec4 position = trail_position(machine.type, sim_pos);        // Where the trail is drawn (belt: in the belt's frame)
  std::scoped_lock extrusion_lock(extrusion_mutex);
  auto& extruder = extrusion[hotend_index];

  if (raw != extruder.position) {

    // smooths out extrusion over a minimum length to fill in gaps todo: implement an simulation to do this better
    // also use Z (Y in opengl) change to reduce minimum extrude length
    // "Vertical" is along the layer normal: on a belt printer the nozzle's world Y changes whenever the gantry moves, which is
    // not a layer change and made the check run (and see no E step yet) every few hundredths of a millimeter
    const float layer_deviation = glm::abs(glm::dot(glm::vec3(position) - glm::vec3(extruder.last_extrusion_check), extrude_layer_normal));
    if (glm::length(glm::vec3(position) - glm::vec3(extruder.last_extrusion_check)) > m_config.extrusion_check_min_line_length || layer_deviation > m_config.extrusion_check_max_vertical_deviation) {
      extruder.extruding = position.w - extruder.last_extrusion_check.w > 0.0f;
      extruder.last_extrusion_check = position;
    }

    extend_trail(extruder, position, state.color);
    extruder.position = raw;   // Marlin's position, which update() reads back for the printer model
  }

  // The laser or spindle marks the work at the tool position: a mark in the surface (engraving, or a spindle
  // cutting part way down), or a cut right through the sheet
  if (hotend_index == 0 && Cutter::present()) {
    float power = 0, thickness = 0;
    const bool on = Cutter::cutting(power) || (!Cutter::is_laser() && Cutter::level() > 0);
    const bool sheet = Cutter::sheet(thickness);
    const float surface = sheet ? thickness : 0.0f;
    const float depth = on ? Cutter::cut_depth(glm::vec3(sim_pos)) : 0.0f;
    const bool through = on && sheet && depth >= thickness;
    const bool marking = on && !through && (Cutter::is_laser() || depth > 0);

    // The laser works at its offset from the nozzle. A trail hangs its thickness below the point, so a mark is lifted to sit on the surface.
    const glm::vec3 at = glm::vec3(sim_pos) + Cutter::offset();
    const glm::vec4 mark_at = trail_position(machine.type, { at.x, at.y, surface + mark_thickness + 0.02f, 0.0f }),
                    through_at = trail_position(machine.type, { at.x, at.y, surface + 0.05f, 0.0f });
    const glm::vec3 color = burn_color(depth, surface > 0 ? surface : 4.0f);

    // A laser that fired in one spot (a dwell) burned a spot there: draw a short dash across it
    glm::vec3 spot; float spot_depth;
    while (Cutter::next_dwell(dwell_seen, spot, spot_depth)) {
      const bool spot_through = sheet && spot_depth >= thickness;
      Extrusion& trail = spot_through ? through_trail : cut_trail;
      const float z = spot_through ? surface + 0.05f : surface + mark_thickness + 0.02f;
      const glm::vec3 spot_color = spot_through ? through_color : burn_color(spot_depth, surface > 0 ? surface : 4.0f);
      trail.extruding = false;
      extend_trail(trail, trail_position(machine.type, { spot.x - 0.4f, spot.y, z, 0.0f }), spot_color);
      trail.extruding = true;
      const glm::vec4 end = trail_position(machine.type, { spot.x + 0.4f, spot.y, z, 0.0f });
      extend_trail(trail, end, spot_color);
      trail.extruding = false;
      trail.position = end;
    }

    if (mark_at != cut_trail.position || marking != cut_trail.extruding) {
      cut_trail.extruding = marking;
      extend_trail(cut_trail, mark_at, color);
      cut_trail.position = mark_at;
    }
    if (through_at != through_trail.position || through != through_trail.extruding) {
      through_trail.extruding = through;
      extend_trail(through_trail, through_at, through_color);
      through_trail.position = through_at;
    }
  }
}

// Add a point to a trail. trail.extruding (the stretch up to here is drawn) and the color are already decided.
void Visualisation::extend_trail(Extrusion& extruder, const glm::vec4 position, const glm::vec3 extrude_color) {
  auto active_mesh = renderer::get_mesh_by_id(extruder.mesh);
  if (!active_mesh) return;
  auto active_buffer = active_mesh->buffer<renderer::vertex_data_t>();

  if (active_buffer != nullptr && active_buffer->size() > 1 && active_buffer->size() < renderer::MAX_BUFFER_SIZE) {

    if (glm::length(glm::vec3(position) - glm::vec3(extruder.last_position)) > m_config.extrusion_segment_minimum_length) { // smooth out the path so the model renders with less geometry, rendering each individual step hurts the fps
      // A color is stored per vertex and blends between vertices, so a straight run whose color keeps changing (a mixing
      // extruder following a gradient) needs a new vertex each time the color has moved a visible amount
      const glm::vec4& last_color = active_buffer->cdata().end()[-2].color;
      const bool color_moved = extruder.extruding && glm::length(extrude_color - glm::vec3(last_color)) > 0.08f;
      if ((points_are_collinear(position, active_buffer->cdata().end()[-3].position, active_buffer->cdata().end()[-2].position, m_config.extrusion_segment_collinearity_max_deviation) && extruder.extruding == extruder.last_extruding && !color_moved) || ( extruder.extruding == false && extruder.last_extruding == false)) {
        // collinear and extrusion state has not changed so we can just change the current point.
        active_buffer->data().end()[-2].position = position;
        active_buffer->data().end()[-1].position = position;
      } else { // new point is not collinear with current path add new point
        active_buffer->data().end()[-1] = {position, {0.0, 1.0, 0.0}, {extrude_color, extruder.extruding}};
        active_buffer->add_vertex(active_buffer->cdata().back());
      }
      extruder.last_position = position;
      extruder.last_extruding = extruder.extruding;
    }

  } else { // need to change geometry buffer
    if (active_buffer == nullptr) {
      auto buffer = renderer::Buffer<renderer::vertex_data_t>::create();
      buffer->data().reserve(renderer::MAX_BUFFER_SIZE);
      buffer->m_geometry_type = renderer::GeometryPrimitive::LINE_STRIP_ADJACENCY;
      buffer->data().push_back({position, {0.0, 1.0, 0.0}, {extrude_color, 0.0}});
      active_mesh->buffer_vector<renderer::vertex_data_t>().push_back(buffer);
      active_buffer = buffer;
      extruder.last_extrusion_check = position;
    } else {
      renderer::vertex_data_t last_vertex = active_buffer->cdata().back();
      auto buffer = renderer::Buffer<renderer::vertex_data_t>::create();
      buffer->data().reserve(renderer::MAX_BUFFER_SIZE);
      buffer->m_geometry_type = renderer::GeometryPrimitive::LINE_STRIP_ADJACENCY;
      buffer->add_vertex(last_vertex);
      buffer->add_vertex({position, {0.0, 1.0, 0.0}, {extrude_color, extruder.extruding}});
      buffer->add_vertex(buffer->cdata().back());

      active_buffer = buffer;
      active_mesh->buffer_vector<renderer::vertex_data_t>().push_back(buffer);
    }
    // extra dummy verticies for line strip adjacency
    active_buffer->add_vertex(active_buffer->cdata().back());
    active_buffer->add_vertex(active_buffer->cdata().back());
    extruder.last_position = position;
  }
}

bool Visualisation::points_are_collinear(const glm::vec3 a, const glm::vec3 b, const glm::vec3 c, double const threshold) const {
  return glm::abs(glm::dot(b - a, c - a) - (glm::length(b - a) * glm::length(c - a))) < threshold;
}

//
// UI – viewport menu (camera settings, extrusion controls)
//
void Visualisation::ui_viewport_menu_callback(UiWindow*) {
  std::scoped_lock extrusion_lock(extrusion_mutex);
  bool open_settings = false;
  if (ImGui::BeginMenuBar()) {
    if (ImGui::BeginMenu("Camera")) {
      if (ImGui::MenuItem("Reset", "R")) {
        if (camera_mode == CAMERA_TURNTABLE)
          turntable = turntable_home();
        else {
          follow_mode = FOLLOW_NONE;
          camera = initCamera;
          camera.generate();
        }
      }
      if (ImGui::BeginMenu("Mode")) {
        if (ImGui::MenuItem("Turntable", nullptr, camera_mode == CAMERA_TURNTABLE)) set_camera_mode(CAMERA_TURNTABLE);
        if (ImGui::MenuItem("Fly", nullptr, camera_mode == CAMERA_FLY)) set_camera_mode(CAMERA_FLY);
        ImGui::EndMenu();
      }

      if (camera_mode == CAMERA_TURNTABLE) {
        // Turntable view presets (yaw, pitch)
        if (ImGui::BeginMenu("View")) {
          if (ImGui::MenuItem("Front", "1"))  turntable_preset(  0.0f,  0.0f);
          if (ImGui::MenuItem("Right", "3"))  turntable_preset( 90.0f,  0.0f);
          if (ImGui::MenuItem("Back"))        turntable_preset(180.0f,  0.0f);
          if (ImGui::MenuItem("Left"))        turntable_preset(-90.0f,  0.0f);
          if (ImGui::MenuItem("Top", "7"))    turntable_preset(  0.0f, 89.0f);
          if (ImGui::MenuItem("3/4", "0"))    turntable_preset( 30.0f, 25.0f);
          ImGui::EndMenu();
        }
        ImGui::MenuItem("Follow Nozzle", "F", &follow_nozzle);
        if (!follow_nozzle && ImGui::MenuItem("Center on Bed")) turntable.target = turntable_home().target;
        ImGui::MenuItem("Auto-Rotate", nullptr, &auto_rotate);
      }
      else if (ImGui::BeginMenu("Focus View")) {
        // Fly camera presets
        if (ImGui::MenuItem("Centre X (Right)")) {
          camera.position = {build_plate_dimension.x, 10.0f, -(build_plate_dimension.y / 2.0f)};
          camera.rotation = {-90.0f, 0.0, 0.0f};
        }
        if (ImGui::MenuItem("Centre Y (Front)")) {
          camera.position = {build_plate_dimension.x / 2.0f, 10.0f, 0.0f};
          camera.rotation = {-180.0f, 0.0, 0.0f};
        }
        if (ImGui::MenuItem("Centre Z (Top)")) {
          camera.position = {build_plate_dimension.x / 2.0, 200.0f, -(build_plate_dimension.y / 2.0f)};
          camera.rotation = {90.0f, -90.0, 0.0f};
        }
        ImGui::EndMenu();
      }
      ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Printer")) {
      if (ImGui::MenuItem("Show Printer", "P", show_machine)) toggle_printer();
      if (ImGui::MenuItem("Bed Markings", "M", bed_markings.visible)) toggle_markings();
      #if ENABLED(DELTA)
        if (ImGui::MenuItem("Printable Volume", "V", reach_volume.visible)) toggle_volume();
      #endif
      ImGui::Separator();
      for (uint8_t t = 0; t < MACHINE_TYPE_COUNT; ++t) {
        const MachineType type = MachineType(t);
        if (!MachineModel::is_available(type)) continue;
        const bool is_default = type == MachineModel::default_type();
        char label[40];
        snprintf(label, sizeof(label), "%s%s", MachineModel::type_name(type), is_default ? " (config)" : "");
        if (ImGui::MenuItem(label, nullptr, machine.type == type) && machine.type != type)
          set_machine_type(type);
      }
      ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Extrusion")) {
      if (ImGui::MenuItem("Settings")) {
        open_settings = true;
      }
      if (ImGui::MenuItem("Hide All")) {
        for (auto& ext : extrusion) {
          ext.is_visible = false;
        }
        cut_trail.is_visible = false;
        through_trail.is_visible = false;
        ink_visible = false;
      }
      if (ImGui::MenuItem("Show All")) {
        for (auto& ext : extrusion) {
          ext.is_visible = true;
        }
        cut_trail.is_visible = true;
        through_trail.is_visible = true;
        ink_visible = true;
      }
      if (ImGui::MenuItem("Clear Bed")) {
        for (auto& ext : extrusion) {
          ext.should_clear = true;
        }
        cut_trail.should_clear = true;
        through_trail.should_clear = true;
        Pen::clear();
      }
      if (ImGui::BeginMenu("Visible")) {
        size_t count = 0;
        for (auto& extruder : extrusion) {
          bool vis          = extruder.is_visible;
          std::string label = "Extrusion ";
          label += std::to_string(count);
          if (ImGui::Checkbox(label.c_str(), &vis)) {
            extruder.is_visible = vis;
          }
          ++count;
        }
        if (Cutter::present()) {
          bool vis = cut_trail.is_visible;
          if (ImGui::Checkbox(Cutter::is_laser() ? "Laser Burns" : "Spindle Cuts", &vis)) cut_trail.is_visible = through_trail.is_visible = vis;
        }
        if (Pen::present()) ImGui::Checkbox("Ink", &ink_visible);
        ImGui::EndMenu();
      }
      ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Webcam")) {
      bool on = webcam::enabled();
      if (ImGui::MenuItem("Serve Viewport as Webcam", nullptr, &on)) {
        if (on) webcam::enable(); else webcam::disable();
      }
      if (webcam::enabled()) {
        char url[64];
        snprintf(url, sizeof(url), "Stream:   http://localhost:%u/stream", unsigned(webcam::port()));
        ImGui::TextUnformatted(url);
        snprintf(url, sizeof(url), "Snapshot: http://localhost:%u/snapshot", unsigned(webcam::port()));
        ImGui::TextUnformatted(url);
        ImGui::Text("Clients: %u", unsigned(webcam::client_count()));
      }
      else ImGui::TextDisabled("Off. Hosts such as OctoPrint can show it as a webcam.");
      ImGui::EndMenu();
    }
    ImGui::EndMenuBar();
  }

  if (open_settings) {
    ImGui::OpenPopup("Extrusion Settings");
  }
}

//
// Apply a pending POST /view request and publish the camera for GET /view
//
void Visualisation::apply_view_request() {
  view_control::Request r;
  bool have = false;
  {
    std::scoped_lock lock(view_control::mutex);
    if (view_control::pending) { r = view_control::request; view_control::pending = false; have = true; }
  }
  if (have) {
    if (!r.machine.empty()) {
      const MachineType type = machine_type_from_name(r.machine.c_str());
      if (MachineModel::is_available(type) && type != machine.type) {
        machine.build(type, lit_program);
        machine.set_visible(show_machine);
        render_list_dirty = true;
      }
    }
    camera_mode = CAMERA_TURNTABLE;
    if (!r.preset.empty()) {
      if (r.preset == "home") turntable = turntable_home();
      else if (r.preset == "front") turntable_preset(0, 15);
      else if (r.preset == "right") turntable_preset(90, 15);
      else if (r.preset == "back")  turntable_preset(180, 15);
      else if (r.preset == "left")  turntable_preset(-90, 15);
      else if (r.preset == "top")   turntable_preset(0, 89);
      else if (r.preset == "iso")   turntable_preset(30, 25);
    }
    if (r.has_yaw) turntable.yaw = r.yaw;
    if (r.has_pitch) turntable.pitch = r.pitch;
    if (r.has_distance) turntable.distance = r.distance;
    if (r.has_target) {   // Marlin -> GL. A hanging plotter's Y is up the wall.
      const glm::vec3 t { r.target[0], r.target[1], r.target[2] };
      turntable.target = machine.type == MACHINE_POLARGRAPH ? t : glm::vec3(t.x, t.z, -t.y);
    }
    if (r.has_follow) follow_nozzle = r.follow;
    if (r.has_markings) { bed_markings.set_visible(r.markings); bed_markings_dirty = true; }
    if (r.has_volume) reach_volume.set_visible(r.volume);
    auto_rotate = false;
  }
  std::scoped_lock lock(view_control::mutex);
  auto& s = view_control::state;
  s.turntable = camera_mode == CAMERA_TURNTABLE;
  s.yaw = turntable.yaw; s.pitch = turntable.pitch; s.distance = turntable.distance;
  const bool wall = machine.type == MACHINE_POLARGRAPH;
  s.target[0] = turntable.target.x;
  s.target[1] = wall ? turntable.target.y : -turntable.target.z;
  s.target[2] = wall ? turntable.target.z : turntable.target.y;
  s.follow = follow_nozzle;
  s.machine = MachineModel::type_name(machine.type);
  s.tool_held = machine.type == MACHINE_TOOLCHANGER ? machine.tool_held.load() : -2;
  s.tool_collisions = machine.tool_collisions.load(); s.tool_colliding = machine.tool_colliding.load();
  s.docks = s.bed_mount = "";
  if (machine.type == MACHINE_TOOLCHANGER) {
    const CubeLayout l = CubeLayout::for_type(MACHINE_TOOLCHANGER);
    s.docks = l.docks_front() ? "front" : "rear";
    s.bed_mount = l.pillar() ? "pillar" : "rods";
  }
  s.markings = bed_markings.visible;
  s.volume = reach_volume.visible;
}

//
// Switch the printer model shown in the viewport.
// The caller must hold extrusion_mutex (the viewport menu callback does). It's
// a plain std::mutex, so locking it again here deadlocked the UI thread.
//
void Visualisation::set_machine_type(const MachineType type) {
  machine.build(type, lit_program);
  machine.set_visible(show_machine);
  render_list_dirty = true;
  if (camera_mode == CAMERA_TURNTABLE && !follow_nozzle) {
    const TurntableView home = turntable_home();
    turntable.target = home.target;
    turntable.distance = home.distance;
  }
}

//
// Turntable camera
//

// Home view: 3/4 from the front-right, framing the whole build volume
TurntableView Visualisation::turntable_home() const {
  // Frame the printer model, or the build volume when the model is hidden.
  // GL coordinates: X right, Y up, Z toward the viewer (Marlin -Y)
  glm::vec3 lo { 0.0f, 0.0f, -float(build_plate_dimension.y) },
            hi { float(build_plate_dimension.x), float(Z_MAX_POS - Z_MIN_POS), 0.0f };
  if (show_machine) { lo = machine.bounds_min; hi = machine.bounds_max; }
  const glm::vec3 size = hi - lo;
  TurntableView v;
  v.target = (lo + hi) * 0.5f;
  // Distance at which the bounding sphere fits the vertical field of view
  const float radius = glm::length(size) * 0.5f;
  v.distance = radius / sin(camera.fov * 0.5f) * 0.9f;
  if (machine.type == MACHINE_POLARGRAPH) { v.yaw = 20.0f; v.pitch = 5.0f; }   // It faces the viewer
  return v;
}

void Visualisation::turntable_preset(const float yaw, const float pitch) {
  turntable.yaw = yaw;
  turntable.pitch = pitch;
  auto_rotate = false;
}

// Place the camera on a sphere around the target
void Visualisation::turntable_apply() {
  turntable.pitch = glm::clamp(turntable.pitch, -10.0f, 89.0f);
  turntable.distance = glm::clamp(turntable.distance, 20.0f, 4500.0f);
  turntable.yaw = fmod(turntable.yaw, 360.0f);
  const float yaw = glm::radians(turntable.yaw), pitch = glm::radians(turntable.pitch);
  const glm::vec3 offset { sin(yaw) * cos(pitch), sin(pitch), cos(yaw) * cos(pitch) };
  camera.look_at(turntable.target + offset * turntable.distance, turntable.target);
}

void Visualisation::set_camera_mode(const CameraMode mode) {
  if (mode == camera_mode) return;
  if (mode == CAMERA_FLY) {
    // Fly continues from the current turntable view (look_at synced the angles)
    follow_mode = FOLLOW_NONE;
    camera.update_view();
  }
  else
    turntable_apply();
  camera_mode = mode;
}

// Printer menu toggles, also on the P / M / V keys
void Visualisation::toggle_printer() {
  show_machine = !show_machine;
  machine.set_visible(show_machine);
}
void Visualisation::toggle_markings() {
  bed_markings.set_visible(!bed_markings.visible);
  bed_markings_dirty = true;
}
void Visualisation::toggle_volume() {
  TERN_(DELTA, reach_volume.set_visible(!reach_volume.visible));
}

// Left-drag rotates the printer, right/middle-drag pans, wheel zooms.
// The pointer is never captured.
void Visualisation::turntable_input(Viewport& viewport, const float delta) {
  ImGuiIO& io = ImGui::GetIO();

  if (viewport.active) {
    const ImVec2 d = io.MouseDelta;
    if (ImGui::IsMouseDown(ImGuiMouseButton_Left) && !io.KeyShift) {
      turntable.yaw   -= d.x * 0.3f;  // Drag right: printer turns right
      turntable.pitch += d.y * 0.3f;  // Drag down: tip the top toward the viewer
      auto_rotate = false;
    }
    else if (ImGui::IsMouseDown(ImGuiMouseButton_Right) || ImGui::IsMouseDown(ImGuiMouseButton_Middle) || io.KeyShift) {
      // Pan in the view plane, scaled so the point under the cursor tracks it
      const float units_per_pixel = 2.0f * turntable.distance * tan(camera.fov * 0.5f) / std::max(1.0f, viewport.viewport_size.y);
      turntable.target += (-d.x * camera.right + d.y * camera.up) * units_per_pixel;
      follow_nozzle = false;
    }
  }

  if (viewport.hovered && io.MouseWheel != 0)
    turntable.distance *= pow(1.0f - turntable_wheel_zoom, io.MouseWheel);

  if (viewport.double_clicked) turntable = turntable_home();

  if (viewport.focused) {
    if (ImGui::IsKeyPressed(ImGuiKey_R)) turntable = turntable_home();
    if (ImGui::IsKeyPressed(ImGuiKey_F)) follow_nozzle ^= true;
    if (ImGui::IsKeyPressed(ImGuiKey_1) || ImGui::IsKeyPressed(ImGuiKey_Keypad1)) turntable_preset( 0.0f,  0.0f);
    if (ImGui::IsKeyPressed(ImGuiKey_3) || ImGui::IsKeyPressed(ImGuiKey_Keypad3)) turntable_preset(90.0f,  0.0f);
    if (ImGui::IsKeyPressed(ImGuiKey_7) || ImGui::IsKeyPressed(ImGuiKey_Keypad7)) turntable_preset( 0.0f, 89.0f);
    if (ImGui::IsKeyPressed(ImGuiKey_0) || ImGui::IsKeyPressed(ImGuiKey_Keypad0)) turntable_preset(30.0f, 25.0f);
    // Arrow keys turn and tilt; +/- zoom
    const float turn = 90.0f * delta;
    if (ImGui::IsKeyDown(ImGuiKey_LeftArrow))  turntable.yaw   += turn;
    if (ImGui::IsKeyDown(ImGuiKey_RightArrow)) turntable.yaw   -= turn;
    if (ImGui::IsKeyDown(ImGuiKey_UpArrow))    turntable.pitch += turn;
    if (ImGui::IsKeyDown(ImGuiKey_DownArrow))  turntable.pitch -= turn;
    if (ImGui::IsKeyDown(ImGuiKey_Equal) || ImGui::IsKeyDown(ImGuiKey_KeypadAdd))      turntable.distance *= 1.0f - turntable_key_zoom * delta;
    if (ImGui::IsKeyDown(ImGuiKey_Minus) || ImGui::IsKeyDown(ImGuiKey_KeypadSubtract)) turntable.distance *= 1.0f + turntable_key_zoom * delta;
  }

  if (auto_rotate && !viewport.active) turntable.yaw += 12.0f * delta;
}

// Free-flying camera (the original controls)
void Visualisation::fly_input(Viewport& viewport, const float delta) {
  static bool invert_pan = false;
  auto& ex = extrusion[0];

  if (viewport.focused) {
    // R = Camera Reset
    if (ImGui::IsKeyDown(ImGuiKey_R)) {
      follow_mode = FOLLOW_NONE;
      camera = initCamera;
      camera.generate();
    }
    // W A S D = Camera Pan
    if (ImGui::IsKeyDown(ImGuiKey_W)) {
      const glm::vec3 dist = camera.world_up * camera.speed * delta;
      camera.position += invert_pan ? -dist : dist;
    }
    if (ImGui::IsKeyDown(ImGuiKey_S)) {
      const glm::vec3 dist = camera.world_up * camera.speed * delta;
      camera.position -= invert_pan ? -dist : dist;
    }
    if (ImGui::IsKeyDown(ImGuiKey_A)) {
      const glm::vec3 dist = glm::normalize(glm::cross(camera.direction, camera.up)) * camera.speed * delta;
      camera.position -= invert_pan ? -dist : dist;
    }
    if (ImGui::IsKeyDown(ImGuiKey_D)) {
      const glm::vec3 dist = glm::normalize(glm::cross(camera.direction, camera.up)) * camera.speed * delta;
      camera.position += invert_pan ? -dist : dist;
    }
    // I = Invert WASD
    if (ImGui::IsKeyPressed(ImGuiKey_I)) {
      invert_pan ^= true;
    }
    // E / Q = Camera Zoom / Unzoom
    if (ImGui::IsKeyDown(ImGuiKey_E)) {
      camera.position += fly_key_zoom * camera.direction * delta;
    }
    if (ImGui::IsKeyDown(ImGuiKey_Q)) {
      camera.position -= fly_key_zoom * camera.direction * delta;
    }
    if (ImGui::IsKeyPressed(ImGuiKey_F)) {
      follow_mode = follow_mode == FOLLOW_Z ? FOLLOW_NONE : FOLLOW_Z;
      if (follow_mode != FOLLOW_NONE) {
        camera.position = glm::vec3(ex.position.x, ex.position.y + 10.0, ex.position.z);
        camera.rotation.y = -89.99999;
      }
    }
    if (ImGui::IsKeyPressed(ImGuiKey_G)) {
      follow_mode = follow_mode == FOLLOW_XY ? FOLLOW_NONE : FOLLOW_XY;
      if (follow_mode != FOLLOW_NONE)
        follow_offset = camera.position - glm::vec3(ex.position);
    }
    if (ImGui::GetIO().MouseWheel != 0 && viewport.hovered) {
      camera.position += fly_wheel_zoom * camera.direction * ImGui::GetIO().MouseWheel;
    }
  }

  bool last_mouse_captured = mouse_captured;
  if (ImGui::IsMouseDown(0) && viewport.active) {
    mouse_captured = true;
  } else if (!ImGui::IsMouseDown(0)) {
    mouse_captured = false;
  }

  // IMGUI: Relative Mouse mode within a window does not seem to be supported through the imgui mouse api
  if (mouse_captured && !last_mouse_captured) {        // Mouse button was just pressed
    ImVec2 mouse_pos = ImGui::GetMousePos();
    mouse_lock_pos = { mouse_pos.x, mouse_pos.y };
    SDL_SetWindowGrab(SDL_GL_GetCurrentWindow(), SDL_TRUE);
    SDL_SetRelativeMouseMode(SDL_TRUE);
    SDL_GetRelativeMouseState(nullptr, nullptr);
  } else if (!mouse_captured && last_mouse_captured) { // Mouse button was just released
    SDL_SetRelativeMouseMode(SDL_FALSE);
    SDL_SetWindowGrab(SDL_GL_GetCurrentWindow(), SDL_FALSE);
    SDL_WarpMouseInWindow(SDL_GL_GetCurrentWindow(), mouse_lock_pos.x, mouse_lock_pos.y);
    SDL_GetRelativeMouseState(nullptr, nullptr);
  } else if (mouse_captured) {                         // Mouse button is being held
    int rel_x, rel_y;
    SDL_GetRelativeMouseState(&rel_x, &rel_y);
    camera.rotation.x -= rel_x * 0.2;
    camera.rotation.y -= rel_y * 0.2;
    if (camera.rotation.y > 89.0f) camera.rotation.y = 89.0f;
    else if (camera.rotation.y < -89.0f) camera.rotation.y = -89.0f;
  }
}

//
// UI – viewport rendering + camera controls
//
void Visualisation::ui_viewport_callback(UiWindow* window) {
  std::scoped_lock extrusion_lock(extrusion_mutex);
  auto now = clock.now();
  float delta = std::chrono::duration_cast<std::chrono::duration<float>>(now- last_update).count();
  last_update = now;

  Viewport& viewport = *((Viewport*)window);

  if (viewport.dirty) {
    viewport.viewport_size.x = viewport.viewport_size.x > 0 ? viewport.viewport_size.x : 0;
    viewport.viewport_size.y = viewport.viewport_size.y > 0 ? viewport.viewport_size.y : 0;
    framebuffer->update(viewport.viewport_size.x, viewport.viewport_size.y);
    viewport_height = viewport.viewport_size.y;
    viewport.texture_id = framebuffer->texture_id();
    camera.update_aspect_ratio(viewport.viewport_size.x / viewport.viewport_size.y);
  }

  if (camera_mode == CAMERA_TURNTABLE)
    turntable_input(viewport, delta);
  else
    fly_input(viewport, delta);

  // Show / hide keys, in either camera mode
  if (viewport.focused) {
    if (ImGui::IsKeyPressed(ImGuiKey_P, false)) toggle_printer();
    if (ImGui::IsKeyPressed(ImGuiKey_M, false)) toggle_markings();
    if (ImGui::IsKeyPressed(ImGuiKey_V, false)) toggle_volume();
  }

  //
  // Render the “Extrusion Settings” popup
  //
  if (ImGui::BeginPopup("Extrusion Settings")) {
    ImGui::PushItemWidth(150);
    ImGui::Text("Extrude Width    ");
    ImGui::PopItemWidth();
    ImGui::PushItemWidth(50);
    ImGui::SameLine();
    ImGui::InputFloat("##Extrude_Width", &extrude_width);
    ImGui::PopItemWidth();

    ImGui::PushItemWidth(150);
    ImGui::Text("Extrude Thickness");
    ImGui::PopItemWidth();
    ImGui::PushItemWidth(50);
    ImGui::SameLine();
    ImGui::InputFloat("##Extrude_Thickness", &extrude_thickness);
    ImGui::PopItemWidth();

    ImGui::PushItemWidth(150);
    ImGui::Text("Extrusion Check Min");
    ImGui::PopItemWidth();
    ImGui::PushItemWidth(100);
    ImGui::InputDouble("##Extrusion_Check_Min", &m_config.extrusion_check_min_line_length);
    ImGui::PopItemWidth();

    ImGui::PushItemWidth(150);
    ImGui::Text("Extrusion Check Vertical Max");
    ImGui::PopItemWidth();
    ImGui::PushItemWidth(100);
    ImGui::InputDouble("##Extrusion_Check_Vertical_Max", &m_config.extrusion_check_max_vertical_deviation);
    ImGui::PopItemWidth();

    ImGui::PushItemWidth(150);
    ImGui::Text("Extrusion Segment Min Length");
    ImGui::PopItemWidth();
    ImGui::PushItemWidth(100);
    ImGui::InputDouble("##Extrusion_Segment_Min_Length", &m_config.extrusion_segment_minimum_length);
    ImGui::PopItemWidth();

    ImGui::PushItemWidth(150);
    ImGui::Text("Extrusion Collinearity Max Deviation");
    ImGui::PopItemWidth();
    ImGui::PushItemWidth(100);
    ImGui::InputDouble("##Extrusion_Collinearity_Max_Deviation", &m_config.extrusion_segment_collinearity_max_deviation);
    ImGui::PopItemWidth();
    ImGui::EndPopup();
  }
};

//
// UI – info panel (FPS, shader reload)
//
void Visualisation::ui_info_callback(UiWindow* w) {
  ImGui::Text("Application average %.3f ms/frame", 1000.0f / ImGui::GetIO().Framerate);
  ImGui::Text("%.1f FPS", ImGui::GetIO().Framerate);

  if (ImGui::Button("Reload Shaders")) {
    if (!extrusion_program->reload()) {
      logger::warning("Shader Reload Failed!\n");
    }
  }
}
