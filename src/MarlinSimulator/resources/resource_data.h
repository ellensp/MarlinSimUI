#pragma once

namespace resource {

static const char * data_shader_extrusion_gs = R"SHADERSTR(
  #version 330 core
  layout (lines_adjacency) in;
  layout (triangle_strip, max_vertices = 28) out;

  in vec3 g_normal[];
  in vec4 g_color[];
  out vec4 v_color;
  out vec3 v_normal;
  out vec4 v_position;

  uniform mat4 u_mvp;
  uniform float u_layer_thickness;// = 0.3;
  uniform float u_layer_width;// = 0.4;
  uniform vec3 u_layer_normal;    // Which way the layers stack. Flat printers: (0,1,0). A belt printer's layers lie in the tilted gantry plane.

  vec4 mvp_vertices[9];
  vec4 vertices[9];
  void emit(const int a, const int b, const int c, const int d) {
    gl_Position = mvp_vertices[a]; v_position = vertices[a]; EmitVertex();
    gl_Position = mvp_vertices[b]; v_position = vertices[b]; EmitVertex();
    gl_Position = mvp_vertices[c]; v_position = vertices[c]; EmitVertex();
    gl_Position = mvp_vertices[d]; v_position = vertices[d]; EmitVertex();
    EndPrimitive();
  }

  const float epsilon = 0.0004;

  void main() {
    vec3 prev = gl_in[0].gl_Position.xyz;
    vec3 start = gl_in[1].gl_Position.xyz;
    vec3 end = gl_in[2].gl_Position.xyz;
    vec3 next = gl_in[3].gl_Position.xyz;

    vec4 prev_color = g_color[1];
    vec4 active_color = g_color[2];
    vec4 next_color = g_color[3];

    vec3 forward = normalize(end - start);
    bool flat_layers = u_layer_normal == vec3(0.0, 1.0, 0.0);
    vec3 layer_n = flat_layers ? g_normal[2] : u_layer_normal;
    vec3 left = normalize(cross(forward, layer_n)); // what if formward is world_up? zero vector
    if (left == vec3(0.0)) return; //panic

    vec3 up = normalize(cross(forward, left));
    up *= sign(up); // make sure up is positive
    if (!flat_layers) up = layer_n; // tilted layers: the thickness goes along the layer normal, the width stays in the layer plane

    bool first_segment = length(start - prev) < epsilon;
    bool last_segment = length(end - next) < epsilon;
    vec3 a = normalize(start - prev);
    vec3 b = normalize(start - end);
    vec3 c = (a + b) * 0.5;
    vec3 start_lhs = normalize(c) * sign(dot(c, left));
    a = normalize(end - start);
    b = normalize(end - next);
    c = (a + b) * 0.5;
    vec3 end_lhs = normalize(c) * sign(dot(c, left));



    // Directions within the layer plane (flat layers: the XZ directions, as before)
    vec3 plane_a = normalize(start - prev - layer_n * dot(start - prev, layer_n));
    vec3 plane_b = normalize(end - start - layer_n * dot(end - start, layer_n));
    vec3 plane_c = normalize(next - end - layer_n * dot(next - end, layer_n));
    // A path leaves the layer plane when it moves along the layer normal (flat: any Y change; tilted: a small tolerance for float noise)
    float out_of_plane = abs(dot(normalize(next - prev), layer_n));
    bool leaves_plane = flat_layers ? out_of_plane != 0.0 : out_of_plane > 0.01;

    // remove edge cases that will break teh following algorithm, angle more than 90 degrees or 0 (points collinear), also break on extrude state change (color)
    if(first_segment || active_color.a != prev_color.a || leaves_plane || dot(plane_a, plane_b) < epsilon || dot(plane_a, plane_b) > 1.0 - epsilon) {
      start_lhs = left;
      first_segment = true;
    }
    if(last_segment || active_color.a != next_color.a || leaves_plane || dot(plane_b, plane_c) < epsilon || dot(plane_b, plane_c) > 1.0 - epsilon) {
      end_lhs = left;
      last_segment = true;
    }

    float start_join_scale = dot(start_lhs, left);
    float end_join_scale = dot(end_lhs, left);
    start_lhs *= u_layer_width * 0.5;
    end_lhs *= u_layer_width * 0.5;

    float half_layer_width = u_layer_width / 2.0;
    vertices[0] = vec4(start - start_lhs / start_join_scale, 1.0); // top_back_left
    vertices[1] = vec4(start + start_lhs / start_join_scale, 1.0); // top_back_right
    vertices[2] = vec4(end   - end_lhs / end_join_scale, 1.0);   // top_front_left
    vertices[3] = vec4(end   + end_lhs / end_join_scale, 1.0);   // top_front_right
    vertices[4] = vec4(start - start_lhs / start_join_scale - (up * u_layer_thickness), 1.0); // bottom_back_left
    vertices[5] = vec4(start + start_lhs / start_join_scale - (up * u_layer_thickness), 1.0); // bottom_back_right
    vertices[6] = vec4(end   - end_lhs / end_join_scale - (up * u_layer_thickness), 1.0);   // bottom_front_left
    vertices[7] = vec4(end   + end_lhs / end_join_scale - (up * u_layer_thickness), 1.0);   // bottom_front_right

    mvp_vertices[0] = u_mvp * vertices[0];
    mvp_vertices[1] = u_mvp * vertices[1];
    mvp_vertices[2] = u_mvp * vertices[2];
    mvp_vertices[3] = u_mvp * vertices[3];
    mvp_vertices[4] = u_mvp * vertices[4];
    mvp_vertices[5] = u_mvp * vertices[5];
    mvp_vertices[6] = u_mvp * vertices[6];
    mvp_vertices[7] = u_mvp * vertices[7];

    vertices[8] = vec4(start - (left * half_layer_width) + (up * 1.0), 1.0);
    mvp_vertices[8] = u_mvp * vertices[8];

    v_color = active_color;
    v_normal = forward;
    if (last_segment) emit(2, 3, 6, 7); // thise should be rounded ends of path diamter, not single po
    v_normal = -forward;
    if (first_segment) emit(1, 0, 5, 4);
    v_normal = -left;
    emit(3, 1, 7, 5);
    v_normal = left;
    emit(0, 2, 4, 6);
    v_normal = up;
    emit(0, 1, 2, 3);
    v_normal = -up;
    emit(5, 4, 7, 6);

    //emit(0, 1, 8, 0); //show up normal
  })SHADERSTR";

static const char * data_shader_extrusion_vs = R"SHADERSTR(
  #version 330 core
  layout(location = 0) in vec3 i_position;
  layout(location = 1) in vec3 i_normal;
  layout(location = 2) in vec4 i_color;
  out vec4 g_color;
  out vec3 g_normal;
  void main() {
      g_color = i_color;
      g_normal = i_normal;
      gl_Position = vec4( i_position, 1.0 );
  })SHADERSTR";

static const char * data_shader_extrusion_fs = R"SHADERSTR(
  #version 330 core
  in vec4 v_color;
  out vec4 o_color;
  in vec3 v_normal;
  in vec4 v_position;

  uniform vec3 u_view_position;
  void main() {
      if(v_color.a < 0.1) discard;

      float ambient_level = 0.1;
      vec3 ambient_color = vec3(1.0, 0.86, 0.66);
      vec3 ambient = ambient_color * ambient_level;

      vec3 light_position = vec3(0,300,0);
      vec3 norm = normalize(v_normal);
      vec3 light_direction = light_position - v_position.xyz;
      float d = length(light_direction);
      float attenuation = 1.0 / ( 1.0 + 0.005 * d); // simplication of 1.0/(1.0 + c1*d + c2*d^2)
      light_direction = normalize(light_direction);
      vec3 diffuse_color = ambient_color;
      float diff = max(dot(norm, light_direction), 0.0);
      vec3 diffuse = diff * diffuse_color;

      float specular_strength = 0.5;
      vec3 view_direction = normalize(u_view_position - v_position.xyz);
      vec3 reflect_direction = reflect(-light_direction, norm);

      float spec = pow(max(dot(view_direction, reflect_direction), 0.0), 32);
      vec3 specular = specular_strength * spec * diffuse_color;

      if(v_color.a < 0.1) {
        o_color = vec4(vec3(0.0, 0.0, 1.0) * (ambient + ((diffuse + specular) * attenuation)), v_color.a);
      } else {
        o_color = vec4(v_color.rgb * (ambient + ((diffuse + specular) * attenuation)), v_color.a);
      }
  })SHADERSTR";

// Pen lines: flat on the bed plane (model space XZ), one GL line per straight piece, drawn as a strip with round ends,
// so pieces join smoothly at any angle and a zero-length piece is a dot. The line width is in the normal's x.
static const char * data_shader_ink_vs = R"SHADERSTR(
  #version 330 core
  layout(location = 0) in vec3 i_position;
  layout(location = 1) in vec3 i_normal;
  layout(location = 2) in vec4 i_color;
  out vec4 g_color;
  out float g_width;
  void main() {
      g_color = i_color;
      g_width = i_normal.x;
      gl_Position = vec4(i_position, 1.0);
  })SHADERSTR";

static const char * data_shader_ink_gs = R"SHADERSTR(
  #version 330 core
  layout (lines) in;
  layout (triangle_strip, max_vertices = 4) out;
  in vec4 g_color[];
  in float g_width[];
  flat out vec4 v_color;
  flat out float v_length;
  flat out float v_radius;
  out vec2 v_along;           // Along the line from its start, and across it
  uniform mat4 u_mvp;
  uniform float u_min_width;  // About a pixel from here, so fine lines don't break up at a distance
  void corner(vec3 p, vec2 along) {
    v_color = g_color[1]; v_length = distance(gl_in[0].gl_Position.xz, gl_in[1].gl_Position.xz);
    v_radius = max(g_width[1], u_min_width) * 0.5;
    v_along = along;
    gl_Position = u_mvp * vec4(p, 1.0);
    EmitVertex();
  }
  void main() {
    vec3 a = gl_in[0].gl_Position.xyz, b = gl_in[1].gl_Position.xyz;
    float len = distance(a.xz, b.xz), r = max(g_width[1], u_min_width) * 0.5;
    vec2 d = len > 0.0001 ? (b.xz - a.xz) / len : vec2(1.0, 0.0);
    vec3 t = vec3(d.x, 0.0, d.y) * r, n = vec3(-d.y, 0.0, d.x) * r;
    corner(a - t - n, vec2(-r, -r));
    corner(a - t + n, vec2(-r, r));
    corner(b + t - n, vec2(len + r, -r));
    corner(b + t + n, vec2(len + r, r));
    EndPrimitive();
  })SHADERSTR";

static const char * data_shader_ink_fs = R"SHADERSTR(
  #version 330 core
  flat in vec4 v_color;
  flat in float v_length;
  flat in float v_radius;
  in vec2 v_along;
  out vec4 o_color;
  void main() {
      if (distance(v_along, vec2(clamp(v_along.x, 0.0, v_length), 0.0)) > v_radius) discard;
      o_color = v_color;
  })SHADERSTR";

static const char * data_shader_default_vs = R"SHADERSTR(
  #version 330 core
  layout(location = 0) in vec3 i_position;
  layout(location = 1) in vec3 i_normal;
  layout(location = 2) in vec4 i_color;
  out vec4 v_color;
  out vec3 v_normal;
  out vec3 v_position;
  uniform mat4 u_mvp;
  void main() {
      v_color = i_color;
      v_normal = i_normal;
      v_position = i_position;
      gl_Position = u_mvp * vec4( i_position, 1.0 );
  })SHADERSTR";

static const char * data_shader_default_fs = R"SHADERSTR(
  #version 330 core
  in vec4 v_color;
  in vec3 v_normal;
  in vec3 v_position;
  out vec4 o_color;
  uniform vec4 u_tint; // Per-mesh recolor: rgb blended over the vertex color by a (bed temperature)
  uniform float u_dim; // Per-mesh brightness: 1 normal, 0.5 half as bright (fault blink)
  void main() {
      if(v_color.a < 0.1) {
        //discard;
        o_color = vec4(0.0, 0.0, 1.0, 1.0);
      } else {
        o_color = vec4(mix(v_color.rgb, u_tint.rgb, u_tint.a) * u_dim, v_color.a);
      }
  })SHADERSTR";

// Lit shader for solid models: one directional key light with half-Lambert wrap
static const char * data_shader_lit_vs = R"SHADERSTR(
  #version 330 core
  layout(location = 0) in vec3 i_position;
  layout(location = 1) in vec3 i_normal;
  layout(location = 2) in vec4 i_color;
  out vec4 v_color;
  out vec3 v_normal;
  uniform mat4 u_mvp;
  uniform mat4 u_model;
  void main() {
      v_color = i_color;
      v_normal = normalize(transpose(inverse(mat3(u_model))) * i_normal);
      gl_Position = u_mvp * vec4(i_position, 1.0);
  })SHADERSTR";

static const char * data_shader_lit_fs = R"SHADERSTR(
  #version 330 core
  in vec4 v_color;
  in vec3 v_normal;
  out vec4 o_color;
  uniform vec4 u_tint;  // Per-mesh recolor: rgb blended over the vertex color by a
  uniform float u_glow; // Per-mesh self-illumination, 0..1 (highlights the active hotend)
  uniform float u_dim;  // Per-mesh brightness: 1 normal, 0.5 half as bright (fault blink)
  void main() {
      const vec3 key_dir = normalize(vec3(0.45, 1.0, 0.65));  // From above, front-right
      const vec3 fill_dir = normalize(vec3(-0.6, 0.3, -0.4)); // Soft fill from back-left
      vec3 n = normalize(v_normal);
      float key = dot(n, key_dir) * 0.5 + 0.5;
      float fill = max(dot(n, fill_dir), 0.0);
      float light = 0.25 + 0.7 * key * key + 0.2 * fill;
      light = mix(light, 1.15, u_glow);
      vec3 base = mix(v_color.rgb, u_tint.rgb, u_tint.a);
      o_color = vec4(min(base * light, vec3(1.0)) * u_dim, v_color.a);
  })SHADERSTR";

}

static constexpr char const* imgui_ini = R"(
[Window][DockSpaceWindwow]
Pos=0,19
Size=1728,934
Collapsed=0

[Window][Debug##Default]
Pos=60,60
Size=400,400
Collapsed=0

[Window][Components]
Pos=1451,19
Size=277,934
Collapsed=0
DockId=0x00000002,0

[Window][Simulation]
Pos=0,19
Size=312,467
Collapsed=0
DockId=0x0000000A,0

[Window][Viewport]
Pos=314,19
Size=1135,707
Collapsed=0
DockId=0x00000004,0

[Window][Status]
Pos=0,109
Size=313,611
Collapsed=0
DockId=0x6F13380E,0

[Window][Signal Analyser]
Pos=314,19
Size=1135,707
Collapsed=0
DockId=0x00000004,1

[Window][Pin List]
Pos=1451,19
Size=277,934
Collapsed=0
DockId=0x00000002,1

[Window][Serial Monitor(0)]
Pos=314,728
Size=1135,225
Collapsed=0
DockId=0x00000003,0

[Window][Serial Monitor(1)]
Pos=314,728
Size=1135,225
Collapsed=0
DockId=0x00000003,2

[Window][Serial Monitor(2)]
Pos=314,728
Size=1135,225
Collapsed=0
DockId=0x00000003,1

[Window][Serial Monitor(3)]
Pos=314,728
Size=1135,225
Collapsed=0
DockId=0x00000003,3

[Window][Serial Monitor]
Pos=272,453
Size=623,267
Collapsed=0
DockId=0x00000008,0

[Window][Choose File##ChooseFileDlgKey]
Pos=271,95
Size=678,431
Collapsed=0

[Window][Debug]
Pos=0,488
Size=312,465
Collapsed=0
DockId=0x0000000B,0

[Window][Log]
Pos=314,728
Size=1135,225
Collapsed=0
DockId=0x00000003,4

[Window][Choose File##ChooseSDFileDlgKey]
Pos=271,95
Size=678,431
Collapsed=0

[Window][SerialHost]
Pos=0,488
Size=312,465
Collapsed=0
DockId=0x0000000B,1

[Window][Motion Analyser]
Pos=314,19
Size=1135,707
Collapsed=0
DockId=0x00000004,2

[Table][0x5E7B4F09,4]
RefScale=13
Column 0  Sort=0v

[Table][0xD049C3E8,4]
RefScale=13
Column 0  Sort=0v

[Table][0xC6018A16,4]
RefScale=13
Column 0  Sort=0v

[Docking][Data]
DockSpace       ID=0x6510BC37 Window=0x21AA7A91 Pos=0,19 Size=1728,934 Split=X
  DockNode      ID=0x00000001 Parent=0x6510BC37 SizeRef=1305,962 Split=X
    DockNode    ID=0x00000006 Parent=0x00000001 SizeRef=312,962 Split=Y Selected=0xCA59C0CF
      DockNode  ID=0x0000000A Parent=0x00000006 SizeRef=312,481 Selected=0xCA59C0CF
      DockNode  ID=0x0000000B Parent=0x00000006 SizeRef=312,479 Selected=0xA78E8264
    DockNode    ID=0x00000009 Parent=0x00000001 SizeRef=1270,962 Split=Y
      DockNode  ID=0x00000004 Parent=0x00000009 SizeRef=1584,707 CentralNode=1 Selected=0xC450F867
      DockNode  ID=0x00000003 Parent=0x00000009 SizeRef=1584,225 Selected=0xD9AEB01A
  DockNode      ID=0x00000002 Parent=0x6510BC37 SizeRef=277,962 Selected=0x0AFE37CF
DockSpace       ID=0x6F13380E Pos=0,19 Size=1280,701 Split=Y
  DockNode      ID=0x00000007 Parent=0x6F13380E SizeRef=448,451 CentralNode=1 Selected=0x995B0CF8
  DockNode      ID=0x00000008 Parent=0x6F13380E SizeRef=448,267 Selected=0xB42549D5

)";
