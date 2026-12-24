#include "Accelerometer.h"

// BSD sockets, as in webcam.cpp. On Windows SDLNet_Init() has already called WSAStartup.
#ifdef _WIN32
  #include <winsock2.h>
  #include <ws2tcpip.h>
  using socket_t = SOCKET;
  #define CLOSE_SOCKET closesocket
  #define BAD_SOCKET INVALID_SOCKET
  #define SEND_FLAGS 0
#else
  #include <sys/socket.h>
  #include <netinet/in.h>
  #include <netinet/tcp.h>
  #include <unistd.h>
  using socket_t = int;
  #define CLOSE_SOCKET ::close
  #define BAD_SOCKET (-1)
  #ifdef MSG_NOSIGNAL
    #define SEND_FLAGS MSG_NOSIGNAL
  #else
    #define SEND_FLAGS 0   // macOS: SO_NOSIGPIPE is set on the socket instead
  #endif
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <mutex>
#include <random>   // Before anything that includes Arduino.h, which defines abs()
#include <thread>
#include <vector>

#include <imgui.h>

#include "../execution_control.h"
#include "../agent/json.h"

namespace {

// Index of the "Accelerometer" entry in Kernel::Timers::timers
constexpr size_t timer_index = 5;

constexpr double mm_s2_per_lsb = 0.0039 * 9806.65;
constexpr double lsb_per_g = 1.0 / 0.0039;
constexpr size_t max_buffer = 64 * 1024;   // A client that doesn't read loses samples, as with a real board

Accelerometer* instance = nullptr;

std::atomic_bool running { false };
std::atomic<uint16_t> listen_port { 0 };
std::atomic<uint32_t> connection_id { 0 };  // Counts connections. Odd while a client is connected.
std::atomic<uint64_t> samples_sent { 0 }, samples_dropped { 0 };

socket_t listener = BAD_SOCKET;
std::thread network_thread;

std::mutex buffer_mutex;                    // Guards buffer
std::condition_variable buffer_cv;
std::vector<uint8_t> buffer;

bool connected() { return connection_id.load() & 1; }

bool queue_packet(const uint8_t (&packet)[6]) {
  std::scoped_lock lock(buffer_mutex);
  if (buffer.size() + sizeof(packet) > max_buffer) return false;
  buffer.insert(buffer.end(), std::begin(packet), std::end(packet));
  if (buffer.size() >= 192) buffer_cv.notify_one();
  return true;
}

bool readable(const socket_t s, const int timeout_us) {
  fd_set set; FD_ZERO(&set); FD_SET(s, &set);
  timeval tv { 0, timeout_us };
  return ::select(int(s) + 1, &set, nullptr, nullptr, &tv) > 0;
}

// Noise, touched only on the simulation thread
std::mt19937 generator;
std::normal_distribution<double> normal;

// Send the samples until the client goes away. Anything it sends is ignored, as the real firmware does.
void serve_client(const socket_t s) {
  std::vector<uint8_t> out;
  char ignored[256];
  while (running.load()) {
    if (readable(s, 0) && ::recv(s, ignored, sizeof(ignored), 0) <= 0) return;
    {
      std::unique_lock lock(buffer_mutex);
      buffer_cv.wait_for(lock, std::chrono::milliseconds(20), []{ return buffer.size() >= 192 || !running.load(); });
      out.swap(buffer);
      buffer.clear();
    }
    const char *data = reinterpret_cast<const char*>(out.data());
    size_t size = out.size();
    while (size) {
      const auto n = ::send(s, data, size, SEND_FLAGS);
      if (n <= 0) return;
      data += n; size -= size_t(n);
    }
  }
}

void network_loop(const socket_t l) {
  while (running.load()) {
    if (!readable(l, 100000)) continue;
    const socket_t s = ::accept(l, nullptr, nullptr);
    if (s == BAD_SOCKET) continue;
    int one = 1;
    #ifdef SO_NOSIGPIPE
      setsockopt(s, SOL_SOCKET, SO_NOSIGPIPE, (const char*)&one, sizeof(one));
    #endif
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char*)&one, sizeof(one));
    { std::scoped_lock lock(buffer_mutex); buffer.clear(); }
    ++connection_id;
    serve_client(s);
    ++connection_id;
    CLOSE_SOCKET(s);
  }
}

} // namespace

void ACCEL_IRQHandler() { Accelerometer::isr(); }

Accelerometer::Accelerometer(std::function<glm::vec3()> position)
  : VirtualPrinter::Component("Accelerometer"), position(position),
    frequency { 55.0f, 42.0f, 90.0f }, damping { 0.05f, 0.05f, 0.05f }, noise_mg(10.0f), sample_rate(3200) {
  instance = this;
}

bool Accelerometer::listen(const uint16_t port) {
  if (running.load()) return true;

  const socket_t l = ::socket(AF_INET, SOCK_STREAM, 0);
  if (l == BAD_SOCKET) { fprintf(stderr, "Accelerometer: socket() failed\n"); return false; }
  int reuse = 1;
  setsockopt(l, SOL_SOCKET, SO_REUSEADDR, (const char*)&reuse, sizeof(reuse));

  sockaddr_in address {};
  address.sin_family = AF_INET;
  address.sin_port = htons(port);
  address.sin_addr.s_addr = htonl(INADDR_ANY);
  if (::bind(l, (sockaddr*)&address, sizeof(address)) != 0 || ::listen(l, 1) != 0) {
    fprintf(stderr, "Accelerometer: can't listen on port %u (in use?)\n", unsigned(port));
    CLOSE_SOCKET(l);
    return false;
  }

  listen_port = port;
  listener = l;
  running = true;
  network_thread = std::thread(network_loop, l);

  auto &timer = Kernel::Timers::timers[timer_index];
  timer.initialise(Kernel::TimeControl::frequency);
  timer.start(Kernel::TimeControl::getTicks(), 3200);
  timer.enable();

  printf("Accelerometer: listening on port %u\n", unsigned(port));
  fflush(stdout);
  return true;
}

void Accelerometer::shutdown() {
  if (!running.load()) return;
  running = false;
  buffer_cv.notify_all();
  if (network_thread.joinable()) network_thread.join();
  CLOSE_SOCKET(listener);
  listener = BAD_SOCKET;
}

void Accelerometer::isr() { if (instance) instance->take_samples(); }

void Accelerometer::take_samples() {
  const uint32_t id = connection_id.load();
  if (!(id & 1)) return;

  const uint64_t now = Kernel::TimeControl::getTicks();
  const uint32_t rate = sample_rate.load();
  const uint64_t interval = Kernel::TimeControl::frequency / rate;
  const glm::dvec3 target(position());

  // Start at rest on a new connection, and after the clock jumped
  if (id != connection || now > next_ticks + Kernel::TimeControl::frequency) {
    connection = id;
    next_ticks = now;
    until_rate = 0;
    mass = target;
    velocity = acceleration = {};
  }

  // The timer may run late, so go by the clock to keep the sample rate exact
  for (; next_ticks <= now; next_ticks += interval) {
    if (!until_rate) { send_rate(); until_rate = rate; }
    --until_rate;
    step(target, 1.0 / rate);
    send_sample();
  }
}

// Move the mass of each axis for one sample. Several small steps keep its frequency right.
void Accelerometer::step(const glm::dvec3 &target, const double dt) {
  constexpr int substeps = 8;
  for (int axis = 0; axis < 3; ++axis) {
    const double hz = frequency[axis].load();
    if (hz <= 0) {   // Rigid: the acceleration of the carriage itself
      const double v = (target[axis] - mass[axis]) / dt;
      acceleration[axis] = (v - velocity[axis]) / dt;
      velocity[axis] = v;
      mass[axis] = target[axis];
      continue;
    }
    const double w = 2.0 * M_PI * hz, c = 2.0 * double(damping[axis].load()) * w, h = dt / substeps;
    for (int i = 0; i < substeps; ++i) {
      acceleration[axis] = w * w * (target[axis] - mass[axis]) - c * velocity[axis];
      velocity[axis] += acceleration[axis] * h;
      mass[axis] += velocity[axis] * h;
    }
  }
}

void Accelerometer::send_sample() {
  const double noise = noise_mg.load() / 1000.0 * lsb_per_g;
  uint64_t bits = 0;
  for (int axis = 0; axis < 3; ++axis) {
    double lsb = acceleration[axis] / mm_s2_per_lsb + normal(generator) * noise;
    if (axis == 2) lsb += lsb_per_g;   // Gravity
    const int64_t value = std::clamp<int64_t>(std::llround(lsb), -4096, 4095);
    bits |= uint64_t(value & 0x1FFF) << (13 * axis);
  }
  const uint8_t packet[6] = { 0xFF, uint8_t(bits), uint8_t(bits >> 8), uint8_t(bits >> 16), uint8_t(bits >> 24), uint8_t(bits >> 32) };
  if (queue_packet(packet)) ++samples_sent; else ++samples_dropped;
}

void Accelerometer::send_rate() {
  const uint32_t rate = sample_rate.load();
  const uint8_t lo = rate & 0xFF, hi = rate >> 8;
  const uint8_t packet[6] = { 0xFE, 'R', lo, hi, uint8_t(~lo), uint8_t(~hi) };
  queue_packet(packet);
}

void Accelerometer::ui_widget() {
  if (!listen_port.load()) {
    ImGui::TextWrapped("Off. Start the simulator with --accel-port <n>.");
    return;
  }
  ImGui::Text("Port %u: %s", unsigned(listen_port.load()), connected() ? "connected" : "waiting for a client");
  static constexpr const char* names[3] = { "X", "Y", "Z" };
  for (int axis = 0; axis < 3; ++axis) {
    ImGui::PushID(axis);
    float hz = frequency[axis].load(), zeta = damping[axis].load();
    ImGui::Text("%s", names[axis]);
    if (ImGui::SliderFloat("Resonance (Hz)", &hz, 0.0f, 200.0f, hz > 0 ? "%.1f" : "rigid")) frequency[axis] = hz;
    if (ImGui::SliderFloat("Damping", &zeta, 0.0f, 0.5f, "%.3f")) damping[axis] = zeta;
    ImGui::PopID();
  }
  float noise = noise_mg.load();
  if (ImGui::SliderFloat("Noise (mg)", &noise, 0.0f, 50.0f, "%.1f")) noise_mg = noise;
}

void Accelerometer::serialize(agent::JsonWriter& writer) const {
  writer.begin_object();
  writer.member("port", int64_t(listen_port.load()));
  writer.member("connected", connected());
  writer.member("sample_rate", int64_t(sample_rate.load()));
  writer.member("samples_sent", int64_t(samples_sent.load()));
  writer.member("samples_dropped", int64_t(samples_dropped.load()));
  writer.member("noise_mg", double(noise_mg.load()));
  static constexpr const char* keys[3][2] = { { "x_hz", "x_damping" }, { "y_hz", "y_damping" }, { "z_hz", "z_damping" } };
  for (int axis = 0; axis < 3; ++axis) {
    writer.member(keys[axis][0], double(frequency[axis].load()));
    writer.member(keys[axis][1], double(damping[axis].load()));
  }
  writer.end_object();
}

// {"x_hz": 55, "x_damping": 0.05} set the resonance of an axis (0 Hz: rigid).
// {"noise_mg": 10} sets the noise. {"sample_rate": 3200 or 1600} picks the sensor's rate.
bool Accelerometer::apply(const agent::JsonValue& body, std::string& error) {
  bool applied = false;
  double value;
  static constexpr const char* keys[3][2] = { { "x_hz", "x_damping" }, { "y_hz", "y_damping" }, { "z_hz", "z_damping" } };
  for (int axis = 0; axis < 3; ++axis) {
    if (body.get_double(keys[axis][0], value)) {
      if (!(value >= 0 && value <= max_frequency)) { error = std::string("'") + keys[axis][0] + "' must be from 0 to 400"; return false; }
      frequency[axis] = float(value); applied = true;
    }
    if (body.get_double(keys[axis][1], value)) {
      if (!(value >= 0 && value <= 1)) { error = std::string("'") + keys[axis][1] + "' must be from 0 to 1"; return false; }
      damping[axis] = float(value); applied = true;
    }
  }
  if (body.get_double("noise_mg", value)) {
    if (!(value >= 0 && value <= 1000)) { error = "'noise_mg' must be from 0 to 1000"; return false; }
    noise_mg = float(value); applied = true;
  }
  if (body.get_double("sample_rate", value)) {
    if (value != 3200 && value != 1600) { error = "'sample_rate' must be 3200 or 1600"; return false; }
    sample_rate = uint32_t(value); applied = true;
  }
  if (!applied) error = "expected 'x_hz', 'x_damping' (also y, z), 'noise_mg' or 'sample_rate'";
  return applied;
}
