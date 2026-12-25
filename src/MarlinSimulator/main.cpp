#include <thread>
#include <soft_spi_bytes.h>
#include <atomic>
#include <cstring>
#include <cstdlib>

#include "application.h"
#include "execution_control.h"

#include "src/inc/MarlinConfig.h"

#include "RawSocketSerial.h"
#include "audio.h"
#include "agent/agent_interface.h"
#include "agent/serial_log.h"
#include "machine_model.h"
#include "thermal_fault_blink.h"
#include "webcam.h"
#include "hardware/Accelerometer.h"

RawSocketSerial net_serial{};

std::atomic_bool main_finished = false;

void HAL_idletask() {
  Kernel::yield();
}

extern void setup();
extern void loop();
void marlin_loop() {
  static bool initialised = false;
  if (!initialised) {
    initialised = true;
    #ifdef MYSERIAL0
      MYSERIAL0.begin(BAUDRATE);
      SERIAL_FLUSHTX();
    #endif
    HAL_timer_init();
    setup();
  } else loop();
}

void simulation_main() {
  #ifdef __APPLE__
    pthread_setname_np("simulation_main");
  #else
    pthread_setname_np(pthread_self(), "simulation_main");
  #endif

  // Marlin Loop 500hz
  Kernel::Timers::timerInit(3, 1000000);
  Kernel::Timers::timerStart(3, 500);
  Kernel::Timers::timerEnable(3);
  Kernel::is_initialized(true);

  while(!main_finished) {
    try {
      Kernel::execute_loop();
    } catch (std::runtime_error& e) {
      // stack unrolled by exception in order to exit cleanly
      // todo: use a custom exception
      printf("Exception: %s\n", e.what());
      printf("Marlin thread terminated\n");
      main_finished = true;
    }
  }
}

struct CommandLineOptions {
  uint16_t serial_port = 8099;  // historical default for the raw G-code socket
  uint16_t agent_port  = 0;     // 0 = agent interface disabled
  uint16_t webcam_port = 0;     // 0 = webcam off at start (the Viewport menu can turn it on)
  uint16_t accel_port  = 0;     // 0 = no USB accelerometer
  bool audio_enabled   = true;
};

static void print_usage(const char* argv0) {
  printf("Usage: %s [options]\n\n", argv0);
  printf("  --serial-port <n>   TCP port for the raw G-code serial socket (default 8099)\n");
  printf("                      (also settable via MARLIN_SIM_SERIAL_PORT)\n");
  printf("  --agent-port <n>    Enable the HTTP agent control interface on 127.0.0.1:<n>\n");
  printf("                      (also settable via MARLIN_SIM_AGENT_PORT)\n");
  printf("  --webcam-port <n>   Serve the Viewport as a webcam on port <n> (snapshot and MJPEG stream)\n");
  printf("                      (also settable via MARLIN_SIM_WEBCAM_PORT). Off by default; the Viewport menu uses the serial port + 2\n");
  printf("  --accel-port <n>    Serve a simulated USB accelerometer on port <n>, for the Marlin USB Resonance Tester\n");
  printf("                      (also settable via MARLIN_SIM_ACCEL_PORT)\n");
  printf("  --no-audio          Disable audio/buzzer emulation\n");
  printf("  --bit-level-spi     Toggle the display's clock and data pins for every bit, as on real hardware\n");
  printf("                      (also MARLIN_SIM_BIT_LEVEL_SPI=1). Default: the display takes whole bytes, much faster\n");
  printf("  --machine <type>    Printer model in the Viewport: bedslinger, cube, delta, rotarydelta, scara, tpara, belt, toolchanger, plotter, polargraph, polar\n");
  printf("                      (default: from the Marlin configuration; DELTA, SCARA, BELTPRINTER, POLARGRAPH, POLAR and plotter builds allow only their own)\n");
  printf("  --belt-angle <deg>  Belt printer gantry tilt from the belt, 1-89 (default %g)\n", MachineModel::belt_default_tilt);
  printf("  --bed-mount <type>  Toolchanger bed support: rods (Z rods and screws) or pillar (one central pillar and threaded rod)\n");
  printf("                      (default: pillar for rear docks, rods for front docks; docks follow SWITCHING_TOOLHEAD_Y_POS)\n");
  printf("  --help              Show this message\n");
}

// Returns false if the program should exit immediately.
static bool parse_command_line(int argc, char** argv, CommandLineOptions& options) {
  // Environment defaults, overridden by the command line
  auto env_port = [](const char* name, uint16_t& target) {
    if (const char* env = getenv(name)) {
      const unsigned long value = strtoul(env, nullptr, 10);
      if (value > 0 && value <= 65535) target = uint16_t(value);
      else fprintf(stderr, "%s: invalid port '%s' (ignored)\n", name, env);
    }
  };
  env_port("MARLIN_SIM_SERIAL_PORT", options.serial_port);
  env_port("MARLIN_SIM_AGENT_PORT", options.agent_port);
  env_port("MARLIN_SIM_WEBCAM_PORT", options.webcam_port);
  env_port("MARLIN_SIM_ACCEL_PORT", options.accel_port);
  if (const char* env = getenv("MARLIN_SIM_BIT_LEVEL_SPI")) SoftSpiBytes::bit_level = strcmp(env, "0") != 0;

  for (int i = 1; i < argc; ++i) {
    const char* arg = argv[i];

    auto next_port = [&](uint16_t& target) {
      if (i + 1 >= argc) {
        fprintf(stderr, "%s requires a port number\n", arg);
        return false;
      }
      unsigned long value = strtoul(argv[++i], nullptr, 10);
      if (value == 0 || value > 65535) {
        fprintf(stderr, "%s: invalid port '%s'\n", arg, argv[i]);
        return false;
      }
      target = uint16_t(value);
      return true;
    };

    if (strcmp(arg, "--serial-port") == 0) {
      if (!next_port(options.serial_port)) return false;
    }
    else if (strcmp(arg, "--agent-port") == 0) {
      if (!next_port(options.agent_port)) return false;
    }
    else if (strcmp(arg, "--webcam-port") == 0) {
      if (!next_port(options.webcam_port)) return false;
    }
    else if (strcmp(arg, "--accel-port") == 0) {
      if (!next_port(options.accel_port)) return false;
    }
    else if (strcmp(arg, "--no-audio") == 0) {
      options.audio_enabled = false;
    }
    else if (strcmp(arg, "--bit-level-spi") == 0) {
      SoftSpiBytes::bit_level = true;
    }
    else if (strcmp(arg, "--machine") == 0) {
      if (i + 1 >= argc || (machine_type_option = machine_type_from_name(argv[++i])) == MACHINE_TYPE_COUNT) {
        fprintf(stderr, "--machine requires one of: bedslinger, cube, delta, rotarydelta, scara, tpara, belt, toolchanger, plotter, polargraph, polar\n");
        return false;
      }
      if (!MachineModel::is_available(machine_type_option)) {
        fprintf(stderr, "--machine %s: not available for this build's kinematics (DELTA builds show only 'delta', ROTARY_DELTA builds only 'rotarydelta', SCARA builds only 'scara', AXEL_TPARA builds only 'tpara', BELTPRINTER builds only 'belt', switching-toolhead builds only 'toolchanger', POLARGRAPH builds only 'polargraph', POLAR builds only 'polar', pen plotter builds only 'plotter')\n", argv[i]);
        return false;
      }
    }
    else if (strcmp(arg, "--bed-mount") == 0) {
      if (i + 1 < argc && strcmp(argv[i + 1], "rods") == 0) bed_mount_option = 1;
      else if (i + 1 < argc && strcmp(argv[i + 1], "pillar") == 0) bed_mount_option = 2;
      else { fprintf(stderr, "--bed-mount requires one of: rods, pillar\n"); return false; }
      ++i;
    }
    else if (strcmp(arg, "--belt-angle") == 0) {
      char* end = nullptr;
      const float angle = i + 1 < argc ? strtof(argv[++i], &end) : 0.0f;
      if (end == nullptr || *end != '\0' || !(angle >= 1.0f && angle <= 89.0f)) {
        fprintf(stderr, "--belt-angle requires an angle in degrees from 1 to 89\n");
        return false;
      }
      belt_angle_option = angle;
    }
    else if (strcmp(arg, "--help") == 0 || strcmp(arg, "-h") == 0) {
      print_usage(argv[0]);
      return false;
    }
    else {
      fprintf(stderr, "Unknown option: %s\n", arg);
      print_usage(argv[0]);
      return false;
    }
  }

  return true;
}

// Main code
int main(int argc, char** argv) {
  CommandLineOptions options;
  if (!parse_command_line(argc, argv, options)) return 0;

  uint32_t sdl_flags = options.audio_enabled ? SDL_INIT_AUDIO : 0;
  SDL_Init(sdl_flags);
  SDLNet_Init();

  if (options.audio_enabled) audio_init();

  // Listen before starting simulator loop to avoid
  // thread synchronization issues if listen_on_port fails
  net_serial.listen_on_port(options.serial_port);

  // Watch Marlin's output for thermal faults, to blink the offending heater.
  // Set before the simulation starts, whether or not the agent interface is on.
  agent::serial_log.set_observer([](uint8_t, const std::string& line) { thermal_fault_blink::observe(line); });

  if (options.agent_port) {
    agent::register_routes();
    agent::server.start(options.agent_port);  // non-fatal on failure
  }

  webcam::set_default_port(uint16_t(options.serial_port + 2));
  if (options.webcam_port) webcam::enable(options.webcam_port);  // non-fatal on failure

  if (options.accel_port) Accelerometer::listen(options.accel_port);  // non-fatal on failure

  Application app;
  std::thread simulation_loop(simulation_main);

  while (app.active) {
    app.update();
    app.render();
    std::this_thread::yield();
  }

  main_finished = true;
  Kernel::quit_requested = true;
  simulation_loop.join();
  agent::server.stop();
  webcam::shutdown();
  Accelerometer::shutdown();
  net_serial.stop();

  SDLNet_Quit();
  SDL_Quit();

  return 0;
}
