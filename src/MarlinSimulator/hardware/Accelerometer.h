#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>

#include <glm/glm.hpp>

#include "../virtual_printer.h"

/**
 * A USB accelerometer on the toolhead, for testing resonance measurement (M495, input shaping) without hardware.
 *
 * It sends the same bytes as the firmware of the Marlin USB Resonance Tester
 * (https://github.com/dbuezas/usb-Input-shaper-calibrator), on a TCP port instead of a USB serial port:
 *
 *   Sample       0xFF, then x, y, z as signed 13-bit values (3.9 mg/LSB) packed little-endian in 5 bytes
 *   Sample rate  0xFE, 'R', rate in Hz (uint16 little-endian), then the same 2 bytes inverted; sent every second
 *
 * Open it as "socket://<host>:<port>" with pyserial.
 *
 * Each axis is a mass on a spring that follows the carriage, so it rings at the frequency and damping set for the
 * axis. The carriage position comes from the motor steps. A frequency of 0 makes the axis rigid.
 *
 * Off by default. Start the simulator with --accel-port <n> (or MARLIN_SIM_ACCEL_PORT). Samples are timed with the
 * simulation clock, so the measured frequencies are right at any simulation speed; only the data rate changes.
 * Like a serial port it has one client at a time. Like the webcam it listens on every interface, for hosts in a
 * Docker container, and it only sends data.
 */
class Accelerometer : public VirtualPrinter::Component {
public:
  Accelerometer(std::function<glm::vec3()> position);

  void ui_widget() override;
  void serialize(agent::JsonWriter& writer) const override;
  bool apply(const agent::JsonValue& body, std::string& error) override;

  // Start listening. Call before the simulation starts. Returns false if the port can't be opened.
  static bool listen(uint16_t port);
  static void shutdown();

  // The Accelerometer pseudo-ISR (Kernel timer): take the samples that are due
  static void isr();

private:
  static constexpr double max_frequency = 400.0;

  void take_samples();
  void step(const glm::dvec3 &target, const double dt);
  void send_sample();
  void send_rate();

  std::function<glm::vec3()> position;

  std::atomic<float> frequency[3];   // (Hz) Resonance of each axis
  std::atomic<float> damping[3];     // Damping ratio of each axis
  std::atomic<float> noise_mg;       // Standard deviation of the noise
  std::atomic<uint32_t> sample_rate; // (Hz) 3200 as an ADXL345, 1600 as a LIS2DW12

  // Touched only on the simulation thread
  uint32_t connection = 0;           // The connection the samples are for
  uint64_t next_ticks = 0;
  uint32_t until_rate = 0;           // Samples until the sample rate is sent again
  glm::dvec3 mass {}, velocity {}, acceleration {};
};

void ACCEL_IRQHandler();
