#pragma once

/**
 * Whole bytes for bit-banged SPI.
 *
 * Marlin drives some devices (the ST7920 display) by toggling a clock and a data pin for every bit, with
 * a short delay around each edge. In the simulator every one of those delays runs the simulation loop,
 * which makes a display redraw the most expensive thing Marlin does.
 *
 * A simulated device that listens to a clock and a data pin can also take whole bytes here. Marlin's
 * simulator HAL then hands it each byte with one call, and waits once for the time the eight bits take.
 * The pins themselves don't toggle, so the Pin List and the signal log don't show the transfer.
 *
 * With bit_level set, write() refuses every byte and Marlin toggles the pins as on real hardware.
 * Set it with --bit-level-spi, MARLIN_SIM_BIT_LEVEL_SPI=1, or the display's "Bit-level SPI" checkbox.
 */

#include <atomic>
#include <cstdint>
#include <functional>

namespace SoftSpiBytes {

  extern std::atomic<bool> bit_level;

  // A device takes the bytes clocked out on these two pins
  void attach(const int sck, const int mosi, std::function<void(uint8_t)> sink);

  // Hand one byte to the device on these pins.
  // Returns false if there is none, or bit_level is set: the caller must then toggle the pins.
  bool write(const int sck, const int mosi, const uint8_t value);

}
