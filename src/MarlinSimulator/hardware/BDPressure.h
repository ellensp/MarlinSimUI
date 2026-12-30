#pragma once

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>

#include <imgui.h>

#include "Gpio.h"
#include "print_bed.h"
#include "../virtual_printer.h"
#include "../agent/json.h"

/**
 * bd_pressure: a strain gauge on the hotend (https://github.com/markniu/bd_pressure),
 * for Marlin's BD_PRESSURE. It follows the module's firmware (firmware_src/Core/Src/main.c):
 *
 * - An I2C slave at address 4 on two GPIO pins, which Marlin bit-bangs. The register file is a
 *   flat byte array with an auto-incrementing offset. A write starts with the offset. A read
 *   continues from the offset of the last write (repeated START). STOP resets the offset.
 * - Endstop mode: the output pin goes high when the reading is THRHOLD_Z or more away from the
 *   baseline, and low again at half of that. The baseline is the reading at a tare (set_normal = 1),
 *   and it follows a steady reading every 2.5 s.
 * - PA mode (status_clk = 7): the output pin is no longer updated. After each extruded line a
 *   result "R:res,lk,rk,Hk,Ha" is written to the measure register.
 *
 * The strain is modeled from the nozzle pressing into the bed: 'gain' counts per mm below the
 * bed surface, plus 'drift'. The module's analysis of the pressure curve is not modeled: the PA
 * result is made from Marlin's Linear Advance K and 'pa_ideal', the K that gives a flat curve.
 */
class BDPressure : public VirtualPrinter::Component {
public:
  enum : uint8_t {
    REG_VERSION = 0, REG_MEASURE = 16, REG_MODE = 48, REG_RAW_OUT = 49, REG_THRESHOLD = 50,
    REG_RANGE = 51, REG_TARE = 52, REG_INVERT = 53, REG_EXT_MAGIC = 54, REG_SIZE = 72
  };
  static constexpr uint8_t I2C_ADDRESS = 0x04, MODE_ENDSTOP = 2, MODE_PA = 7;

  BDPressure(pin_type sda, pin_type scl, pin_type out, glm::vec4& position, PrintBed& bed, std::function<double()> advance_k)
    : VirtualPrinter::Component("BDPressure"), sda_pin(sda), scl_pin(scl), out_pin(out), position(position), bed(bed), advance_k(advance_k) {
    power_on();
    Gpio::attach(sda_pin, [this](GpioEvent& ev){ this->sda_event(ev); });
    Gpio::attach(scl_pin, [this](GpioEvent& ev){ this->scl_event(ev); });
    if (out_pin >= 0) Gpio::attach(out_pin, [this](GpioEvent& ev){ this->out_event(ev); });
  }

  // The module's state after reset
  void power_on() {
    memset(reg, 0, sizeof(reg));
    snprintf((char*)&reg[REG_VERSION], 16, "pandapi3dv1\n");
    reg[REG_THRESHOLD] = 4;
    reg[REG_MODE] = MODE_ENDSTOP;
    reg[REG_INVERT] = 1;
    reg[REG_EXT_MAGIC] = 0xBD; reg[REG_EXT_MAGIC + 1] = 0x01;
    baseline = 0;
    triggered = false;
    state = IDLE;
    slave_low = false;
    offset = 0;
  }

  //
  // The strain gauge
  //

  double nozzle_height() const { return position.z - bed.calculate_z({position.x, position.y}); }

  // The reading, as the module scales it (6000 with no load)
  int reading() const {
    const double below = -nozzle_height();
    return 6000 + int(std::lround(drift.load() + (below > 0 ? below * gain.load() : 0.0)));
  }

  // One pass of the module's main loop
  void run() {
    if (!enabled) return;
    const uint64_t now = Kernel::SimulationRuntime::nanos();
    const int raw = reading();

    // Tare: the baseline becomes the current reading. (Also the first time around.)
    if (reg[REG_TARE] == 1 || baseline == 0) {
      reg[REG_TARE] = 2;
      baseline = raw;
      baseline_ns = now; steady_raw = raw;
      triggered = false;
      ++tares;
    }

    if (reg[REG_MODE] == MODE_PA) { run_pa(now); return; }
    pa_line_active = false;

    // Every 2.5 s the baseline follows a reading that has stayed steady
    if (now - baseline_ns >= 2500000000ULL) {
      const int range = std::abs(raw - steady_raw);
      reg[REG_RANGE] = uint8_t(std::min(range, 255));
      if (!(range > reg[REG_THRESHOLD] || range > 20)) baseline = raw;
      baseline_ns = now; steady_raw = raw;
    }

    const int delta = std::abs(raw - baseline);
    if (delta >= reg[REG_THRESHOLD] && !triggered) triggered = true;
    else if (delta <= reg[REG_THRESHOLD] / 2 && triggered) triggered = false;
  }

  // PA mode: when an extruded line ends, write its result
  void run_pa(const uint64_t now) {
    const double e = position.w;
    if (e != pa_last_e) {
      if (!pa_line_active) { pa_line_active = true; pa_line_start_e = pa_last_e; }
      pa_last_e = e;
      pa_last_move_ns = now;
    }
    else if (pa_line_active && now - pa_last_move_ns >= 100000000ULL) {
      pa_line_active = false;
      if (std::abs(e - pa_line_start_e) >= 1.0) write_pa_result();
    }
  }

  // "R:res,lk,rk,Hk,Ha": the ramp widths and the height of the pressure peak, which shrink
  // to nothing as K comes up to 'pa_ideal' and grow again past it. (The module author's Klipper
  // script stops its sweep when the peak has come back, so the model has it come back.)
  void write_pa_result() {
    const double ideal = pa_ideal.load(), k = advance_k ? advance_k() : 0.0,
                 mag = std::min(ideal > 0 ? std::abs(ideal - k) / ideal : 0.0, 2.0);
    const int lk = int(std::lround(mag * 30)), rk = int(std::lround(mag * 25)),
              hk = int(std::lround(mag * 300)), ha = int(std::lround(mag * 120)),
              res = hk / 10 + rk + ha / 10 + lk;
    char text[32];
    memset(text, 0, sizeof(text));
    snprintf(text, sizeof(text), "R:%d,%d,%d,%d,%d\n", res, lk, rk, hk, ha);
    memcpy(&reg[REG_MEASURE], text, 32);
    ++pa_results;
  }

  //
  // The endstop output
  //

  void out_event(GpioEvent& ev) {
    if (ev.event != GpioEvent::GET_VALUE) return;
    run();
    Gpio::set_pin_value(out_pin, enabled && triggered);
  }

  //
  // The I2C slave. SDA and SCL are open-drain: Marlin drives a line low as an output and
  // releases it as an input with a pull-up. The slave pulls SDA low for an ACK or a 0 bit.
  //

  bool sda_line() const { return !(master_sda_low || slave_low); }

  void put_sda() {
    const bool level = sda_line();
    if (Gpio::get_pin_value(sda_pin) != level) Gpio::set_pin_value(sda_pin, level);
    sda_was = level;
  }

  void sda_event(GpioEvent& ev) {
    if (ev.event == GpioEvent::GET_VALUE) { put_sda(); return; }
    master_sda_low = Gpio::getDir(sda_pin) == pin_data::Direction::OUTPUT;
    const bool was = sda_was;
    put_sda();
    if (scl_high && was != sda_was) {
      if (!sda_was) i2c_start(); else i2c_stop();
    }
  }

  void scl_event(GpioEvent& ev) {
    if (ev.event == GpioEvent::GET_VALUE) return;
    const bool high = Gpio::getDir(scl_pin) != pin_data::Direction::OUTPUT;
    if (high == scl_high) return;
    scl_high = high;
    if (high) i2c_scl_rise(); else i2c_scl_fall();
  }

  void i2c_start() {
    if (!enabled) { state = IDLE; return; }
    state = RX_ADDR; nbits = 0; shift = 0; acking = false;
    slave_low = false;
  }

  void i2c_stop() {
    state = IDLE;
    slave_low = false;
    offset = 0;
    put_sda();
    run();
  }

  void i2c_scl_rise() {
    switch (state) {
      case RX_ADDR: case RX_DATA:
        if (!acking && nbits < 8) { shift = uint8_t((shift << 1) | (sda_line() ? 1 : 0)); ++nbits; }
        break;
      case TX_DATA:
        if (tx_bit == 8) master_nack = sda_line();
        break;
      default: break;
    }
  }

  void i2c_scl_fall() {
    switch (state) {
      case RX_ADDR:
        if (acking) {                         // After the ACK bit
          acking = false; slave_low = false;
          if (reading_dir) { state = TX_DATA; load_tx(); }
          else { state = RX_DATA; nbits = 0; shift = 0; first_byte = true; }
        }
        else if (nbits == 8) {
          if ((shift >> 1) == I2C_ADDRESS) { reading_dir = shift & 1; acking = true; slave_low = true; ++transfers; }
          else state = IDLE;                  // Not for this device
        }
        break;

      case RX_DATA:
        if (acking) { acking = false; slave_low = false; nbits = 0; shift = 0; }
        else if (nbits == 8) {
          if (first_byte) { offset = shift; first_byte = false; }   // A write starts with the offset
          else { if (offset < REG_SIZE) reg[offset] = shift; ++offset; }
          acking = true; slave_low = true;
        }
        break;

      case TX_DATA:
        ++tx_bit;
        if (tx_bit < 8) slave_low = !(tx_byte & (0x80 >> tx_bit));
        else if (tx_bit == 8) slave_low = false;                    // Release for the master's ACK
        else if (master_nack) state = IDLE;                         // That was the last byte
        else { ++offset; load_tx(); }
        break;

      default: break;
    }
    put_sda();
  }

  void load_tx() {
    tx_byte = offset < REG_SIZE ? reg[offset] : 0;
    tx_bit = 0;
    slave_low = !(tx_byte & 0x80);
  }

  //
  // Panel and agent
  //

  void update() override { run(); }

  void ui_widget() override {
    bool on = enabled.load();
    if (ImGui::Checkbox("Connected", &on)) { enabled = on; if (on) power_on(); }
    ImGui::Text("Mode: %s   Threshold: %d", reg[REG_MODE] == MODE_PA ? "PA" : "Endstop", int(reg[REG_THRESHOLD]));
    ImGui::Text("Reading: %d   Baseline: %d   Output: %s", reading(), baseline, triggered ? "TRIGGERED" : "open");
    ImGui::Text("Nozzle above bed: %.3f mm", nozzle_height());
    float d = float(drift.load()), g = float(gain.load()), k = float(pa_ideal.load());
    if (ImGui::SliderFloat("Drift (counts)", &d, -50.0f, 50.0f, "%.0f")) drift = d;
    if (ImGui::SliderFloat("Gain (counts/mm)", &g, 10.0f, 2000.0f, "%.0f")) gain = g;
    if (ImGui::SliderFloat("Ideal PA", &k, 0.0f, 0.2f, "%.3f")) pa_ideal = k;
  }

  void serialize(agent::JsonWriter& writer) const override {
    char measure[33]; memcpy(measure, &reg[REG_MEASURE], 32); measure[32] = '\0';
    for (char &c : measure) if (c == '\n') c = '\0';
    writer.begin_object();
    writer.member("connected", enabled.load());
    writer.member("mode", std::string(reg[REG_MODE] == MODE_PA ? "pa" : "endstop"));
    writer.member("threshold", int64_t(reg[REG_THRESHOLD]));
    writer.member("tare", int64_t(reg[REG_TARE]));
    writer.member("reading", int64_t(reading()));
    writer.member("baseline", int64_t(baseline));
    writer.member("triggered", triggered);
    writer.member("nozzle_height", nozzle_height());
    writer.member("drift", drift.load());
    writer.member("gain", gain.load());
    writer.member("pa_ideal", pa_ideal.load());
    writer.member("measure", std::string(measure));
    writer.member("tares", int64_t(tares));
    writer.member("pa_results", int64_t(pa_results));
    writer.member("i2c_transfers", int64_t(transfers));
    writer.end_object();
  }

  // {"connected": bool} unplugs the module (no I2C answer, output low) or plugs it in again
  // (as after power-on). {"drift": counts}, {"gain": counts per mm}, {"pa_ideal": K}.
  bool apply(const agent::JsonValue& body, std::string& error) override {
    bool applied = false, flag; double v;
    if (body.get_bool("connected", flag)) { enabled = flag; if (flag) power_on(); else { slave_low = false; state = IDLE; put_sda(); } applied = true; }
    if (body.get_double("drift", v)) { drift = v; applied = true; }
    if (body.get_double("gain", v)) { gain = v; applied = true; }
    if (body.get_double("pa_ideal", v)) { pa_ideal = v; applied = true; }
    if (!applied) error = "no recognised field (connected, drift, gain, pa_ideal)";
    return applied;
  }

private:
  pin_type sda_pin, scl_pin, out_pin;
  glm::vec4& position;
  PrintBed& bed;
  std::function<double()> advance_k;

  std::atomic_bool enabled{true};
  std::atomic<double> drift{0.0}, gain{500.0}, pa_ideal{0.04};

  uint8_t reg[REG_SIZE];
  int baseline = 0, steady_raw = 0;
  uint64_t baseline_ns = 0;
  bool triggered = false;
  uint32_t tares = 0, pa_results = 0, transfers = 0;

  // PA mode
  bool pa_line_active = false;
  double pa_last_e = 0, pa_line_start_e = 0;
  uint64_t pa_last_move_ns = 0;

  // I2C
  enum { IDLE, RX_ADDR, RX_DATA, TX_DATA } state = IDLE;
  bool master_sda_low = false, slave_low = false, sda_was = true, scl_high = true,
       acking = false, reading_dir = false, first_byte = false, master_nack = false;
  uint8_t shift = 0, nbits = 0, offset = 0, tx_byte = 0, tx_bit = 0;
};
