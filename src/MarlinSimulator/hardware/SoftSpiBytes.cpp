#include <soft_spi_bytes.h>

#include <vector>

namespace SoftSpiBytes {

  std::atomic<bool> bit_level { false };

  struct Listener {
    int sck, mosi;
    std::function<void(uint8_t)> sink;
  };

  static std::vector<Listener>& listeners() {
    static std::vector<Listener> list;
    return list;
  }

  void attach(const int sck, const int mosi, std::function<void(uint8_t)> sink) {
    listeners().push_back({ sck, mosi, std::move(sink) });
  }

  bool write(const int sck, const int mosi, const uint8_t value) {
    if (bit_level) return false;
    bool taken = false;
    for (auto& l : listeners())
      if (l.sck == sck && l.mosi == mosi) { l.sink(value); taken = true; }
    return taken;
  }

}
