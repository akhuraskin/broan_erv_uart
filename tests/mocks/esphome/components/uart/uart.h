#pragma once
#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

namespace esphome {
namespace uart {
class UARTDevice {
 public:
  std::deque<uint8_t> rx_buf;
  std::vector<std::vector<uint8_t>> tx_frames;
  std::vector<uint8_t> tx_raw;
  int flush_count = 0;

  void feed(const std::vector<uint8_t> &bytes) {
    rx_buf.insert(rx_buf.end(), bytes.begin(), bytes.end());
  }

  size_t available() { return rx_buf.size(); }

  int read() {
    if (rx_buf.empty()) return -1;
    uint8_t b = rx_buf.front();
    rx_buf.pop_front();
    return b;
  }

  bool read_byte(uint8_t *data) {
    if (rx_buf.empty()) return false;
    *data = rx_buf.front();
    rx_buf.pop_front();
    return true;
  }

  bool peek_byte(uint8_t *data) {
    if (rx_buf.empty()) return false;
    *data = rx_buf.front();
    return true;
  }

  bool read_array(uint8_t *data, size_t len) {
    if (rx_buf.size() < len) return false;
    for (size_t i = 0; i < len; ++i) {
      data[i] = rx_buf.front();
      rx_buf.pop_front();
    }
    return true;
  }

  void write(uint8_t b) { tx_raw.push_back(b); }

  void write_array(const std::vector<uint8_t> &data) {
    tx_frames.push_back(data);
    tx_raw.insert(tx_raw.end(), data.begin(), data.end());
  }

  void flush() { ++flush_count; }
};
}  // namespace uart
}  // namespace esphome
