#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "broan.h"
#include "number/intermittent_period_number.h"

using namespace esphome;
using namespace esphome::broan;

namespace {

int g_passed = 0;
int g_failed = 0;

#define EXPECT_TRUE(cond)                                                     \
  do {                                                                        \
    if (!(cond)) {                                                            \
      std::cerr << "FAIL " << __func__ << ":" << __LINE__ << ": " #cond "\n"; \
      ++g_failed;                                                             \
      return;                                                                 \
    }                                                                         \
  } while (0)

#define EXPECT_EQ(a, b)                                                                     \
  do {                                                                                      \
    auto _a = (a);                                                                          \
    auto _b = (b);                                                                          \
    if (!(_a == _b)) {                                                                      \
      std::cerr << "FAIL " << __func__ << ":" << __LINE__ << ": " #a " != " #b "\n";        \
      ++g_failed;                                                                           \
      return;                                                                               \
    }                                                                                       \
  } while (0)

#define EXPECT_NEAR(a, b, eps)                                                              \
  do {                                                                                      \
    float _a = (a), _b = (b);                                                               \
    if (!std::isfinite(_a) || std::fabs(_a - _b) > (eps)) {                                 \
      std::cerr << "FAIL " << __func__ << ":" << __LINE__ << ": " << _a << " != " << _b     \
                << "\n";                                                                    \
      ++g_failed;                                                                           \
      return;                                                                               \
    }                                                                                       \
  } while (0)

uint8_t broan_checksum(uint8_t dst, uint8_t src, const std::vector<uint8_t> &payload) {
  uint8_t total = static_cast<uint8_t>(0x01 + dst + src + 0x01 + payload.size());
  for (uint8_t b : payload) total = static_cast<uint8_t>(total + b);
  return static_cast<uint8_t>(0 - (total - 1));
}

std::vector<uint8_t> make_frame(uint8_t dst, uint8_t src, const std::vector<uint8_t> &payload) {
  std::vector<uint8_t> f;
  f.push_back(0x01);
  f.push_back(dst);
  f.push_back(src);
  f.push_back(0x01);
  f.push_back(static_cast<uint8_t>(payload.size()));
  f.insert(f.end(), payload.begin(), payload.end());
  f.push_back(broan_checksum(dst, src, payload));
  f.push_back(0x04);
  return f;
}

std::vector<uint8_t> make_erv_frame(const std::vector<uint8_t> &payload) {
  return make_frame(0x12, 0x10, payload);
}

void append_tlv_u8(std::vector<uint8_t> &p, uint8_t hi, uint8_t lo, uint8_t v) {
  p.push_back(hi);
  p.push_back(lo);
  p.push_back(1);
  p.push_back(v);
}

void append_tlv_u32(std::vector<uint8_t> &p, uint8_t hi, uint8_t lo, uint32_t v) {
  p.push_back(hi);
  p.push_back(lo);
  p.push_back(4);
  uint8_t b[4];
  std::memcpy(b, &v, 4);
  p.insert(p.end(), b, b + 4);
}

void append_tlv_f32(std::vector<uint8_t> &p, uint8_t hi, uint8_t lo, float v) {
  uint32_t bits = 0;
  std::memcpy(&bits, &v, 4);
  append_tlv_u32(p, hi, lo, bits);
}

void append_tlv_str(std::vector<uint8_t> &p, uint8_t hi, uint8_t lo, const std::string &s) {
  p.push_back(hi);
  p.push_back(lo);
  p.push_back(static_cast<uint8_t>(s.size()));
  p.insert(p.end(), s.begin(), s.end());
}

struct TestRig {
  BroanComponent broan;
  GPIOPin flow_pin;
  sensor::Sensor power, temp_in, temp_out, filter_life, supply_cfm, exhaust_cfm;
  select::Select fan_mode;
  number::Number fan_speed, humidity_setpoint, intermittent_period;
  text_sensor::TextSensor fault_code, warning_code, active_mode, base_mode, fw_version, hw_rev, model;
  switch_::Switch humidity_control;

  TestRig() {
    test_env::g_millis = 1000;
    broan.set_flow_control_pin(&flow_pin);
    broan.set_power_sensor(&power);
    broan.set_temperature_sensor(&temp_in);
    broan.set_temperature_out_sensor(&temp_out);
    broan.set_filter_life_sensor(&filter_life);
    broan.set_supply_cfm_sensor(&supply_cfm);
    broan.set_exhaust_cfm_sensor(&exhaust_cfm);
    broan.set_fan_mode_select(&fan_mode);
    broan.set_fan_speed_number(&fan_speed);
    broan.set_humidity_setpoint_number(&humidity_setpoint);
    broan.set_intermittent_period_number(&intermittent_period);
    broan.set_fault_code_text_sensor(&fault_code);
    broan.set_warning_code_text_sensor(&warning_code);
    broan.set_active_mode_text_sensor(&active_mode);
    broan.set_base_mode_text_sensor(&base_mode);
    broan.set_firmware_version_text_sensor(&fw_version);
    broan.set_hardware_revision_text_sensor(&hw_rev);
    broan.set_model_text_sensor(&model);
    broan.set_humidity_control_switch(&humidity_control);
    broan.setup();
  }

  void send_erv(const std::vector<uint8_t> &payload) {
    broan.feed(make_erv_frame(payload));
    broan.loop();
  }

  // Bring ERV online via 0x02 ping and drain any initial queued read batches
  void handshake_and_grant() {
    send_erv({0x02, 'P', 'i', 'n', 'g'});
    broan.tx_frames.clear();
  }

  // Grant bus control (0x04) and collect all non-heartbeat 0x40 write payloads sent by ESP32
  std::vector<std::vector<uint8_t>> grant_and_collect_writes() {
    broan.tx_frames.clear();
    broan.feed(make_erv_frame({0x04}));
    broan.loop();
    std::vector<std::vector<uint8_t>> writes;
    for (int step = 0; step < 30; ++step) {
      bool found_new = false;
      for (const auto &f : broan.tx_frames) {
        if (f.size() >= 8 && f[5] == 0x40) {
          bool is_heartbeat = (f[4] == 4 && f[6] == 0x00 && f[7] == 0x50 && f[8] == 0x00);
          if (!is_heartbeat)
            writes.push_back(std::vector<uint8_t>(f.begin() + 5, f.begin() + 5 + f[4]));
        }
      }
      if (!broan.tx_frames.empty()) {
        uint8_t last_cmd = broan.tx_frames.back()[5];
        broan.tx_frames.clear();
        if (last_cmd == 0x04) break;
        if (last_cmd == 0x20) {
          broan.feed(make_erv_frame({0x21}));
          found_new = true;
        } else if (last_cmd == 0x40) {
          broan.feed(make_erv_frame({0x41}));
          found_new = true;
        } else if (last_cmd == 0x05) {
          found_new = true;
        }
      }
      if (!found_new) break;
      broan.loop();
    }
    return writes;
  }
};

// 1. Setup puts flow_control_pin in RX mode (LOW) and does not publish fake OK fault/warning
void test_setup_flow_pin_and_no_fake_ok() {
  TestRig r;
  EXPECT_TRUE(r.flow_pin.setup_called);
  EXPECT_EQ(r.flow_pin.state, false);
  EXPECT_TRUE(!r.flow_pin.writes.empty() && r.flow_pin.writes.back() == false);
  EXPECT_TRUE(!r.fault_code.has_value());
  EXPECT_TRUE(!r.warning_code.has_value());
}

// 2. Wire checksum matches known Spitko blog heartbeat packet and send() toggles flow pin HIGH->LOW
void test_ping_echo_and_flow_pin_toggle() {
  // Known packet from spitko.net: 01 10 11 01 04 40 00 50 00 -> checksum 0x4A
  EXPECT_EQ(broan_checksum(0x10, 0x11, {0x40, 0x00, 0x50, 0x00}), 0x4Au);

  TestRig r;
  r.flow_pin.writes.clear();
  r.broan.feed(make_erv_frame({0x02, 'P', 'i', 'n', 'g'}));
  r.broan.loop();

  EXPECT_EQ(r.broan.tx_frames.size(), 1u);
  auto expected = make_frame(0x10, 0x12, {0x03, 'P', 'i', 'n', 'g'});
  EXPECT_TRUE(r.broan.tx_frames[0] == expected);
  EXPECT_EQ(r.flow_pin.writes.size(), 2u);
  EXPECT_EQ(r.flow_pin.writes[0], true);
  EXPECT_EQ(r.flow_pin.writes[1], false);
}

// 3. Sliding-window resync recovers embedded 0x01 start and rejects len==0 frames
void test_sliding_window_resync_and_zero_len() {
  TestRig r;
  // Noise bytes + bad header with embedded 0x01 + len==0 frame + valid ping
  std::vector<uint8_t> stream = {0xAA, 0xBB, 0x01, 0xFF, 0x01};
  auto zero_len = make_erv_frame({});
  auto valid_ping = make_erv_frame({0x02, 0x99});
  stream.insert(stream.end(), zero_len.begin(), zero_len.end());
  stream.insert(stream.end(), valid_ping.begin(), valid_ping.end());

  r.broan.feed(stream);
  r.broan.loop();

  EXPECT_EQ(r.broan.tx_frames.size(), 1u);
  EXPECT_TRUE(r.broan.tx_frames[0] == make_frame(0x10, 0x12, {0x03, 0x99}));
}

// 4. Partial frame timeout (FRAME_TIMEOUT) unsticks parser and allows next valid frame
void test_partial_frame_timeout_recovery() {
  TestRig r;
  // Valid header claiming 100 bytes, only 3 bytes arrive
  r.broan.feed({0x01, 0x12, 0x10, 0x01, 100, 0x21, 0x00, 0x20});
  r.broan.loop();
  EXPECT_EQ(r.broan.tx_frames.size(), 0u);

  // Advance past FRAME_TIMEOUT (250ms) and feed valid ping
  test_env::g_millis += FRAME_TIMEOUT + 10;
  r.broan.feed(make_erv_frame({0x02, 0x42}));
  r.broan.loop();

  EXPECT_EQ(r.broan.tx_frames.size(), 1u);
  EXPECT_TRUE(r.broan.tx_frames[0] == make_frame(0x10, 0x12, {0x03, 0x42}));
}

// 5. Checksum mismatch consumes trailing 0x04 footer cleanly and clears expecting-reply
void test_checksum_mismatch_consumes_footer_and_recovers() {
  TestRig r;
  r.handshake_and_grant();
  r.broan.feed(make_erv_frame({0x04}));
  r.broan.loop();
  r.broan.tx_frames.clear();

  // Corrupt checksum of a 0x21 reply, followed immediately by a valid 0x21 reply
  std::vector<uint8_t> bad = make_erv_frame({0x21, 0x23, 0x50, 0x04, 0, 0, 0, 0});
  bad[bad.size() - 2] ^= 0xFF;  // corrupt checksum, keep 0x04 footer

  std::vector<uint8_t> good_payload = {0x21};
  append_tlv_f32(good_payload, 0x23, 0x50, 42.5f);
  auto good = make_erv_frame(good_payload);

  r.broan.feed(bad);
  r.broan.feed(good);
  r.broan.loop();

  EXPECT_TRUE(r.power.has_value());
  EXPECT_NEAR(r.power.last(), 42.5f, 0.01f);
}

// 6. 0x02 Ping resets m_bHaveControl so ESP32 does not collide on bus after ERV reboot
void test_ping_resets_bus_ownership() {
  TestRig r;
  r.handshake_and_grant();
  // Grant control (0x04) then immediately ERV sends 0x02 Ping (e.g. ERV rebooted)
  r.broan.feed(make_erv_frame({0x04}));
  r.broan.feed(make_erv_frame({0x02, 0x11}));
  r.broan.loop();

  // Last frame sent must be 0x03 ping echo, NOT a queued 0x20/0x40 or spurious 0x04
  EXPECT_TRUE(!r.broan.tx_frames.empty());
  EXPECT_EQ(r.broan.tx_frames.back()[5], 0x03u);
}

// 7. REPLY_TIMEOUT retries lost 0x40 writes up to MAX_SEND_RETRIES, then drops and advances to next command
void test_reply_timeout_preserves_queue() {
  TestRig r;
  r.handshake_and_grant();
  // Drain initial polls first
  r.grant_and_collect_writes();

  r.broan.setFanMode("min");
  r.broan.setFanMode("max");
  r.broan.tx_frames.clear();

  // Grant control: ESP sends 0x05 + attempt 1 of 0x40 (min)
  r.broan.feed(make_erv_frame({0x04}));
  r.broan.loop();
  EXPECT_EQ(r.broan.tx_frames.size(), 2u);
  EXPECT_EQ(r.broan.tx_frames[1][5], 0x40u);
  EXPECT_EQ(r.broan.tx_frames[1][9], static_cast<uint8_t>(BroanFanMode::Min));

  // Attempts 2 and 3 resend the same unanswered "min" write after each REPLY_TIMEOUT
  for (int attempt = 2; attempt <= MAX_SEND_RETRIES; ++attempt) {
    test_env::g_millis += REPLY_TIMEOUT + 50;
    r.broan.tx_frames.clear();
    r.broan.loop();
    EXPECT_EQ(r.broan.tx_frames.size(), 1u);
    EXPECT_EQ(r.broan.tx_frames[0][5], 0x40u);
    EXPECT_EQ(r.broan.tx_frames[0][9], static_cast<uint8_t>(BroanFanMode::Min));
  }

  // After MAX_SEND_RETRIES unanswered attempts, "min" is dropped and "max" goes out
  test_env::g_millis += REPLY_TIMEOUT + 50;
  r.broan.tx_frames.clear();
  r.broan.loop();
  EXPECT_EQ(r.broan.tx_frames.size(), 1u);
  EXPECT_EQ(r.broan.tx_frames[0][5], 0x40u);
  EXPECT_EQ(r.broan.tx_frames[0][9], static_cast<uint8_t>(BroanFanMode::Max));
}

// 8. CONTROL_TIMEOUT handles 49.7-day uint32_t millis() rollover cleanly
void test_millis_rollover_control_timeout() {
  TestRig r;
  test_env::g_millis = 0xFFFFF000u;  // 4096 ms before wrap
  r.broan.feed(make_erv_frame({0x02, 0x01}));
  r.broan.loop();
  r.broan.tx_frames.clear();

  // Advance 2000 ms (wraps to 0x000007D0) — must NOT trigger 5000ms CONTROL_TIMEOUT
  test_env::g_millis += 2000;
  r.broan.setFanMode("min");  // succeeds only if m_bERVReady is still true
  auto writes = r.grant_and_collect_writes();
  EXPECT_EQ(writes.size(), 1u);

  // Advance 6000 ms without ERV contact -> must trigger CONTROL_TIMEOUT and reject writes
  test_env::g_millis += CONTROL_TIMEOUT + 1000;
  r.broan.loop();
  r.broan.setFanMode("max");  // ignored because !m_bERVReady
  r.broan.tx_frames.clear();
  r.broan.feed(make_erv_frame({0x02, 0x02}));  // re-handshake
  r.broan.loop();
  auto writes_after = r.grant_and_collect_writes();
  EXPECT_EQ(writes_after.size(), 0u);
}

// 9. Initial zero values publish once, and identical repeats are suppressed
void test_initial_zero_publishes_once() {
  TestRig r;
  r.handshake_and_grant();

  std::vector<uint8_t> p = {0x21};
  append_tlv_u32(p, 0x07, 0x20, 0);     // ActiveMode = 0 ("Idle")
  append_tlv_f32(p, 0x05, 0x10, 0.0f);  // SupplyCFM = 0
  append_tlv_f32(p, 0x23, 0x50, 0.0f);  // Wattage = 0

  r.send_erv(p);
  EXPECT_EQ(r.active_mode.published.size(), 1u);
  EXPECT_EQ(r.active_mode.last(), std::string("Idle"));
  EXPECT_EQ(r.supply_cfm.published.size(), 1u);
  EXPECT_NEAR(r.supply_cfm.last(), 0.0f, 0.001f);
  EXPECT_EQ(r.power.published.size(), 1u);

  // Sending the exact same zero values again must not re-publish
  r.send_erv(p);
  EXPECT_EQ(r.active_mode.published.size(), 1u);
  EXPECT_EQ(r.supply_cfm.published.size(), 1u);
  EXPECT_EQ(r.power.published.size(), 1u);
}

// 10. Malformed field lengths (truncated, >4 bytes, wrong exact length) are safely skipped
void test_malformed_field_lengths_rejected() {
  TestRig r;
  r.handshake_and_grant();

  // 1) Wrong length (2 bytes) for Float Wattage + oversized (6 bytes) for Byte FanMode
  std::vector<uint8_t> bad = {
      0x21,
      0x23, 0x50, 0x02, 0x11, 0x22,                   // Wattage len=2 (invalid)
      0x00, 0x20, 0x06, 1, 2, 3, 4, 5, 6,             // FanMode len=6 (invalid)
      0x05, 0x10, 0x04, 0x00, 0x00, 0x20, 0x42,       // Valid SupplyCFM = 40.0f
  };
  r.send_erv(bad);
  EXPECT_TRUE(!r.power.has_value());
  EXPECT_TRUE(!r.fan_mode.has_value());
  EXPECT_TRUE(r.supply_cfm.has_value());
  EXPECT_NEAR(r.supply_cfm.last(), 40.0f, 0.01f);

  // 2) Truncated TLV claiming len=10 when only 2 bytes remain
  r.send_erv({0x21, 0x06, 0x10, 0x0A, 0x00, 0x00});
  EXPECT_TRUE(!r.exhaust_cfm.has_value());
}

// 11. FilterLife integer days & negative overdue safety, Fault/Warning codes, FirmwareVersion bounds
void test_filter_life_fault_codes_and_version_bounds() {
  TestRig r;
  r.handshake_and_grant();

  std::vector<uint8_t> p = {0x21};
  append_tlv_u32(p, 0x08, 0x30, 7884000u);                        // 91.25 days -> 91
  append_tlv_u32(p, 0x17, 0x00, 0xFFFFFFFFu);                     // Fault OK
  append_tlv_u32(p, 0x1A, 0x00, 2u);                              // Warning W2
  append_tlv_str(p, 0x01, 0x00, std::string("\x01\x02", 2));      // Too short (<3) -> skipped
  append_tlv_str(p, 0x01, 0x60, std::string("\x02\x00\x05", 3));  // Valid HW rev 2.0.5
  r.send_erv(p);

  EXPECT_EQ(r.filter_life.last(), 91.0f);
  EXPECT_EQ(r.fault_code.last(), std::string("OK"));
  EXPECT_EQ(r.warning_code.last(), std::string("W2"));
  EXPECT_TRUE(!r.fw_version.has_value());
  EXPECT_EQ(r.hw_rev.last(), std::string("2.0.5"));

  // Overdue negative FilterLife (-86400s -> -1 d, not +49710 d) and Fault E1
  std::vector<uint8_t> p2 = {0x21};
  append_tlv_u32(p2, 0x08, 0x30, static_cast<uint32_t>(-86400));
  append_tlv_u32(p2, 0x17, 0x00, 1u);
  r.send_erv(p2);

  EXPECT_EQ(r.filter_life.last(), -1.0f);
  EXPECT_EQ(r.fault_code.last(), std::string("E1"));
}

// 12. fan_speed boot-order: Medium arriving before Min/Max does not publish NaN, publishes once Min/Max arrive
void test_fan_speed_boot_order_publish() {
  TestRig r;
  r.handshake_and_grant();

  std::vector<uint8_t> p1 = {0x21};
  append_tlv_f32(p1, 0x06, 0x22, 80.0f);  // CFMIn_Medium arrives first
  r.send_erv(p1);
  EXPECT_TRUE(!r.fan_speed.has_value());  // Must NOT publish NaN

  std::vector<uint8_t> p2 = {0x21};
  append_tlv_f32(p2, 0x0A, 0x50, 40.0f);  // CFMIn_Min
  append_tlv_f32(p2, 0x0E, 0x50, 120.0f); // CFMIn_Max
  r.send_erv(p2);

  EXPECT_TRUE(r.fan_speed.has_value());
  EXPECT_NEAR(r.fan_speed.last(), 50.0f, 0.01f);
}

// 13. setFanSpeed() preserves unbalanced exhaust CFM, clamps [0, 100], and rejects NaN/inf
void test_set_fan_speed_unbalanced_and_nan() {
  TestRig r;
  r.handshake_and_grant();
  r.grant_and_collect_writes();

  // Supply: 40..120 CFM, Exhaust: 50..150 CFM
  std::vector<uint8_t> limits = {0x21};
  append_tlv_f32(limits, 0x0A, 0x50, 40.0f);   // CFMIn_Min
  append_tlv_f32(limits, 0x0E, 0x50, 120.0f);  // CFMIn_Max
  append_tlv_f32(limits, 0x0B, 0x50, 50.0f);   // CFMOut_Min
  append_tlv_f32(limits, 0x0F, 0x50, 150.0f);  // CFMOut_Max
  r.send_erv(limits);

  // NaN and inf must be rejected
  r.broan.setFanSpeed(std::numeric_limits<float>::quiet_NaN());
  r.broan.setFanSpeed(std::numeric_limits<float>::infinity());
  EXPECT_EQ(r.grant_and_collect_writes().size(), 0u);

  // 50% -> Supply 80.0 CFM, Exhaust 100.0 CFM
  r.broan.setFanSpeed(50.0f);
  auto writes = r.grant_and_collect_writes();
  EXPECT_EQ(writes.size(), 1u);
  // Payload: 0x40 [06 22 04 <80.0f>] [08 22 04 <100.0f>]
  EXPECT_EQ(writes[0].size(), 15u);
  EXPECT_EQ(writes[0][1], 0x06u);
  EXPECT_EQ(writes[0][2], 0x22u);
  float cfm_in = 0.f, cfm_out = 0.f;
  std::memcpy(&cfm_in, &writes[0][4], 4);
  std::memcpy(&cfm_out, &writes[0][11], 4);
  EXPECT_NEAR(cfm_in, 80.0f, 0.01f);
  EXPECT_NEAR(cfm_out, 100.0f, 0.01f);
}

// 14. setFanSpeedCFM(Min, Both, 45.f) writes CFMIn_Min (0A 50) and CFMOut_Min (0B 50)
void test_set_fan_speed_cfm_min_and_both_bitmask() {
  TestRig r;
  r.handshake_and_grant();
  r.grant_and_collect_writes();

  r.broan.setFanSpeedCFM(BroanFanMode::Min, BroanCFMMode::Both, 45.0f);
  auto writes = r.grant_and_collect_writes();
  EXPECT_EQ(writes.size(), 1u);
  EXPECT_EQ(writes[0].size(), 15u);
  EXPECT_EQ(writes[0][1], 0x0Au);  // CFMIn_Min (not 0x0E Max!)
  EXPECT_EQ(writes[0][2], 0x50u);
  EXPECT_EQ(writes[0][8], 0x0Bu);  // CFMOut_Min (Output bit = 1<<1 works!)
  EXPECT_EQ(writes[0][9], 0x50u);
}

// 15. setFanMode handles "away" (0x0F), rejects "ovr" and unknown strings, and republishes valid mode
void test_set_fan_mode_away_ovr_and_unknown() {
  TestRig r;
  r.handshake_and_grant();
  r.grant_and_collect_writes();

  // ERV reports Min (0x09)
  std::vector<uint8_t> p = {0x21};
  append_tlv_u8(p, 0x00, 0x20, BroanFanMode::Min);
  r.send_erv(p);
  EXPECT_EQ(r.fan_mode.last(), std::string("min"));

  // Selecting "ovr" or unknown string must NOT write Off and must republish "min"
  size_t pub_before = r.fan_mode.published.size();
  r.broan.setFanMode("ovr");
  r.broan.setFanMode("typo_mode");
  EXPECT_EQ(r.grant_and_collect_writes().size(), 0u);
  EXPECT_EQ(r.fan_mode.published.size(), pub_before + 2);
  EXPECT_EQ(r.fan_mode.last(), std::string("min"));

  // Selecting "away" must write 0x0F
  r.broan.setFanMode("away");
  auto writes = r.grant_and_collect_writes();
  EXPECT_EQ(writes.size(), 1u);
  EXPECT_EQ(writes[0][4], static_cast<uint8_t>(BroanFanMode::Away));
}

// 16. Humidity NaN/clamp & IntermittentPeriodNumber float->uint32 bounds
void test_humidity_and_intermittent_bounds() {
  TestRig r;
  r.handshake_and_grant();
  r.grant_and_collect_writes();

  r.broan.setCurrentHumidity(std::numeric_limits<float>::quiet_NaN());
  r.broan.setHumiditySetpoint(std::numeric_limits<float>::infinity());
  EXPECT_EQ(r.grant_and_collect_writes().size(), 0u);

  r.broan.setCurrentHumidity(150.0f);  // clamps to 100.0f
  auto writes = r.grant_and_collect_writes();
  EXPECT_EQ(writes.size(), 1u);
  float hum = 0.f;
  std::memcpy(&hum, &writes[0][4], 4);
  EXPECT_NEAR(hum, 100.0f, 0.01f);

  IntermittentPeriodNumber num;
  num.set_parent(&r.broan);
  // Test via base pointer (control is protected on subclass, public on mock base)
  number::Number *base = &num;
  base->control(std::numeric_limits<float>::quiet_NaN());
  base->control(-5.0f);
  base->control(4294967296.0f);  // 2^32 -> rejected
  EXPECT_EQ(r.grant_and_collect_writes().size(), 0u);

  base->control(1200.0f);
  auto iw = r.grant_and_collect_writes();
  EXPECT_EQ(iw.size(), 1u);
  uint32_t period = 0;
  std::memcpy(&period, &iw[0][4], 4);
  EXPECT_EQ(period, 1200u);
}

// 17. resetFilter() sends 3-step sequence when ready and skips when not ready
void test_reset_filter_sequence() {
  TestRig r;
  // Not ready yet -> skipped
  r.broan.resetFilter();
  r.handshake_and_grant();
  EXPECT_EQ(r.grant_and_collect_writes().size(), 0u);

  // Ready -> queues 3 writes: 09:30 stage, 08:30+01:30 reset, 08:30 confirm
  r.broan.resetFilter();
  auto writes = r.grant_and_collect_writes();
  EXPECT_EQ(writes.size(), 3u);
  EXPECT_EQ(writes[0][1], 0x09u);
  EXPECT_EQ(writes[0][2], 0x30u);
  EXPECT_EQ(writes[1][1], 0x08u);
  EXPECT_EQ(writes[1][2], 0x30u);
  EXPECT_EQ(writes[2][1], 0x08u);
  EXPECT_EQ(writes[2][2], 0x30u);
}

// 18. UPDATE_RATE_ONCE stops retrying unsupported fields after MAX_ONCE_RETRIES
void test_update_rate_once_retry_cap() {
  TestRig r;
  r.handshake_and_grant();

  // Simulate 10 poll cycles (each advancing 10s, draining multiple batches per cycle)
  // where ERV replies empty 0x21 (never returning Model 02 60).
  int model_polls = 0;
  for (int cycle = 0; cycle < 10; ++cycle) {
    test_env::g_millis += UPDATE_RATE_FAST + 10;
    for (int round = 0; round < 5; ++round) {
      r.broan.tx_frames.clear();
      r.broan.feed(make_erv_frame({0x04}));
      r.broan.loop();
      for (int step = 0; step < 15; ++step) {
        if (r.broan.tx_frames.empty()) break;
        auto frames = r.broan.tx_frames;
        r.broan.tx_frames.clear();
        uint8_t last_cmd = frames.back()[5];
        for (const auto &f : frames) {
          if (f.size() >= 8 && f[5] == 0x20) {
            for (size_t i = 6; i + 1 < 5u + f[4]; i += 2) {
              if (f[i] == 0x02 && f[i + 1] == 0x60) ++model_polls;  // Model opcode
            }
          }
        }
        if (last_cmd == 0x04) break;
        if (last_cmd == 0x20) r.broan.feed(make_erv_frame({0x21}));
        if (last_cmd == 0x40) r.broan.feed(make_erv_frame({0x41}));
        r.broan.loop();
      }
    }
  }
  EXPECT_EQ(model_polls, MAX_ONCE_RETRIES);
}

// 19. BaseMode/ActiveMode accept both 1-byte and 4-byte replies; other Int fields require 4 bytes
void test_int_field_accepts_1_and_4_bytes() {
  TestRig r;
  r.handshake_and_grant();

  // 1-byte BaseMode (0x08) and 1-byte ActiveMode (0x01 = "Running")
  std::vector<uint8_t> p1 = {0x21};
  append_tlv_u8(p1, 0x02, 0x20, 8);  // BaseMode len=1
  append_tlv_u8(p1, 0x07, 0x20, 1);  // ActiveMode len=1 -> "Running"
  r.send_erv(p1);
  EXPECT_TRUE(r.base_mode.has_value());
  EXPECT_EQ(r.base_mode.last(), std::string("8"));
  EXPECT_TRUE(r.active_mode.has_value());
  EXPECT_EQ(r.active_mode.last(), std::string("Running"));

  // 4-byte BaseMode (0x09) and 4-byte ActiveMode (0x02 = "Max") also work
  std::vector<uint8_t> p4 = {0x21};
  append_tlv_u32(p4, 0x02, 0x20, 9);
  append_tlv_u32(p4, 0x07, 0x20, 2);
  r.send_erv(p4);
  EXPECT_EQ(r.base_mode.last(), std::string("9"));
  EXPECT_EQ(r.active_mode.last(), std::string("Max"));

  // Invalid 2-byte BaseMode and 1-byte FaultCode/WarningCode (0xFF) must be rejected
  std::vector<uint8_t> p_bad = {0x21, 0x02, 0x20, 0x02, 0x0A, 0x00};
  append_tlv_u8(p_bad, 0x17, 0x00, 0xFF);  // FaultCode len=1 -> must not publish E255
  append_tlv_u8(p_bad, 0x1A, 0x00, 0xFF);  // WarningCode len=1 -> must not publish W255
  r.send_erv(p_bad);
  EXPECT_EQ(r.base_mode.last(), std::string("9"));
  EXPECT_TRUE(!r.fault_code.has_value());
  EXPECT_TRUE(!r.warning_code.has_value());
}

// 20. Complete buffered frame is NOT dropped after a slow loop exceeding FRAME_TIMEOUT (split at 1, 3, 4, or 5 bytes)
void test_complete_frame_survives_slow_loop() {
  const size_t splits[] = {1, 3, 4, 5};
  for (size_t split : splits) {
    TestRig r;
    r.handshake_and_grant();

    std::vector<uint8_t> payload = {0x21};
    append_tlv_f32(payload, 0x23, 0x50, 33.5f);
    auto frame = make_erv_frame(payload);

    // Feed first `split` bytes so partial header or full header is cached
    r.broan.feed(std::vector<uint8_t>(frame.begin(), frame.begin() + split));
    r.broan.loop();
    EXPECT_TRUE(!r.power.has_value());

    // Rest of frame arrives while loop() is stalled > FRAME_TIMEOUT (300ms)
    r.broan.feed(std::vector<uint8_t>(frame.begin() + split, frame.end()));
    test_env::g_millis += FRAME_TIMEOUT + 50;
    r.broan.loop();

    EXPECT_TRUE(r.power.has_value());
    EXPECT_NEAR(r.power.last(), 33.5f, 0.01f);
  }
}

// 21. Acked write is sent once; stale 0x41 for register A and 0x21 do not complete write B
void test_write_acked_once_and_stale_ack_ignored() {
  TestRig r;
  r.handshake_and_grant();
  r.grant_and_collect_writes();

  r.broan.setFanMode("min");         // Write A: 00 20
  r.broan.setHumidityControl(true);  // Write B: 0F 22
  r.broan.tx_frames.clear();

  // Grant -> sends 0x05 + Write A (00 20)
  r.broan.feed(make_erv_frame({0x04}));
  r.broan.loop();
  EXPECT_EQ(r.broan.tx_frames.size(), 2u);
  EXPECT_EQ(r.broan.tx_frames[1][6], 0x00u);
  EXPECT_EQ(r.broan.tx_frames[1][7], 0x20u);

  // Matching ACK for Write A -> advances immediately to Write B (0F 22)
  r.broan.tx_frames.clear();
  r.send_erv({0x41, 0x00, 0x20});
  EXPECT_EQ(r.broan.tx_frames.size(), 1u);
  EXPECT_EQ(r.broan.tx_frames[0][6], 0x0Fu);
  EXPECT_EQ(r.broan.tx_frames[0][7], 0x22u);

  // Stale ACK for Write A (00 20) and an unrelated 0x21 must NOT pop Write B or release bus
  r.broan.tx_frames.clear();
  r.send_erv({0x41, 0x00, 0x20});
  r.send_erv({0x21});
  EXPECT_EQ(r.broan.tx_frames.size(), 0u);

  // Matching ACK for Write B -> pops Write B (next frame is 0x20 dirty read-back, NOT a duplicate 0x40)
  r.send_erv({0x41, 0x0F, 0x22});
  EXPECT_EQ(r.broan.tx_frames.size(), 1u);
  EXPECT_EQ(r.broan.tx_frames[0][5], 0x20u);
}

// 22. Unanswered 0x20 read is NOT retried; following 0x40 write still goes out
void test_unanswered_read_not_retried_and_write_follows() {
  TestRig r;
  r.handshake_and_grant();
  // Initial handshake queued a 0x20 read batch; now also queue a 0x40 write behind it
  r.broan.setFanMode("max");
  r.broan.tx_frames.clear();

  // Grant -> sends 0x05 + 0x20 read batch
  r.broan.feed(make_erv_frame({0x04}));
  r.broan.loop();
  EXPECT_EQ(r.broan.tx_frames.size(), 2u);
  EXPECT_EQ(r.broan.tx_frames[1][5], 0x20u);

  // No 0x21 reply; after 1x REPLY_TIMEOUT, read is dropped (not retried) and next item goes out
  test_env::g_millis += REPLY_TIMEOUT + 50;
  r.broan.tx_frames.clear();
  r.broan.loop();
  EXPECT_EQ(r.broan.tx_frames.size(), 1u);
  // Either another queued 0x20 or our 0x40 write — specifically NOT the same dropped 0x20 retried
  // Drain any remaining 0x20 batches by replying 0x21 and verify our 0x40 max write goes out
  bool saw_max_write = false;
  for (int i = 0; i < 10; ++i) {
    if (!r.broan.tx_frames.empty()) {
      auto f = r.broan.tx_frames.back();
      r.broan.tx_frames.clear();
      if (f[5] == 0x40 && f[6] == 0x00 && f[7] == 0x20 && f[9] == static_cast<uint8_t>(BroanFanMode::Max)) {
        saw_max_write = true;
        break;
      }
      if (f[5] == 0x20) r.send_erv({0x21});
      else if (f[5] == 0x40) r.send_erv({0x41});
    }
  }
  EXPECT_TRUE(saw_max_write);
}

// 23. 0x04 grant or 0x02 ping arriving during a pending write leads to resend, not loss
void test_grant_and_ping_during_pending_write_resends() {
  // Case A: new 0x04 grant while waiting for ACK
  {
    TestRig r;
    r.handshake_and_grant();
    r.grant_and_collect_writes();
    r.broan.setFanMode("max");
    r.broan.tx_frames.clear();

    r.send_erv({0x04});  // sends 0x05 + 0x40 (max)
    EXPECT_EQ(r.broan.tx_frames.size(), 2u);
    EXPECT_EQ(r.broan.tx_frames[1][5], 0x40u);

    // ERV sends another 0x04 grant instead of 0x41 -> must resend 0x40 (max)
    r.broan.tx_frames.clear();
    r.send_erv({0x04});
    EXPECT_EQ(r.broan.tx_frames.size(), 2u);
    EXPECT_EQ(r.broan.tx_frames[0][5], 0x05u);
    EXPECT_EQ(r.broan.tx_frames[1][5], 0x40u);
    EXPECT_EQ(r.broan.tx_frames[1][9], static_cast<uint8_t>(BroanFanMode::Max));
  }

  // Case B: 0x02 ping while waiting for ACK, followed by 0x04 grant -> resends 0x40 (max)
  {
    TestRig r;
    r.handshake_and_grant();
    r.grant_and_collect_writes();
    r.broan.setFanMode("max");
    r.broan.tx_frames.clear();

    r.send_erv({0x04});  // sends 0x05 + 0x40 (max)
    r.broan.tx_frames.clear();

    r.send_erv({0x02, 0x77});  // ping echoes 0x03 and clears control without dropping write
    EXPECT_EQ(r.broan.tx_frames.size(), 1u);
    EXPECT_EQ(r.broan.tx_frames[0][5], 0x03u);

    r.broan.tx_frames.clear();
    r.send_erv({0x04});  // next grant resends 0x40 (max)
    EXPECT_EQ(r.broan.tx_frames.size(), 2u);
    EXPECT_EQ(r.broan.tx_frames[1][5], 0x40u);
    EXPECT_EQ(r.broan.tx_frames[1][9], static_cast<uint8_t>(BroanFanMode::Max));
  }
}

}  // namespace

#define RUN_TEST(fn)            \
  do {                          \
    int before = g_failed;      \
    fn();                       \
    if (g_failed == before) {   \
      ++g_passed;               \
    }                           \
  } while (0)

int main() {
  RUN_TEST(test_setup_flow_pin_and_no_fake_ok);
  RUN_TEST(test_ping_echo_and_flow_pin_toggle);
  RUN_TEST(test_sliding_window_resync_and_zero_len);
  RUN_TEST(test_partial_frame_timeout_recovery);
  RUN_TEST(test_checksum_mismatch_consumes_footer_and_recovers);
  RUN_TEST(test_ping_resets_bus_ownership);
  RUN_TEST(test_reply_timeout_preserves_queue);
  RUN_TEST(test_millis_rollover_control_timeout);
  RUN_TEST(test_initial_zero_publishes_once);
  RUN_TEST(test_malformed_field_lengths_rejected);
  RUN_TEST(test_filter_life_fault_codes_and_version_bounds);
  RUN_TEST(test_fan_speed_boot_order_publish);
  RUN_TEST(test_set_fan_speed_unbalanced_and_nan);
  RUN_TEST(test_set_fan_speed_cfm_min_and_both_bitmask);
  RUN_TEST(test_set_fan_mode_away_ovr_and_unknown);
  RUN_TEST(test_humidity_and_intermittent_bounds);
  RUN_TEST(test_reset_filter_sequence);
  RUN_TEST(test_update_rate_once_retry_cap);
  RUN_TEST(test_int_field_accepts_1_and_4_bytes);
  RUN_TEST(test_complete_frame_survives_slow_loop);
  RUN_TEST(test_write_acked_once_and_stale_ack_ignored);
  RUN_TEST(test_unanswered_read_not_retried_and_write_follows);
  RUN_TEST(test_grant_and_ping_during_pending_write_resends);

  std::cout << "C++ tests: " << g_passed << " passed, " << g_failed << " failed\n";
  return g_failed == 0 ? 0 : 1;
}
