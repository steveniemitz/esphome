#include "emporia_vue.h"

#include <cerrno>
#include <cmath>
#include <cstring>
#include <string>

#if defined(USE_ESP_IDF) || defined(ESP_PLATFORM)
#include <fcntl.h>
#include <lwip/inet.h>
#include <lwip/sockets.h>
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome {
namespace emporia_vue {

static const char *const TAG = "emporia_vue";

#if defined(EMPORIA_VUE_VARIANT_VUE3)
static constexpr float EMPORIA_VUE_FREQUENCY_CONSTANT = 19610.0f;

// Stock Emporia Vue 3 (Vue3-726) IEEE-754 double metrology constants from IROM:
static constexpr double VUE3_STOCK_V_MULT = 0.01916124554;            // [0x400d17c0] = 0x3f939f016bc79aa5
static constexpr double VUE3_STOCK_P_MULT_MAINS = 0.003526308831;     // [0x400d1930] = 0x3f6ce334a35a09c7
static constexpr double VUE3_STOCK_P_MULT_BRANCH = 0.0008805986397;   // [0x400d1938] = 0x3f4cdaff2de07f16
static constexpr double VUE3_STOCK_I_MULT_MAINS = 0.0182125198186468; // [0x400d1940] = 0x3f92a64d83fecfd8
static constexpr double VUE3_STOCK_I_MULT_BRANCH = 0.00458673577488621; // [0x400d1948] = 0x3f72c98a8260607b
#else
static constexpr float EMPORIA_VUE_FREQUENCY_CONSTANT = 25310.0f;
#endif

// Standard MSB-first CRC-8-CCITT lookup table (polynomial 0x07), matching stock DROM @ 0x3F42AD88.
static constexpr uint8_t CRC8_TABLE_07[256] = {
    0x00, 0x07, 0x0e, 0x09, 0x1c, 0x1b, 0x12, 0x15, 0x38, 0x3f, 0x36, 0x31, 0x24, 0x23, 0x2a, 0x2d,
    0x70, 0x77, 0x7e, 0x79, 0x6c, 0x6b, 0x62, 0x65, 0x48, 0x4f, 0x46, 0x41, 0x54, 0x53, 0x5a, 0x5d,
    0xe0, 0xe7, 0xee, 0xe9, 0xfc, 0xfb, 0xf2, 0xf5, 0xd8, 0xdf, 0xd6, 0xd1, 0xc4, 0xc3, 0xca, 0xcd,
    0x90, 0x97, 0x9e, 0x99, 0x8c, 0x8b, 0x82, 0x85, 0xa8, 0xaf, 0xa6, 0xa1, 0xb4, 0xb3, 0xba, 0xbd,
    0xc7, 0xc0, 0xc9, 0xce, 0xdb, 0xdc, 0xd5, 0xd2, 0xff, 0xf8, 0xf1, 0xf6, 0xe3, 0xe4, 0xed, 0xea,
    0xb7, 0xb0, 0xb9, 0xbe, 0xab, 0xac, 0xa5, 0xa2, 0x8f, 0x88, 0x81, 0x86, 0x93, 0x94, 0x9d, 0x9a,
    0x27, 0x20, 0x29, 0x2e, 0x3b, 0x3c, 0x35, 0x32, 0x1f, 0x18, 0x11, 0x16, 0x03, 0x04, 0x0d, 0x0a,
    0x57, 0x50, 0x59, 0x5e, 0x4b, 0x4c, 0x45, 0x42, 0x6f, 0x68, 0x61, 0x66, 0x73, 0x74, 0x7d, 0x7a,
    0x89, 0x8e, 0x87, 0x80, 0x95, 0x92, 0x9b, 0x9c, 0xb1, 0xb6, 0xbf, 0xb8, 0xad, 0xaa, 0xa3, 0xa4,
    0xf9, 0xfe, 0xf7, 0xf0, 0xe5, 0xe2, 0xeb, 0xec, 0xc1, 0xc6, 0xcf, 0xc8, 0xdd, 0xda, 0xd3, 0xd4,
    0x69, 0x6e, 0x67, 0x60, 0x75, 0x72, 0x7b, 0x7c, 0x51, 0x56, 0x5f, 0x58, 0x4d, 0x4a, 0x43, 0x44,
    0x19, 0x1e, 0x17, 0x10, 0x05, 0x02, 0x0b, 0x0c, 0x21, 0x26, 0x2f, 0x28, 0x3d, 0x3a, 0x33, 0x34,
    0x4e, 0x49, 0x40, 0x47, 0x52, 0x55, 0x5c, 0x5b, 0x76, 0x71, 0x78, 0x7f, 0x6a, 0x6d, 0x64, 0x63,
    0x3e, 0x39, 0x30, 0x37, 0x22, 0x25, 0x2c, 0x2b, 0x06, 0x01, 0x08, 0x0f, 0x1a, 0x1d, 0x14, 0x13,
    0xae, 0xa9, 0xa0, 0xa7, 0xb2, 0xb5, 0xbc, 0xbb, 0x96, 0x91, 0x98, 0x9f, 0x8a, 0x8d, 0x84, 0x83,
    0xde, 0xd9, 0xd0, 0xd7, 0xc2, 0xc5, 0xcc, 0xcb, 0xe6, 0xe1, 0xe8, 0xef, 0xfa, 0xfd, 0xf4, 0xf3,
};

uint8_t calculate_crc8(const uint8_t *buf, size_t len) {
  if (len < 2) {
    return 0;
  }
  uint8_t crc = CRC8_TABLE_07[0xDEu ^ buf[0]];
  for (size_t i = 2; i < len; ++i) {
    crc = CRC8_TABLE_07[crc ^ buf[i]];
  }
  return crc;
}

static inline bool is_mains_port(CTInputPort port) {
  return port == CTInputPort::A || port == CTInputPort::B || port == CTInputPort::C;
}

static inline bool is_private_ipv4_be(uint32_t addr_be) {
  const uint32_t ip = ntohl(addr_be);
  return ((ip & 0xFF000000u) == 0x0A000000u) ||  // 10.0.0.0/8
         ((ip & 0xFFF00000u) == 0xAC100000u) ||  // 172.16.0.0/12
         ((ip & 0xFFFF0000u) == 0xC0A80000u) ||  // 192.168.0.0/16
         ((ip & 0xFFC00000u) == 0x64400000u) ||  // 100.64.0.0/10 (Tailscale CGNAT)
         ((ip & 0xFF000000u) == 0x7F000000u);    // 127.0.0.0/8 (loopback tests)
}

void EmporiaVueComponent::ensure_udp_socket_() {
  if (this->udp_stream_port_ == 0 || this->udp_sock_ >= 0) {
    return;
  }
  const int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (fd < 0) {
    return;
  }
  const int reuse = 1;
  (void) setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
  const int flags = fcntl(fd, F_GETFL, 0);
  if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
#if defined(USE_ESP_IDF) || defined(ESP_PLATFORM)
    lwip_close(fd);
#else
    close(fd);
#endif
    return;
  }
  sockaddr_in bind_addr{};
  bind_addr.sin_family = AF_INET;
  bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
  bind_addr.sin_port = htons(this->udp_stream_port_);
  if (bind(fd, reinterpret_cast<const sockaddr *>(&bind_addr), sizeof(bind_addr)) < 0) {
#if defined(USE_ESP_IDF) || defined(ESP_PLATFORM)
    lwip_close(fd);
#else
    close(fd);
#endif
    return;
  }
  this->udp_sock_ = fd;
  ESP_LOGI(TAG, "Bound non-blocking 240 ms raw telemetry UDP socket on port %u",
           static_cast<unsigned>(this->udp_stream_port_));
}

void EmporiaVueComponent::poll_udp_subscribers_(uint32_t now_ms) {
  if (this->udp_sock_ < 0) {
    return;
  }
  uint8_t buf[16]{};
  for (int i = 0; i < 4; ++i) {
    sockaddr_in src{};
    socklen_t src_len = sizeof(src);
    const ssize_t n = recvfrom(this->udp_sock_, buf, sizeof(buf), 0, reinterpret_cast<sockaddr *>(&src), &src_len);
    if (n < 0) {
      break;
    }
    if (n != static_cast<ssize_t>(sizeof(EMPORIA_VUE_UDP_SUB_MAGIC)) ||
        std::memcmp(buf, EMPORIA_VUE_UDP_SUB_MAGIC, sizeof(EMPORIA_VUE_UDP_SUB_MAGIC)) != 0) {
      continue;
    }
    if (src.sin_family != AF_INET || !is_private_ipv4_be(src.sin_addr.s_addr)) {
      continue;
    }
    size_t target_idx = 0;
    bool matched = false;
    for (size_t s = 0; s < EMPORIA_VUE_MAX_UDP_SUBSCRIBERS; ++s) {
      if (this->udp_subscribers_[s].active && this->udp_subscribers_[s].addr_be == src.sin_addr.s_addr &&
          this->udp_subscribers_[s].port_be == src.sin_port) {
        target_idx = s;
        matched = true;
        break;
      }
    }
    if (!matched) {
      uint32_t oldest_age = 0;
      for (size_t s = 0; s < EMPORIA_VUE_MAX_UDP_SUBSCRIBERS; ++s) {
        const uint32_t age = now_ms - this->udp_subscribers_[s].last_seen_ms;
        if (!this->udp_subscribers_[s].active || age > EMPORIA_VUE_UDP_SUB_TTL_MS) {
          target_idx = s;
          break;
        }
        if (age >= oldest_age) {
          oldest_age = age;
          target_idx = s;
        }
      }
      char ip_str[INET_ADDRSTRLEN]{};
      inet_ntop(AF_INET, &src.sin_addr, ip_str, sizeof(ip_str));
      ESP_LOGI(TAG, "Registered raw telemetry UDP subscriber %s:%u", ip_str, static_cast<unsigned>(ntohs(src.sin_port)));
    }
    this->udp_subscribers_[target_idx].addr_be = src.sin_addr.s_addr;
    this->udp_subscribers_[target_idx].port_be = src.sin_port;
    this->udp_subscribers_[target_idx].last_seen_ms = now_ms;
    this->udp_subscribers_[target_idx].active = true;
  }
}

void EmporiaVueComponent::emit_udp_telemetry_(const SensorReading &reading, uint32_t now_ms) {
  if (this->udp_sock_ < 0) {
    return;
  }
  bool any_active = false;
  for (auto &sub : this->udp_subscribers_) {
    if (sub.active && (now_ms - sub.last_seen_ms) <= EMPORIA_VUE_UDP_SUB_TTL_MS) {
      any_active = true;
    } else {
      sub.active = false;
    }
  }
  if (!any_active) {
    return;
  }
  UdpTelemetryPacket pkt{};
  pkt.magic[0] = 'E';
  pkt.magic[1] = 'V';
  pkt.magic[2] = 'U';
  pkt.magic[3] = '3';
  pkt.version = 1;
#if defined(EMPORIA_VUE_VARIANT_VUE3)
  pkt.variant = 3;
#else
  pkt.variant = 2;
#endif
  pkt.reserved = 0;
  pkt.uptime_ms = now_ms;
  pkt.reading = reading;

  for (const auto &sub : this->udp_subscribers_) {
    if (!sub.active) {
      continue;
    }
    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_addr.s_addr = sub.addr_be;
    dst.sin_port = sub.port_be;
    (void) sendto(this->udp_sock_, &pkt, sizeof(pkt), 0, reinterpret_cast<const sockaddr *>(&dst), sizeof(dst));
  }
}

void EmporiaVueComponent::setup() {
  if (this->reset_pin_ != nullptr) {
    // Pre-latch output register HIGH before enabling GPIO output driver so active-LOW
    // ATSAMD09 (U6) /RESET never sees a boot-time LOW glitch, then write HIGH again
    // after setup() so GPIO hold state (if enabled) also latches HIGH.
    this->reset_pin_->digital_write(true);
    this->reset_pin_->setup();
    this->reset_pin_->digital_write(true);
  }
}

void EmporiaVueComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "Emporia Vue");
#if defined(EMPORIA_VUE_VARIANT_VUE3)
  ESP_LOGCONFIG(TAG, "  Variant: Vue 3");
#else
  ESP_LOGCONFIG(TAG, "  Variant: Vue 2");
#endif
  LOG_I2C_DEVICE(this);
  LOG_PIN("  Reset Pin: ", this->reset_pin_);
  if (this->udp_stream_port_ != 0) {
    ESP_LOGCONFIG(TAG, "  UDP Raw Stream Port: %u", static_cast<unsigned>(this->udp_stream_port_));
  }

  for (auto *phase : this->phases_) {
    std::string wire;
    switch (phase->get_input_wire()) {
      case PhaseInputWire::BLACK:
        wire = "BLACK";
        break;
      case PhaseInputWire::RED:
        wire = "RED";
        break;
      case PhaseInputWire::BLUE:
        wire = "BLUE";
        break;
    }
    ESP_LOGCONFIG(TAG, "  Phase");
    ESP_LOGCONFIG(TAG, "    Wire: %s", wire.c_str());
    ESP_LOGCONFIG(TAG, "    Calibration: %.8f", phase->get_calibration());
    LOG_SENSOR("    ", "Voltage", phase->get_voltage_sensor());
    LOG_SENSOR("    ", "Frequency", phase->get_frequency_sensor());
    LOG_SENSOR("    ", "Phase Angle", phase->get_phase_angle_sensor());
  }

  for (auto *ct_clamp : this->ct_clamps_) {
    ESP_LOGCONFIG(TAG, "  CT Clamp");
    if (ct_clamp->get_phase() != nullptr) {
      ESP_LOGCONFIG(TAG, "    Phase Calibration: %.8f", ct_clamp->get_phase()->get_calibration());
    }
    ESP_LOGCONFIG(TAG, "    CT Calibration: %.6f", ct_clamp->get_calibration());
    ESP_LOGCONFIG(TAG, "    CT Port Index: %d", ct_clamp->get_input_port());
    LOG_SENSOR("    ", "Power", ct_clamp->get_power_sensor());
    LOG_SENSOR("    ", "Current", ct_clamp->get_current_sensor());
  }
}

void EmporiaVueComponent::publish_nan_to_all_sensors_() {
  for (auto *phase : this->phases_) {
    phase->publish_nan();
  }
  for (auto *ct_clamp : this->ct_clamps_) {
    ct_clamp->publish_nan();
  }
  this->callback_.call();
}

void EmporiaVueComponent::handle_read_failure_() {
  this->consecutive_failures_++;

  if (this->consecutive_failures_ >= EMPORIA_VUE_NAN_FAILURE_THRESHOLD && !this->outage_nan_published_) {
    ESP_LOGW(TAG, "%lu consecutive metrology read failures; marking component warning and publishing NAN",
             static_cast<unsigned long>(this->consecutive_failures_));
    this->status_set_warning();
    this->publish_nan_to_all_sensors_();
    this->outage_nan_published_ = true;
  }

  if (this->consecutive_failures_ >= EMPORIA_VUE_RESET_FAILURE_THRESHOLD) {
    this->consecutive_failures_ = 0;
    this->has_last_sequence_num_ = false;
    if (this->reset_pin_ != nullptr) {
      ESP_LOGW(TAG, "31 consecutive metrology read failures; asserting hardware /RESET LOW for 1 poll cycle");
      this->reset_pin_->digital_write(false);
      this->reset_asserted_ = true;
    } else {
      ESP_LOGE(TAG, "31 consecutive metrology read failures and no reset_pin configured");
    }
  }
}

void EmporiaVueComponent::update() {
  if (this->reset_asserted_) {
    if (this->reset_pin_ != nullptr) {
      this->reset_pin_->digital_write(true);
    }
    this->reset_asserted_ = false;
    ESP_LOGI(TAG, "Released metrology MCU hardware /RESET HIGH; resuming I2C polling next cycle");
    return;
  }

  SensorReading sensor_reading{};

  if (this->udp_stream_port_ != 0) {
    const uint32_t poll_ms = millis();
    this->ensure_udp_socket_();
    this->poll_udp_subscribers_(poll_ms);
  }

  i2c::ErrorCode err = this->read(reinterpret_cast<uint8_t *>(&sensor_reading), sizeof(sensor_reading));
  const uint32_t read_ms = millis();

  if (err != i2c::ErrorCode::ERROR_OK) {
    ESP_LOGE(TAG, "Failed to read from sensor due to I2C error %d", err);
    this->handle_read_failure_();
    return;
  }

  if (sensor_reading.status == EMPORIA_VUE_STATUS_ALREADY_READ) {
    ESP_LOGV(TAG, "Ignoring sensor reading that is marked as already read (status 0x00)");
    return;
  }

  if (sensor_reading.status != EMPORIA_VUE_STATUS_UNREAD) {
    ESP_LOGE(TAG, "Failed to read from sensor due to unexpected status byte 0x%02X (expected 0x03)",
             sensor_reading.status);
    this->handle_read_failure_();
    return;
  }

  if (sensor_reading.end != 0) {
    ESP_LOGE(TAG, "Failed to read from sensor due to a malformed reading, should end in null bytes but is 0x%04X",
             sensor_reading.end);
    this->handle_read_failure_();
    return;
  }

  const uint8_t expected_crc =
      calculate_crc8(reinterpret_cast<const uint8_t *>(&sensor_reading), sizeof(sensor_reading));
  if (sensor_reading.checksum != expected_crc) {
    ESP_LOGE(TAG, "Failed to read from sensor due to CRC-8 mismatch (header=0x%02X, calculated=0x%02X)",
             sensor_reading.checksum, expected_crc);
    this->handle_read_failure_();
    return;
  }

  if (this->consecutive_failures_ > 0 || this->outage_nan_published_) {
    this->consecutive_failures_ = 0;
    if (this->outage_nan_published_) {
      this->outage_nan_published_ = false;
      this->status_clear_warning();
    }
  }

  ESP_LOGV(TAG, "Received sensor reading with sequence #%u", static_cast<unsigned>(sensor_reading.sequence_num));

  if (this->has_last_sequence_num_) {
    const uint8_t seq_delta = static_cast<uint8_t>(sensor_reading.sequence_num - this->last_sequence_num_);
    if (seq_delta > 1) {
      ESP_LOGW(TAG, "Detected %u missing reading(s), data may not be accurate!",
               static_cast<unsigned>(seq_delta - 1));
    }
  }

  if (this->udp_stream_port_ != 0) {
    this->emit_udp_telemetry_(sensor_reading, read_ms);
  }

  for (auto *phase : this->phases_) {
    phase->update_from_reading(sensor_reading);
  }
  for (auto *ct_clamp : this->ct_clamps_) {
    ct_clamp->update_from_reading(sensor_reading);
  }

  this->last_sequence_num_ = sensor_reading.sequence_num;
  this->has_last_sequence_num_ = true;

  this->callback_.call();
}

void EmporiaVueComponent::add_on_update_callback(std::function<void()> &&callback) {
  this->callback_.add(std::move(callback));
}

void PhaseConfig::publish_nan() {
  if (this->voltage_sensor_ != nullptr) {
    this->voltage_sensor_->publish_state(NAN);
  }
  if (this->frequency_sensor_ != nullptr) {
    this->frequency_sensor_->publish_state(NAN);
  }
  if (this->phase_angle_sensor_ != nullptr) {
    this->phase_angle_sensor_->publish_state(NAN);
  }
}

void PhaseConfig::update_from_reading(const SensorReading &sensor_reading) {
  if (this->voltage_sensor_ != nullptr) {
    const uint16_t raw_voltage = sensor_reading.voltage[static_cast<uint8_t>(this->input_wire_)];
    const float calibrated_voltage = static_cast<float>(static_cast<double>(raw_voltage) * this->calibration_);
    this->voltage_sensor_->publish_state(calibrated_voltage);
  }

  const uint16_t raw_frequency = sensor_reading.frequency;
  const bool freq_valid = (raw_frequency != 0 && raw_frequency != 0xFFFF);

  // Validation that these sensors are allowed on this phase is done in the codegen stage,
  // with runtime bounds/zero checks retained here as defense-in-depth.
  if (this->frequency_sensor_ != nullptr) {
    if (!freq_valid) {
      this->frequency_sensor_->publish_state(NAN);
    } else {
      const float frequency = EMPORIA_VUE_FREQUENCY_CONSTANT / static_cast<float>(raw_frequency);
      this->frequency_sensor_->publish_state(frequency);
    }
  }
  if (this->phase_angle_sensor_ != nullptr) {
    if (!freq_valid || this->input_wire_ == PhaseInputWire::BLACK) {
      this->phase_angle_sensor_->publish_state(NAN);
    } else {
      const uint8_t deg_idx = static_cast<uint8_t>(this->input_wire_) - 1;
      if (deg_idx < 2) {
        const uint16_t raw_phase_angle = sensor_reading.degrees[deg_idx];
        const float phase_angle =
            (static_cast<float>(raw_phase_angle) * 360.0f) / static_cast<float>(raw_frequency);
        this->phase_angle_sensor_->publish_state(phase_angle);
      } else {
        this->phase_angle_sensor_->publish_state(NAN);
      }
    }
  }
}

int32_t PhaseConfig::extract_power_for_phase(const ReadingPowerEntry &power_entry) const {
  switch (this->input_wire_) {
    case PhaseInputWire::BLACK:
      return power_entry.phase_black;
    case PhaseInputWire::RED:
      return power_entry.phase_red;
    case PhaseInputWire::BLUE:
      return power_entry.phase_blue;
    default:
      ESP_LOGE(TAG, "Unsupported phase input wire, this should never happen");
      return 0;
  }
}

void CTClampConfig::publish_nan() {
  if (this->power_sensor_ != nullptr) {
    this->power_sensor_->publish_state(NAN);
  }
  if (this->current_sensor_ != nullptr) {
    this->current_sensor_->publish_state(NAN);
  }
}

void CTClampConfig::update_from_reading(const SensorReading &sensor_reading) {
  if (this->phase_ == nullptr) {
    return;
  }

  const uint16_t raw_current = sensor_reading.current[this->input_port_];
  if (raw_current > EMPORIA_VUE_OPEN_CT_THRESHOLD) {
    if (!this->unplugged_warned_) {
      ESP_LOGW(TAG, "CT port index %u appears unplugged (raw_current=%u > %u); reporting 0 W / 0 A",
               static_cast<unsigned>(this->input_port_), static_cast<unsigned>(raw_current),
               static_cast<unsigned>(EMPORIA_VUE_OPEN_CT_THRESHOLD));
      this->unplugged_warned_ = true;
    }
    if (this->power_sensor_ != nullptr) {
      this->power_sensor_->publish_state(0.0f);
    }
    if (this->current_sensor_ != nullptr) {
      this->current_sensor_->publish_state(0.0f);
    }
    return;
  }

  if (this->unplugged_warned_) {
    ESP_LOGI(TAG, "CT port index %u reconnected (raw_current=%u)", static_cast<unsigned>(this->input_port_),
             static_cast<unsigned>(raw_current));
    this->unplugged_warned_ = false;
  }

  if (this->power_sensor_ != nullptr) {
    const ReadingPowerEntry power_entry = sensor_reading.power[this->input_port_];
    const int32_t raw_power = this->phase_->extract_power_for_phase(power_entry);
    const float calibrated_power = this->get_calibrated_power(raw_power);
    this->power_sensor_->publish_state(calibrated_power);
  }

  if (this->current_sensor_ != nullptr) {
    const double raw_current_d = static_cast<double>(raw_current);
#if defined(EMPORIA_VUE_VARIANT_VUE3)
    const double scalar = is_mains_port(this->input_port_) ? VUE3_STOCK_I_MULT_MAINS : VUE3_STOCK_I_MULT_BRANCH;
#else
    const double scalar = is_mains_port(this->input_port_) ? (775.0 / 42624.0) : (775.0 / 170496.0);
#endif
    this->current_sensor_->publish_state(static_cast<float>(raw_current_d * scalar * this->calibration_));
  }
}

float CTClampConfig::get_calibrated_power(int32_t raw_power) const {
  if (this->phase_ == nullptr) {
    return 0.0f;
  }
  const double phase_calibration = this->phase_->get_calibration();
#if defined(EMPORIA_VUE_VARIANT_VUE3)
  const double power_ratio = is_mains_port(this->input_port_) ? (VUE3_STOCK_P_MULT_MAINS / VUE3_STOCK_V_MULT)
                                                              : (VUE3_STOCK_P_MULT_BRANCH / VUE3_STOCK_V_MULT);
  return static_cast<float>(static_cast<double>(raw_power) * power_ratio * phase_calibration * this->calibration_);
#else
  const double correction_factor = is_mains_port(this->input_port_) ? 5.5 : 22.0;
  return static_cast<float>(((static_cast<double>(raw_power) * phase_calibration) / correction_factor) *
                            this->calibration_);
#endif
}

}  // namespace emporia_vue
}  // namespace esphome
