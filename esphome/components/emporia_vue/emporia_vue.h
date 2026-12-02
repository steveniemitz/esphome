#pragma once

#ifdef USE_ESP32

#include <cstddef>
#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/components/i2c/i2c.h"
#include "esphome/components/sensor/sensor.h"

namespace esphome {
namespace emporia_vue {

static constexpr uint8_t EMPORIA_VUE_STATUS_ALREADY_READ = 0x00;
static constexpr uint8_t EMPORIA_VUE_STATUS_UNREAD = 0x03;
static constexpr uint16_t EMPORIA_VUE_OPEN_CT_THRESHOLD = 19999;  // 0x4E1F
static constexpr uint32_t EMPORIA_VUE_NAN_FAILURE_THRESHOLD = 5;
static constexpr uint32_t EMPORIA_VUE_RESET_FAILURE_THRESHOLD = 31;
static constexpr uint8_t EMPORIA_VUE_UDP_SUB_MAGIC[8] = {'E', 'V', 'U', '3', 'S', 'U', 'B', 0x01};
static constexpr uint32_t EMPORIA_VUE_UDP_SUB_TTL_MS = 65000;
static constexpr size_t EMPORIA_VUE_MAX_UDP_SUBSCRIBERS = 2;

#if defined(EMPORIA_VUE_VARIANT_VUE3)
static constexpr double EMPORIA_VUE_DEFAULT_CALIBRATION = 0.01916125;
#else
static constexpr double EMPORIA_VUE_DEFAULT_CALIBRATION = 0.022;
#endif

/// Compute Emporia metrology packet CRC-8-CCITT (poly=0x07, init=0xDE, xorout=0x00)
/// over buf[0] followed by buf[2..len-1], skipping buf[1] (the checksum byte itself).
uint8_t calculate_crc8(const uint8_t *buf, size_t len);

struct __attribute__((__packed__)) ReadingPowerEntry {
  int32_t phase_black;
  int32_t phase_red;
  int32_t phase_blue;
};

struct __attribute__((__packed__)) SensorReading {
  uint8_t status;
  uint8_t checksum;
  uint8_t unknown;
  uint8_t sequence_num;

  ReadingPowerEntry power[19];

  uint16_t voltage[3];
  uint16_t frequency;
  uint16_t degrees[2];

  uint16_t current[19];

  uint16_t end;
};

static_assert(sizeof(ReadingPowerEntry) == 12, "ReadingPowerEntry must be 12 bytes");
static_assert(sizeof(SensorReading) == 284, "SensorReading must be 284 bytes");

struct __attribute__((__packed__)) UdpTelemetryPacket {
  uint8_t magic[4];       // "EVU3"
  uint8_t version;        // 1
  uint8_t variant;        // 3 = vue3, 2 = vue2
  uint16_t reserved;      // 0
  uint32_t uptime_ms;     // millis() monotonic ESP32 timestamp at I2C read
  SensorReading reading;  // 284-byte CRC-8-validated ATSAMD09 frame
};

static_assert(sizeof(UdpTelemetryPacket) == 296, "UdpTelemetryPacket must be 296 bytes");

class PhaseConfig;
class CTClampConfig;

class EmporiaVueComponent : public PollingComponent, public i2c::I2CDevice {
 public:
  void setup() override;
  void dump_config() override;

  float get_setup_priority() const override { return esphome::setup_priority::HARDWARE; }

  void set_phases(std::vector<PhaseConfig *> phases) { this->phases_ = std::move(phases); }
  void set_ct_clamps(std::vector<CTClampConfig *> ct_clamps) { this->ct_clamps_ = std::move(ct_clamps); }
  void set_reset_pin(GPIOPin *reset_pin) { this->reset_pin_ = reset_pin; }
  GPIOPin *get_reset_pin() const { return this->reset_pin_; }
  void set_udp_stream_port(uint16_t port) { this->udp_stream_port_ = port; }
  uint16_t get_udp_stream_port() const { return this->udp_stream_port_; }

  void update() override;

  void add_on_update_callback(std::function<void()> &&callback);

 protected:
  struct UdpSubscriber {
    uint32_t addr_be{0};
    uint16_t port_be{0};
    uint32_t last_seen_ms{0};
    bool active{false};
  };

  void handle_read_failure_();
  void publish_nan_to_all_sensors_();
  void ensure_udp_socket_();
  void poll_udp_subscribers_(uint32_t now_ms);
  void emit_udp_telemetry_(const SensorReading &reading, uint32_t now_ms);

  GPIOPin *reset_pin_{nullptr};
  uint16_t udp_stream_port_{0};
  int udp_sock_{-1};
  UdpSubscriber udp_subscribers_[EMPORIA_VUE_MAX_UDP_SUBSCRIBERS]{};
  uint8_t last_sequence_num_{0};
  bool has_last_sequence_num_{false};
  bool reset_asserted_{false};
  bool outage_nan_published_{false};
  uint32_t consecutive_failures_{0};
  std::vector<PhaseConfig *> phases_;
  std::vector<CTClampConfig *> ct_clamps_;
  CallbackManager<void()> callback_;
};

enum PhaseInputWire : uint8_t {
  BLACK = 0,
  RED = 1,
  BLUE = 2,
};

class PhaseConfig {
 public:
  void set_input_wire(PhaseInputWire input_wire) { this->input_wire_ = input_wire; }
  PhaseInputWire get_input_wire() const { return this->input_wire_; }
  void set_calibration(double calibration) { this->calibration_ = calibration; }
  double get_calibration() const { return this->calibration_; }
  void set_voltage_sensor(sensor::Sensor *voltage_sensor) { this->voltage_sensor_ = voltage_sensor; }
  sensor::Sensor *get_voltage_sensor() const { return this->voltage_sensor_; }
  void set_frequency_sensor(sensor::Sensor *frequency_sensor) { this->frequency_sensor_ = frequency_sensor; }
  sensor::Sensor *get_frequency_sensor() const { return this->frequency_sensor_; }
  void set_phase_angle_sensor(sensor::Sensor *phase_angle_sensor) { this->phase_angle_sensor_ = phase_angle_sensor; }
  sensor::Sensor *get_phase_angle_sensor() const { return this->phase_angle_sensor_; }

  void update_from_reading(const SensorReading &sensor_reading);
  void publish_nan();

  int32_t extract_power_for_phase(const ReadingPowerEntry &power_entry) const;

 protected:
  PhaseInputWire input_wire_{PhaseInputWire::BLACK};
  double calibration_{EMPORIA_VUE_DEFAULT_CALIBRATION};
  sensor::Sensor *voltage_sensor_{nullptr};
  sensor::Sensor *frequency_sensor_{nullptr};
  sensor::Sensor *phase_angle_sensor_{nullptr};
};

enum CTInputPort : uint8_t {
#if defined(EMPORIA_VUE_VARIANT_VUE3)
  A = 2,
  B = 1,
  C = 0,
#else
  A = 0,
  B = 1,
  C = 2,
#endif
  ONE = 3,
  TWO = 4,
  THREE = 5,
  FOUR = 6,
  FIVE = 7,
  SIX = 8,
  SEVEN = 9,
  EIGHT = 10,
  NINE = 11,
  TEN = 12,
  ELEVEN = 13,
  TWELVE = 14,
  THIRTEEN = 15,
  FOURTEEN = 16,
  FIFTEEN = 17,
  SIXTEEN = 18,
};

class CTClampConfig {
 public:
  void set_phase(PhaseConfig *phase) { this->phase_ = phase; }
  const PhaseConfig *get_phase() const { return this->phase_; }
  void set_input_port(CTInputPort input_port) { this->input_port_ = input_port; }
  CTInputPort get_input_port() const { return this->input_port_; }
  void set_calibration(double calibration) { this->calibration_ = calibration; }
  double get_calibration() const { return this->calibration_; }
  void set_power_sensor(sensor::Sensor *power_sensor) { this->power_sensor_ = power_sensor; }
  sensor::Sensor *get_power_sensor() const { return this->power_sensor_; }
  void set_current_sensor(sensor::Sensor *current_sensor) { this->current_sensor_ = current_sensor; }
  sensor::Sensor *get_current_sensor() const { return this->current_sensor_; }

  void update_from_reading(const SensorReading &sensor_reading);
  void publish_nan();
  float get_calibrated_power(int32_t raw_power) const;

 protected:
  PhaseConfig *phase_{nullptr};
  CTInputPort input_port_{CTInputPort::ONE};
  double calibration_{1.0};
  bool unplugged_warned_{false};
  sensor::Sensor *power_sensor_{nullptr};
  sensor::Sensor *current_sensor_{nullptr};
};

}  // namespace emporia_vue
}  // namespace esphome

#endif  // ifdef USE_ESP32
