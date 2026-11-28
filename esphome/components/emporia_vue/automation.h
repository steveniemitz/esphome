#pragma once

#ifdef USE_ESP32

#include "emporia_vue.h"

#include "esphome/core/automation.h"

namespace esphome {
namespace emporia_vue {

// Trigger fired after Emporia Vue sensors are updated
class EmporiaVueUpdateTrigger : public Trigger<> {
 public:
  explicit EmporiaVueUpdateTrigger(EmporiaVueComponent *parent) {
    parent->add_on_update_callback([this]() { this->trigger(); });
  }
};

}  // namespace emporia_vue
}  // namespace esphome

#endif  // ifdef USE_ESP32
