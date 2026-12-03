#pragma once
#include "esphome/core/defines.h"
#ifdef USE_CLIMATE
// Thermostat entity for the sauna: mode OFF / HEAT, target temperature and current
// temperature, all taken from (and applied through) the knob bus. The UKU stays the
// thermostat; this entity only presses and turns the knob for you. See uku_control.h.

#include <cmath>
#include "esphome/core/component.h"
#include "esphome/components/climate/climate.h"
#include "esphome/components/uku_bridge/uku_bridge.h"
#include "uku_control.h"

namespace esphome {
namespace uku_bridge {

class UkuClimate : public climate::Climate, public Component {
 public:
  void set_parent(UkuBridge *parent) { this->parent_ = parent; }
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

 protected:
  climate::ClimateTraits traits() override;
  void control(const climate::ClimateCall &call) override;
  void sync_(bool force);

  UkuBridge *parent_{nullptr};
  UkuControl<UkuBridge> ctl_;
  float last_target_{NAN};
  uint32_t last_tick_{0};
};

}  // namespace uku_bridge
}  // namespace esphome
#endif  // USE_CLIMATE
