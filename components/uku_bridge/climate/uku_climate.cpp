#include "uku_climate.h"
#ifdef USE_CLIMATE
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include <cmath>

namespace esphome {
namespace uku_bridge {

static const char *const TAG = "uku_bridge.climate";
static const uint32_t TICK_MS = 250;

static bool same(float a, float b) { return (std::isnan(a) && std::isnan(b)) || a == b; }

void UkuClimate::setup() {
  this->ctl_.set_bridge(this->parent_);
  // Only the target is restored (for display until the knob shows it again). The mode is
  // never restored: after a restart the entity shows what the bridge has actually seen.
  auto restore = this->restore_state_();
  if (restore.has_value() && restore->target_temperature >= UkuControl<UkuBridge>::MIN_TARGET &&
      restore->target_temperature <= 110.0f)
    this->last_target_ = restore->target_temperature;
  this->mode = climate::CLIMATE_MODE_OFF;
  this->action = climate::CLIMATE_ACTION_OFF;
  this->target_temperature = this->last_target_;
  this->current_temperature = NAN;
}

void UkuClimate::dump_config() { LOG_CLIMATE("", "UKU sauna climate", this); }

climate::ClimateTraits UkuClimate::traits() {
  auto traits = climate::ClimateTraits();
  traits.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE | climate::CLIMATE_SUPPORTS_ACTION);
  traits.set_supported_modes({climate::CLIMATE_MODE_OFF, climate::CLIMATE_MODE_HEAT});
  traits.set_visual_min_temperature(UkuControl<UkuBridge>::MIN_TARGET);
  traits.set_visual_max_temperature(UkuBridge::MAX_REMOTE_TARGET);
  traits.set_visual_temperature_step(1.0f);
  return traits;
}

void UkuClimate::control(const climate::ClimateCall &call) {
  const uint32_t now = millis();
  if (call.get_target_temperature().has_value()) {
    const int want = (int) lroundf(*call.get_target_temperature());
    this->ctl_.request_target(want, UkuBridge::MAX_REMOTE_TARGET, now);
  }
  if (call.get_mode().has_value()) {
    const bool on = *call.get_mode() == climate::CLIMATE_MODE_HEAT;
    ESP_LOGI(TAG, "%s requested", on ? "HEAT" : "OFF");
    this->ctl_.request_power(on, now);
  }
  this->sync_(true);
}

void UkuClimate::loop() {
  const uint32_t now = millis();
  if (now - this->last_tick_ < TICK_MS)
    return;
  this->last_tick_ = now;
  const bool was_busy = this->ctl_.power_pending() || this->ctl_.target_pending();
  this->ctl_.tick(now);
  const bool busy = this->ctl_.power_pending() || this->ctl_.target_pending();
  this->sync_(was_busy && !busy);
}

// Publish what the UKU shows. While a request is being carried out the requested value is
// shown; once it has finished (or failed) the entity goes back to the real state.
void UkuClimate::sync_(bool force) {
  const bool heating = this->parent_->get_heating();
  const int temp = this->parent_->get_temp();
  const int target = this->parent_->get_target();
  if (target >= 0 && !this->ctl_.target_pending())
    this->last_target_ = target;

  const bool show_on = this->ctl_.power_pending() ? this->ctl_.want_on() : heating;
  const auto new_mode = show_on ? climate::CLIMATE_MODE_HEAT : climate::CLIMATE_MODE_OFF;
  auto new_action = climate::CLIMATE_ACTION_OFF;
  if (heating)
    new_action = (temp >= 0 && target >= 0 && temp >= target) ? climate::CLIMATE_ACTION_IDLE
                                                             : climate::CLIMATE_ACTION_HEATING;
  const float new_current = temp >= 0 ? (float) temp : NAN;
  const float new_target = this->ctl_.target_pending() ? (float) this->ctl_.want_target() : this->last_target_;

  if (!force && new_mode == this->mode && new_action == this->action && same(new_current, this->current_temperature) &&
      same(new_target, this->target_temperature))
    return;
  this->mode = new_mode;
  this->action = new_action;
  this->current_temperature = new_current;
  this->target_temperature = new_target;
  this->publish_state();
}

}  // namespace uku_bridge
}  // namespace esphome
#endif  // USE_CLIMATE
