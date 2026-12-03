#pragma once
// Closed-loop control behind the climate entity. It uses no ESPHome types, so the logic
// can be tested on a PC (tests/test_control.cpp).
//
// The UKU has no "on" or "off" command: a knob press toggles the heater, and turning the
// knob moves the target. So every request is carried out as "act, then look at what the
// UKU drew":
//   * Power: press, wait for the start or stop repaint, and press again if the heater ended
//     up in the opposite state (the bridge's idea of the state was out of date).
//   * OFF is pressed only while the bridge has itself seen the heater start. If it believes
//     the heater is off, an OFF request does nothing, because a press could only switch it on.
//   * A HEAT request gets at most 2 presses and an OFF request at most 3, so a request that
//     cannot be confirmed ends with the heater off wherever the presses got through.
//   * Target: turn by the difference, read the target back from the display, repeat if needed.
#include <cstdint>
#include <cstdlib>

#ifndef UKU_CTL_LOGI
#include "esphome/core/log.h"
#define UKU_CTL_LOGI(...) ESP_LOGI("uku_bridge.climate", __VA_ARGS__)
#define UKU_CTL_LOGW(...) ESP_LOGW("uku_bridge.climate", __VA_ARGS__)
#endif

namespace esphome {
namespace uku_bridge {

// Bridge must provide: get_heating(), get_transitions(), get_payload_count(), press(),
// get_target(), turn(int), turn_busy().
template<class Bridge> class UkuControl {
 public:
  static constexpr int MIN_TARGET = 40;
  static constexpr uint32_t PRESS_TIMEOUT_MS = 4000;  // the repaint follows a press within about 0.5 s
  static constexpr uint32_t REPRESS_DELAY_MS = 1500;

  void set_bridge(Bridge *b) { this->b_ = b; }

  void request_power(bool on, uint32_t now) {
    this->want_on_ = on;
    if (this->pw_ == Pw::WAIT) {  // a press is in flight: its result decides the next step
      if (this->presses_ > 1)
        this->presses_ = 1;
      return;
    }
    this->presses_ = 0;
    this->pw_ = Pw::START;
    this->pw_at_ = now;
  }

  void request_target(int celsius, int max_target, uint32_t now) {
    if (celsius < MIN_TARGET)
      celsius = MIN_TARGET;
    if (celsius > max_target)
      celsius = max_target;
    this->want_target_ = celsius;
    this->tgt_pending_ = true;
    this->turns_ = 0;
    this->wakes_ = 0;
    this->tgt_polls_ = 0;
    this->tgt_at_ = now;
  }

  void tick(uint32_t now) {
    this->run_power_(now);
    if (this->pw_ == Pw::IDLE)
      this->run_target_(now);
  }

  bool power_pending() const { return this->pw_ != Pw::IDLE; }
  bool want_on() const { return this->want_on_; }
  bool target_pending() const { return this->tgt_pending_; }
  int want_target() const { return this->want_target_; }
  uint8_t presses() const { return this->presses_; }

 protected:
  enum class Pw : uint8_t { IDLE, START, WAIT };

  static bool due_(uint32_t now, uint32_t at) { return (int32_t) (now - at) >= 0; }

  void run_power_(uint32_t now) {
    if (this->pw_ == Pw::IDLE)
      return;
    const bool on = this->b_->get_heating();

    if (this->pw_ == Pw::START) {
      if (!due_(now, this->pw_at_))
        return;
      if (on == this->want_on_) {
        if (this->presses_ == 0 && !on)
          UKU_CTL_LOGI("OFF requested: the heater is off as far as the bridge has seen, so no press");
        this->pw_ = Pw::IDLE;
        return;
      }
      if (this->presses_ >= (this->want_on_ ? 2 : 3)) {
        UKU_CTL_LOGW("could not switch the heater %s after %u presses", this->want_on_ ? "ON" : "OFF", this->presses_);
        this->pw_ = Pw::IDLE;
        return;
      }
      this->seq0_ = this->b_->get_transitions();
      this->pay0_ = this->b_->get_payload_count();
      if (!this->b_->press()) {
        UKU_CTL_LOGW("cannot switch the heater %s: the knob link is down", this->want_on_ ? "ON" : "OFF");
        this->pw_ = Pw::IDLE;
        return;
      }
      this->presses_++;
      this->pw_ = Pw::WAIT;
      this->pw_at_ = now + PRESS_TIMEOUT_MS;
      return;
    }

    // WAIT: has the UKU drawn a start or stop screen since the press?
    if (this->b_->get_transitions() != this->seq0_) {
      if (on == this->want_on_) {
        UKU_CTL_LOGI("heater is %s (%u press%s)", on ? "ON" : "OFF", this->presses_, this->presses_ == 1 ? "" : "es");
        this->pw_ = Pw::IDLE;
        return;
      }
      UKU_CTL_LOGW("heater went %s, the opposite of the request: the bridge's state was out of date; pressing again",
                   on ? "ON" : "OFF");
      this->pw_ = Pw::START;
      this->pw_at_ = now + REPRESS_DELAY_MS;
      return;
    }
    if (!due_(now, this->pw_at_))
      return;
    if (this->presses_ == 1 && this->b_->get_payload_count() != this->pay0_) {
      UKU_CTL_LOGI("the first press only woke the display; pressing once more");
      this->pw_ = Pw::START;
      this->pw_at_ = now + 300;
      return;
    }
    if (!this->want_on_ && on) {
      UKU_CTL_LOGW("no reaction to the OFF press; trying again");
      this->pw_ = Pw::START;  // START stops after 3 presses in total
      this->pw_at_ = now + 300;
      return;
    }
    UKU_CTL_LOGW("no reaction from the UKU to the press; leaving it as it is");
    this->pw_ = Pw::IDLE;
  }

  void run_target_(uint32_t now) {
    if (!this->tgt_pending_ || !due_(now, this->tgt_at_) || this->b_->turn_busy())
      return;
    if (++this->tgt_polls_ > 30) {
      UKU_CTL_LOGW("target: gave up setting %d C", this->want_target_);
      this->tgt_pending_ = false;
      return;
    }
    const int cur = this->b_->get_target();
    if (cur < 0) {
      // The display has not shown its target since the ESP32 started. One click down wakes
      // it; whatever that does to the target is corrected below.
      if (this->wakes_ >= 2) {
        UKU_CTL_LOGW("target: cannot read the target from the knob display");
        this->tgt_pending_ = false;
        return;
      }
      if (this->b_->turn(-1)) {
        this->wakes_++;
        this->tgt_at_ = now + 2500;
      } else {
        this->tgt_at_ = now + 1000;
      }
      return;
    }
    if (cur == this->want_target_) {
      UKU_CTL_LOGI("target is %d C", cur);
      this->tgt_pending_ = false;
      return;
    }
    if (this->turns_ >= 4) {
      UKU_CTL_LOGW("target: stuck at %d C, wanted %d C", cur, this->want_target_);
      this->tgt_pending_ = false;
      return;
    }
    const int diff = this->want_target_ - cur;
    if (this->b_->turn(diff)) {
      this->turns_++;
      this->tgt_at_ = now + 2000 + 30u * (uint32_t) std::abs(diff);
    } else {
      this->tgt_at_ = now + 1000;  // refused (too soon after the last change, or link down)
    }
  }

  Bridge *b_{nullptr};
  Pw pw_{Pw::IDLE};
  bool want_on_{false};
  uint8_t presses_{0};
  uint32_t seq0_{0}, pay0_{0}, pw_at_{0};

  bool tgt_pending_{false};
  int want_target_{0};
  uint8_t turns_{0}, wakes_{0}, tgt_polls_{0};
  uint32_t tgt_at_{0};
};

}  // namespace uku_bridge
}  // namespace esphome
