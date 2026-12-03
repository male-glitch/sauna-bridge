// PC test for the climate control logic:  g++ -std=gnu++17 -I.. test_control.cpp && ./a.out
#include <cstdio>
#include <cstdarg>
#include <cstdint>
#include <vector>
#include <string>
static bool g_verbose = false;
static void tlog(const char *lvl, const char *fmt, ...) {
  if (!g_verbose) return;
  va_list ap; va_start(ap, fmt); printf("      [%s] ", lvl); vprintf(fmt, ap); printf("\n"); va_end(ap);
}
#define UKU_CTL_LOGI(...) tlog("I", __VA_ARGS__)
#define UKU_CTL_LOGW(...) tlog("W", __VA_ARGS__)
#include "components/uku_bridge/climate/uku_control.h"
using namespace esphome::uku_bridge;

// A simulated UKU + bridge. "actual" is the real heater; "believed" is what the bridge reports.
struct Fake {
  bool actual{false}, believed{false};
  bool link{true};
  bool asleep{false};            // if wake_first: the first press only wakes the display
  bool wake_first{false};
  bool swallow_next{false};      // the UKU ignores the next press completely
  bool blind{false};             // repaints are not observed by the bridge
  int actual_target{60}; int shown_target{60}; bool target_known{true};
  int max_remote{100};
  int drop_clicks{0};            // the UKU loses this many clicks of the next turn
  uint32_t transitions{0}, payloads{0};
  int presses{0}, turns{0};
  uint32_t now{0};
  struct Ev { uint32_t at; int kind; int arg; };
  std::vector<Ev> evs;
  bool get_heating() { return believed; }
  uint32_t get_transitions() { return transitions; }
  uint32_t get_payload_count() { return payloads; }
  bool turn_busy() { for (auto &e : evs) if (e.kind == 1) return true; return false; }
  int get_target() { return target_known ? shown_target : -1; }
  bool press() { if (!link) return false; presses++; evs.push_back({now + 200, 0, 0}); return true; }
  bool turn(int clicks) {
    if (!link) return false;
    if (clicks > 0) { if (!target_known) return false; int room = max_remote - shown_target; if (room <= 0) return false; if (clicks > room) clicks = room; }
    turns++; evs.push_back({now + 300, 1, clicks}); return true;
  }
  void step(uint32_t t) {
    now = t;
    for (size_t i = 0; i < evs.size();) {
      if ((int32_t) (now - evs[i].at) < 0) { i++; continue; }
      Ev e = evs[i]; evs.erase(evs.begin() + i);
      if (e.kind == 0) {
        if (swallow_next) { swallow_next = false; continue; }
        if (wake_first && asleep) { asleep = false; payloads += 5; continue; }
        actual = !actual; payloads += 1;
        if (!blind) { believed = actual; transitions++; }
      } else {
        int c = e.arg;
        if (drop_clicks && c > 0) { c -= drop_clicks; drop_clicks = 0; }
        if (asleep && wake_first) { asleep = false; c = c > 0 ? c - 1 : c + 1; }
        actual_target += c; if (actual_target < 40) actual_target = 40; if (actual_target > 110) actual_target = 110;
        shown_target = actual_target; target_known = true; payloads += 2;
      }
    }
  }
};

static int fails = 0;
static void run(Fake &f, UkuControl<Fake> &c, uint32_t ms) {
  uint32_t end = f.now + ms;
  for (uint32_t t = f.now; t <= end; t += 50) { f.step(t); if (t % 250 == 0) c.tick(t); }
}
static void check(const char *name, bool ok, const Fake &f) {
  printf("%-62s %s   (presses %d, heater %s, bridge believes %s)\n", name, ok ? "ok  " : "FAIL", f.presses,
         f.actual ? "ON" : "off", f.believed ? "ON" : "off");
  if (!ok) fails++;
}

int main(int argc, char **) {
  g_verbose = argc > 1;
  { Fake f; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_power(true, 0); run(f, c, 8000);
    check("off, HEAT requested", f.actual && f.presses == 1 && !c.power_pending(), f); }
  { Fake f; f.actual = f.believed = true; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_power(false, 0); run(f, c, 8000);
    check("on, OFF requested", !f.actual && f.presses == 1 && !c.power_pending(), f); }
  { Fake f; f.actual = true; f.believed = false; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_power(true, 0); run(f, c, 12000);
    check("really on but believed off, HEAT requested", f.actual && f.presses == 2, f); }
  { Fake f; f.actual = false; f.believed = true; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_power(false, 0); run(f, c, 12000);
    check("really off but believed on, OFF requested", !f.actual && f.presses == 2, f); }
  { Fake f; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_power(false, 0); run(f, c, 8000);
    check("off, OFF requested: must not press", !f.actual && f.presses == 0, f); }
  { Fake f; f.actual = true; f.believed = false; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_power(false, 0); run(f, c, 8000);
    check("really on but believed off, OFF requested: no press", f.actual && f.presses == 0, f); }
  { Fake f; f.wake_first = f.asleep = true; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_power(true, 0); run(f, c, 12000);
    check("display asleep and first press only wakes, HEAT", f.actual && f.presses == 2, f); }
  { Fake f; f.wake_first = f.asleep = true; f.actual = f.believed = true; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_power(false, 0); run(f, c, 12000);
    check("display asleep and first press only wakes, OFF", !f.actual && f.presses == 2, f); }
  { Fake f; f.link = false; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_power(true, 0); run(f, c, 8000);
    check("knob link down, HEAT requested", !f.actual && f.presses == 0 && !c.power_pending(), f); }
  { Fake f; f.swallow_next = true; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_power(true, 0); run(f, c, 12000);
    check("UKU ignores the press, HEAT: one press, then give up", !f.actual && f.presses == 1 && !c.power_pending(), f); }
  { Fake f; f.actual = f.believed = true; f.swallow_next = true; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_power(false, 0); run(f, c, 15000);
    check("UKU ignores the first OFF press: retried", !f.actual && f.presses == 2, f); }
  { Fake f; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_power(true, 0); run(f, c, 100); c.request_power(false, f.now); run(f, c, 12000);
    check("HEAT then OFF 0.1 s later: ends off", !f.actual && !c.power_pending(), f); }
  { Fake f; f.actual = f.believed = true; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_power(false, 0); run(f, c, 100); c.request_power(true, f.now); run(f, c, 12000);
    check("OFF then HEAT 0.1 s later: ends on", f.actual && !c.power_pending(), f); }
  { Fake f; f.blind = true; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_power(true, 0); run(f, c, 20000);
    check("bridge cannot see repaints, HEAT: ends off, <=2 presses", !f.actual && f.presses <= 2 && !c.power_pending(), f); }
  { Fake f; f.blind = true; f.actual = f.believed = true; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_power(false, 0); run(f, c, 30000);
    check("bridge cannot see repaints, OFF: ends off, 3 presses", !f.actual && f.presses == 3 && !c.power_pending(), f); }
  // ---- target
  { Fake f; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_target(85, 100, 0); run(f, c, 15000);
    check("target 60 -> 85", f.actual_target == 85 && f.turns == 1 && !c.target_pending(), f); }
  { Fake f; f.drop_clicks = 3; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_target(85, 100, 0); run(f, c, 20000);
    check("target 60 -> 85 with 3 clicks lost: corrected", f.actual_target == 85 && f.turns == 2, f); }
  { Fake f; f.target_known = false; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_target(70, 100, 0); run(f, c, 20000);
    check("target unknown after restart -> 70", f.actual_target == 70 && !c.target_pending(), f); }
  { Fake f; f.target_known = false; f.wake_first = f.asleep = true; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_target(70, 100, 0); run(f, c, 20000);
    check("target unknown, first click only wakes -> 70", f.actual_target == 70 && !c.target_pending(), f); }
  { Fake f; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_target(120, 100, 0); run(f, c, 15000);
    check("target 120 requested: capped at 100", f.actual_target == 100, f); }
  { Fake f; f.link = false; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_target(80, 100, 0); run(f, c, 60000);
    check("target with knob link down: gives up", f.actual_target == 60 && !c.target_pending(), f); }
  { Fake f; UkuControl<Fake> c; c.set_bridge(&f);
    c.request_target(80, 100, 0); c.request_power(true, 0); run(f, c, 20000);
    check("HEAT and target 80 together", f.actual && f.actual_target == 80 && f.presses == 1, f); }
  printf("%s\n", fails ? "SOME TESTS FAILED" : "all tests passed");
  return fails;
}
