# Sauna bridge — HUUM UKU knob bus, man-in-the-middle on ESP32

Sits between the UKU main module (terminals 1–4) and the wall knob. Since v2 it
terminates the protocol on each side: it echoes command CRCs and acks payloads
towards the controller itself (the knob does this within ~8 µs, faster than any
relay), replays the same commands to the knob at the knob's pace and consumes the
knob's own echoes/acks. It can inject a knob press or a knob turn, and reads
the temperature / target / heating state off the drawing commands the
controller sends to the knob's screen. The knob keeps working exactly as before.

## Parts
- ESP32 DevKitC (WROOM-32U, antenna attached)
- 2× RS485 transceiver module, 3.3 V type (MAX3485 / SP3485), with DE and RE pins
- 5 V USB supply for the ESP32 (do not power the ESP32 from the knob's 5 V rail
  until it has been measured — Wi-Fi peaks are ~300 mA)
- small screw-terminal breakout or WAGO 221s for the four knob wires

## Wiring

Breaker OFF for all of this. The bus side is 5 V logic, nothing dangerous, but
the terminals sit next to 400 V in the UKU box.

```
UKU terminal 1 (A) ───── module A: A
UKU terminal 2 (B) ───── module A: B
UKU terminal 3 (+5V) ──┬─ knob wire 3
UKU terminal 4 (GND) ──┼─ knob wire 4 ──── ESP32 GND  (common ground is required)
                       │
knob wire 1 (A) ────────┼─ module B: A
knob wire 2 (B) ────────┘  module B: B

module A (controller side)        module B (knob side)
  VCC  -> ESP32 3V3                 VCC  -> ESP32 3V3
  GND  -> ESP32 GND                 GND  -> ESP32 GND
  RO   -> GPIO16                    RO   -> GPIO26
  DI   -> GPIO17                    DI   -> GPIO25
  DE+RE (tied together) -> GPIO4    DE+RE (tied together) -> GPIO27
```

If the modules have a 120 Ω termination jumper, either setting is fine at 3 m.
If you can only get MAX485 (5 V) modules: feed VCC from 5 V and put a
10 kΩ / 20 kΩ divider on each RO before the ESP32 pin.

The pins are arbitrary — change them in `sauna-bridge.yaml` if a different
layout suits the box better. Avoid GPIO 0, 2, 12, 15 (boot straps) and 34–39
(input-only) for TX/DE.

## Flashing
1. Home Assistant → ESPHome Builder → New device → paste `sauna-bridge.yaml`.
   The `external_components` line pulls the C++ component straight from this
   repository at compile time, so nothing else needs copying.
   Wi-Fi credentials go in ESPHome's `secrets.yaml` (Secrets button, top right).
2. First flash over USB (Install → Plug into this computer); later updates go OTA.

## First run — bring-up order
1. Power the ESP32 with the modules connected but the knob wires NOT yet attached.
   Check the log for `uku_bridge` dump_config.
2. Breaker on. Connect module A to UKU terminals 1–2 (module B still dangling).
   The knob is disconnected, so the UKU will think no panel is attached. Nothing
   should happen; log stays quiet.
3. Breaker off. Connect knob wires 1–2 to module B, 3–4 to the 5 V / GND rail.
   Breaker on. Within a second "Sauna panel link" should go on and "Sauna frames
   relayed" should start counting ~50/s. The knob should wake and behave normally
   — turn it, press it: if the display responds as before, relay timing is fine.
4. Touch the knob so the display is awake. "Sauna temperature" and "Sauna target
   temperature" should fill in within 5 s. If the log says `unknown glyph: S x=.. len=..`,
   note what the display shows and send me the line — one line per new digit, ten
   per font, then it's complete.
5. Press "Sauna knob press" from HA: the knob should react exactly as to a finger.
   Watch "Sauna heating" — it flips on the full-screen repaint. If it reads
   inverted, the type-01/type-02 guess was wrong; one-line fix.
6. "Sauna target +1 / -1": the target digits on the knob should change by one per
   press. Then the number entity "Sauna target temperature" works too.

## What can go wrong
- Panel link stays Disconnected right after a v2 install → the DE/RE (RTS) polarity
  of the ESP32's RS485 half-duplex mode is inverted for this module; invert the RTS
  signal in `open_side()`.
- Knob stuck on the logo / ignores input → check the stats line logged every 10 s
  (`knob echo/ack timeout`, `junk`, `abort`).
- Link on but no digits → display asleep; touch the knob.
- Heating state only changes on the two captured repaints (start: type 02 / 1196 bytes,
  stop: type 01 / 166 bytes); other full-screen repaints such as the logo are ignored.

## Protocol summary (from the logic-analyzer captures)
- 921600 baud 8N1, RS485 A/B on terminals 1/2, +5 V on 3, GND on 4
- CRC-16/CCITT-FALSE (0x1021, init 0xFFFF), little-endian, no bit reflection
- panel → controller, every 20 ms: `01 <button> <encoder> 00 00` + CRC
  - button 01 while pressed; encoder = 8-bit absolute counter, 2 counts per detent
- controller → panel: `<type> x y w h lenLo lenHi 00 00` + CRC, then `len` bytes;
  type 01 = glyph bitmap, type 02 = fill rect (8-byte params);
  all-zero command = nothing to draw. Panel acks by echoing the CRC / `AA A2`.
- screen 128×160: current temp big digits at (39,62),(67,62) 23×34; target at
  (64|81|98, 6) 17×22; full-screen repaint on start/stop.

## Current temperature

The temperature is read from the big digits the UKU draws on the knob display. Each digit is a
4-bit run-length bitmap (`components/uku_bridge/glyph.h`); the bridge decodes it and checks its
shape (holes: 0 4 6 8 9; a narrow glyph is a 1) on top of a table of bitmap lengths.

- The UKU redraws the digits about 20 times a second while the knob display is lit and not at all
  while it is dark. A reading older than 5 minutes is reported as unknown.
- The template sensor must publish NaN for unknown, otherwise Home Assistant keeps the last value:

```yaml
    lambda: |-
      int t = id(uku).get_temp();
      if (t < 0) return NAN;
      return (float) t;
```

- Each new digit bitmap is logged once as a picture (`temperature glyph len=... read as '...'`),
  so a wrong table entry is easy to spot.
- Tests: `cd tests && g++ -std=gnu++17 -I.. test_glyph.cpp -o test_glyph && ./test_glyph`
  (104 glyphs: ten fonts plus the real UKU glyphs; `gen_glyph_testdata.py` regenerates the data).

## Thermostat entity (climate)

Add this to the device YAML to get a thermostat card in Home Assistant (mode Off / Heat,
target 40–100 °C, current temperature):

```yaml
climate:
  - platform: uku_bridge
    name: "Sauna"
```

How it works (see `components/uku_bridge/climate/uku_control.h`):

- The UKU has no on/off command; a knob press toggles. Heat and Off are therefore carried out
  as "press, then check which screen the UKU drew" (start screen: type 02 / 1196 bytes, stop
  screen: type 01 / 166 bytes). If the heater ended up in the opposite state, it presses again.
- Off is pressed only while the bridge has itself seen the heater start. If it believes the
  heater is off (for example after an ESP32 restart during a session), an Off request does
  nothing, because a press could only switch the heater on. Use the knob in that case.
- A Heat request gets at most 2 presses, an Off request at most 3.
- The target is set by turning by the difference and reading the result back from the display.
- The current temperature is shown only when all its digits are known. The log line
  `temperature glyphs seen, in order` lists the glyph lengths per digit position in order of
  first appearance; one heat-up is enough to complete the table in `DIGITS[]`.

The control logic has a PC test: `cd tests && g++ -std=gnu++17 -I.. test_control.cpp && ./a.out`
