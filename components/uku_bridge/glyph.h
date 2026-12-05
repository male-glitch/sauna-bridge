#pragma once
// Decoding and checking the digit bitmaps the UKU draws on the knob (draw type 01).
// No ESPHome types, so it can be tested on a PC (tests/test_glyph.cpp).
//
// Bitmap format, worked out from the November captures:
//   byte 0   flags (varies between redraws of the same glyph: 00/04/08/0C)
//   byte 1   bits per pixel (4)
//   byte 2   palette entries - 1 (0x0F = 16 entries)
//   then 3 bytes (RGB) per palette entry; index 0 is the background, higher = brighter ink
//   then one byte per run, row by row: (count - 1) << 4 | palette index
#include <cstddef>
#include <cstdint>

namespace esphome {
namespace uku_bridge {

static constexpr int GLYPH_MAX_W = 23;
static constexpr int GLYPH_MAX_H = 34;
static constexpr int GLYPH_MAX_PX = GLYPH_MAX_W * GLYPH_MAX_H;
static constexpr int GLYPH_MASK_BYTES = (GLYPH_MAX_PX + 7) / 8;
static constexpr uint8_t GLYPH_INK_INDEX = 8;  // palette index from which a pixel counts as ink

struct GlyphMask {
  uint8_t w{0}, h{0};
  uint8_t bits[GLYPH_MASK_BYTES]{};
  bool ink(int x, int y) const {
    const int i = y * this->w + x;
    return (this->bits[i >> 3] >> (i & 7)) & 1;
  }
};

// Returns false unless the payload is a 4-bit run-length bitmap of exactly w*h pixels.
inline bool decode_glyph(const uint8_t *p, size_t len, int w, int h, GlyphMask *m) {
  if (p == nullptr || len < 3 || p[1] != 4 || w <= 0 || h <= 0 || w > GLYPH_MAX_W || h > GLYPH_MAX_H)
    return false;
  const size_t start = 3 + 3 * ((size_t) p[2] + 1);
  if (start > len)
    return false;
  m->w = (uint8_t) w;
  m->h = (uint8_t) h;
  for (auto &b : m->bits)
    b = 0;
  const int total = w * h;
  int pos = 0;
  for (size_t i = start; i < len; i++) {
    const int n = (p[i] >> 4) + 1;
    if (pos + n > total)
      return false;
    if ((p[i] & 0x0F) >= GLYPH_INK_INDEX)
      for (int k = pos; k < pos + n; k++)
        m->bits[k >> 3] |= (uint8_t) (1 << (k & 7));
    pos += n;
  }
  return pos == total;
}

struct GlyphShape {
  bool any_ink{false};
  uint8_t left{0}, right{0}, top{0}, bottom{0};  // ink bounding box
  uint8_t holes{0};                               // enclosed background areas (0, 4, 6, 9: one; 8: two)
  float hole_y[2]{0, 0};                          // hole centres, 0 = top of the ink, 1 = bottom
  float bottom_width{0};                          // ink width at 84-92 % height / full ink width
  int ink_width() const { return this->any_ink ? this->right - this->left + 1 : 0; }
};

inline GlyphShape analyze_glyph(const GlyphMask &m) {
  GlyphShape s;
  const int w = m.w, h = m.h;
  int l = w, r = -1, t = h, b = -1;
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++)
      if (m.ink(x, y)) {
        if (x < l) l = x;
        if (x > r) r = x;
        if (y < t) t = y;
        if (y > b) b = y;
      }
  if (r < 0)
    return s;
  s.any_ink = true;
  s.left = (uint8_t) l;
  s.right = (uint8_t) r;
  s.top = (uint8_t) t;
  s.bottom = (uint8_t) b;
  const int ih = b - t + 1, iw = r - l + 1;

  // width of the ink near the bottom: wide for 0 2 3 5 6 8, narrow for 4 7 (only the stem)
  int widest = 0;
  for (int y = t + (int) (0.84f * ih); y <= t + (int) (0.92f * ih) && y <= b; y++) {
    int a = -1, z = -1;
    for (int x = 0; x < w; x++)
      if (m.ink(x, y)) {
        if (a < 0) a = x;
        z = x;
      }
    if (a >= 0 && z - a + 1 > widest)
      widest = z - a + 1;
  }
  s.bottom_width = (float) widest / (float) iw;

  // holes: background areas that do not reach the edge of the bitmap
  static uint8_t seen[GLYPH_MASK_BYTES];
  static uint16_t stack[GLYPH_MAX_PX];
  for (auto &v : seen)
    v = 0;
  auto is_seen = [&](int i) { return (seen[i >> 3] >> (i & 7)) & 1; };
  auto set_seen = [&](int i) { seen[i >> 3] |= (uint8_t) (1 << (i & 7)); };
  for (int start = 0; start < w * h; start++) {
    if (is_seen(start) || m.ink(start % w, start / w))
      continue;
    int sp = 0, count = 0;
    long ysum = 0;
    bool edge = false;
    stack[sp++] = (uint16_t) start;
    set_seen(start);
    while (sp) {
      const int i = stack[--sp];
      const int x = i % w, y = i / w;
      count++;
      ysum += y;
      if (x == 0 || y == 0 || x == w - 1 || y == h - 1)
        edge = true;
      const int nb[4][2] = {{x + 1, y}, {x - 1, y}, {x, y + 1}, {x, y - 1}};
      for (auto &n : nb) {
        if (n[0] < 0 || n[1] < 0 || n[0] >= w || n[1] >= h)
          continue;
        const int j = n[1] * w + n[0];
        if (!is_seen(j) && !m.ink(n[0], n[1])) {
          set_seen(j);
          stack[sp++] = (uint16_t) j;
        }
      }
    }
    if (!edge && count >= 3) {
      if (s.holes < 2)
        s.hole_y[s.holes] = ((float) ysum / count - t) / ih;
      s.holes++;
    }
  }
  return s;
}

// The digit a shape must be if it has holes; 0 if it has none (1 2 3 5 7 cannot be told apart
// by holes). Checked against ten fonts and the real UKU glyphs (tests/test_glyph.cpp).
inline char digit_from_holes(const GlyphShape &s) {
  if (!s.any_ink)
    return ' ';
  if (s.holes >= 2)
    return '8';
  if (s.holes == 1) {
    if (s.hole_y[0] < 0.40f)
      return '9';
    if (s.hole_y[0] > 0.58f)
      return '6';
    return s.bottom_width >= 0.6f ? '0' : '4';
  }
  return 0;
}

// Combines the digit looked up by bitmap length with what the shape says.
// table: digit from the length table, or '?' if the length is not in it.
// narrow_px: ink this narrow (or narrower) is a '1' (the other digits are much wider).
inline char decide_digit(char table, const GlyphShape &s, int narrow_px) {
  if (!s.any_ink)
    return ' ';
  const char holed = digit_from_holes(s);
  if (holed)
    return holed;  // 0 4 6 8 9 are certain from their holes
  // no holes: 1 2 3 5 7
  if (s.ink_width() <= narrow_px)
    return '1';
  switch (table) {
    case '3':
    case '4':
      // the length table pairs 3 and 4 (order alone could not tell them apart). Without a hole
      // it is a 3 (wide at the bottom) or an open-topped 4 (only the stem reaches the bottom).
      return s.bottom_width >= 0.6f ? '3' : '4';
    case '2':
    case '5':
    case '7':
      return table;
    default:
      return '?';
  }
}

}  // namespace uku_bridge
}  // namespace esphome
