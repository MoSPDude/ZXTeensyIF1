#include "HdmiOsd.h"

#include <atomic>
#include <pico.h>

#include "MenuFont.h"

namespace zx {
namespace {

constexpr size_t kMaxWidth = kHdmiOsdTextLimit * 8;
constexpr uint32_t kPendingFrame = 4;
static_assert(kHdmiOsdLeft + kMaxWidth <= kVideoWidth);
static_assert(kHdmiOsdTop >= kBorderTop + kSpectrumHeight);
static_assert(std::atomic<uint32_t>::is_always_lock_free);

struct OsdFrame {
  size_t width;
  uint32_t rows[kHdmiOsdHeight][kMaxWidth];
};

// Core 0 builds a complete frame before publishing it. The published slot can
// be replaced while core 1 holds its own slot for both HDMI fields.
OsdFrame frames[3];
uint32_t renderSlot = 0;
std::atomic<uint32_t> publishedSlot{1};
uint32_t displaySlot = 2;

const MenuGlyph &osdGlyph(uint8_t code) {
  switch (code) {
    case kHdmiOsdMicrodrive:
      return kMenuMicrodrive;
    case kHdmiOsdMicroSd:
      return kMenuMicroSd;
    case kHdmiOsdFloppy:
      return kMenuFloppy;
    case kHdmiOsdTapeLeft:
      return kMenuTapeLeft;
    case kHdmiOsdTapeRight:
      return kMenuTapeRight;
    default:
      return kMenuFont[code - ' '];
  }
}

}  // namespace

void setHdmiOsdText(const uint8_t *text, size_t length) {
  OsdFrame &frame = frames[renderSlot];
  size_t x = 0;
  for (size_t i = 0; i < length; ++i) {
    const MenuGlyph &glyph = osdGlyph(text[i]);
    for (size_t row = 0; row < kHdmiOsdHeight; ++row) {
      uint8_t bits = glyph.rows[row];
      for (size_t column = 0; column < glyph.width; ++column) {
        frame.rows[row][x + column] = (bits & 0x80) ? 0xffffffff : 0;
        bits <<= 1;
      }
    }
    x += glyph.width;
  }
  frame.width = x;
  renderSlot = publishedSlot.exchange(renderSlot | kPendingFrame,
                                       std::memory_order_acq_rel) & ~kPendingFrame;
}

void __not_in_flash_func(beginHdmiOsdFrame)() {
  uint32_t pending = publishedSlot.load(std::memory_order_relaxed);
  // Keep the current frame if the publisher wins the race at line zero.
  if ((pending & kPendingFrame) &&
      publishedSlot.compare_exchange_weak(pending, displaySlot,
                                          std::memory_order_acq_rel,
                                          std::memory_order_relaxed)) {
    displaySlot = pending & ~kPendingFrame;
  }
}

void __not_in_flash_func(drawHdmiOsdLine)(uint32_t *pixels, size_t row) {
  const OsdFrame &frame = frames[displaySlot];
  for (size_t x = 0; x < frame.width; ++x) {
    pixels[kHdmiOsdLeft + x] = frame.rows[row][x];
  }
}

}  // namespace zx
