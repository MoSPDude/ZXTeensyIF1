#pragma once

#include "UlaVideo.h"

namespace zx {

constexpr uint16_t kHdmiOsdAddress = 0xfff5;
constexpr size_t kHdmiOsdTextLimit = 32;
constexpr uint8_t kHdmiOsdMicrodrive = 0x14;
constexpr uint8_t kHdmiOsdMicroSd = 0x15;
constexpr uint8_t kHdmiOsdFloppy = 0x17;
constexpr uint8_t kHdmiOsdTapeLeft = 0x1e;
constexpr uint8_t kHdmiOsdTapeRight = 0x1f;
constexpr size_t kHdmiOsdHeight = 8;
constexpr size_t kHdmiOsdLeft = kBorderLeft / 4;
constexpr size_t kHdmiOsdTop = kVideoHeight - kBorderTop / 4 - kHdmiOsdHeight;

constexpr bool isHdmiOsdGlyph(uint8_t code) {
  return (code >= ' ' && code <= '~') || code == kHdmiOsdMicrodrive ||
         code == kHdmiOsdMicroSd || code == kHdmiOsdFloppy ||
         code == kHdmiOsdTapeLeft || code == kHdmiOsdTapeRight;
}

void setHdmiOsdText(const uint8_t *text, size_t length);
void beginHdmiOsdFrame();
void drawHdmiOsdLine(uint32_t *pixels, size_t row);

}  // namespace zx
