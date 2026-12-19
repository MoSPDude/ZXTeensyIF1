#pragma once
// SP0256 command addresses on the HDMI USB link.

#include <stdint.h>

namespace zx {

constexpr uint16_t kUspeechRomAddress = 0xd000;
constexpr uint16_t kUspeechAllophoneAddress = 0xf000;
constexpr uint16_t kUspeechControlAddress = 0xfff0;
constexpr uint16_t kUspeechPitchAddress = 0xfff1;
constexpr uint16_t kUspeechRomSize = 2048;
enum UspeechControl : uint8_t {
  kUspeechDisable, kUspeechBeginRom, kUspeechEnable
};

}  // namespace zx

