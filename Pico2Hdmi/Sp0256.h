#pragma once

#include "UspeechProtocol.h"

namespace zx {

struct UspeechLpcState {
  int32_t rpt, cnt;
  uint32_t per, rng;
  int32_t amp;
  int16_t f_coef[6], b_coef[6], z_data[6][2];
  uint8_t r[16];
  int32_t interp;
  int update(int count, int16_t *out, uint32_t *position);
  void regdec();
  static int16_t limit(int16_t sample);
};

// Internal synthesis state; playback restarts when a Spectrum state is loaded.
struct Sp0256State {
  UspeechLpcState m_filt;
  int32_t m_lrq, m_ald, m_pc, m_stack, m_halted, m_silent;
  uint32_t m_mode, m_page;
  uint32_t phase, clock;
  int32_t previous, sample, lowPass;
  uint8_t pitch;
};

class Sp0256 : public Sp0256State {
 public:
  void reset();
  bool command(uint16_t address, uint8_t data);
  int16_t render();
  bool busy() const { return enabled_ && !m_lrq; }
  bool enabled() const { return enabled_; }
  bool canAcceptPacket() const { return queueCount_ <= kQueueSize - 16; }
  uint8_t queuedAllophones() const { return queueCount_; }

 private:
  uint32_t getb(int count);
  void micro();
  uint8_t romByte(uint32_t address) const;
  uint8_t rom_[kUspeechRomSize] = {};
  // A USB packet can contain sixteen ordinary commands. Reserve a whole
  // packet before parsing it, then let USB backpressure bound longer stalls.
  static constexpr uint8_t kQueueSize = 64;
  uint8_t queue_[kQueueSize] = {};
  uint8_t queueRead_ = 0;
  uint8_t queueWrite_ = 0;
  uint8_t queueCount_ = 0;
  void loadNextAllophone();
  uint16_t romCount_ = 0;
  bool enabled_ = false;
};

extern Sp0256 uspeech;

}  // namespace zx

