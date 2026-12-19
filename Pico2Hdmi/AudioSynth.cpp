#include "AudioSynth.h"

#include <pico.h>

#include "EmulationState.h"
#include "Sp0256.h"

namespace zx {
namespace {

// The 128K Spectrum clocks its AY-3-8912 at half the 3.5468 MHz CPU clock.
constexpr uint32_t kAyClock = 1773400;
constexpr uint32_t kSpectrumClock = kAyClock * 2;
constexpr uint32_t kToneDivider = 8;
constexpr uint32_t kNoiseDivider = 16;
// One envelope level advances every 16 AY clocks. A complete 16-level ramp
// therefore has the often-quoted AY envelope divisor of 256.
constexpr uint32_t kEnvelopeDivider = 16;

// Logarithmic AY DAC levels adapted from fruit-bat/pico-zxspectrum's
// ZxSpectrumAy.h (MIT). Values are normalized to an 8-bit peak.
// Kept in SRAM with the hot synthesis path, as in pico-zxspectrum.
uint8_t kAyVolume[16] = {
    0, 3, 5, 7, 10, 15, 21, 34,
    41, 65, 91, 114, 144, 181, 216, 255,
};

constexpr int32_t kAyOuterWeight = 16;
constexpr int32_t kAyCentreWeight = 11;
constexpr int32_t kAyCrossfeedWeight = 4;

// Approximate the grey +2 SOUND socket as a resistor-weighted ULA level feeding
// a 160 Hz AC-coupling high-pass and a 10 kHz output low-pass. Filter state is
// Q16 and coefficients are Q15, calculated for the 44.1 kHz HDMI sample rate.
constexpr int32_t kBeeperStateShift = 16;
constexpr int32_t kBeeperCoefficientShift = 15;
constexpr int32_t kBeeperHighPassCoefficient = 32029;
constexpr int32_t kBeeperLowPassCoefficient = 24885;
// Retain approximately the previous EAR/MIC peak relationship and level.
constexpr int32_t kEarLevel = 112 * 55;
constexpr int32_t kMicLevel = 112 * 14;

// Approximate the original ZN428/TL084 output topology: two low-pass sections,
// then 1 uF coupling into 100 kohm through 680 ohm to remove DC at 1.58 Hz.
// Retain drum transients with four 11.668 kHz poles (about 4.87 kHz overall
// -3 dB at 44.1 kHz), equivalent to equal 6k2/2n2 RC sections.
// NOTE: The R. Koning schematic labels only one filter capacitor as 0.01 uF.
// The reconstruction response is provisional; assuming four equal 10 nF
// capacitors suppressed the hi-hat body with an overall corner near 1.1 kHz.
// https://worldofspectrum.net/pub/sinclair/technical-docs/CheetahSpecDrum_Schematics.gif
constexpr int32_t kSpecDrumCoefficientShift = 30;
constexpr int32_t kSpecDrumLowPassCoefficient = 487389210;
constexpr int32_t kSpecDrumCouplingCoefficient = 120904;
static_assert(kSpecDrumLowPassCoefficient < (int32_t{1} << 29) &&
              kSpecDrumCouplingCoefficient < (int32_t{1} << 29),
              "SpecDrum Q32 coefficients must fit in a signed word");
// Give a full DAC excursion an 8192-unit PCM span, including the output load.
// The original external amplifier provides no fixed gain relative to the ULA.
constexpr int32_t kSpecDrumLevel = 8192 * 100000 / 100680;
constexpr int32_t kSpecDrumSampleScale = (kSpecDrumLevel * 65536) / 255;
// The factory kit reserves DAC headroom for three summed drums. Raise the
// external source by 12 dB so quieter instruments remain audible beside ULA
// sync clicks. Apply gain after filtering to retain safe Q16 state headroom.
constexpr int32_t kSpecDrumGain = 4;

// Bring speech's low average level alongside the other sources. Keep the
// 18 dB boost in the 32-bit mixer so combined peaks saturate only at output.
constexpr int32_t kUspeechGain = 8;

uint16_t tonePeriod(const uint8_t *registers, size_t channel) {
  uint16_t period =
      static_cast<uint16_t>(registers[channel * 2]) |
      (static_cast<uint16_t>(registers[channel * 2 + 1] & 0x0f) << 8);
  return period == 0 ? 1 : period;
}

uint8_t noisePeriod(const uint8_t *registers) {
  const uint8_t period = registers[6] & 0x1f;
  return period == 0 ? 1 : period;
}

uint16_t envelopePeriod(const uint8_t *registers) {
  const uint16_t period = static_cast<uint16_t>(registers[11]) |
                          (static_cast<uint16_t>(registers[12]) << 8);
  return period == 0 ? 1 : period;
}

void advanceTone(AyState &ay, size_t channel) {
  const uint32_t limit =
      kAudioSampleRate * kToneDivider * tonePeriod(ay.registers, channel);
  uint32_t phase = ay.tonePhase[channel] + kAyClock;
  while (phase >= limit) {
    phase -= limit;
    ay.toneOutput ^= static_cast<uint8_t>(1u << channel);
  }
  ay.tonePhase[channel] = phase;
}

void advanceNoise(AyState &ay) {
  const uint32_t limit =
      kAudioSampleRate * kNoiseDivider * noisePeriod(ay.registers);
  uint32_t phase = ay.noisePhase + kAyClock;
  while (phase >= limit) {
    phase -= limit;
    const uint32_t feedback = (ay.noiseLfsr ^ (ay.noiseLfsr >> 3)) & 1;
    ay.noiseLfsr = (ay.noiseLfsr >> 1) | (feedback << 16);
    ay.noiseOutput = (ay.noiseLfsr & 1) != 0;
  }
  ay.noisePhase = phase;
}

void advanceEnvelopeStep(AyState &ay) {
  if (ay.envelopeHolding) {
    return;
  }

  const int next = static_cast<int>(ay.envelopeLevel) +
                   ay.envelopeDirection;
  if (next >= 0 && next <= 15) {
    ay.envelopeLevel = static_cast<uint8_t>(next);
    return;
  }

  const uint8_t shape = ay.registers[13] & 0x0f;
  if ((shape & 0x08) == 0) {
    // CONTINUE clear always decays to zero after the first ramp, including
    // nominal attack shapes 4-7.
    ay.envelopeLevel = 0;
    ay.envelopeHolding = true;
    return;
  }

  if ((shape & 0x01) != 0) {
    if ((shape & 0x02) != 0) {
      ay.envelopeLevel = ay.envelopeDirection > 0 ? 0 : 15;
    }
    ay.envelopeHolding = true;
    return;
  }

  if ((shape & 0x02) != 0) {
    ay.envelopeDirection = -ay.envelopeDirection;
  }
  ay.envelopeLevel = ay.envelopeDirection > 0 ? 0 : 15;
}

void advanceEnvelope(AyState &ay) {
  const uint64_t limit = static_cast<uint64_t>(kAudioSampleRate) *
                         kEnvelopeDivider * envelopePeriod(ay.registers);
  ay.envelopePhase += kAyClock;
  while (ay.envelopePhase >= limit) {
    ay.envelopePhase -= limit;
    advanceEnvelopeStep(ay);
  }
}

int32_t __not_in_flash_func(channelSignal)(const AyState &ay,
                                           size_t channel) {
  const uint8_t volumeRegister = ay.registers[8 + channel];
  const uint8_t level = (volumeRegister & 0x10) != 0
                            ? ay.envelopeLevel
                            : volumeRegister & 0x0f;
  const int32_t amplitude = kAyVolume[level];
  if (amplitude == 0) {
    return 0;
  }

  const uint8_t mixer = ay.registers[7];
  const bool toneEnabled = (mixer & (1u << channel)) == 0;
  const bool noiseEnabled = (mixer & (1u << (channel + 3))) == 0;
  if (!toneEnabled && !noiseEnabled) {
    // A disabled channel produces only DC on the physical chip. Suppressing
    // that DC keeps the signed HDMI stream centred and preserves headroom.
    return 0;
  }

  const bool toneHigh =
      !toneEnabled || (ay.toneOutput & (1u << channel)) != 0;
  const bool noiseHigh = !noiseEnabled || ay.noiseOutput;
  const bool gateHigh = toneHigh && noiseHigh;

  // Tone or noise alone has a 50% duty cycle. With both enabled, the AND gate
  // has a 25% duty cycle, so +3/-1 removes its DC component without a filter.
  if (toneEnabled && noiseEnabled) {
    return gateHigh ? amplitude * 3 : -amplitude;
  }
  return gateHigh ? amplitude : -amplitude;
}

int16_t clampSample(int32_t sample) {
  if (sample > 32767) {
    return 32767;
  }
  if (sample < -32768) {
    return -32768;
  }
  return static_cast<int16_t>(sample);
}

inline int32_t scaleFixedTowardZero(int64_t value, uint32_t shift) {
  return static_cast<int32_t>(value / (int64_t{1} << shift));
}

inline int32_t filterBeeper(UlaState &ula, int32_t input) {
  const int32_t fixedInput = input << kBeeperStateShift;
  const int32_t highPassInput =
      ula.beeperHighPass + fixedInput - ula.beeperPreviousInput;
  ula.beeperHighPass = scaleFixedTowardZero(
      static_cast<int64_t>(kBeeperHighPassCoefficient) * highPassInput,
      kBeeperCoefficientShift);
  ula.beeperPreviousInput = fixedInput;

  ula.beeperLowPass += scaleFixedTowardZero(
      static_cast<int64_t>(kBeeperLowPassCoefficient) *
          (ula.beeperHighPass - ula.beeperLowPass),
      kBeeperCoefficientShift);
  return ula.beeperLowPass / (int32_t{1} << kBeeperStateShift);
}

int32_t __not_in_flash_func(renderBeeper)(UlaState &ula) {
  if (!ula.beeperSampleReady && ula.beeperSampleCount >= kBeeperSamplePrefill) {
    ula.beeperSampleReady = true;
  }
  if (ula.beeperSampleReady && ula.beeperSampleCount == 0) {
    ula.beeperSampleReady = false;
    ++ula.beeperSampleUnderflows;
  }
  if (ula.beeperSampleReady) {
    ula.beeperSample = ula.beeperSamples[ula.beeperSampleRead];
    ula.beeperSampleRead =
        (ula.beeperSampleRead + 1) & (kBeeperSampleQueueSize - 1);
    --ula.beeperSampleCount;
  }

  const int32_t input = ula.beeperSample * (kEarLevel + kMicLevel) / 255;
  return filterBeeper(ula, input);
}

inline int32_t filterSpecDrumPole(int32_t input, int32_t &state,
                                 int32_t coefficient) {
  // Trapezoidal integration preserves the analogue RC time constant without
  // the extra high-frequency gain of a simple exponential smoothing filter.
  // Both coefficients are below one half. Scaling them to Q32 lets the ARM
  // use just the high multiply word, with the same truncation toward zero.
  const int32_t difference = input - state;
  const uint32_t magnitude = difference < 0 ? -static_cast<uint32_t>(difference)
                                           : static_cast<uint32_t>(difference);
  const uint32_t scaledCoefficient =
      static_cast<uint32_t>(coefficient) << (32 - kSpecDrumCoefficientShift);
  int32_t delta = static_cast<int32_t>(
      (static_cast<uint64_t>(magnitude) * scaledCoefficient) >> 32);
  if (difference < 0) {
    delta = -delta;
  }
  const int32_t output = state + delta;
  state = output + delta;
  return output;
}

int32_t __not_in_flash_func(renderSpecDrum)(SpecDrumState &drum) {
  int32_t output = 0;
  if (drum.enabled) {
    if (!drum.sampleReady && drum.sampleCount >= kSpecDrumSamplePrefill) {
      drum.sampleReady = true;
    }
    if (drum.sampleReady && drum.sampleCount == 0) {
      drum.sampleReady = false;
      ++drum.sampleUnderflows;
    }
    if (drum.sampleReady) {
      drum.sample = drum.samples[drum.sampleRead];
      drum.sampleRead = (drum.sampleRead + 1) & (kSpecDrumSampleQueueSize - 1);
      --drum.sampleCount;
    }

    if (drum.sampleReady || drum.filterReady) {
      int32_t filtered = drum.sample * kSpecDrumSampleScale;
      if (!drum.filterReady) {
        // Start from the held DAC level, without imposing a PCM midpoint or
        // injecting an artificial coupling transient when the stream begins.
        for (int32_t &pole : drum.lowPass) {
          pole = filtered;
        }
        drum.coupling = filtered;
        drum.filterReady = true;
      }
      for (int32_t &pole : drum.lowPass) {
        filtered = filterSpecDrumPole(filtered, pole,
                                     kSpecDrumLowPassCoefficient);
      }
      const int32_t dc = filterSpecDrumPole(filtered, drum.coupling,
                                           kSpecDrumCouplingCoefficient);
      output = (filtered - dc) / (65536 / kSpecDrumGain);
    }
  }
  return output;
}

}  // namespace

StereoSample __not_in_flash_func(renderAudioSample)() {
  AyState &ay = machineState.ay;

  for (size_t channel = 0; channel < 3; ++channel) {
    advanceTone(ay, channel);
  }
  advanceNoise(ay);
  advanceEnvelope(ay);

  const int32_t channelA = channelSignal(ay, 0);
  const int32_t channelB = channelSignal(ay, 1);
  const int32_t channelC = channelSignal(ay, 2);

  // ABC stereo: A is left, B is centred and C is right, with modest
  // crossfeed so no channel disappears when only one speaker is available.
  int32_t left = channelA * kAyOuterWeight +
                 channelB * kAyCentreWeight +
                 channelC * kAyCrossfeedWeight;
  int32_t right = channelA * kAyCrossfeedWeight +
                  channelB * kAyCentreWeight +
                  channelC * kAyOuterWeight;

  // AC-couple and band-limit the resistor-weighted ULA level. EAR remains
  // roughly four times louder than MIC, matching the previous relationship.
  const int32_t beeper = renderBeeper(machineState.ula);
  left += beeper;
  right += beeper;

  // Mix the separately reconstructed external DAC at unity gain. Retain
  // headroom in 32 bits and saturate only the final HDMI PCM output.
  const int32_t specDrum = renderSpecDrum(machineState.specDrum);
  left += specDrum;
  right += specDrum;

  if (uspeech.enabled()) {
    const int32_t speech = uspeech.render() * kUspeechGain;
    left += speech;
    right += speech;
  }

  return {clampSample(left), clampSample(right)};
}

}  // namespace zx
