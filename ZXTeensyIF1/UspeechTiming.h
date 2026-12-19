#pragma once

#include <stdint.h>

// Native output samples (oscillator / 312) decoded from the AL2 ROM by the
// Pico SP0256 sequencer. Count samples rather than rounded datasheet times.
static constexpr uint16_t USPEECH_ALLOPHONE_SAMPLES[64] = {
      65, 260, 455, 975, 2015, 2944, 1748, 552,
     772, 1485, 992, 1748, 460, 965, 1288, 552,
    1840, 774, 1380, 1748, 2024, 460, 644, 736,
     644, 1288, 828, 896, 368, 1280, 736, 1748,
    2576, 728, 1116, 1288, 728, 1984, 1348, 828,
    1088, 1362, 1159, 1496, 2024, 828, 1472, 2484,
    1456, 920, 1477, 1104, 2116, 1748, 1840, 640,
    1380, 1264, 2392, 2024, 2484, 700, 1380, 508
};

class UspeechTiming
{
    static constexpr uint32_t CPU_CLOCK = 720000000;
    static constexpr uint64_t SAMPLE_DIVISOR = uint64_t(CPU_CLOCK) * 312;
    static constexpr uint32_t LATCH_CYCLES = (CPU_CLOCK / 1000000) * 32;
    static constexpr uint32_t SLEW_CYCLES = uint64_t(CPU_CLOCK) * 4096 / 44100;
    uint32_t lastCycle = 0;
    uint64_t phase = 0;
    uint32_t clock = 3050000;
    uint32_t remaining = 0;
    uint32_t latchCycles = 0;
    uint8_t pending = 0xFF;

public:
    void reset(uint32_t cycle)
    {
        lastCycle = cycle;
        phase = 0;
        clock = 3050000;
        remaining = latchCycles = 0;
        pending = 0xFF;
    }

    void advance(uint32_t cycle, uint8_t pitch)
    {
        const uint32_t elapsed = cycle - lastCycle;
        lastCycle = cycle;
        if (elapsed != 0)
        {
            // Approximate the same oscillator settling as the Pico, without
            // putting synthesis, division or elapsed-time work in the ISR.
            const uint32_t previousClock = clock;
            const int32_t difference = (pitch ? 3263500 : 3050000) - int32_t(clock);
            if (difference != 0)
            {
                clock += int64_t(difference) * elapsed / (int64_t(SLEW_CYCLES) + elapsed);
            }
            phase += uint64_t(elapsed) * ((previousClock + clock) / 2);
            uint32_t samples = phase / SAMPLE_DIVISOR;
            phase %= SAMPLE_DIVISOR;
            latchCycles = (elapsed < latchCycles) ? latchCycles - elapsed : 0;
            if (samples >= remaining)
            {
                samples -= remaining;
                remaining = 0;
                if (pending != 0xFF)
                {
                    remaining = USPEECH_ALLOPHONE_SAMPLES[pending];
                    pending = 0xFF;
                    remaining = (samples < remaining) ? remaining - samples : 0;
                }
            } else {
                remaining -= samples;
            }
        }
    }

    void write(uint8_t allophone, uint32_t cycle, uint8_t pitch)
    {
        advance(cycle, pitch);
        if (!busy())
        {
            if (remaining != 0)
            {
                pending = allophone & 63;
            } else {
                remaining = USPEECH_ALLOPHONE_SAMPLES[allophone & 63];
                latchCycles = LATCH_CYCLES;
            }
        }
    }

    bool busy() const { return (pending != 0xFF) || (latchCycles != 0); }
    bool playing() const { return remaining != 0; }
};
