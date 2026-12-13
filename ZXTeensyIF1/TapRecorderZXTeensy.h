#ifndef TAP_RECORDER_ZX_TEENSY_H
#define TAP_RECORDER_ZX_TEENSY_H

#include <Arduino.h>
#include "DefinesZXTeensy.h"
#include "RingBuffer.h"

// Decode standard ROM SAVE output without allocating a second tape buffer.
// Call begin/end/onTick in foreground and writeData from the ULA write ISR.
class TapRecorderZXTeensy
{
    public :
        // Keep the capture queue in RAM2 while the small decoder stays in RAM1.
        typedef RingBuffer<512> PulseBuffer;

    protected :
        enum phase_t : uint8_t { PILOT, SYNC, DATA };
        static const uint16_t MIN_PILOT_PULSES = 256;
        static const uint8_t NO_HALF_PULSE = 2;
        static const size_t OUTPUT_PATH_SIZE = MAX_PATH;
        static const uint32_t PULSE_GAP = 0xFFFFFFFF;

        // Publish the buffer and decoder together, without masking bus capture.
        uint32_t enabled;
        volatile uint8_t* tapeBuffer;
        size_t bufferSize;
        volatile size_t tapeLength;
        PulseBuffer& pulseBuffer;
        uint32_t lostPulses;
        uint32_t seenLostPulses;
        uint32_t blockLength;
        uint32_t edgeCycle;
        uint32_t edgeMillis;
        uint16_t pilotPulses;
        phase_t phase;
        uint8_t currentLevel;
        uint8_t halfPulse;
        uint8_t bitCount;
        uint8_t tapeByte;
        uint8_t parity;
        bool haveEdge;
        volatile bool bufferFull;
        bool pulseOverrun;
        bool appendToFile;
        uint64_t appendPosition;
        char outputPath[OUTPUT_PATH_SIZE];

        void findPilot(uint32_t duration);
        void finishBlock();
        void onPulse(uint32_t duration);
        void decodePulses()
            __attribute__((noinline));
        bool saveBuffer();
        bool appendBuffer();

    public :
        constexpr explicit TapRecorderZXTeensy(PulseBuffer& pulses) : enabled(0),
            tapeBuffer(0), bufferSize(0), tapeLength(0), pulseBuffer(pulses),
            lostPulses(0), seenLostPulses(0), blockLength(0), edgeCycle(0), edgeMillis(0), pilotPulses(0),
            phase(PILOT), currentLevel(0), halfPulse(NO_HALF_PULSE), bitCount(0),
            tapeByte(0), parity(0), haveEdge(false), bufferFull(false), pulseOverrun(false),
            appendToFile(false), appendPosition(UINT64_MAX), outputPath{}
        {
        }

        // length is the writable buffer size in bytes; pulses must outlive this object.
        // A failed end retains ownership of the buffer, allowing end to retry.
        // Copy appendFileName before the player releases its loaded tape identity.
        bool begin(volatile uint8_t* buffer, size_t length, const char* appendFileName = 0);
        // Stop capture without requiring storage or releasing the recorded data.
        void stop();
        void discard();
        bool end();

        inline bool isRecording() const __attribute__((always_inline))
        {
            return (__atomic_load_n(&enabled, __ATOMIC_ACQUIRE) != 0);
        }

        inline bool ownsBuffer() const __attribute__((always_inline))
        {
            return (tapeBuffer != 0);
        }

        inline bool isBufferFull() const __attribute__((always_inline))
        {
            return bufferFull;
        }

        inline bool hasOverrun() const __attribute__((always_inline))
        {
            return pulseOverrun;
        }

        inline size_t getLength() const __attribute__((always_inline))
        {
            return tapeLength;
        }

        inline const char* getOutputPath() const __attribute__((always_inline))
        {
            return outputPath;
        }

        inline void onTick() __attribute__((always_inline, hot, optimize("O3")))
        {
            if (pulseBuffer.canRead())
            {
                decodePulses();
            }
        }

        inline void writeData(uint8_t data, uint32_t cycle)
            __attribute__((always_inline, hot, optimize("O3")))
        {
            if (isRecording())
            {
                uint8_t level = (data & 0x08);
                if (!haveEdge || (level != currentLevel))
                {
                    uint32_t milliseconds = millis();
                    if (haveEdge)
                    {
                        // Preserve timing across cycle-counter wrap and long silence.
                        uint32_t duration = (((uint32_t)(milliseconds - edgeMillis) > 2) ?
                            PULSE_GAP : (cycle - edgeCycle));
                        if (pulseBuffer.getFree() >= 4)
                        {
                            uint8_t pulse[4] = {(uint8_t)duration, (uint8_t)(duration >> 8),
                                (uint8_t)(duration >> 16), (uint8_t)(duration >> 24)};
                            pulseBuffer.writeFixedBlock(pulse);
                        } else {
                            // Tell foreground to discard the broken block and reacquire pilot.
                            uint32_t lost = __atomic_load_n(&lostPulses, __ATOMIC_RELAXED);
                            __atomic_store_n(&lostPulses, lost + 1, __ATOMIC_RELEASE);
                        }
                    }
                    currentLevel = level;
                    edgeCycle = cycle;
                    edgeMillis = milliseconds;
                    haveEdge = true;
                }
            }
        }
};

#endif
