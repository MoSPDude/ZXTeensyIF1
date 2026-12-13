#include "TapRecorderZXTeensy.h"
#include <SD.h>
#include <SdFat.h>
#include <TimeLib.h>

// Allow ROM timing variation, contention and the 128K machine's faster clock.
static inline bool pulseMatches(uint32_t cycles, uint16_t minimum, uint16_t maximum)
{
    return ((cycles >= (TEENSY_CLK_FREQ * minimum / 3500000ULL)) &&
        (cycles <= (TEENSY_CLK_FREQ * maximum / 3500000ULL)));
}

FLASHMEM bool TapRecorderZXTeensy::begin(volatile uint8_t* buffer, size_t length,
    const char* appendFileName)
{
    bool success = false;
    if (!ownsBuffer() && (buffer != 0) && (length >= 4) &&
        ((appendFileName == 0) || (strlen(appendFileName) < OUTPUT_PATH_SIZE)))
    {
        tapeBuffer = buffer;
        bufferSize = length;
        tapeLength = 0;
        pulseBuffer.clear();
        lostPulses = 0;
        seenLostPulses = 0;
        blockLength = 0;
        pilotPulses = 0;
        phase = PILOT;
        currentLevel = 0;
        halfPulse = NO_HALF_PULSE;
        bitCount = 0;
        tapeByte = 0;
        parity = 0;
        haveEdge = false;
        bufferFull = false;
        pulseOverrun = false;
        appendToFile = ((appendFileName != 0) && (appendFileName[0] != 0));
        appendPosition = UINT64_MAX;
        if (appendToFile)
        {
            strcpy(outputPath, appendFileName);
        } else {
            outputPath[0] = 0;
        }
        __atomic_store_n(&enabled, 1, __ATOMIC_RELEASE);
        success = true;
    }
    return success;
}

void TapRecorderZXTeensy::findPilot(uint32_t duration)
{
    if (pulseMatches(duration, 1950, 2450))
    {
        if (pilotPulses < MIN_PILOT_PULSES)
        {
            ++pilotPulses;
        }
    } else {
        if ((pilotPulses >= MIN_PILOT_PULSES) && pulseMatches(duration, 550, 780))
        {
            phase = SYNC;
        }
        pilotPulses = 0;
    }
}

void TapRecorderZXTeensy::finishBlock()
{
    // Publish only whole, parity-checked blocks; abandon an interrupted SAVE.
    // NOTE: The ROM's return to the border colour can add one trailing half-pulse.
    if ((phase == DATA) && (bitCount == 0) && (blockLength >= 2) && (parity == 0))
    {
        tapeBuffer[tapeLength] = (blockLength & 0xFF);
        tapeBuffer[tapeLength + 1] = (blockLength >> 8);
        tapeLength += (blockLength + 2);
    }
    blockLength = 0;
    pilotPulses = 0;
    phase = PILOT;
}

void TapRecorderZXTeensy::decodePulses()
{
    // Bound each foreground visit so other peripherals continue to be serviced.
    size_t count = (pulseBuffer.getSize() / 4);
    while ((count > 0) && !bufferFull)
    {
        uint32_t lost = __atomic_load_n(&lostPulses, __ATOMIC_ACQUIRE);
        if (lost != seenLostPulses)
        {
            // Do not join bytes on opposite sides of a missing pulse.
            pulseBuffer.clear();
            phase = PILOT;
            blockLength = 0;
            pilotPulses = 0;
            seenLostPulses = lost;
            pulseOverrun = true;
            count = 0;
        } else {
            uint8_t pulse[4];
            pulseBuffer.readFixedBlock(pulse);
            uint32_t duration = pulse[0] | ((uint32_t)pulse[1] << 8) |
                ((uint32_t)pulse[2] << 16) | ((uint32_t)pulse[3] << 24);
            onPulse(duration);
            --count;
        }
    }
    if (bufferFull)
    {
        __atomic_store_n(&enabled, 0, __ATOMIC_RELEASE);
        pulseBuffer.clear();
    }
}

void TapRecorderZXTeensy::onPulse(uint32_t duration)
{
    if (duration == PULSE_GAP)
    {
        finishBlock();
    } else if (phase == PILOT)
    {
        findPilot(duration);
    } else if (phase == SYNC)
    {
        if (pulseMatches(duration, 600, 850))
        {
            if ((bufferSize - tapeLength) >= 4)
            {
                blockLength = 0;
                halfPulse = NO_HALF_PULSE;
                bitCount = 0;
                tapeByte = 0;
                parity = 0;
                phase = DATA;
            } else {
                bufferFull = true;
            }
        } else {
            phase = PILOT;
            findPilot(duration);
        }
    } else {
        uint8_t bit = NO_HALF_PULSE;
        if (pulseMatches(duration, 680, 1100))
        {
            bit = 0;
        } else if (pulseMatches(duration, 1400, 1940))
        {
            bit = 1;
        }
        if (bit == NO_HALF_PULSE)
        {
            finishBlock();
            findPilot(duration);
        } else if (halfPulse == NO_HALF_PULSE)
        {
            halfPulse = bit;
        } else if (halfPulse == bit)
        {
            halfPulse = NO_HALF_PULSE;
            tapeByte = ((tapeByte << 1) | bit);
            if (++bitCount == 8)
            {
                // Reserve the TAP length prefix and never publish a partial block.
                if ((blockLength < 65535) &&
                    (blockLength < (bufferSize - tapeLength - 2)))
                {
                    tapeBuffer[tapeLength + 2 + blockLength] = tapeByte;
                    ++blockLength;
                    parity ^= tapeByte;
                    bitCount = 0;
                    tapeByte = 0;
                } else {
                    bufferFull = true;
                    phase = PILOT;
                    blockLength = 0;
                }
            }
        } else {
            // Require both halves of each bit to agree before trusting the block.
            phase = PILOT;
            blockLength = 0;
            pilotPulses = 0;
        }
    }
}

FLASHMEM bool TapRecorderZXTeensy::saveBuffer()
{
    bool success = false;
    time_t timeNow = now();
    snprintf(outputPath, OUTPUT_PATH_SIZE, F_CSTR("/tape-%04d%02d%02d-%02d%02d%02d.tap"),
        year(timeNow), month(timeNow), day(timeNow),
        hour(timeNow), minute(timeNow), second(timeNow));
    // Use exclusive creation so an existing recording can never be overwritten.
    for (uint16_t suffix = 0; suffix <= 99; ++suffix)
    {
        if (suffix != 0)
        {
            snprintf(outputPath + 21, OUTPUT_PATH_SIZE - 21, F_CSTR("-%02u.tap"), suffix);
        }
        if (!SD.exists(outputPath))
        {
            FsFile file = SD.sdfs.open(outputPath, O_WRONLY | O_CREAT | O_EXCL);
            if (file)
            {
                success = (file.write((const uint8_t*)tapeBuffer, tapeLength) == tapeLength);
                success = (file.sync() && success);
                success = (file.close() && success);
                if (!success)
                {
                    SD.remove(outputPath);
                }
            }
            break;
        }
    }
    if (!success)
    {
        outputPath[0] = 0;
    }
    return success;
}

FLASHMEM bool TapRecorderZXTeensy::appendBuffer()
{
    bool success = false;
    // Require the original file to exist; never replace a missing loaded tape.
    FsFile file = SD.sdfs.open(outputPath, O_RDWR);
    if (file)
    {
        uint64_t fileSize = file.size();
        if (appendPosition == UINT64_MAX)
        {
            appendPosition = fileSize;
        }
        // Retry from the original EOF so a failed append cannot duplicate blocks.
        if ((fileSize >= appendPosition) && file.truncate(appendPosition) &&
            file.seekSet(appendPosition))
        {
            success = (file.write((const uint8_t*)tapeBuffer, tapeLength) == tapeLength);
            success = (file.sync() && success);
            if (!success)
            {
                // Preserve the old tape even when only part of a block was written.
                file.truncate(appendPosition);
                file.sync();
            }
        }
        success = (file.close() && success);
    }
    return success;
}

FLASHMEM void TapRecorderZXTeensy::stop()
{
    // On this single-core MCU an interrupted foreground resumes after the ISR.
    // With publication withdrawn, the decoder and buffer are foreground-owned.
    if (__atomic_exchange_n(&enabled, 0, __ATOMIC_ACQ_REL) != 0)
    {
        onTick();
        finishBlock();
    }
}

FLASHMEM void TapRecorderZXTeensy::discard()
{
    stop();
    pulseBuffer.clear();
    tapeBuffer = 0;
    bufferSize = 0;
    tapeLength = 0;
    blockLength = 0;
    appendToFile = false;
    appendPosition = UINT64_MAX;
    outputPath[0] = 0;
}

FLASHMEM bool TapRecorderZXTeensy::end()
{
    stop();
    bool success = true;
    if (ownsBuffer())
    {
        if (tapeLength != 0)
        {
            success = (appendToFile ? appendBuffer() : saveBuffer());
        }
        if (success)
        {
            tapeBuffer = 0;
        }
    }
    return success;
}
