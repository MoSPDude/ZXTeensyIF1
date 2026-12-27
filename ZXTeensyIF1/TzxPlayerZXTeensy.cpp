
#include <cstdio>
#include "TzxPlayerZXTeensy.h"

extern bool menuPrintDebug(bool clearDebug, const char *fmt, ...);

void TzxPlayerZXTeensy::sendTapeCommand(block_type_t block, uint16_t zero, uint16_t one,
    uint32_t count, uint8_t finalBits, size_t position, uint16_t firstData, uint8_t firstDataSize)
{
    // Pack the command
    uint8_t command[COMMAND_SIZE + 2] = {
        uint8_t(block), uint8_t(zero), uint8_t(zero >> 8), uint8_t(one), uint8_t(one >> 8)
    };
    const uint32_t sourcePosition = position;
    memcpy(command + COMMAND_COUNT_OFFSET, &count, sizeof(count));
    command[COMMAND_FINAL_BITS_OFFSET] = finalBits;
    memcpy(command + COMMAND_POSITION_OFFSET, &sourcePosition, sizeof(sourcePosition));

    // Add the first data, consumed with the command
    command[COMMAND_SIZE] = firstData & 0xFF;
    command[COMMAND_SIZE + 1] = firstData >> 8;
    dataBuffer.writeBlock(command, COMMAND_SIZE + firstDataSize);
}

void TzxPlayerZXTeensy::sendStopCommand()
{
    sendTapeCommand(BLOCK_STOP, 0, 0, 0, 0, tapePosition);
}

void TzxPlayerZXTeensy::sendLevelCommand(uint8_t level, size_t position)
{
    sendTapeCommand((level != 0) ? BLOCK_HIGH : BLOCK_LOW, 0, 0, 0, 0, position);
}

void TzxPlayerZXTeensy::sendPulseSeqCommand(uint8_t numPulses, uint16_t firstLength)
{
    sendTapeCommand(BLOCK_PULSES, 0, 0, numPulses, 0, tapePosition - 2, firstLength, 2);
}

void TzxPlayerZXTeensy::sendPauseCommand(uint16_t durationMs, size_t position)
{
    // Pulse width is 1ms
    uint32_t numBytes = durationMs / 8;
    uint8_t numFinalBits = durationMs % 8;
    if (numFinalBits > 0)
    {
        ++numBytes;
    } else {
        numFinalBits = 8;
    }
    sendTapeCommand(BLOCK_PAUSE, 0x0DAC, 0x0DAC, numBytes, numFinalBits, position);
}

void TzxPlayerZXTeensy::sendPilotCommand(uint32_t numPulses, uint16_t pulseLength)
{
    uint32_t numBytes = numPulses / 8;
    uint8_t numFinalBits = numPulses % 8;
    if (numFinalBits > 0)
    {
        ++numBytes;
    } else {
        numFinalBits = 8;
    }
    sendTapeCommand(BLOCK_PILOT, pulseLength, pulseLength, numBytes, numFinalBits,
        tapeBlockPosition);
}

void TzxPlayerZXTeensy::sendSyncCommand(uint16_t firstLength, uint16_t secondLength)
{
    sendTapeCommand(BLOCK_SYNC, firstLength, secondLength, 1, 2, tapeBlockPosition);
}

void TzxPlayerZXTeensy::sendDataCommand(uint16_t zeroLength, uint16_t oneLength,
    uint32_t numBytes, uint8_t numFinalBits, uint8_t firstByte)
{
    sendTapeCommand(BLOCK_DATA, zeroLength, oneLength, numBytes, numFinalBits,
        tapePosition - 1, firstByte, 1);
}

void TzxPlayerZXTeensy::sendSamplesCommand(uint16_t pulseLength,
    uint32_t numBytes, uint8_t numFinalBits, uint8_t firstByte)
{
    sendTapeCommand(BLOCK_SAMPLES, pulseLength, pulseLength, numBytes, numFinalBits,
        tapePosition - 1, firstByte, 1);
}

void TzxPlayerZXTeensy::insertStandardSpeedBlock(uint32_t numBytes, uint8_t flag)
{
    sendPilotCommand(((flag & 0x80) ? 3223 : 8063), 2168);
    sendSyncCommand(667, 735);
    sendDataCommand(855, 1710, numBytes, 8, flag);
}

void TzxPlayerZXTeensy::insertPauseBlock(uint16_t durationMs, size_t position)
{
    if (durationMs > 0)
    {
        sendTapeCommand(BLOCK_SYNC, 0x0DAC, 0x0DAC, 1, 1, position);
        if (durationMs > 1)
        {
            sendLevelCommand(0, position);
            sendPauseCommand(durationMs - 1, position);
        }
    }
}

bool TzxPlayerZXTeensy::runTape()
{
    uint32_t elapsed = (ARM_DWT_CYCCNT - edgeCycleCount);
    while (elapsed >= pulseDuration)
    {
        edgeCycleCount += pulseDuration;
        if (currentBlock <= BLOCK_STOP)
        {
            currentLevel = !currentLevel;
            if (currentBlock == BLOCK_PULSES)
            {
                playbackPosition += 2;
            }
        }
        if (doublePulse)
        {
            doublePulse = false;
        } else if (pulseShiftCount < 7)
        {
            pulseData <<= 1;
            ++pulseShiftCount;
            doublePulse = (currentBlock == BLOCK_DATA);
        } else {
            if ((currentBlock == BLOCK_DATA) || (currentBlock == BLOCK_SAMPLES))
            {
                ++playbackPosition;
            }
            if (numBytes > 0)
            {
                if (!runTapeNextByte())
                {
                    return false;
                }
            } else if (!runTapeNextBlock())
            {
                return false;
            }
        }
        elapsed -= pulseDuration;
        if (currentBlock != BLOCK_SAMPLES)
        {
            uint32_t newDuration = (((pulseData & 0x80) != 0) ?
                oneDuration : zeroDuration) * TAPE_DELAY_CNT;
            pulseDuration = newDuration;
        } else {
            currentLevel = ((pulseData & 0x80) != 0);
            pulseDuration = (zeroDuration * TAPE_DELAY_CNT);
        }
    }
    return true;
}

bool TzxPlayerZXTeensy::startTape()
{
    // Set current level to "low" when starting to play a TZX file
    currentLevel = false;

    // Start the tape
    if (runTapeNextBlock())
    {
        uint32_t newDuration = (((pulseData & 0x80) != 0) ?
            oneDuration : zeroDuration) * TAPE_DELAY_CNT;
        pulseDuration = newDuration;
    } else {
        return false;
    }
    return true;
}

void TzxPlayerZXTeensy::bufferTape()
{
    bool loaded = false;
    if ((generalizedBlock.endPosition != 0) && (dataBlockSize == 0))
    {
        bufferGeneralizedDataBlock();
        loaded = true;
    }
    if ((dataBlockSize > 0) &&
        (dataBuffer.getFree() > (TAPE_BUFFER_SIZE + COMMAND_BUFFER_RESERVE)))
    {
        manageTape(false);
        uint16_t count = truncateTapeLength(
            (dataBlockSize > TAPE_BUFFER_SIZE) ?
                TAPE_BUFFER_SIZE : dataBlockSize);
        if (count > 0)
        {
            insertTapeData(count);
            dataBlockSize -= count;
        } else {
            dataBlockSize = 0;
        }
        if (dataBlockSize == 0)
        {
            insertPauseBlock(pauseAfterBlock, tapePosition);
            pauseAfterBlock = 0;
            generalizedBlock.endPosition = 0;
        }
    }
    if ((generalizedBlock.endPosition == 0) && (dataBlockSize == 0) &&
        (dataBuffer.getFree() > (TAPE_BUFFER_SIZE + COMMAND_BUFFER_RESERVE)))
    {
        if (!tapeBufferStarted)
        {
            insertPauseBlock(1000, tapePosition);
            tapeBufferStarted = true;
        }

        if (loadFromTape())
        {
            loaded = true;
        } else {
            tapeBufferEnded = true;
            isBuffering = false;
            if (!isPlaying && (currentBlock == BLOCK_IDLE) && !dataBuffer.canRead())
            {
                playbackPosition = tapeLength;
            }
        }
    }

    // Start the tape once a loader has queued something to play
    if (loaded && tapeBufferAutoPlay && dataBuffer.canRead())
    {
        tapeBufferAutoPlay = false;
        if (!isPlaying && startTape())
        {
            edgeCycleCount = ARM_DWT_CYCCNT;
            isPlaying = true;
        }
    }
}

bool TzxPlayerZXTeensy::loadStandardSpeedBlock()
{
    dataBlockSize = readTapeWord();
    size_t count = truncateTapeLength(
        (dataBlockSize > TAPE_BUFFER_SIZE) ?
            TAPE_BUFFER_SIZE : dataBlockSize);
    if (count > 0)
    {
        insertStandardSpeedBlock(dataBlockSize, readTapeByte());
        insertTapeData(count - 1);
        dataBlockSize -= count;
        if (dataBlockSize == 0)
        {
            insertPauseBlock(pauseAfterBlock, tapePosition);
            pauseAfterBlock = 0;
        }
        return true;
    }
    return false;
}

bool TzxPlayerZXTeensy::loadTurboSpeedBlock()
{
    uint16_t pilotLength = readTapeWord();
    uint16_t firstLength = readTapeWord();
    uint16_t secondLength = readTapeWord();
    uint16_t zeroLength = readTapeWord();
    uint16_t oneLength = readTapeWord();
    uint16_t pilotNumPulses = readTapeWord();
    uint8_t numFinalBits = readTapeByte();
    pauseAfterBlock = readTapeWord();
    dataBlockSize = readTapeWord();
    dataBlockSize |= (readTapeByte() << 16);
    size_t count = truncateTapeLength(
        (dataBlockSize > TAPE_BUFFER_SIZE) ?
            TAPE_BUFFER_SIZE : dataBlockSize);
    if (count > 0)
    {
        sendPilotCommand(pilotNumPulses, pilotLength);
        sendSyncCommand(firstLength, secondLength);
        sendDataCommand(zeroLength, oneLength, dataBlockSize, numFinalBits, readTapeByte());
        insertTapeData(count - 1);
        dataBlockSize -= count;
        if (dataBlockSize == 0)
        {
            insertPauseBlock(pauseAfterBlock, tapePosition);
            pauseAfterBlock = 0;
        }
        return true;
    }
    return false;
}

bool TzxPlayerZXTeensy::loadPureDataBlock()
{
    uint16_t zeroLength = readTapeWord();
    uint16_t oneLength = readTapeWord();
    uint8_t numFinalBits = readTapeByte();
    pauseAfterBlock = readTapeWord();
    dataBlockSize = readTapeWord();
    dataBlockSize |= (readTapeByte() << 16);
    size_t count = truncateTapeLength(
        (dataBlockSize > TAPE_BUFFER_SIZE) ?
            TAPE_BUFFER_SIZE : dataBlockSize);
    if (count > 0)
    {
        sendDataCommand(zeroLength, oneLength, dataBlockSize, numFinalBits, readTapeByte());
        insertTapeData(count - 1);
        dataBlockSize -= count;
        if (dataBlockSize == 0)
        {
            insertPauseBlock(pauseAfterBlock, tapePosition);
            pauseAfterBlock = 0;
        }
        return true;
    }
    return false;
}

bool TzxPlayerZXTeensy::loadPulseSequenceBlock()
{
    uint8_t length = readTapeByte();
    dataBlockSize = (length * 2);
    size_t count = truncateTapeLength(
        (dataBlockSize > TAPE_BUFFER_SIZE) ?
            TAPE_BUFFER_SIZE : dataBlockSize);
    if (count > 1)
    {
        sendPulseSeqCommand(length, readTapeWord());
        insertTapeData(count - 2);
        dataBlockSize -= count;
        return true;
    }
    return false;
}

bool TzxPlayerZXTeensy::loadDirectRecordingBlock()
{
    uint16_t pulseLength = readTapeWord();
    pauseAfterBlock = readTapeWord();
    uint8_t numFinalBits = readTapeByte();
    dataBlockSize = readTapeWord();
    dataBlockSize |= (readTapeByte() << 16);
    size_t count = truncateTapeLength(
        (dataBlockSize > TAPE_BUFFER_SIZE) ?
            TAPE_BUFFER_SIZE : dataBlockSize);
    if (count > 0)
    {
        sendSamplesCommand(pulseLength, dataBlockSize, numFinalBits, readTapeByte());
        insertTapeData(count - 1);
        dataBlockSize -= count;
        if (dataBlockSize == 0)
        {
            insertPauseBlock(pauseAfterBlock, tapePosition);
            pauseAfterBlock = 0;
        }
        return true;
    }
    return false;
}

FLASHMEM bool TzxPlayerZXTeensy::readGeneralizedDataBlock(generalized_block_t& block, bool cachePilot)
{
    // Record where to resume scanning if this block is incompatible
    const uint32_t length = readTapeDword();
    block.endPosition = tapePosition + truncateTapeLength(length);
    if ((length >= 14) && (block.endPosition - tapePosition == length) &&
        (tapePosition + 14 <= tapeFillPosition))
    {
        // Read the pause and the layout of the pilot and data sections
        block.pauseMs = readTapeWord();
        uint32_t pilotRecords = readTapeDword();
        uint8_t maxPilotPulses = readTapeByte();
        uint8_t pilotAlphabet = readTapeByte();
        block.dataBits = readTapeDword();
        uint8_t maxDataPulses = readTapeByte();
        uint8_t dataAlphabet = readTapeByte();

        // Size the pilot table when the block contains pilot records
        // NOTE: A zero pilot alphabet size represents 256 symbols
        block.pilotSymbols = pilotRecords ? (pilotAlphabet ? pilotAlphabet : 256) : 0;
        block.pilotSymbolSize = 1 + 2 * maxPilotPulses;
        size_t pilotTableSize = block.pilotSymbols * block.pilotSymbolSize;

        // Each of the two data symbols has a flag and two pulse lengths
        size_t dataTableSize = block.dataBits ? 10 : 0;
        size_t dataSize = (block.dataBits / 8) + ((block.dataBits % 8) != 0);

        // This is not a full implementation - only accept binary data and alternating pilot/sync
        // pulses that can map to existing blocks
        if (((pilotRecords == 0) || (maxPilotPulses > 0)) &&
            ((block.dataBits == 0) || ((maxDataPulses == 2) && (dataAlphabet == 2))) &&
            (uint64_t(pilotRecords) * 3 + pilotTableSize + dataTableSize + dataSize ==
                block.endPosition - tapePosition))
        {
            // Locate the pilot definitions, the end of the pilot records and the packed data
            block.pilotTablePosition = tapePosition;
            block.dataPosition = block.endPosition - dataSize;
            block.pilotEndPosition = block.dataPosition - dataTableSize;

            // Check that each pilot symbol starts with an edge and supplies a pulse to play
            for (uint16_t i = 0; i < block.pilotSymbols; ++i)
            {
                manageTape(false);
                if ((tapePosition + block.pilotSymbolSize) <= tapeFillPosition)
                {
                    const volatile uint8_t* symbol = getTapeBufferPtr();
                    if ((symbol[0] == 0) && ((symbol[1] | symbol[2]) != 0))
                    {
                        if (isStreamed && cachePilot)
                        {
                            // When streaming from the file, copy the symbol table OUTSIDE
                            // the rolling file buffer
                            memcpy((void*)(tapeBuffer + FILE_BUFFER_SIZE + (i * block.pilotSymbolSize)),
                                (const void*)symbol, block.pilotSymbolSize);
                        }
                        ignoreTapeData(block.pilotSymbolSize);
                        continue;
                    }
                }
                return false;
            }

            // Skip over the pilot records to read the bit timings
            tapePosition = block.pilotEndPosition;
            if (dataTableSize > 0)
            {
                manageTape(false);
                if (block.dataPosition <= tapeFillPosition)
                {
                    uint8_t zeroFlags = readTapeByte();
                    block.zeroLength = readTapeWord();
                    uint16_t zeroSecondLength = readTapeWord();
                    uint8_t oneFlags = readTapeByte();
                    block.oneLength = readTapeWord();
                    uint16_t oneSecondLength = readTapeWord();

                    // Check for two equal pulses per bit and the normal starting edge
                    return ((zeroFlags | oneFlags) == 0) && (block.zeroLength > 0) &&
                        (block.oneLength > 0) && (block.zeroLength == zeroSecondLength) &&
                        (block.oneLength == oneSecondLength);
                }
            } else {
                return true;
            }
        }
    }
    return false;
}

FLASHMEM void TzxPlayerZXTeensy::bufferGeneralizedDataBlock()
{
    // Use the pilot table in the loaded image or the streamed tape's cached copy
    const volatile uint8_t* pilotTable = tapeBuffer +
        (isStreamed ? FILE_BUFFER_SIZE : generalizedBlock.pilotTablePosition);

    // Queue a bounded batch of pilot and sync commands before the packed data.
    for (size_t i = 0; (i < TAPE_BUFFER_SIZE / COMMAND_SIZE) &&
        (dataBuffer.getFree() >= (COMMAND_BUFFER_RESERVE + COMMAND_SIZE)) &&
        ((generalizedPilotRepeats > 0) || (tapePosition < generalizedBlock.pilotEndPosition)); ++i)
    {
        // Read the next pilot record once the current symbol's repetitions are queued
        if (generalizedPilotRepeats == 0)
        {
            manageTape(false);
            if ((tapePosition + 3 <= tapeFillPosition) &&
                (*getTapeBufferPtr() < generalizedBlock.pilotSymbols))
            {
                generalizedPilotSymbol = readTapeByte();
                generalizedPilotRepeats = readTapeWord();
                const volatile uint8_t* symbol = pilotTable +
                    (generalizedPilotSymbol * generalizedBlock.pilotSymbolSize);

                // Count the pulses to emit for each repetition
                // NOTE: The first zero-length entry ends the symbol
                generalizedPilotPulse = 0;
                generalizedPilotPulses = 0;
                for (uint16_t p = 1; p < generalizedBlock.pilotSymbolSize; p += 2)
                {
                    if ((symbol[p] | symbol[p + 1]) == 0)
                    {
                        break;
                    }
                    ++generalizedPilotPulses;
                }
            } else {
                // Skip the rest of the block if the pilot record cannot be used
                tapePosition = generalizedBlock.endPosition;
                generalizedBlock.endPosition = 0;
                return;
            }
        }

        // Use pilot commands for repeated single pulses or equal pairs
        // Use sync commands to queue the remaining pulse patterns
        if (generalizedPilotRepeats > 0)
        {
            const volatile uint8_t* pulse = pilotTable +
                (generalizedPilotSymbol * generalizedBlock.pilotSymbolSize) +
                (1 + (2 * generalizedPilotPulse));
            uint16_t firstLength = pulse[0] | (uint16_t(pulse[1]) << 8);
            if (generalizedPilotPulses == 1)
            {
                sendPilotCommand(generalizedPilotRepeats, firstLength);
                generalizedPilotRepeats = 0;
            } else if (generalizedPilotPulse + 1 < generalizedPilotPulses)
            {
                uint16_t secondLength = pulse[2] | (uint16_t(pulse[3]) << 8);
                if ((generalizedPilotPulses == 2) && (firstLength == secondLength))
                {
                    sendPilotCommand(2 * uint32_t(generalizedPilotRepeats), firstLength);
                    generalizedPilotRepeats = 0;
                } else {
                    sendSyncCommand(firstLength, secondLength);
                    generalizedPilotPulse += 2;
                }
            } else {
                sendTapeCommand(BLOCK_SYNC, firstLength, firstLength, 1, 1, tapeBlockPosition);
                ++generalizedPilotPulse;
            }

            // Return to the first pulse for the next repetition of this symbol
            if ((generalizedPilotRepeats > 0) && (generalizedPilotPulse == generalizedPilotPulses))
            {
                generalizedPilotPulse = 0;
                --generalizedPilotRepeats;
            }
        }
    }

    // Start the packed data once the pilot stream is fully queued
    if ((generalizedPilotRepeats == 0) && (tapePosition == generalizedBlock.pilotEndPosition) &&
        (dataBuffer.getFree() > TAPE_BUFFER_SIZE + COMMAND_BUFFER_RESERVE))
    {
        tapePosition = generalizedBlock.dataPosition;
        if (generalizedBlock.dataBits > 0)
        {
            manageTape(false);
            if (tapePosition < tapeFillPosition)
            {
                // Queue the first byte with the command and let the tape refill copy the rest
                uint32_t count = generalizedBlock.endPosition - tapePosition;
                uint8_t finalBits = 1 + ((generalizedBlock.dataBits - 1) % 8);
                sendDataCommand(generalizedBlock.zeroLength, generalizedBlock.oneLength,
                    count, finalBits, readTapeByte());
                dataBlockSize = count - 1;
            } else {
                tapePosition = generalizedBlock.endPosition;
                generalizedBlock.endPosition = 0;
                return;
            }
        }

        // Queue the pause here or defer it until the refill path queues the remaining data
        if (dataBlockSize > 0)
        {
            pauseAfterBlock = generalizedBlock.pauseMs;
        } else {
            insertPauseBlock(generalizedBlock.pauseMs, tapePosition);
            generalizedBlock.endPosition = 0;
        }
    }
}

FLASHMEM bool TzxPlayerZXTeensy::loadGeneralizedDataBlock()
{
    if (readGeneralizedDataBlock(generalizedBlock, true))
    {
        tapePosition = generalizedBlock.pilotTablePosition +
            (generalizedBlock.pilotSymbols * generalizedBlock.pilotSymbolSize);
        generalizedPilotRepeats = 0;
        bufferGeneralizedDataBlock();
    } else {
        tapePosition = generalizedBlock.endPosition;
        generalizedBlock.endPosition = 0;
    }
    return true;
}

bool TzxPlayerZXTeensy::loadFromTape()
{
    tapeBlockPosition = tapePosition;
    if (isTzxTapeFile)
    {
        if (tapePosition < tapeLength)
        {
            manageTape(false);
            uint8_t blockId = readTapeByte();
            switch (blockId)
            {
                case 0x10 :
                    // Load Standard Speed Block
                    if (hasTapeLength(4))
                    {
                        pauseAfterBlock = readTapeWord();
                        return loadStandardSpeedBlock();
                    }
                    break;
                case 0x11 :
                    // Load Turbo Speed Block
                    if (hasTapeLength(0x12))
                    {
                        return loadTurboSpeedBlock();
                    }
                    break;
                case 0x12 :
                    // Load Pure Tone Block
                    if (hasTapeLength(4))
                    {
                        uint16_t pulseLength = readTapeWord();
                        sendPilotCommand(readTapeWord(), pulseLength);
                        return true;
                    }
                    break;
                case 0x13 :
                    // Load Pulse Sequence
                    if (hasTapeLength(1))
                    {
                        return loadPulseSequenceBlock();
                    }
                    break;
                case 0x14 :
                    // Load Pure Data Block
                    if (hasTapeLength(0x0A))
                    {
                        return loadPureDataBlock();
                    }
                    break;
                case 0x15 :
                    // Load Direct Recording Block
                    if (hasTapeLength(8))
                    {
                        return loadDirectRecordingBlock();
                    }
                    break;
                case 0x18 :
                    // CSW Recording
                    if (hasTapeLength(4))
                    {
                        uint32_t length = readTapeWord();
                        length = truncateTapeLength(length | (readTapeWord() << 16));
                        ignoreTapeData(length);
                        return loadFromTape();
                    }
                    break;
                case 0x19 :
                    // Load compatible Generalized Data Block
                    if (((tapeLength - tapePosition) >= 4) &&
                        (tapeFillPosition >= (tapePosition + 4)))
                    {
                        return loadGeneralizedDataBlock();
                    }
                    break;
                case 0x20 :
                    // Load Insert Pause Block
                    if (hasTapeLength(2))
                    {
                        uint16_t durationMs = readTapeWord();
                        if (durationMs > 0)
                        {
                            insertPauseBlock(durationMs, tapeBlockPosition);
                        } else {
                            sendStopCommand();
                        }
                        return true;
                    }
                    break;
                case 0x21 :
                    // Group Start
                    if (hasTapeLength(1))
                    {
                        uint8_t length = truncateTapeLength(readTapeByte());
                        ignoreTapeData(length);
                        return loadFromTape();
                    }
                    break;
                case 0x22 :
                    // Group End
                    return loadFromTape();
                case 0x23 :
                    // Jump To Block
                    if (hasTapeLength(2))
                    {
                        // Jump relative to the next block
                        int16_t target = (int16_t)readTapeWord();
                        jumpRelative(target - 1);
                        return loadFromTape();
                    }
                    break;
                case 0x24 :
                    // Loop Start
                    if (hasTapeLength(2) && (tapeStackCount < TAPE_STACK_SIZE))
                    {
                        uint16_t count = readTapeWord();
                        if (count > 0)
                        {
                            --count;
                        }
                        tapeStack[tapeStackCount].argument = count;
                        tapeStack[tapeStackCount].position = tapePosition;
                        ++tapeStackCount;
                        return loadFromTape();
                    }
                    break;
                case 0x25 :
                    // Loop End
                    if (tapeStackCount > 0)
                    {
                        if (tapeStack[(tapeStackCount - 1)].argument > 0)
                        {
                            tapePosition = tapeStack[(tapeStackCount - 1)].position;
                            --tapeStack[(tapeStackCount - 1)].argument;
                        } else {
                            --tapeStackCount;
                        }
                    }
                    return loadFromTape();
                case 0x26 :
                    // Call Sequence
                    if (hasTapeLength(2) && (tapeStackCount < TAPE_STACK_SIZE))
                    {
                        uint32_t length = readTapeWord();
                        if (hasTapeLength(2 * length))
                        {
                            if (length > 0)
                            {
                                tapeStack[tapeStackCount].argument = 1;
                                tapeStack[tapeStackCount].position = tapePosition - 3;
                                ++tapeStackCount;
                                int16_t target = (int16_t)readTapeWord();
                                ignoreTapeData(2 * (length - 1));

                                // Jump relative to the block AFTER the
                                // Call Sequence
                                jumpRelative(target - 1);
                            }
                            return loadFromTape();
                        }
                    }
                    break;
                case 0x27 :
                    // Return From Sequence
                    if (tapeStackCount > 0)
                    {
                        tapePosition = tapeStack[(tapeStackCount - 1)].position;
                        if (readTapeByte() == 0x26)
                        {
                            uint32_t length = readTapeWord();
                            if (hasTapeLength(2 * length))
                            {
                                size_t retPosition = tapePosition + (2 * length);
                                uint16_t call = tapeStack[(tapeStackCount - 1)].argument;
                                if (call < length)
                                {
                                    ignoreTapeData(2 * call);
                                    int16_t target = (int16_t)readTapeWord();
                                    ++tapeStack[(tapeStackCount - 1)].argument;

                                    // Jump relative to the block AFTER the
                                    // Call Sequence
                                    tapePosition = retPosition;
                                    jumpRelative(target - 1);
                                } else {
                                    tapePosition = retPosition;
                                    --tapeStackCount;
                                }
                                return loadFromTape();
                            }
                        }
                    }
                    break;
                case 0x28 :
                    // Select
                    if (hasTapeLength(2))
                    {
                        uint16_t length = readTapeWord();
                        ignoreTapeData(length);
                        return loadFromTape();
                    }
                    break;
                case 0x2A :
                    // Load Stop Tape if 48K Block
                    if (hasTapeLength(4))
                    {
                        ignoreTapeData(4);
                        if (stopOn48k)
                        {
                            sendStopCommand();
                            return true;
                        } else {
                            return loadFromTape();
                        }
                    }
                    break;
                case 0x2B :
                    // Set Signal Level
                    if (hasTapeLength(4))
                    {
                        uint32_t length = readTapeWord();
                        length = truncateTapeLength(length | (readTapeWord() << 16));
                        if (length >= 1)
                        {
                            sendLevelCommand(readTapeByte(), tapeBlockPosition);
                            ignoreTapeData(length - 1);
                        }
                        return loadFromTape();
                    }
                    break;
                case 0x30 :
                    // Load Text Description
                    if (hasTapeLength(1))
                    {
                        uint8_t length = truncateTapeLength(readTapeByte());
                        ignoreTapeData(length);
                        return loadFromTape();
                    }
                    break;
                case 0x31 :
                    // Load Message
                    if (hasTapeLength(2))
                    {
                        ignoreTapeData(1);
                        uint8_t length = truncateTapeLength(readTapeByte());
                        ignoreTapeData(length);
                        return loadFromTape();
                    }
                    break;
                case 0x32 :
                    // Archive Info
                    if (hasTapeLength(2))
                    {
                        uint16_t length = truncateTapeLength(readTapeWord());
                        ignoreTapeData(length);
                        return loadFromTape();
                    }
                    break;
                case 0x33 :
                    // Hardware Type
                    if (hasTapeLength(1))
                    {
                        uint16_t length = readTapeByte();
                        length = truncateTapeLength(3 * length);
                        ignoreTapeData(length);
                        return loadFromTape();
                    }
                    break;
                case 0x35 :
                    // Custom Info
                    if (hasTapeLength(20))
                    {
                        ignoreTapeData(16);
                        uint32_t length = readTapeWord();
                        length = truncateTapeLength(length | (readTapeWord() << 16));
                        ignoreTapeData(length);
                        return loadFromTape();
                    }
                    break;
                case 0x5A :
                    // Glue Block
                    if (hasTapeLength(9))
                    {
                        ignoreTapeData(9);
                        return loadFromTape();
                    }
                    break;
                default :
                    menuPrintDebug(false, F_CSTR("tzxPlayer %d unknown ID %d"),
                        (tapePosition - 1), blockId);
                    tapePosition = tapeLength;
                    break;
            }
        }
    } else if (hasTapeLength(2))
    {
        pauseAfterBlock = 1000;
        manageTape(false);
        return loadStandardSpeedBlock();
    }
    tapePosition = tapeLength;
    return false;
}

FLASHMEM bool TzxPlayerZXTeensy::decodeBasicHeader(char* blockName)
{
    // Decode tape header
    char tmpName[MAX_PATH];
    uint8_t flag = readTapeByte();
    switch (flag)
    {
        case 0 :
            strcpy(blockName, "Program: ");
            break;
        case 1 :
            strcpy(blockName, "Num. array: ");
            break;
        case 2 :
            strcpy(blockName, "Chr. array: ");
            break;
        case 3 :
            strcpy(blockName, "Bytes: ");
            break;
        default :
            return false;
    }
    memcpy(tmpName, (void *)getTapeBufferPtr(), 10);
    tmpName[10] = 0;
    int i = 9;
    while (i >= 0)
    {
        if (tmpName[i] == ' ')
        {
            tmpName[i] = 0;
            --i;
        } else {
            break;
        }
    }
    while (i >= 0)
    {
        if ((tmpName[i] < ' ') || (tmpName[i] >= 128))
        {
            tmpName[i] = '?';
        }
        --i;
    }
    strcat(blockName, tmpName);
    ignoreTapeData(10);
    uint16_t length = readTapeWord();
    uint16_t param1 = readTapeWord();
    ignoreTapeData(2);
    switch (flag)
    {
        case 0 :
            if (param1 < 0x8000)
            {
                snprintf(tmpName, MAX_PATH, " LINE %0d", param1);
                strcat(blockName, tmpName);
            }
            break;
        case 1 :
        case 2 :
            strcpy(tmpName, ((flag == 2) ? " DATA ?$()" : " DATA ?()"));
            tmpName[6] = 0x60 + (param1 & 0x1F);
            strcat(blockName, tmpName);
            break;
        case 3 :
            if ((param1 == 0x4000) && (length == 6912))
            {
                strcat(blockName, " SCREEN$");
            } else {
                snprintf(tmpName, MAX_PATH, " CODE %d,%d", param1, length);
                strcat(blockName, tmpName);
            }
            break;
    }
    return true;
}

FLASHMEM __attribute__((noinline)) uint32_t TzxPlayerZXTeensy::doScanTape(bool seekBlock, bool seekRelative,
    uint32_t blockNum, char (*tapeMarkNames)[MENU_STR_LEN])
{
    uint8_t index = 0;
    uint32_t blockCount = 0;
    size_t currentTapePosition = tapePosition;
    if (!seekRelative)
    {
        tapePosition = (isTzxTapeFile ? 0x0A : 0x00);
    }
    if (tapeMarkNames != 0)
    {
        strcpy(tapeMarkNames[index], "Start of Tape");
        tapeMarkPosition[index] = tapePosition;
        ++index;
    }
    while ((tapePosition < tapeLength) && (index < 255))
    {
        uint8_t blockId;
        size_t blockPosition = tapePosition;
        manageTape(false);
        if (isTzxTapeFile)
        {
            blockId = readTapeByte();
        } else {
            blockId = 0x10;
        }
        switch (blockId)
        {
            case 0x10 :
                // Standard Speed Block
                if (hasTapeLength(4))
                {
                    if (isTzxTapeFile)
                    {
                        ignoreTapeData(2);
                    }
                    uint16_t length = truncateTapeLength(readTapeWord());
                    size_t nextPosition = tapePosition + length;

                    // Store block
                    if (tapeMarkNames != 0)
                    {
                        char blockName[MAX_PATH];
                        if ((length == 19) && ((readTapeByte() & 0x80) == 0x00) &&
                            decodeBasicHeader(blockName))
                        {
                            strncpy(tapeMarkNames[index], blockName, MENU_STR_LEN);
                            tapeMarkNames[index][(MENU_STR_LEN - 1)] = 0;
                        } else {
                            // Subtract 2 for flag and checksum bytes
                            snprintf(tapeMarkNames[index], MENU_STR_LEN,
                                "Standard Data %dB", ((length > 2) ? (length - 2) : 0));
                        }
                        tapeMarkPosition[index] = blockPosition;
                        ++index;
                    }
                    tapePosition = nextPosition;
                }
                break;
            case 0x11 :
                // Turbo Speed Block
                if (hasTapeLength(0x12))
                {
                    ignoreTapeData(0x0F);
                    uint32_t length = readTapeWord();
                    length |= (readTapeByte() << 16);
                    size_t nextPosition = tapePosition + truncateTapeLength(length);

                    // Store block
                    if (tapeMarkNames != 0)
                    {
                        char blockName[MAX_PATH];
                        if ((length == 19) && ((readTapeByte() & 0x80) == 0x00) &&
                            decodeBasicHeader(blockName))
                        {
                            strncpy(tapeMarkNames[index], blockName, MENU_STR_LEN);
                            tapeMarkNames[index][(MENU_STR_LEN - 1)] = 0;
                        } else {
                            snprintf(tapeMarkNames[index], MENU_STR_LEN,
                                "Turbo Data %dB", (int)length);
                        }
                        tapeMarkPosition[index] = blockPosition;
                        ++index;
                    }
                    tapePosition = nextPosition;
                }
                break;
            case 0x12 :
                // Pure Tone Block
                ignoreTapeData(4);
                break;
            case 0x13 :
                // Pulse Sequence
                if (hasTapeLength(1))
                {
                    uint32_t length = readTapeByte() * 2;
                    ignoreTapeData(length);
                }
                break;
            case 0x14 :
                // Pure Data Block
                if (hasTapeLength(0x0A))
                {
                    ignoreTapeData(7);
                    uint32_t length = readTapeWord();
                    length |= (readTapeByte() << 16);
                    ignoreTapeData(length);
                }
                break;
            case 0x15 :
                // Direct Recording Block
                if (hasTapeLength(8))
                {
                    uint32_t rate = readTapeWord();
                    ignoreTapeData(3);
                    uint32_t length = readTapeWord();
                    length |= (readTapeByte() << 16);
                    ignoreTapeData(length);
                    if (tapeMarkNames != 0)
                    {
                        size_t durationMs = (rate * length * 8) / 3500ULL;
                        if (snprintf(tapeMarkNames[index], MENU_STR_LEN,
                            "Direct Recording %dms", durationMs) >= MENU_STR_LEN)
                        {
                            tapeMarkNames[index][(MENU_STR_LEN - 1)] = 0;
                        }
                        tapeMarkPosition[index] = blockPosition;
                        ++index;
                    }
                }
                break;
            case 0x18 :
                // CSW Recording
                if (hasTapeLength(4))
                {
                    uint32_t length = readTapeWord();
                    length = truncateTapeLength(length | (readTapeWord() << 16));
                    ignoreTapeData(length);
                    if (tapeMarkNames != 0)
                    {
                        if (snprintf(tapeMarkNames[index], MENU_STR_LEN,
                            "UNSUPPORTED ID 0x%02x", blockId) >= MENU_STR_LEN)
                        {
                            tapeMarkNames[index][(MENU_STR_LEN - 1)] = 0;
                        }
                        tapeMarkPosition[index] = blockPosition;
                        ++index;
                    }
                }
                break;
            case 0x19 :
                // Generalized Data
                if (((tapeLength - tapePosition) >= 4) &&
                    (tapeFillPosition >= (tapePosition + 4)))
                {
                    if (tapeMarkNames != 0)
                    {
                        generalized_block_t block;
                        if (readGeneralizedDataBlock(block, false))
                        {
                            snprintf(tapeMarkNames[index], MENU_STR_LEN, "Generalized Data %uB",
                                (unsigned int)(block.endPosition - block.dataPosition));
                        } else {
                            snprintf(tapeMarkNames[index], MENU_STR_LEN, "UNSUPPORTED ID 0x%02x",
                                blockId);
                        }
                        tapeMarkNames[index][(MENU_STR_LEN - 1)] = 0;
                        tapeMarkPosition[index] = blockPosition;
                        ++index;
                        tapePosition = block.endPosition;
                    } else {
                        ignoreTapeData(truncateTapeLength(readTapeDword()));
                    }
                } else {
                    tapePosition = tapeLength;
                }
                break;
            case 0x20 :
                // Insert Pause Block
                if (hasTapeLength(2))
                {
                    uint16_t durationMs = readTapeWord();
                    if (tapeMarkNames != 0)
                    {
                        if (durationMs == 0)
                        {
                            strcpy(tapeMarkNames[index], "Stop Tape");
                        } else if (snprintf(tapeMarkNames[index], MENU_STR_LEN,
                            "Pause %dms", durationMs) >= MENU_STR_LEN)
                        {
                            tapeMarkNames[index][(MENU_STR_LEN - 1)] = 0;
                        }
                        tapeMarkPosition[index] = blockPosition;
                        ++index;
                    }
                }
                break;
            case 0x21 :
            case 0x30 :
                // Group Start, Text Description
                if (hasTapeLength(1))
                {
                    uint8_t length = truncateTapeLength(readTapeByte());
                    if (tapeMarkNames != 0)
                    {
                        uint8_t size = ((length >= MENU_STR_LEN) ?
                            (MENU_STR_LEN - 1) : length);
                        memcpy(tapeMarkNames[index], (void *)getTapeBufferPtr(), size);
                        tapeMarkNames[index][size] = 0;
                        tapeMarkPosition[index] = blockPosition;
                        ++index;
                    }
                    ignoreTapeData(length);
                }
                break;
            case 0x23 :
            case 0x24 :
                // Jump To Block, Loop Start
                ignoreTapeData(2);
                break;
            case 0x26:
                // Call Sequence
                if (hasTapeLength(2))
                {
                    uint32_t length = truncateTapeLength(readTapeWord() * 2);
                    ignoreTapeData(length);
                }
                break;
            case 0x22 :
            case 0x25 :
            case 0x27 :
                // Group End, Loop End, Return From Sequence
                break;
            case 0x28 :
                // Select
                if (hasTapeLength(2))
                {
                    uint16_t length = readTapeWord();
                    ignoreTapeData(length);
                    if (tapeMarkNames != 0)
                    {
                        if (snprintf(tapeMarkNames[index], MENU_STR_LEN,
                            "UNSUPPORTED ID 0x%02x", blockId) >= MENU_STR_LEN)
                        {
                            tapeMarkNames[index][(MENU_STR_LEN - 1)] = 0;
                        }
                        tapeMarkPosition[index] = blockPosition;
                        ++index;
                    }
                }
                break;
            case 0x2A :
                // Stop Tape if 48K Block
                ignoreTapeData(4);
                break;
            case 0x2B :
                // Set Signal Level
                if (hasTapeLength(4))
                {
                    uint32_t length = readTapeWord();
                    length = truncateTapeLength(length | (readTapeWord() << 16));
                    ignoreTapeData(length);
                }
                break;
            case 0x31 :
                // Message
                if (hasTapeLength(2))
                {
                    ignoreTapeData(1);
                    uint8_t length = truncateTapeLength(readTapeByte());
                    if (tapeMarkNames != 0)
                    {
                        uint8_t size = ((length >= MENU_STR_LEN) ?
                            (MENU_STR_LEN - 1) : length);
                        memcpy(tapeMarkNames[index], (void *)getTapeBufferPtr(), size);
                        tapeMarkNames[index][size] = 0;
                        tapeMarkPosition[index] = blockPosition;
                        ++index;
                    }
                    ignoreTapeData(length);
                }
                break;
            case 0x32 :
                // Archive Info
                if (hasTapeLength(2))
                {
                    uint16_t length = truncateTapeLength(readTapeWord());
                    ignoreTapeData(length);
                }
                break;
            case 0x33 :
                // Hardware Type
                if (hasTapeLength(1))
                {
                    uint16_t length = readTapeByte();
                    length = truncateTapeLength(3 * length);
                    ignoreTapeData(length);
                }
                break;
            case 0x35 :
                // Custom Info
                if (hasTapeLength(20))
                {
                    if (tapeMarkNames != 0)
                    {
                        memcpy(tapeMarkNames[index], (void *)getTapeBufferPtr(), 16);
                        tapeMarkNames[index][16] = 0;
                        tapeMarkPosition[index] = blockPosition;
                        ++index;
                    }
                    ignoreTapeData(16);
                    uint32_t length = readTapeWord();
                    length = truncateTapeLength(length | (readTapeWord() << 16));
                    ignoreTapeData(length);
                }
                break;
            case 0x5A :
                // Glue Block
                ignoreTapeData(9);
                break;
            default :
                menuPrintDebug(false, F_CSTR("tzxPlayer %d unknown ID %d"),
                    (tapePosition - 1), blockId);
                tapePosition = tapeLength;
                break;
        }

        // Determine if complete scan action
        if (seekBlock)
        {
            ++blockCount;
            if (blockCount >= blockNum)
            {
                return blockCount;
            }
        } else if ((tapeMarkNames == 0) && (tapePosition > currentTapePosition))
        {
            break;
        } else {
            ++blockCount;
        }
    }

    // Store markers, and restore tape position
    if (!seekBlock)
    {
        tapeMarkCount = index;
        tapePosition = currentTapePosition;
    }
    return blockCount;
}

void TzxPlayerZXTeensy::jumpRelative(int16_t target)
{
    if (target > 0)
    {
        doScanTape(true, true, target, 0);
    } else if (target < 0)
    {
        uint32_t block = doScanTape(false, false, 0, 0);
        doScanTape(true, false, block + target, 0);
    }
}

FLASHMEM void TzxPlayerZXTeensy::scanTape(char (*tapeMarkNames)[MENU_STR_LEN])
{
    doScanTape(false, false, 0, tapeMarkNames);
}

void TzxPlayerZXTeensy::manageTape(bool reload)
{
    if (isStreamed)
    {
        size_t position = 0;
        size_t fillPosition = 0;
        if (tapePosition < bufferPosition)
        {
            reload = true;
        } else {
            position = tapePosition - bufferPosition;
            if (position < FILE_BUFFER_SIZE)
            {
                fillPosition = tapeFillPosition - bufferFillPosition;
                reload |= ((fillPosition >= FILE_BUFFER_SIZE) ||
                    ((bufferFillPosition >= tapePosition) &&
                        (position < fillPosition)));
            } else {
                reload = true;
            }
        }

        if (reload)
        {
            tapeFile.seek(tapePosition, SeekSet);
            size_t size = tapeFile.readBytes((char*)tapeBuffer, FILE_BUFFER_SIZE);

            // Update the indices
            bufferPosition = tapePosition;
            tapeFillPosition = tapePosition + size;
            bufferFillPosition = tapeFillPosition;
        } else {
            if ((tapeFillPosition < tapeLength) &&
                ((position - fillPosition) >= TAPE_BUFFER_SIZE))
            {
                size_t size = tapeFile.readBytes((char*)&(tapeBuffer[fillPosition]),
                    (position - fillPosition));
                tapeFillPosition += size;
            }
            if ((position >= FILE_BUFFER_MARK) && (tapePosition < bufferFillPosition))
            {
                // Rotate the buffer
                size_t size = (FILE_BUFFER_SIZE - position);
                if (size > 0)
                {
                    uint8_t tail[DATA_BUFFER_SIZE];
                    memcpy((void*)tail, (void*)&(tapeBuffer[position]), size);
                    memmove((void*)&(tapeBuffer[size]), (void*)tapeBuffer, position);
                    memcpy((void*)tapeBuffer, (void*)tail, size);
                }

                // Update the indices
                bufferPosition = tapePosition;
                bufferFillPosition = tapeFillPosition;
            }
        }
    }
}

FLASHMEM __attribute__((noinline)) void TzxPlayerZXTeensy::seek(uint8_t index)
{
    if (index < tapeMarkCount)
    {
        isPlaying = false;
        isPaused = false;
        isBuffering = false;
        tapeBufferEnded = false;
        dataBlockSize = 0;
        pauseAfterBlock = 0;
        generalizedBlock.endPosition = 0;
        currentBlock = BLOCK_IDLE;
        dataBuffer.clear();
        tapePosition = tapeMarkPosition[index];
        playbackPosition = tapePosition;
        manageTape(false);
    }
}

FLASHMEM __attribute__((noinline)) bool TzxPlayerZXTeensy::begin(char* fileName, volatile uint8_t* buffer, size_t length,
    bool is48k)
{
    // Ensure the player is reset
    end();

    // Open the file
    if (fileName != 0)
    {
        tapeFile = SD.open(fileName, FILE_READ);
        if (tapeFile)
        {
            length = tapeFile.size();
        } else {
            length = 0;
        }
    }
    // Keep a blank TAP selected so the recorder can append its first SAVE.
    const char* extension = (fileName ? strrchr(fileName, '.') : 0);
    bool emptyTap = (tapeFile && extension && (stricmp(extension, ".tap") == 0));
    if ((length > 0) || emptyTap)
    {
        // Store and load the tape buffer
        tapePosition = 0;
        tapeBuffer = buffer;
        tapeLength = length;
        if (tapeFile)
        {
            if (length <= BUFFER_SIZE)
            {
                bufferPosition = 0;
                bufferFillPosition = 0;
                tapeFillPosition = length;
                isStreamed = false;
                tapeFile.readBytes((char*)tapeBuffer, length);
                tapeFile.close();
            } else {
                isStreamed = true;
                manageTape(true);
            }
        } else {
            bufferPosition = 0;
            bufferFillPosition = 0;
            tapeFillPosition = length;
            isStreamed = false;
        }

        // Determine if TZX or TAP file
        if ((length >= 7) && (memcmp((void*)tapeBuffer, "ZXTape!", 7) == 0))
        {
            tapePosition = 0x0A;
            isTzxTapeFile = true;
        } else {
            isTzxTapeFile = false;
        }
        playbackPosition = tapePosition;

        // Enable the player
        enabled = true;
        stopOn48k = is48k;
    }
    return enabled;
}

FLASHMEM __attribute__((noinline)) bool TzxPlayerZXTeensy::reopen(char* fileName)
{
    if (tapeFile || (tapeLength <= BUFFER_SIZE))
    {
        return true;
    }
    if (fileName != 0)
    {
        tapeFile = SD.open(fileName, FILE_READ);
        return tapeFile;
    }
    return false;
}

FLASHMEM __attribute__((noinline)) void TzxPlayerZXTeensy::close()
{
    tapeFile.close();
}

FLASHMEM __attribute__((noinline)) void TzxPlayerZXTeensy::end()
{
    isPlaying = false;
    isPaused = false;
    isBuffering = false;
    tapeBufferEnded = false;
    dataBlockSize = 0;
    pauseAfterBlock = 0;
    generalizedBlock.endPosition = 0;
    currentBlock = BLOCK_IDLE;
    dataBuffer.clear();
    enabled = false;
    tapeMarkCount = 0;
    tapeStackCount = 0;
    tapePosition = 0;
    tapeLength = 0;
    playbackPosition = 0;
    close();
}
