#ifdef HDMI_CDC_OUTPUT

static constexpr uint16_t CDC_OSD_ADDRESS = 0xFFF5;
static constexpr size_t CDC_OSD_TEXT_LIMIT = 32;
static constexpr uint32_t CDC_OSD_UPDATE_MS = 1000;
static constexpr uint32_t CDC_OSD_PACKET_WAIT_MS = 100;
static char hdmiCdcOsdText[CDC_OSD_TEXT_LIMIT + 1];
static size_t hdmiCdcOsdLength = 0;
static uint32_t hdmiCdcOsdLastPoll = 0;
static uint32_t hdmiCdcOsdLastUpdate = 0;
static uint32_t hdmiCdcOsdPendingSince = 0;
static uint32_t hdmiCdcOsdLastSdSelect = 0;
static bool hdmiCdcOsdActive = false;
static bool hdmiCdcOsdPending = false;
static bool hdmiCdcOsdShowing = false;
static bool hdmiCdcOsdSdActive = false;

static FASTRUN __attribute__((noinline, optimize("O3"))) void hdmiCdcUpdateOsd(uint32_t now)
{
    bool tape = false;
    bool fdd = false;
    bool mdr = false;
    bool sd = false;
    if (hdmiOsdEnabled)
    {
        tape = tzxEnabled && tzxPlayer.isTapePlaying();
        fdd = dskEnabled && dskController.isMotorOn();
        mdr = interface1Enabled && mdrCartridge.isMotorOn();
        if (divMmcState.enabled)
        {
            // Keep brief DivMMC selections visible at the OSD refresh rate.
            if (hdmiCdcOsdSdSelectPending || (divMmcDrive != DIVMMC_NONE))
            {
                hdmiCdcOsdLastSdSelect = now;
                sd = true;
            } else {
                sd = hdmiCdcOsdSdActive &&
                    now - hdmiCdcOsdLastSdSelect < CDC_OSD_UPDATE_MS;
            }
        }
    }
    hdmiCdcOsdSdSelectPending = false;
    hdmiCdcOsdSdActive = sd;
    const bool driveActive = fdd || mdr || sd;
    const bool active = tape || driveActive;
    if (active && (!hdmiCdcOsdActive || now - hdmiCdcOsdLastUpdate >= CDC_OSD_UPDATE_MS))
    {
        // Keep the latest media status while the audio/video packet is full.
        size_t length = 0;
        if (driveActive)
        {
            // Use the same icon codes as the Menu ROM.
            hdmiCdcOsdText[length++] = ' ';
            hdmiCdcOsdText[length++] = '[';
            if (fdd)
            {
                hdmiCdcOsdText[length++] = '\x17';
            }
            if (mdr)
            {
                hdmiCdcOsdText[length++] = '\x14';
            }
            if (sd)
            {
                hdmiCdcOsdText[length++] = '\x15';
            }
            hdmiCdcOsdText[length++] = ']';
        }
        if (tape)
        {
            if (driveActive)
            {
                hdmiCdcOsdText[length++] = ' ';
            }
            const unsigned int progress = tzxPlayer.getProgress();
            length += snprintf(hdmiCdcOsdText + length, sizeof(hdmiCdcOsdText) - length,
                "\x1E\x1F %u.%02u%% ", (progress / 100), (progress % 100));
        } else {
            hdmiCdcOsdText[length++] = ' ';
        }
        hdmiCdcOsdLength = length;
        if (!hdmiCdcOsdPending)
        {
            hdmiCdcOsdPendingSince = now;
        }
        hdmiCdcOsdPending = true;
        hdmiCdcOsdLastUpdate = now;
    } else if (!active && hdmiCdcOsdActive)
    {
        // Drop an unsent update, or clear the text the Pico is already showing.
        hdmiCdcOsdLength = 0;
        hdmiCdcOsdPendingSince = now;
        hdmiCdcOsdPending = hdmiCdcOsdShowing;
    }
    hdmiCdcOsdActive = active;
}

struct HdmiCdcBeeperSnapshot
{
    uint32_t cycle;
    uint32_t earHighCycles;
    uint32_t micHighCycles;
};

inline __attribute__((always_inline, optimize("O3"))) HdmiCdcBeeperSnapshot hdmiCdcReadBeeperSnapshot();

inline __attribute__((always_inline, optimize("O3"))) HdmiCdcBeeperSnapshot hdmiCdcReadBeeperSnapshot()
{
    // Synchronise with the ISR to get latest beeper values
    HdmiCdcBeeperSnapshot snapshot;
    uint32_t lastCycle;
    uint8_t levels;
    do
    {
        lastCycle = hdmiCdcBeeperLastCycle;
        snapshot.earHighCycles = hdmiCdcBeeperEarHighCycles;
        snapshot.micHighCycles = hdmiCdcBeeperMicHighCycles;
        levels = hdmiCdcUlaBeeper;
        snapshot.cycle = ARM_DWT_CYCCNT;
    } while (lastCycle != hdmiCdcBeeperLastCycle);

    // Calculate the beeper snapshot
    const uint32_t elapsed = snapshot.cycle - lastCycle;
    if (levels & 0x10)
    {
        snapshot.earHighCycles += elapsed;
    }
    if (levels & 0x08)
    {
        snapshot.micHighCycles += elapsed;
    }
    return snapshot;
}

__attribute__((noinline, optimize("O3"))) void hdmiCdcWritePacket()
{
    for (size_t i = 0; i < CDC_PACKET_SIZE; ++i)
    {
        hdmiCdc.write(hdmiCdcOutputPacket[i]);

        // Perform regular work
        // NOTE: Keep foreground services running between USB bytes
        // Yielded service must not re-enter filesystem or USB host tasks.
        if (hdmiCdcYieldActive)
        {
            hdmiCdcSampleAudio();
        } else {
            subLoop();
        }
    }
}

FLASHMEM __attribute__((noinline, optimize("O3"))) void hdmiCdcBegin()
{
    hdmiCdcConnected = false;
    hdmiCdc.writeTimeOut(0);
    hdmiCdc.begin(115200);
    hdmiCdcBuffer.clear();
    const HdmiCdcBeeperSnapshot snapshot = hdmiCdcReadBeeperSnapshot();
    hdmiCdcAudioCycleCount = snapshot.cycle;
    hdmiCdcAudioEarHighCycles = snapshot.earHighCycles;
    hdmiCdcAudioMicHighCycles = snapshot.micHighCycles;
    hdmiCdcAudioRemainder = 0;
    hdmiCdcAudioWaitCycles =
        (TEENSY_CLK_FREQ + CDC_AUDIO_SAMPLE_RATE - 1) / CDC_AUDIO_SAMPLE_RATE;
    hdmiCdcAudioRead = 0;
    hdmiCdcAudioWrite = 0;
    hdmiCdcAudioCount = 0;
    hdmiCdcSpecDrumRead = 0;
    hdmiCdcSpecDrumWrite = 0;
    hdmiCdcSpecDrumCount = 0;
    hdmiCdcSpecDrumStreaming = false;
    hdmiCdcLastAudioWasSpecDrum = false;
    hdmiCdcLastPacketWasAudio = false;
    hdmiCdcOsdActive = false;
    hdmiCdcOsdPending = false;
    hdmiCdcOsdShowing = false;
    hdmiCdcOsdSdSelectPending = false;
    hdmiCdcOsdSdActive = false;
    hdmiCdcOsdLastPoll = millis() - 1;
    hdmiCdcFrameSyncValid = false;
    hdmiCdcLastTimestamp = CDC_RASTER_TIMESTAMP_INVALID;
    hdmiCdcFrameHasDisplayWrites = false;
    hdmiCdcSettlingFrameCount = 0;
    hdmiCdcFrameAckCycleValid = false;
    hdmiCdcAppliedPeriodGeneration = hdmiCdcPeriodGeneration;

    // Reset the Pico HDMI over USB Serial
    hdmiCdcOutputPacket[0] = 0xFF;
    hdmiCdcOutputPacket[1] = 0xFF;
    hdmiCdcOutputPacket[2] = 0xFF;
    hdmiCdcOutputPacket[3] = 0x00;

    // Restore the current border after reset, before any queued writes
    hdmiCdcOutputPacket[4] = 0xFE;
    hdmiCdcOutputPacket[5] = 0xFF;
    hdmiCdcOutputPacket[6] = hdmiCdcUlaBorder;
    hdmiCdcOutputPacket[7] = 0x00;

    // Terminate packet
    hdmiCdcOutputPacket[8] = 0xFF;
    hdmiCdcOutputPacket[9] = 0xFF;
    hdmiCdcOutputPacket[10] = 0x00;
    hdmiCdcOutputPacket[11] = 0x00;

    // Capture may start now: writes queue behind this reset packet. Keep
    // session setup out of subLoop, and do not clear captured state afterward.
    hdmiCdcConnected = true;
    menuRedraw = true;
    hdmiCdc.write(hdmiCdcOutputPacket, CDC_PACKET_SIZE);
    uspeechStartHdmi();
    if (!uspeechEnabled)
    {
        // The reset packet already disables speech on the Pico.
        uspeechHdmiState = USPEECH_HDMI_IDLE;
    }
}

__attribute__((noinline, optimize("O3"))) void hdmiCdcSampleAudio()
{
    if (!hdmiCdcConnected ||
        ((ARM_DWT_CYCCNT - hdmiCdcAudioCycleCount) < hdmiCdcAudioWaitCycles))
    {
        return;
    }

    const HdmiCdcBeeperSnapshot snapshot = hdmiCdcReadBeeperSnapshot();
    const uint32_t elapsed = snapshot.cycle - hdmiCdcAudioCycleCount;
    const uint64_t phase = (uint64_t)elapsed * CDC_AUDIO_SAMPLE_RATE +
        hdmiCdcAudioRemainder;
    uint32_t sampleCount = phase / TEENSY_CLK_FREQ;
    hdmiCdcAudioRemainder = phase % TEENSY_CLK_FREQ;
    hdmiCdcAudioWaitCycles = (TEENSY_CLK_FREQ - hdmiCdcAudioRemainder +
        CDC_AUDIO_SAMPLE_RATE - 1) / CDC_AUDIO_SAMPLE_RATE;

    uint32_t micCycles;
    const uint32_t earCycles = snapshot.earHighCycles - hdmiCdcAudioEarHighCycles;
    if (hdmiTapeFeedback && tzxEnabled && tzxPlayer.isTapePlaying())
    {
        // Monitor the tape on the MIC channel when playing
        micCycles = tzxPlayer.getTapeByte() ? elapsed : 0;
    } else {
        micCycles = snapshot.micHighCycles - hdmiCdcAudioMicHighCycles;
    }
    hdmiCdcAudioCycleCount = snapshot.cycle;
    hdmiCdcAudioEarHighCycles = snapshot.earHighCycles;
    hdmiCdcAudioMicHighCycles = snapshot.micHighCycles;


    // Match the Pico's 55:14 EAR/MIC resistor weighting. All normalization is
    // foreground-only; the ISR just accumulates unsigned cycle counts.
    const uint64_t weightedCycles = ((uint64_t)earCycles * 55) + ((uint64_t)micCycles * 14);
    const uint64_t fullScale = (uint64_t)elapsed * 69;
    const uint8_t sample = (weightedCycles * 255 + fullScale / 2) / fullScale;

    // Sample the independent DAC on the same clock without adding GPIO ISR
    // work. Start only after the Pico has been told to enable this stream.
    const bool sampleSpecDrum = specDrumEnabled && hdmiCdcSpecDrumStreaming;
    const uint8_t drumSample = specDrumData;

    // A late snapshot preserves total pulse area but cannot reconstruct past
    // sample boundaries. Spread its average across the elapsed periods.
    if (sampleCount > CDC_AUDIO_BUFFER_SIZE)
    {
        sampleCount = CDC_AUDIO_BUFFER_SIZE;
    }
    if (hdmiCdcAudioCount + sampleCount > CDC_AUDIO_BUFFER_SIZE)
    {
        const uint32_t discard = hdmiCdcAudioCount + sampleCount - CDC_AUDIO_BUFFER_SIZE;
        hdmiCdcAudioRead = (hdmiCdcAudioRead + discard) & (CDC_AUDIO_BUFFER_SIZE - 1);
        hdmiCdcAudioCount -= discard;
    }
    if (sampleSpecDrum && hdmiCdcSpecDrumCount + sampleCount > CDC_AUDIO_BUFFER_SIZE)
    {
        const uint32_t discard = hdmiCdcSpecDrumCount + sampleCount - CDC_AUDIO_BUFFER_SIZE;
        hdmiCdcSpecDrumRead = (hdmiCdcSpecDrumRead + discard) & (CDC_AUDIO_BUFFER_SIZE - 1);
        hdmiCdcSpecDrumCount -= discard;
    }
    while (sampleCount-- != 0)
    {
        hdmiCdcAudioBuffer[hdmiCdcAudioWrite] = sample;
        hdmiCdcAudioWrite = (hdmiCdcAudioWrite + 1) & (CDC_AUDIO_BUFFER_SIZE - 1);
        ++hdmiCdcAudioCount;
        if (sampleSpecDrum)
        {
            hdmiCdcSpecDrumBuffer[hdmiCdcSpecDrumWrite] = drumSample;
            hdmiCdcSpecDrumWrite = (hdmiCdcSpecDrumWrite + 1) & (CDC_AUDIO_BUFFER_SIZE - 1);
            ++hdmiCdcSpecDrumCount;
        }
    }
}

inline __attribute__((optimize("O3"))) bool hdmiCdcSendData(uint16_t address, uint8_t data)
{
    if (hdmiCdcConnected && (hdmiCdcBuffer.getFree() >= 3))
    {
        uint8_t buffer[3];
        buffer[0] = address & 0xFF;
        buffer[1] = address >> 8;
        buffer[2] = data;
        hdmiCdcBuffer.writeFixedBlock(buffer);
        return true;
    }
    return false;
}

FASTRUN void hdmiCdcOnInterruptAcknowledge(const bool isAck, uint32_t cycle)
{
    if (isAck && hdmiCdcFrameSyncValid)
    {
        const uint32_t elapsed = cycle - hdmiCdcFrameStartCycle;
        const uint32_t phaseLowerBound =
            CDC_FRAME_APPROX_PERIOD_CYCLES -
            CDC_FRAME_APPROX_PHASE_TOLERANCE_CYCLES;
        const uint32_t phaseUpperBound =
            CDC_FRAME_APPROX_PERIOD_CYCLES +
            CDC_FRAME_APPROX_PHASE_TOLERANCE_CYCLES;
        if ((elapsed < CDC_FRAME_MIN_ACK_CYCLES) ||
            ((elapsed <= CDC_FRAME_APPROX_LONG_ACK_CYCLES) &&
            ((elapsed < phaseLowerBound) ||
            (elapsed > phaseUpperBound))))
        {
            return;
        }
    }

    const bool frameChanged =
        (hdmiCdcLastTimestamp != CDC_RASTER_TIMESTAMP_INVALID) ||
        hdmiCdcFrameHasDisplayWrites;
    const bool markerNeeded = !hdmiCdcFrameSyncValid || frameChanged ||
        (hdmiCdcSettlingFrameCount != 0);
    if (markerNeeded)
    {
        if (hdmiCdcBuffer.getFree() < 3)
        {
            return;
        }

        const uint8_t sequence = hdmiCdcFrameSequence + 1;
        uint8_t marker[3];
        marker[0] = CDC_FRAME_MARKER_ADDRESS & 0xFF;
        marker[1] = CDC_FRAME_MARKER_ADDRESS >> 8;
        marker[2] = sequence;
        hdmiCdcBuffer.writeFixedBlock(marker);
        hdmiCdcFrameSequence = sequence;
        hdmiCdcLastTimestamp = CDC_RASTER_TIMESTAMP_INVALID;
        hdmiCdcFrameHasDisplayWrites = false;
        if (frameChanged || !hdmiCdcFrameSyncValid)
        {
            // Complete both fields after display changes and initial sync.
            hdmiCdcSettlingFrameCount = CDC_FRAME_SETTLING_COUNT;
        } else if (hdmiCdcSettlingFrameCount != 0)
        {
            --hdmiCdcSettlingFrameCount;
        }
    }

    if (isAck)
    {
        if (hdmiCdcFrameAckCycleValid)
        {
            hdmiCdcPreviousFrameAckCycle = hdmiCdcFrameAckCycle;
            hdmiCdcFrameAckCycle = cycle;
            ++hdmiCdcPeriodGeneration;
        } else {
            hdmiCdcFrameAckCycle = cycle;
            hdmiCdcFrameAckCycleValid = true;
        }
    } else {
        hdmiCdcFrameAckCycleValid = false;
    }

    hdmiCdcFrameStartCycle = cycle;
    hdmiCdcFrameSyncValid = true;
}

inline void hdmiCdcOnReadTick(uint32_t cycle)
{
    if (hdmiCdcFrameSyncValid)
    {
        // Generate a frame marker if one looks to have been missed eg.
        // interrupts disabled
        const uint32_t elapsed = cycle - hdmiCdcFrameStartCycle;
        if (elapsed >= CDC_FRAME_APPROX_MISSED_ACK_CYCLES)
        {
            hdmiCdcOnInterruptAcknowledge(false,
                hdmiCdcFrameStartCycle + hdmiCdcFramePeriodCycles);
        }
    }
}

inline __attribute__((always_inline, optimize("O3"))) uint16_t hdmiCdcRasterTimestamp(
    const bool isBorderWrite, uint32_t cycle, uint16_t* address)
{
    if (hdmiCdcFrameSyncValid)
    {
        const uint32_t lineCycles = hdmiCdcFrameLineCycles;
        if (lineCycles != 0)
        {
            // A source line begins at the visible left border, 52 pixel times
            // before the ULA's display fetch. Keep all writes on this same grid
            // so a border wrapping into the next line cannot move RAM backwards.
            const uint32_t lineOffset =
                lineCycles * CDC_RASTER_LEFT_BORDER_TSTATES / CDC_ULA_TSTATES_PER_LINE;
            const uint32_t elapsed = cycle - hdmiCdcFrameStartCycle + lineOffset;
            uint32_t sourceLine = elapsed / lineCycles;
            if (isBorderWrite)
            {
                // Carry horizontal border timing in the write itself so normal
                // writes can continue sharing one timestamp per source line.
                const uint32_t remainder = elapsed - sourceLine * lineCycles;
                const uint8_t borderPhase = (remainder << CDC_RASTER_PHASE_BITS) / lineCycles;
                *address = (CDC_BORDER_PHASE_BASE | borderPhase);
            }
            // Keep display line zero at protocol line 64 for both PAL models.
            // The 128K ULA starts it one physical line earlier than the 48K.
            sourceLine += CDC_ULA_LINE_BIAS;
            if (sourceLine >= CDC_RASTER_SOURCE_LINES)
            {
                sourceLine = CDC_RASTER_SOURCE_LINES - 1;
            }
            return (uint16_t)((sourceLine << CDC_RASTER_PHASE_BITS) |
                CDC_ULA_TIMING_FLAG);
        }
    }
    return 0;
}

inline __attribute__((optimize("O3"))) bool hdmiCdcSendTimedData(uint16_t address,
    uint8_t data, uint32_t cycle)
{
    if (hdmiCdcConnected)
    {
        if (!hdmiCdcFrameSyncValid)
        {
            return hdmiCdcSendData(address, data);
        } else {
            const uint16_t timestamp = hdmiCdcRasterTimestamp(
                (address == 0xFFFE), cycle, &address);
            const bool timestampChanged =
                (timestamp != hdmiCdcLastTimestamp);
            const size_t required = timestampChanged ? 6 : 3;
            if (hdmiCdcBuffer.getFree() >= required)
            {
                // Write timestamp marker first
                uint8_t buffer[3];
                if (timestampChanged)
                {
                    buffer[0] = timestamp & 0xFF;
                    buffer[1] = 0xFC;
                    buffer[2] = timestamp >> 8;
                    hdmiCdcBuffer.writeFixedBlock(buffer);
                    hdmiCdcLastTimestamp = timestamp;
                }

                // Write data
                buffer[0] = address & 0xFF;
                buffer[1] = address >> 8;
                buffer[2] = data;
                hdmiCdcBuffer.writeFixedBlock(buffer);
                return true;
            }
        }
    }
    return false;
}

void hdmiCdcResolveFrameMarker()
{
    // Synchronise with the ISR to get latest frame values
    uint32_t generation;
    uint32_t previousCycle;
    uint32_t lastCycle;
    do
    {
        generation = hdmiCdcPeriodGeneration;
        previousCycle = hdmiCdcPreviousFrameAckCycle;
        lastCycle = hdmiCdcFrameAckCycle;
    } while (generation != hdmiCdcPeriodGeneration);

    // Calculate the frame periods
    if (generation != hdmiCdcAppliedPeriodGeneration)
    {
        const uint32_t measuredPeriod = lastCycle - previousCycle;
        uint32_t period = hdmiCdcFramePeriodCycles;
        const uint32_t measurementError =
            (measuredPeriod >= period) ?
            (measuredPeriod - period) : (period - measuredPeriod);
        if (measurementError <= (period / 8))
        {
            const int32_t error = (int32_t)(measuredPeriod - period);
            period = (uint32_t)((int32_t)period + (error / 8));

            // Publish the measured line period to the GPIO capture interrupt
            // with one aligned word store, keeping bus capture enabled.
            // NOTE: GPIO capture must never be masked while foreground timing is updated
            hdmiCdcFrameLineCycles = period / CDC_ULA_SOURCE_LINES;
            hdmiCdcFramePeriodCycles = period;
        }
        hdmiCdcAppliedPeriodGeneration = generation;
    }
}

// Count equal data at consecutive addresses without consuming the ring.
// The result includes the preceding copy already emitted into the packet.
// Keep the repeat scanner separate so its tight loop does not spill the
// packet encoder's live state on every captured byte.
FASTRUN __attribute__((noinline, hot, optimize("O3"))) size_t hdmiCdcCountRepeats(
    const volatile uint8_t* input, uint32_t value, int32_t addressStep, size_t remainingBytes)
{
    // NOTE: input/value identify the first queued match, already checked by
    // the caller; remainingBytes includes it and excludes the emitted copy.
    const size_t address = value & 0xFFFF;
    const volatile uint8_t* const bufferStart = hdmiCdcBuffer.getBufferPointer();
    const volatile uint8_t* const bufferEnd = bufferStart + CDC_BUFFER_SIZE;
    // Reject short repeats before calculating the limits of a longer scan.
    #pragma GCC unroll 2
    for (size_t copies = 1; copies < 3; ++copies)
    {
        if (remainingBytes < (copies + 1) * 3)
        {
            return copies + 1;
        }
        value += addressStep;
        if ((value & 0xFFFF) >= 0xFF00)
        {
            return copies + 1;
        }
        input += 3;
        if (input == bufferEnd)
        {
            input = bufferStart;
        }
        if (reinterpret_cast<const volatile HdmiCdcCommand*>(input)->value() != value)
        {
            return copies + 1;
        }
    }
    // Allow at most 126 queued copies, keeping the total count within 0x7F.
    size_t limit = remainingBytes / 3;
    if (limit > 126)
    {
        limit = 126;
    }
    // Bound the scan once instead of testing reserved addresses in the loop.
    // NOTE: Ascending runs stop before 0xFF00; descending runs stop after zero.
    const size_t addressLimit = (addressStep > 0) ? (0xFF00 - address) : (address + 1);
    if (limit > addressLimit)
    {
        limit = addressLimit;
    }
    // The first queued match and both short probes have now matched.
    size_t copies = 3;
    if (copies == limit)
    {
        return copies + 1;
    }
    input += 3;
    if (input == bufferEnd)
    {
        input = bufferStart;
    }
    // Count by pointer distance on exit, and inspect four records per loop.
    // Each contiguous span is bounded before any loads, including at wrap.
    for (;;)
    {
        const volatile uint8_t* const spanStart = input;
        size_t spanCount = (bufferEnd - input) / 3;
        if (spanCount > (limit - copies))
        {
            spanCount = limit - copies;
        }
        const volatile uint8_t* const groupedEnd = input + (spanCount & ~size_t(3)) * 3;
        while (input != groupedEnd)
        {
            value += addressStep;
            if (reinterpret_cast<const volatile HdmiCdcCommand*>(input)->value() != value)
            {
                return copies + (input - spanStart) / 3 + 1;
            }
            value += addressStep;
            if (reinterpret_cast<const volatile HdmiCdcCommand*>(input + 3)->value() != value)
            {
                return copies + (input - spanStart) / 3 + 2;
            }
            value += addressStep;
            if (reinterpret_cast<const volatile HdmiCdcCommand*>(input + 6)->value() != value)
            {
                return copies + (input - spanStart) / 3 + 3;
            }
            value += addressStep;
            if (reinterpret_cast<const volatile HdmiCdcCommand*>(input + 9)->value() != value)
            {
                return copies + (input - spanStart) / 3 + 4;
            }
            input += 12;
        }
        // Check any remaining one to three records in this contiguous span.
        const volatile uint8_t* const spanEnd = spanStart + spanCount * 3;
        while (input != spanEnd)
        {
            value += addressStep;
            if (reinterpret_cast<const volatile HdmiCdcCommand*>(input)->value() != value)
            {
                return copies + (input - spanStart) / 3 + 1;
            }
            input += 3;
        }
        // Continue at the ring start only if the bounded scan has more to read.
        copies += spanCount;
        if (copies == limit)
        {
            return copies + 1;
        }
        input = bufferStart;
    }
}

// Pack captured commands into one video packet, preserving their order.
// NOTE: captured is the first command, already removed by hdmiCdcOnTick;
// remainingBytes bounds the queued snapshot and excludes that command.
FASTRUN __attribute__((noinline, hot, optimize("O3"))) size_t hdmiCdcPackVideoPacket(
    uint32_t captured, size_t remainingBytes, size_t outputSize)
{
    // Captured commands are complete three-byte records, so each record
    // is contiguous even when the read cursor reaches the ring boundary.
    static_assert((CDC_BUFFER_SIZE % 3) == 0, "CDC commands must not straddle the ring end");
    const volatile uint8_t* const bufferStart = hdmiCdcBuffer.getBufferPointer();
    const volatile uint8_t* const bufferEnd = bufferStart + CDC_BUFFER_SIZE;
    const volatile uint8_t* input = hdmiCdcBuffer.getReadPointer();
    for (;;)
    {
        // Keep run arithmetic native-width; reserved addresses stop a run
        // before it could wrap through the 16-bit address boundary.
        uint32_t address = captured & 0xFFFF;
        uint8_t data = captured >> 16;
        // Detect frame marker, and update frame timings
        if (address == CDC_FRAME_MARKER_ADDRESS)
        {
            hdmiCdcResolveFrameMarker();
        }

        uint8_t extension = 0x00;

        bool isRun = false;
        int32_t addressStep = 1;
        uint32_t nextAddress = 0;
        uint8_t nextData = 0;
        size_t nextDataSize = 0;
        // Peek ahead to choose a run direction outside the reserved controls.
        // Reserve its header, first escaped value and two-byte run terminator.
        if ((address < 0xFF00) && (remainingBytes >= 3))
        {
            const volatile HdmiCdcCommand* command =
                reinterpret_cast<const volatile HdmiCdcCommand*>(input);
            nextAddress = command->address;
            nextData = command->data;
            nextDataSize = (nextData == CDC_ESCAPE) ? 2 : 1;
            if (nextAddress == (address - 1))
            {
                addressStep = -1;
            }
            isRun = (nextAddress < 0xFF00) &&
                (nextAddress == (address + addressStep)) &&
                ((outputSize + 4 + nextDataSize + 2) <= CDC_PACKET_SIZE);
            if (isRun)
            {
                extension |= CDC_EXTENSION_INCREMENTAL;
                if (addressStep < 0)
                {
                    // Stack-based screen fills arrive in descending
                    // address order. Preserve that order on the wire.
                    extension |= CDC_EXTENSION_DECREMENTING;
                }
            }
        }

        // Emit the address, first data byte and run flags as one four-byte header.
        const uint32_t message = captured | (uint32_t)extension << 24;
        __builtin_memcpy(hdmiCdcOutputPacket + outputSize, &message, sizeof(message));
        outputSize += sizeof(message);

        if (isRun)
        {
            do
            {
                // Collapse repeated values within this address run.
                // The count includes the last byte already emitted;
                // only use a marker when it saves packet space.
                size_t repeatCount = 1;
                if ((nextData == data) &&
                    ((outputSize + 4) <= CDC_PACKET_SIZE))
                {
                    repeatCount = hdmiCdcCountRepeats(input,
                        nextAddress | (uint32_t)data << 16, addressStep, remainingBytes);
                }
                // A two-byte token saves space for at least four ordinary
                // copies, or three escaped B6 copies, including the first byte.
                if ((repeatCount + nextDataSize) > 4)
                {
                    // Emit B6/count in place of the additional equal values.
                    hdmiCdcOutputPacket[outputSize++] = CDC_ESCAPE;
                    hdmiCdcOutputPacket[outputSize++] = repeatCount;
                    // Advance over those records together, wrapping if needed,
                    // then publish the freed space for the GPIO producer.
                    const size_t repeatBytes = (repeatCount - 1) * 3;
                    const size_t contiguous = bufferEnd - input;
                    input = (repeatBytes >= contiguous) ?
                        bufferStart + (repeatBytes - contiguous) : input + repeatBytes;
                    hdmiCdcBuffer.setReadPointer(input);
                    address += (repeatCount - 1) * addressStep;
                    remainingBytes -= repeatBytes;
                } else if (repeatCount == 3) {
                    // Two ordinary copies tie a repeat marker. Emit both now
                    // instead of scanning this short group a second time.
                    hdmiCdcOutputPacket[outputSize++] = nextData;
                    hdmiCdcOutputPacket[outputSize++] = nextData;
                    const size_t contiguous = bufferEnd - input;
                    input = (contiguous <= 6) ? bufferStart + (6 - contiguous) : input + 6;
                    hdmiCdcBuffer.setReadPointer(input);
                    address = nextAddress + addressStep;
                    data = nextData;
                    remainingBytes -= 6;
                } else {
                    // Emit one literal, doubling B6 to distinguish it from a marker.
                    hdmiCdcOutputPacket[outputSize++] = nextData;
                    if (nextData == CDC_ESCAPE)
                    {
                        hdmiCdcOutputPacket[outputSize++] = CDC_ESCAPE;
                    }
                    address = nextAddress;
                    data = nextData;
                    input += 3;
                    if (input == bufferEnd)
                    {
                        input = bufferStart;
                    }
                    hdmiCdcBuffer.setReadPointer(input);
                    remainingBytes -= 3;
                }
                // Stop at the snapshot boundary; later ISR writes wait for a
                // subsequent packet. Otherwise peek without consuming yet.
                if (remainingBytes < 3)
                {
                    break;
                }

                const volatile HdmiCdcCommand* command =
                    reinterpret_cast<const volatile HdmiCdcCommand*>(input);
                nextAddress = command->address;
                nextData = command->data;
                nextDataSize = (nextData == CDC_ESCAPE) ? 2 : 1;
            } while ((nextAddress < 0xFF00) &&
                (nextAddress == (address + addressStep)) &&
                ((outputSize + nextDataSize + 2) <= CDC_PACKET_SIZE));
            // Close every incremental run before another header or packet end.
            hdmiCdcOutputPacket[outputSize++] = CDC_ESCAPE;
            hdmiCdcOutputPacket[outputSize++] = CDC_RUN_END;
        }
        // Start another header only when a complete command and header fit.
        if ((remainingBytes < 3) || ((outputSize + 4) > CDC_PACKET_SIZE))
        {
            break;
        }
        const volatile HdmiCdcCommand* command =
            reinterpret_cast<const volatile HdmiCdcCommand*>(input);
        captured = command->address | (uint32_t)command->data << 16;
        input += 3;
        if (input == bufferEnd)
        {
            input = bufferStart;
        }
        hdmiCdcBuffer.setReadPointer(input);
        remainingBytes -= 3;
    }
    return outputSize;
}

FASTRUN __attribute__((noinline)) size_t hdmiCdcAppendOsd(size_t outputSize)
{
    hdmiCdcOutputPacket[outputSize++] = CDC_OSD_ADDRESS & 0xFF;
    hdmiCdcOutputPacket[outputSize++] = CDC_OSD_ADDRESS >> 8;
    hdmiCdcOutputPacket[outputSize++] = hdmiCdcOsdLength;
    hdmiCdcOutputPacket[outputSize++] = 0;
    memcpy(hdmiCdcOutputPacket + outputSize, hdmiCdcOsdText, hdmiCdcOsdLength);
    hdmiCdcOsdShowing = (hdmiCdcOsdLength != 0);
    hdmiCdcOsdPending = false;
    return outputSize + hdmiCdcOsdLength;
}

inline void hdmiCdcFinishCommandsPacket(size_t outputSize)
{
    // Give captured commands first use of the packet and put the OSD in any
    // space still available before the terminator.
    if (hdmiCdcOsdPending && outputSize + 4 + hdmiCdcOsdLength <= CDC_PACKET_SIZE)
    {
        outputSize = hdmiCdcAppendOsd(outputSize);
    }
    // With fewer than four bytes left, the receiver cannot read another header.
    if (outputSize + 4 <= CDC_PACKET_SIZE)
    {
        const uint32_t terminator = 0x0000FFFF;
        __builtin_memcpy(hdmiCdcOutputPacket + outputSize, &terminator, sizeof(terminator));
    }
}

// Share command space between speech and captured video without allowing
// either producer to write into the other's ISR-owned ring.
FASTRUN void hdmiCdcPackCommandsPacket(size_t remainingBytes, size_t outputSize)
{
    const bool videoReady = (remainingBytes >= 3);
    // Reserve video space during speech uploads and bursts of queued writes.
    if ((uspeechHdmiState != USPEECH_HDMI_IDLE) || (uspeechCommands.getSize() >= 3))
    {
        outputSize = uspeechPackCommands(outputSize,
            videoReady ? outputSize + 16 : CDC_PACKET_SIZE);
    }
    if (videoReady)
    {
        // Free the first record before encoding so GPIO capture can continue.
        const volatile uint8_t* const start = hdmiCdcBuffer.getBufferPointer();
        const volatile uint8_t* input = hdmiCdcBuffer.getReadPointer();
        const volatile HdmiCdcCommand* command =
            reinterpret_cast<const volatile HdmiCdcCommand*>(input);
        const uint32_t captured = command->address | (uint32_t)command->data << 16;
        input += 3;
        if (input == (start + CDC_BUFFER_SIZE))
        {
            input = start;
        }
        hdmiCdcBuffer.setReadPointer(input);
        remainingBytes -= 3;
        // Frame markers still use the encoder to update their timing state.
        if ((remainingBytes == 0) && ((captured & 0xFFFF) != CDC_FRAME_MARKER_ADDRESS))
        {
            __builtin_memcpy(hdmiCdcOutputPacket + outputSize, &captured, sizeof(captured));
            outputSize += sizeof(captured);
        } else {
            outputSize = hdmiCdcPackVideoPacket(captured, remainingBytes, outputSize);
        }
    }
    hdmiCdcFinishCommandsPacket(outputSize);
}

FASTRUN void hdmiCdcOnTick()
{
    // Send only complete 64-byte full-speed bulk packets.
    // After encoding commands and incremental runs, append one packet terminator.
    // The Pico ignores that header and every remaining filler byte.
    // Snapshot queued input and wait until USB has room for the entire packet.
    if (uspeechEnabled)
    {
        uspeechTimingOnTick();
    }
    bool osdPacketDue = false;
    if (hdmiOsdEnabled || hdmiCdcOsdActive || hdmiCdcOsdPending)
    {
        const uint32_t now = millis();
        if (hdmiCdcOsdLastPoll != now)
        {
            hdmiCdcOsdLastPoll = now;
            hdmiCdcUpdateOsd(now);
        }
        osdPacketDue = hdmiCdcOsdPending && now - hdmiCdcOsdPendingSince >= CDC_OSD_PACKET_WAIT_MS;
    }
    const size_t remainingBytes = hdmiCdcBuffer.getSize();
    const bool videoReady = (remainingBytes >= 3);
    const bool speechReady = (uspeechHdmiState != USPEECH_HDMI_IDLE) ||
        (uspeechCommands.getSize() >= 3);
    const bool commandsReady = videoReady || speechReady;
    const bool audioReady = (hdmiCdcAudioCount >= CDC_AUDIO_BLOCK_SAMPLES);
    const bool drumEnabled = specDrumEnabled;
    const bool drumChanged = (drumEnabled != hdmiCdcSpecDrumStreaming);
    const bool drumReady = drumEnabled && !drumChanged &&
        (hdmiCdcSpecDrumCount >= CDC_AUDIO_BLOCK_SAMPLES);
    if ((commandsReady || audioReady || drumReady || drumChanged || osdPacketDue) &&
        (hdmiCdc.availableForWrite() >= CDC_PACKET_SIZE))
    {
        // subLoop can replenish audio during a send. Give queued commands the
        // next turn after audio so a continuous PCM backlog cannot starve them.
        if ((uspeechHdmiState == USPEECH_HDMI_BEGIN) ||
            (uspeechHdmiState == USPEECH_HDMI_DISABLE))
        {
            // Put resets first so the Pico can clear a full speech queue.
            hdmiCdcPackCommandsPacket(remainingBytes, 0);
            hdmiCdcLastPacketWasAudio = false;
        } else if (drumChanged)
        {
            // Drop old samples across enable changes and explicitly mute the
            // Pico when sampling stops, even when no video is being sent.
            hdmiCdcSpecDrumRead = 0;
            hdmiCdcSpecDrumWrite = 0;
            hdmiCdcSpecDrumCount = 0;
            hdmiCdcSpecDrumStreaming = drumEnabled;
            hdmiCdcOutputPacket[0] = CDC_SPECDRUM_ENABLE_ADDRESS & 0xFF;
            hdmiCdcOutputPacket[1] = CDC_SPECDRUM_ENABLE_ADDRESS >> 8;
            hdmiCdcOutputPacket[2] = drumEnabled ? 1 : 0;
            hdmiCdcOutputPacket[3] = 0;
            hdmiCdcPackCommandsPacket(remainingBytes, 4);
            hdmiCdcLastPacketWasAudio = !commandsReady;
        } else if (osdPacketDue)
        {
            // Bound update latency when sustained traffic leaves no padding.
            hdmiCdcFinishCommandsPacket(0);
        } else if ((audioReady || drumReady) && (!commandsReady || !hdmiCdcLastPacketWasAudio))
        {
            // One header plus 60 PCM bytes, rather than one padded packet per
            // changed level. Sampling continues even while CDC is backpressured.
            // Alternate the audio sources as well as giving video its turn.
            const bool sendSpecDrum = drumReady && (!audioReady || !hdmiCdcLastAudioWasSpecDrum);
            const uint16_t address = sendSpecDrum ? CDC_SPECDRUM_BLOCK_ADDRESS : CDC_AUDIO_BLOCK_ADDRESS;
            const uint8_t* const audioBuffer = sendSpecDrum ? hdmiCdcSpecDrumBuffer : hdmiCdcAudioBuffer;
            uint16_t& audioRead = sendSpecDrum ? hdmiCdcSpecDrumRead : hdmiCdcAudioRead;
            uint16_t& audioCount = sendSpecDrum ? hdmiCdcSpecDrumCount : hdmiCdcAudioCount;
            hdmiCdcOutputPacket[0] = address & 0xFF;
            hdmiCdcOutputPacket[1] = address >> 8;
            hdmiCdcOutputPacket[2] = CDC_AUDIO_BLOCK_SAMPLES;
            hdmiCdcOutputPacket[3] = 0x00;
            const size_t first = CDC_AUDIO_BUFFER_SIZE - audioRead;
            if (first >= CDC_AUDIO_BLOCK_SAMPLES)
            {
                // Copy the whole PCM block directly when it does not wrap.
                memcpy(hdmiCdcOutputPacket + 4, audioBuffer + audioRead,
                    CDC_AUDIO_BLOCK_SAMPLES);
            } else if ((audioRead & 3) == 0) {
                // Normal packet reads remain word aligned. Keep wrapped
                // copies word-sized too; overflow-discard offsets fall back
                // to the general byte-aligned copy below.
                size_t offset = audioRead;
                #pragma GCC unroll 15
                for (size_t i = 0; i < CDC_AUDIO_BLOCK_SAMPLES; i += 4)
                {
                    uint32_t samples;
                    __builtin_memcpy(&samples, audioBuffer + offset, sizeof(samples));
                    __builtin_memcpy(hdmiCdcOutputPacket + 4 + i, &samples, sizeof(samples));
                    offset = (offset + 4) & (CDC_AUDIO_BUFFER_SIZE - 1);
                }
            } else {
                // Split an unaligned wrapped block between ring end and start.
                memcpy(hdmiCdcOutputPacket + 4, audioBuffer + audioRead, first);
                memcpy(hdmiCdcOutputPacket + 4 + first, audioBuffer,
                    CDC_AUDIO_BLOCK_SAMPLES - first);
            }
            // Consume all 60 samples once the packet owns a copy of them.
            audioRead = (audioRead + CDC_AUDIO_BLOCK_SAMPLES) &
                (CDC_AUDIO_BUFFER_SIZE - 1);
            audioCount -= CDC_AUDIO_BLOCK_SAMPLES;
            hdmiCdcLastPacketWasAudio = true;
            hdmiCdcLastAudioWasSpecDrum = sendSpecDrum;
            // Encode held levels with their full duration, reclaiming the
            // remaining packet space for captured video without assuming a
            // silence midpoint or changing the reconstructed audio waveform.
            const uint8_t heldSample = hdmiCdcOutputPacket[4];
            const uint32_t repeated = (uint32_t)heldSample * 0x01010101u;
            bool held = true;
            for (size_t i = 4; i < CDC_PACKET_SIZE; i += 4)
            {
                uint32_t samples;
                __builtin_memcpy(&samples, hdmiCdcOutputPacket + i, sizeof(samples));
                if (samples != repeated)
                {
                    held = false;
                    break;
                }
            }
            if (held)
            {
                const uint16_t repeatAddress = sendSpecDrum ?
                    CDC_SPECDRUM_REPEAT_ADDRESS : CDC_AUDIO_REPEAT_ADDRESS;
                hdmiCdcOutputPacket[0] = repeatAddress & 0xFF;
                hdmiCdcOutputPacket[1] = repeatAddress >> 8;
                hdmiCdcOutputPacket[2] = heldSample;
                hdmiCdcOutputPacket[3] = CDC_AUDIO_BLOCK_SAMPLES;
                hdmiCdcPackCommandsPacket(remainingBytes, 4);
                hdmiCdcLastPacketWasAudio = !commandsReady;
            }
        } else {
            hdmiCdcPackCommandsPacket(remainingBytes, 0);
            hdmiCdcLastPacketWasAudio = false;
        }
        hdmiCdcWritePacket();
    }
}
// Drain captured video while libraries yield to foreground services.
void hdmiOnYield()
{
    if (hdmiCdcConnected && !hdmiCdcYieldActive)
    {
        hdmiCdcYieldActive = true;
        hdmiSubLoop();
        hdmiCdcYieldActive = false;
    }
}

FASTRUN void hdmiSubLoop()
{
    // NOTE: Reset handling and HDMI sends stay outside subLoop so a packet
    // cannot be restarted while it is yielding to foreground services
    // NOTE: Menu Start/Stop Server actions can yield here from subLoop.
    static bool active = false;
    if (usbEnabled && !isGlobalStateReset() && !active)
    {
        active = true;
        if (!hdmiCdcYieldActive)
        {
            usbHost.Task();
        }
        if (hdmiCdc)
        {
            if (hdmiCdcConnected)
            {
                hdmiCdcSampleAudio();
                hdmiCdcOnTick();
            } else {
                hdmiCdcBegin();
            }
        } else if (hdmiCdcConnected)
        {
            hdmiCdcConnected = false;
            hdmiCdcBuffer.clear();
            menuRedraw = true;
        }
        active = false;
    }
}

#endif
