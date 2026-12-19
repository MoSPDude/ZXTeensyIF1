#ifdef HDMI_CDC_OUTPUT

FLASHMEM __attribute__((noinline)) void uspeechStartHdmi()
{
    const bool enabled = uspeechEnabled;
    // Pause speech bus handling while resetting the shared transport state.
    uspeechEnabled = false;
    uspeechCommands.clear();
    // Hold speech writes busy until the shared HDMI sender finishes setup.
    // Keep local ROM banking available while reset/load uploads are pending.
    uspeechStatus = ((uspeechStatus + 0x100) & 0xFF00) | 1;
    uspeechTimingRequest = uspeechStatus & 0xFF00;
    uspeechTiming.reset(ARM_DWT_CYCCNT);
    uspeechUploadOffset = 0;
    uspeechHdmiState = enabled ? USPEECH_HDMI_BEGIN : USPEECH_HDMI_DISABLE;
    uspeechEnabled = enabled;
}

// Append ordered setup or captured speech writes to the shared HDMI packet.
size_t uspeechPackCommands(size_t outputSize, size_t limit)
{
    while (((outputSize + 4) <= limit) &&
        ((uspeechHdmiState != USPEECH_HDMI_IDLE) || (uspeechCommands.getSize() >= 3)))
    {
        uint16_t address = USPEECH_CONTROL_ADDRESS;
        uint8_t data = 0;
        switch (uspeechHdmiState)
        {
            case USPEECH_HDMI_DISABLE :
                data = USPEECH_DISABLE;
                uspeechHdmiState = USPEECH_HDMI_IDLE;
                break;
            case USPEECH_HDMI_BEGIN :
                data = USPEECH_BEGIN_ROM;
                uspeechHdmiState = USPEECH_HDMI_ROM;
                break;
            case USPEECH_HDMI_ROM :
                address = USPEECH_ROM_ADDRESS + uspeechUploadOffset;
                data = uspeechAl2[uspeechUploadOffset++];
                if (uspeechUploadOffset == sizeof(uspeechAl2))
                {
                    uspeechHdmiState = USPEECH_HDMI_ENABLE;
                }
                break;
            case USPEECH_HDMI_ENABLE :
                data = USPEECH_ENABLE;
                uspeechHdmiState = USPEECH_HDMI_PITCH;
                break;
            case USPEECH_HDMI_PITCH :
                address = USPEECH_PITCH_ADDRESS;
                data = uspeechPitch;
                uspeechHdmiState = USPEECH_HDMI_IDLE;
                break;
            case USPEECH_HDMI_IDLE :
                uint8_t record[3];
                uspeechCommands.readFixedBlock(record);
                address = record[0] | (uint16_t(record[1]) << 8);
                data = record[2];
                break;
        }
        const uint32_t message = address | (uint32_t(data) << 16);
        __builtin_memcpy(hdmiCdcOutputPacket + outputSize, &message, sizeof(message));
        outputSize += sizeof(message);
    }
    return outputSize;
}

FLASHMEM __attribute__((noinline)) void uspeechTimingOnTick()
{
    const uint32_t request = uspeechStatus;
    const uint32_t cycle = ARM_DWT_CYCCNT;
    if ((request & 0xFF00) != uspeechTimingRequest)
    {
        // Busy prevents the ISR replacing these data until this request is
        // consumed. The generation also rejects a later stale ready publish.
        uspeechTiming.write(uspeechAllophone, cycle, uspeechPitch);
        uspeechTimingRequest = request & 0xFF00;
    } else {
        uspeechTiming.advance(cycle, uspeechPitch);
    }
    if ((uspeechHdmiState == USPEECH_HDMI_IDLE) && (request & 1) &&
        !uspeechTiming.busy() && (uspeechCommands.getFree() >= 3))
    {
        uint32_t expected = request;
        __atomic_compare_exchange_n(&uspeechStatus, &expected, request & ~1U,
            false, __ATOMIC_RELAXED, __ATOMIC_RELAXED);
    }
}

#endif
