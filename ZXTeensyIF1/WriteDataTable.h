// Precompute the GPIO7 SET value that presents each Spectrum byte.
struct WriteDataTable
{
    uint32_t pins[256];

    constexpr WriteDataTable(uint32_t direction) : pins{}
    {
        for (uint32_t data = 0; data < 256; ++data)
        {
            pins[data] = direction | (data & 0x07) |
                ((data & 0x38) << 7) | ((data & 0xC0) << 10);
        }
    }
};
