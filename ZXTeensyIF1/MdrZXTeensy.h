#ifndef MDR_ZX_TEENSY_H
#define MDR_ZX_TEENSY_H

#include <stddef.h>
#include <stdint.h>
#include <SD.h>
#include "DefinesZXTeensy.h"


// Present an SD-backed cartridge on the Interface 1 data and control ports.
// Call begin, end and onTick in foreground; bus accessors run in the GPIO ISR.
class MdrZXTeensy
{
    public :
        typedef enum {
            NO_ERROR,
            BUFFER_OVERRUN,
            SEEK_FAILED,
            READ_FAILED,
            WRITE_FAILED,
            SYNC_FAILED
        } error_t;

    protected :
        static const size_t SECTOR_SIZE = 543;
        static const size_t FILE_SECTOR_SIZE = 512;
        static const uint8_t BUFFER_SECTORS = 16;
        static const size_t BUFFER_SIZE = BUFFER_SECTORS * FILE_SECTOR_SIZE;
        static const size_t HEADER_SIZE = 15;
        static const size_t RECORD_SIZE = SECTOR_SIZE - HEADER_SIZE;

        // Satisfy the ROM's consecutive gap polls before signalling sync.
        static const size_t NON_GAP_READS = 8;
        static const size_t GAP_READS = 6;
        static const size_t GAP_SIZE = NON_GAP_READS + GAP_READS + 1;
        static const size_t RECORD_POSITION = HEADER_SIZE + GAP_SIZE;
        static const size_t SECTOR_END = SECTOR_SIZE + GAP_SIZE;
        // Let the leading gap wrap to header byte zero without moving the data.
        static const size_t HEADER_GAP_POSITION = (size_t)0 - GAP_SIZE;
        static const uint32_t WRITE_PROTECTED = 0x100;
        static const uint32_t CARTRIDGE_STOPPED = 0x200;

        FsFile mdrFile;
        bool mdrEnabled;
        bool mdrReadOnly;
        uint8_t numSectors;
        size_t dataSize;
        size_t nextFilePosition;
        size_t filePosition[BUFFER_SECTORS];

        // Publish the complete cartridge configuration in one aligned store.
        // Withdraw it before changing configuration; retain it after an I/O error
        // so the physical Interface 1 cannot take over an unfinished command.
        volatile uint32_t cartridgeState;

        // Retire file sectors only after the MDR head can no longer revisit them.
        // Publish refilled slots with one aligned counter store, without masking the ISR.
        // Use byte counters to preserve distances across ring and counter wrap.
        volatile uint32_t bufferEndIndex;
        volatile uint8_t fileSectorIndex;
        volatile uint32_t sectorBufferIndex;
        volatile size_t bufferIndex;
        volatile size_t headPosition;
        // The ISR marks each file sector it writes, independently of MDR boundaries.
        volatile uint16_t sectorDirty;
        volatile uint8_t driveSelected;
        volatile uint8_t controlByte;
        uint8_t lastData;
        bool fileNeedsSync;
        size_t preamblePosition;
        size_t writeBytesRemaining;
        bool invalidPreamble;
        // Align every file-sector transfer for the SD driver's DMA path.
        // Keep bus state before the linear ring so ISR offsets remain small.
        uint8_t buffer[BUFFER_SIZE] __attribute__((aligned(16)));

        void close();
        error_t loadSector(uint8_t slot);
        error_t saveSector(uint8_t slot);

        inline bool isSelected(uint32_t state) const __attribute__((always_inline))
        {
            return ((state & CARTRIDGE_STOPPED) == 0) &&
                ((state & driveSelected & 0xFF) != 0);
        }

        // Keep the whole MDR sector available for header/record restarts.
        inline bool isSectorReady() const __attribute__((always_inline))
        {
            return ((int32_t)(bufferEndIndex - sectorBufferIndex) >= (int32_t)SECTOR_SIZE);
        }

        inline void requestNextSector() __attribute__((always_inline))
        {
            uint32_t next = sectorBufferIndex + SECTOR_SIZE;
            uint32_t sector = fileSectorIndex + 1;
            if (sector == numSectors)
            {
                // Skip the final file sector's padding and the protection trailer.
                next = (next + FILE_SECTOR_SIZE - 1) & ~(FILE_SECTOR_SIZE - 1);
                sector = 0;
            }
            bufferIndex = next & (BUFFER_SIZE - 1);
            fileSectorIndex = sector;
            headPosition = HEADER_GAP_POSITION;
            asm volatile ("" ::: "memory");
            sectorBufferIndex = next;
        }

    public :
        MdrZXTeensy() : mdrEnabled(false), mdrReadOnly(false), numSectors(0),
            dataSize(0), nextFilePosition(0), filePosition{},
            cartridgeState(0),
            bufferEndIndex(BUFFER_SIZE), fileSectorIndex(0),
            sectorBufferIndex(0), bufferIndex(0),
            headPosition(HEADER_GAP_POSITION), sectorDirty(0),
            driveSelected(0), controlByte(0xEE), lastData(0xFF), fileNeedsSync(false),
            preamblePosition(0), writeBytesRemaining(0),
            invalidPreamble(false), buffer{}
        {
        }

        // Open an existing image; onTick fetches sectors and commits bus writes.
        void begin(const char* fileName, uint8_t drive);
        void end();
        void onTick();
        inline bool isMounted() const
        {
            return (cartridgeState != 0);
        }

        inline bool isDriveSelected() const
        {
            return ((cartridgeState & driveSelected & 0xFF) != 0);
        }

        inline bool isMotorOn() const
        {
            return isSelected(cartridgeState);
        }

        inline bool getCurrentFileSector(uint8_t* fileSector) const
        {
            bool ready = (fileSector != 0) && isMounted() && isSectorReady();
            if (ready)
            {
                *fileSector = fileSectorIndex;
            }
            return ready;
        }

        // Claim the port from one cartridge-state snapshot and drive the byte
        // before advancing the head.
        template <void (*driveData)(uint8_t)>
        inline __attribute__((always_inline, optimize("O3"))) void readData()
        {
            const uint32_t state = cartridgeState;
            if (state & driveSelected)
            {
                if (!(state & CARTRIDGE_STOPPED) && isSectorReady() &&
                    ((controlByte & 0x0C) == 0x0C))
                {
                    const size_t position = headPosition;
                    if ((position < HEADER_SIZE) ||
                        ((position >= RECORD_POSITION) && (position < SECTOR_END)))
                    {
                        const size_t index = bufferIndex;
                        const uint8_t data = buffer[index];
                        driveData(data);
                        lastData = data;
                        bufferIndex = (index + 1) & (BUFFER_SIZE - 1);
                        headPosition = position + 1;
                    } else {
                        // Retain the ULA data latch for the ROM's format read test.
                        driveData(lastData);
                    }
                } else {
                    driveData(0xFF);
                }
            }
        }

        template <void (*driveData)(uint8_t)>
        inline __attribute__((always_inline, optimize("O3"))) void readStatus()
        {
            const uint32_t state = cartridgeState;
            if (state & driveSelected)
            {
                // The image trailer's write protection clears status bit zero.
                const uint8_t mask = 0xFF ^ ((state & WRITE_PROTECTED) / WRITE_PROTECTED);
                if (state & CARTRIDGE_STOPPED)
                {
                    driveData(0xFF);
                } else if (!(controlByte & 0x08))
                {
                    driveData(mask);
                } else if (!isSectorReady())
                {
                    driveData(0xFB & mask);
                } else {
                    size_t position = headPosition;
                    if ((position >= RECORD_POSITION) && (position < HEADER_GAP_POSITION))
                    {
                        driveData(0xFB & mask);
                        // Let descriptor-only reads advance past the remaining data.
                        requestNextSector();
                    } else {
                        const bool abandonedHeader = (position < HEADER_SIZE);
                        if (abandonedHeader)
                        {
                            position = HEADER_SIZE;
                        }
                        const size_t gapPosition = (position >= HEADER_GAP_POSITION) ?
                            position - HEADER_GAP_POSITION : position - HEADER_SIZE;
                        const uint8_t status = (gapPosition < NON_GAP_READS) ? 0xFF :
                            ((gapPosition < NON_GAP_READS + GAP_READS) ? 0xFB : 0xFD);
                        driveData(status & mask);
                        // Resume searching at the gap after an abandoned header.
                        if (abandonedHeader)
                        {
                            bufferIndex = (sectorBufferIndex + HEADER_SIZE) & (BUFFER_SIZE - 1);
                        }
                        headPosition = position + 1;
                    }
                }
            }
        }

        inline void writeControl(uint8_t data) __attribute__((always_inline, optimize("O3")))
        {
            if (cartridgeState != 0)
            {
                uint8_t previous = controlByte;
                uint8_t previousSelection = driveSelected;
                controlByte = data;

                // Clock the active-low selection bit through the eight-drive chain.
                if (((previous & 0x02) != 0) && ((data & 0x02) == 0))
                {
                    driveSelected = (driveSelected << 1) | ((data & 0x01) ? 0 : 1);
                }
                if (((data & 0x0C) != (previous & 0x0C)) ||
                    (previousSelection != driveSelected))
                {
                    preamblePosition = 0;
                    writeBytesRemaining = 0;
                    invalidPreamble = false;
                    if (((data & 0x0C) == 0x0C) && ((previous & 0x08) == 0))
                    {
                        // Restart reading a partially written sector through its gap.
                        // NOTE: Complete records already requested the next sector.
                        if (isSectorReady())
                        {
                            headPosition = HEADER_GAP_POSITION;
                            bufferIndex = sectorBufferIndex & (BUFFER_SIZE - 1);
                        }
                    }
                }
            }
        }

        inline void writeData(uint8_t data) __attribute__((always_inline, optimize("O3")))
        {
            uint32_t state = cartridgeState;
            if (isSelected(state) && ((state & WRITE_PROTECTED) == 0) &&
                ((controlByte & 0x0C) == 0) && !invalidPreamble)
            {
                // Strip the on-tape preamble; MDR files contain only block payloads.
                if (preamblePosition < 12)
                {
                    if (data != ((preamblePosition < 10) ? 0x00 : 0xFF))
                    {
                        invalidPreamble = true;
                    }
                    ++preamblePosition;
                } else {
                    if (preamblePosition == 12)
                    {
                        ++preamblePosition;
                        if (isSectorReady())
                        {
                            bool header = ((data & 0x01) != 0);
                            headPosition = header ? 0 : RECORD_POSITION;
                            bufferIndex = (sectorBufferIndex + (header ? 0 : HEADER_SIZE)) & (BUFFER_SIZE - 1);
                            writeBytesRemaining = header ? HEADER_SIZE : RECORD_SIZE;
                        } else {
                            // Stop transfers until foreground can close the exhausted cartridge.
                            cartridgeState |= CARTRIDGE_STOPPED;
                        }
                    }
                    if (writeBytesRemaining != 0)
                    {
                        // Capture payload bytes across file-sector and ring boundaries.
                        size_t index = bufferIndex;
                        buffer[index] = data;
                        asm volatile ("" ::: "memory");
                        uint16_t dirty = 1U << (index / FILE_SECTOR_SIZE);
                        if ((sectorDirty & dirty) == 0)
                        {
                            __atomic_fetch_or(&sectorDirty, dirty, __ATOMIC_RELAXED);
                        }
                        bufferIndex = (index + 1) & (BUFFER_SIZE - 1);
                        --writeBytesRemaining;
                        ++headPosition;
                        if ((writeBytesRemaining == 0) && (headPosition == SECTOR_END))
                        {
                            // Release consumed file sectors for foreground writeback and refill.
                            requestNextSector();
                        }
                    }
                }
            }
        }
};

#endif
