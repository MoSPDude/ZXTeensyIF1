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
        static const uint8_t BUFFER_SECTORS = 8;
        static const uint8_t BATCH_SECTORS = BUFFER_SECTORS / 2;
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
        static const uint8_t NO_SECTOR = 0xFF;
        static const uint32_t WRITE_PROTECTED = 0x100;
        static const uint32_t CARTRIDGE_STOPPED = 0x200;

        FsFile mdrFile;
        bool mdrEnabled;
        bool mdrReadOnly;
        uint8_t numSectors;
        uint8_t bufferSectors;

        // Publish the complete cartridge configuration in one aligned store.
        // Withdraw it before changing configuration; retain it after an I/O error
        // so the physical Interface 1 cannot take over an unfinished command.
        volatile uint32_t cartridgeState;

        // The ISR advances the head counter through the batch published by foreground.
        // Keep its counter separate from the batch's physical position in the file.
        volatile uint8_t headSectorIndex;
        volatile uint8_t sectorIndex;
        volatile uint8_t fileSectorIndex;
        volatile uint8_t bufferStart;
        volatile size_t headPosition;
        // Clear dirty flags before publishing a batch; the ISR marks its written slots.
        volatile bool sectorDirty[BUFFER_SECTORS];
        volatile uint8_t driveSelected;
        volatile uint8_t controlByte;
        uint8_t lastData;
        bool fileNeedsSync;
        size_t preamblePosition;
        uint8_t* writeBufferPtr;
        uint8_t* writeBufferEnd;
        bool invalidPreamble;
        // Alternate capture windows within one pool; retired slots stay pinned during SD writes.
        // Keep bus state before the pool so ISR offsets remain small.
        uint8_t buffer[BUFFER_SECTORS][SECTOR_SIZE];

        void close();
        error_t loadSectors(uint8_t firstSlot, uint8_t firstSector);
        error_t saveSectors(uint8_t firstSlot, uint8_t firstSector, uint8_t dirty);

        inline bool isSelected(uint32_t state) const __attribute__((always_inline))
        {
            return ((state & CARTRIDGE_STOPPED) == 0) &&
                ((state & driveSelected & 0xFF) != 0);
        }

        // Observe foreground publication before accessing the current sector.
        inline bool isSectorReady() const __attribute__((always_inline))
        {
            return ((uint8_t)(headSectorIndex - sectorIndex) < bufferSectors);
        }

        inline void requestNextSector() __attribute__((always_inline))
        {
            headPosition = HEADER_GAP_POSITION;
            ++headSectorIndex;
        }

    public :
        MdrZXTeensy() : mdrEnabled(false), mdrReadOnly(false), numSectors(0), bufferSectors(0),
            cartridgeState(0),
            headSectorIndex(0), sectorIndex(NO_SECTOR), fileSectorIndex(NO_SECTOR), bufferStart(0),
            headPosition(HEADER_GAP_POSITION), sectorDirty{},
            driveSelected(0), controlByte(0xEE), lastData(0xFF), fileNeedsSync(false),
            preamblePosition(0), writeBufferPtr(0), writeBufferEnd(0),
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
            uint8_t slot = (uint8_t)(headSectorIndex - sectorIndex);
            uint8_t firstSector = fileSectorIndex;
            if ((fileSector == 0) || (firstSector == NO_SECTOR) ||
                (slot >= bufferSectors))
            {
                return false;
            }
            uint16_t sector = (uint16_t)firstSector + slot;
            if (sector >= numSectors)
            {
                sector -= numSectors;
            }
            *fileSector = (uint8_t)sector;
            return true;
        }

        // Return ownership and the byte from the same cartridge-state snapshot.
        inline bool readData(uint8_t& data) __attribute__((always_inline, optimize("O3")))
        {
            data = 0xFF;
            const uint32_t state = cartridgeState;
            const bool selected = ((state & driveSelected) != 0);
            if (selected && !(state & CARTRIDGE_STOPPED))
            {
                uint8_t slot = (uint8_t)(headSectorIndex - sectorIndex);
                if ((slot < bufferSectors) && ((controlByte & 0x0C) == 0x0C))
                {
                    size_t position = headPosition;
                    if ((position < HEADER_SIZE) ||
                        ((position >= RECORD_POSITION) && (position < SECTOR_END)))
                    {
                        size_t bufferPosition = (position < HEADER_SIZE) ?
                            position : position - GAP_SIZE;
                        lastData = buffer[bufferStart + slot][bufferPosition];
                        headPosition = position + 1;
                    }
                    // Retain the ULA data latch for the ROM's format read test.
                    data = lastData;
                }
            }
            return selected;
        }

        inline bool getStatusByte(uint8_t& data) __attribute__((always_inline, optimize("O3")))
        {
            data = 0xFF;
            const uint32_t state = cartridgeState;
            const bool selected = ((state & driveSelected) != 0);
            if (selected && !(state & CARTRIDGE_STOPPED))
            {
                uint8_t status = 0xFF;
                if ((controlByte & 0x08) != 0)
                {
                    status = 0xFB;
                    if (isSectorReady())
                    {
                        size_t position = headPosition;
                        if ((position >= RECORD_POSITION) && (position < HEADER_GAP_POSITION))
                        {
                            // Let descriptor-only reads advance past the remaining data.
                            requestNextSector();
                        } else {
                            // Resume searching at the gap after an abandoned header.
                            if (position < HEADER_SIZE)
                            {
                                position = HEADER_SIZE;
                            }
                            size_t gapPosition = (position >= HEADER_GAP_POSITION) ?
                                position - HEADER_GAP_POSITION : position - HEADER_SIZE;
                            headPosition = position + 1;
                            status = (gapPosition < NON_GAP_READS) ? 0xFF :
                                ((gapPosition < NON_GAP_READS + GAP_READS) ? 0xFB : 0xFD);
                        }
                    }
                }
                // The image trailer's write protection clears status bit zero.
                data = status & ~((state & WRITE_PROTECTED) / WRITE_PROTECTED);
            }
            return selected;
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
                    writeBufferPtr = writeBufferEnd = 0;
                    invalidPreamble = false;
                    if (((data & 0x0C) == 0x0C) && ((previous & 0x08) == 0))
                    {
                        // Restart reading a partially written sector through its gap.
                        // NOTE: Complete records already requested the next sector.
                        if (isSectorReady())
                        {
                            headPosition = HEADER_GAP_POSITION;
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
                    if (writeBufferPtr == 0)
                    {
                        uint8_t slot = (uint8_t)(headSectorIndex - sectorIndex);
                        if (slot < bufferSectors)
                        {
                            slot += bufferStart;
                            bool header = ((data & 0x01) != 0);
                            headPosition = header ? 0 : RECORD_POSITION;
                            writeBufferPtr = buffer[slot] + (header ? 0 : HEADER_SIZE);
                            writeBufferEnd = writeBufferPtr + (header ? HEADER_SIZE : RECORD_SIZE);
                            sectorDirty[slot] = true;
                        } else {
                            // Stop transfers until foreground can close the exhausted cartridge.
                            cartridgeState |= CARTRIDGE_STOPPED;
                        }
                    }
                    if (writeBufferPtr != writeBufferEnd)
                    {
                        // Capture directly into the current sector of the published batch.
                        // NOTE: Its cached pointers remain valid until the record completes.
                        *writeBufferPtr++ = data;
                        ++headPosition;
                        if ((writeBufferPtr == writeBufferEnd) && (headPosition == SECTOR_END))
                        {
                            // Leave this sector for foreground and use the next buffered sector.
                            requestNextSector();
                        }
                    }
                }
            }
        }
};

#endif
