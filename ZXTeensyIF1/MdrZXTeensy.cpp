#include "MdrZXTeensy.h"
#include <cstdio>
#include <string.h>

extern bool menuPrintDebug(bool clearDebug, const char *fmt, ...);

FLASHMEM __attribute__((noinline)) void MdrZXTeensy::begin(const char* fileName, uint8_t drive)
{
    end();
    if ((fileName != 0) && (drive >= 1) && (drive <= 8))
    {
        // Open without creating or truncating an image, with read-only fallback.
        mdrFile = SD.sdfs.open(fileName, O_RDWR);
        if (!mdrFile)
        {
            mdrFile = SD.sdfs.open(fileName, O_RDONLY);
            mdrReadOnly = true;
        }
        if (mdrFile)
        {
            uint64_t fileSize = mdrFile.size();
            uint64_t sectors = fileSize / SECTOR_SIZE;

            // Accept complete sectors with an optional cartridge write-protect byte.
            if ((sectors >= 16) && (sectors <= 254) &&
                ((fileSize % SECTOR_SIZE) <= 1))
            {
                numSectors = (uint8_t)sectors;
                dataSize = numSectors * SECTOR_SIZE;
                uint8_t protectedByte = 0;
                if (((fileSize % SECTOR_SIZE) == 0) ||
                    (mdrFile.seek(numSectors * SECTOR_SIZE) &&
                        (mdrFile.read(&protectedByte, 1) == 1)))
                {
                    // Initialise shared state while the cartridge is withdrawn.
                    headPosition = HEADER_GAP_POSITION;
                    bufferEndIndex = BUFFER_SIZE;
                    fileSectorIndex = 0;
                    sectorBufferIndex = bufferIndex = 0;
                    nextFilePosition = 0;
                    sectorDirty = 0;
                    error_t ioError = NO_ERROR;
                    for (uint8_t slot = 0; (slot < BUFFER_SECTORS) && (ioError == NO_ERROR); ++slot)
                    {
                        ioError = loadSector(slot);
                    }
                    fileNeedsSync = false;
                    driveSelected = 0;
                    controlByte = 0xEE;
                    lastData = 0xFF;
                    preamblePosition = 0;
                    writeBytesRemaining = 0;
                    invalidPreamble = false;
                    if (ioError == NO_ERROR)
                    {
                        asm volatile ("" ::: "memory");
                        cartridgeState = (1U << (drive - 1)) |
                            ((protectedByte || mdrReadOnly) ? WRITE_PROTECTED : 0);
                        mdrEnabled = true;
                    }
                }
            }
        }
        if (!mdrEnabled)
        {
            menuPrintDebug(false, F_CSTR("Failed to mount MDR '%s'"), fileName);
            end();
        }
    }
}

FLASHMEM __attribute__((noinline)) void MdrZXTeensy::end()
{
    // Withdraw the cartridge before draining completed and partial sector writes.
    cartridgeState = 0;
    asm volatile ("" ::: "memory");
    while (mdrEnabled && ((sectorDirty != 0) || fileNeedsSync))
    {
        onTick();
    }
    close();
}

void MdrZXTeensy::close()
{
    // Stop data transfers while retaining ownership of the mounted drive's ports.
    if (cartridgeState != 0)
    {
        cartridgeState |= CARTRIDGE_STOPPED;
        asm volatile ("" ::: "memory");
    }
    mdrFile.close();
    mdrEnabled = false;
    mdrReadOnly = false;
    fileNeedsSync = false;
}

MdrZXTeensy::error_t MdrZXTeensy::loadSector(uint8_t slot)
{
    error_t error = NO_ERROR;
    size_t length = dataSize - nextFilePosition;
    if (length > FILE_SECTOR_SIZE)
    {
        length = FILE_SECTOR_SIZE;
    }
    if (mdrFile.seek(nextFilePosition))
    {
        if (mdrFile.read(buffer + slot * FILE_SECTOR_SIZE, length) == (int)length)
        {
            filePosition[slot] = nextFilePosition;
            nextFilePosition += length;
            if (nextFilePosition == dataSize)
            {
                nextFilePosition = 0;
            }
        } else {
            error = READ_FAILED;
        }
    } else {
        error = SEEK_FAILED;
    }
    return error;
}

MdrZXTeensy::error_t MdrZXTeensy::saveSector(uint8_t slot)
{
    error_t error = NO_ERROR;
    size_t length = dataSize - filePosition[slot];
    if (length > FILE_SECTOR_SIZE)
    {
        length = FILE_SECTOR_SIZE;
    }
    if (mdrFile.seek(filePosition[slot]))
    {
        // Retain any new ISR writes made while a stopped/read-mode slot is saved.
        uint16_t dirty = 1U << slot;
        __atomic_fetch_and(&sectorDirty, (uint16_t)~dirty, __ATOMIC_RELAXED);
        asm volatile ("" ::: "memory");
        if (mdrFile.write(buffer + slot * FILE_SECTOR_SIZE, length) == length)
        {
            fileNeedsSync = true;
        } else {
            error = WRITE_FAILED;
        }
    } else {
        error = SEEK_FAILED;
    }
    return error;
}

void MdrZXTeensy::onTick()
{
    if (mdrEnabled)
    {
        error_t ioError = (cartridgeState & CARTRIDGE_STOPPED) ? BUFFER_OVERRUN : NO_ERROR;
        bool readingOrStopped = (!isMotorOn() || ((controlByte & 0x0C) == 0x0C));
        uint32_t index = bufferEndIndex;
        bool retired = ((int32_t)(sectorBufferIndex - (index - BUFFER_SIZE)) >= (int32_t)FILE_SECTOR_SIZE);
        uint8_t slot = (index % BUFFER_SIZE) / FILE_SECTOR_SIZE;
        uint16_t dirty = sectorDirty;
        if (retired)
        {
            dirty &= 1U << slot;
        } else if (dirty && readingOrStopped)
        {
            // Drain at most one dirty file sector per entry, including partial blocks.
            slot = __builtin_ctz((unsigned)dirty);
        }
        if (dirty && !mdrReadOnly && (retired || readingOrStopped))
        {
            error_t writeError = saveSector(slot);
            if (writeError != NO_ERROR)
            {
                ioError = writeError;
            }
        }
        // Recycle one consumed slot after saving its old physical file sector.
        if (retired && (cartridgeState != 0) && (ioError == NO_ERROR))
        {
            ioError = loadSector(slot);
            if (ioError == NO_ERROR)
            {
                asm volatile ("" ::: "memory");
                bufferEndIndex = index + FILE_SECTOR_SIZE;
            }
        } else if (retired && (cartridgeState == 0))
        {
            bufferEndIndex = index + FILE_SECTOR_SIZE;
        }
        // FORMAT has a fixed inter-sector delay. Defer filesystem sync until writing stops.
        if ((ioError == NO_ERROR) && fileNeedsSync && (sectorDirty == 0) && readingOrStopped)
        {
            if (mdrFile.sync())
            {
                fileNeedsSync = false;
            } else {
                ioError = SYNC_FAILED;
            }
        }
        if ((ioError == NO_ERROR) && ((cartridgeState & CARTRIDGE_STOPPED) != 0))
        {
            ioError = BUFFER_OVERRUN;
        }
        if (ioError != NO_ERROR)
        {
            close();
            menuPrintDebug(false, F_CSTR("MDR I/O failed %d"), ioError);
        }
    }
}
