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
            if ((sectors > 0) && (sectors <= 254) &&
                ((fileSize % SECTOR_SIZE) <= 1))
            {
                numSectors = (uint8_t)sectors;
                bufferSectors = (numSectors < BUFFER_SECTORS) ? numSectors : BUFFER_SECTORS;
                uint8_t protectedByte = 0;
                if (((fileSize % SECTOR_SIZE) == 0) ||
                    (mdrFile.seek(numSectors * SECTOR_SIZE) &&
                        (mdrFile.read(&protectedByte, 1) == 1)))
                {
                    // Initialise shared state while the cartridge is withdrawn.
                    headPosition = HEADER_GAP_POSITION;
                    headSectorIndex = 0;
                    sectorIndex = (uint8_t)(0 - bufferSectors);
                    fileSectorIndex = NO_SECTOR;
                    for (uint8_t slot = 0; slot < BUFFER_SECTORS; ++slot)
                    {
                        sectorDirty[slot] = false;
                    }
                    savedSectors = 0;
                    fileNeedsSync = false;
                    driveSelected = 0;
                    controlByte = 0xEE;
                    lastData = 0xFF;
                    preamblePosition = 0;
                    writeBufferPtr = writeBufferEnd = 0;
                    invalidPreamble = false;
                    asm volatile ("" ::: "memory");
                    cartridgeState = (1U << (drive - 1)) |
                        ((protectedByte || mdrReadOnly) ? WRITE_PROTECTED : 0);
                    mdrEnabled = true;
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
    onTick();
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
    fileSectorIndex = NO_SECTOR;
}

void MdrZXTeensy::onTick()
{
    if (mdrEnabled)
    {
        error_t ioError = (cartridgeState & CARTRIDGE_STOPPED) ? BUFFER_OVERRUN : NO_ERROR;
        uint8_t index = headSectorIndex;
        uint8_t completed = (uint8_t)(index - sectorIndex);
        if ((fileSectorIndex != NO_SECTOR) &&
            ((cartridgeState == 0) || (ioError != NO_ERROR)) &&
            (completed < bufferSectors) && sectorDirty[completed])
        {
            // Preserve an unfinished block when ejecting or stopping after an error.
            ++completed;
        }
        uint8_t pending = (fileSectorIndex != NO_SECTOR) ? completed - savedSectors : 0;
        if ((pending > 0) || ((fileSectorIndex == NO_SECTOR) &&
            (cartridgeState != 0) && (ioError == NO_ERROR)))
        {
            do {
                bool savePending = false;
                size_t savedSector = 0;
                if (pending > 0)
                {
                    // Preserve one completed sector before making its slot reusable.
                    uint8_t slot = savedSectors;
                    savePending = sectorDirty[slot];
                    if (savePending)
                    {
                        asm volatile ("" ::: "memory");
                        memcpy(saveBuffer, buffer[slot], SECTOR_SIZE);
                        savedSector = (size_t)fileSectorIndex + slot;
                        if (savedSector >= numSectors)
                        {
                            savedSector -= numSectors;
                        }
                    }
                    ++savedSectors;
                    --pending;
                }

                // Refill only after every old slot has been preserved or committed.
                // Let end drain the withdrawn cartridge without fetching another batch.
                if ((cartridgeState != 0) && (ioError == NO_ERROR) &&
                    ((cartridgeState & CARTRIDGE_STOPPED) == 0) &&
                    ((fileSectorIndex == NO_SECTOR) || (savedSectors == bufferSectors)))
                {
                    size_t nextSector = (fileSectorIndex != NO_SECTOR) ?
                        (size_t)fileSectorIndex + bufferSectors : 0;
                    if (nextSector >= numSectors)
                    {
                        nextSector -= numSectors;
                    }

                    // A fully resident cartridge already contains its newest bytes.
                    bool loaded = (fileSectorIndex != NO_SECTOR) &&
                        (numSectors == bufferSectors);
                    if (!loaded)
                    {
                        size_t firstSectors = numSectors - nextSector;
                        if (firstSectors > bufferSectors)
                        {
                            firstSectors = bufferSectors;
                        }
                        if (mdrFile.seek(nextSector * SECTOR_SIZE))
                        {
                            size_t length = firstSectors * SECTOR_SIZE;
                            if (mdrFile.read(buffer, length) == (int)length)
                            {
                                loaded = true;
                            } else {
                                ioError = READ_FAILED;
                            }
                        } else {
                            ioError = SEEK_FAILED;
                        }
                        // Split the batch at the cartridge end, excluding its protection byte.
                        if (loaded && (firstSectors < bufferSectors))
                        {
                            loaded = false;
                            if (mdrFile.seek(0))
                            {
                                size_t length = (bufferSectors - firstSectors) * SECTOR_SIZE;
                                if (mdrFile.read(buffer[firstSectors], length) == (int)length)
                                {
                                    loaded = true;
                                } else {
                                    ioError = READ_FAILED;
                                }
                            } else {
                                ioError = SEEK_FAILED;
                            }
                        }
                    }
                    if (loaded && (ioError == NO_ERROR) &&
                        ((cartridgeState & CARTRIDGE_STOPPED) == 0))
                    {
                        // Publish all ready sectors before starting the final sector's SD write.
                        for (uint8_t slot = 0; slot < bufferSectors; ++slot)
                        {
                            sectorDirty[slot] = false;
                        }
                        fileSectorIndex = (uint8_t)nextSector;
                        savedSectors = 0;
                        asm volatile ("" ::: "memory");
                        sectorIndex = index;
                    }
                }

                // Commit one private snapshot while the ISR advances through the main batch.
                if (savePending && !mdrReadOnly)
                {
                    if (mdrFile.seek(savedSector * SECTOR_SIZE))
                    {
                        if (mdrFile.write(saveBuffer, SECTOR_SIZE) == SECTOR_SIZE)
                        {
                            fileNeedsSync = true;
                        } else {
                            ioError = WRITE_FAILED;
                        }
                    } else {
                        ioError = SEEK_FAILED;
                    }
                }
            } while (pending > 0);
        }

        // FORMAT has a fixed inter-sector delay. Defer filesystem sync until writing stops.
        if (fileNeedsSync &&
            (((controlByte & 0x0C) == 0x0C) || (cartridgeState == 0)))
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
