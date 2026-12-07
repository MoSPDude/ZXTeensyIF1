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
            if ((sectors > 8) && (sectors <= 254) &&
                ((fileSize % SECTOR_SIZE) <= 1))
            {
                numSectors = (uint8_t)sectors;
                bufferSectors = (numSectors < BATCH_SECTORS) ? numSectors : BATCH_SECTORS;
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
                    bufferStart = 0;
                    for (uint8_t slot = 0; slot < BUFFER_SECTORS; ++slot)
                    {
                        sectorDirty[slot] = false;
                    }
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

MdrZXTeensy::error_t MdrZXTeensy::loadSectors(uint8_t firstSlot, uint8_t firstSector)
{
    error_t error = NO_ERROR;
    uint8_t firstCount = numSectors - firstSector;
    if (firstCount > bufferSectors)
    {
        firstCount = bufferSectors;
    }
    if (mdrFile.seek((size_t)firstSector * SECTOR_SIZE))
    {
        size_t length = firstCount * SECTOR_SIZE;
        if (mdrFile.read(buffer[firstSlot], length) != (int)length)
        {
            error = READ_FAILED;
        }
    } else {
        error = SEEK_FAILED;
    }
    // Split a window at the cartridge end, excluding its protection byte.
    if ((error == NO_ERROR) && (firstCount < bufferSectors))
    {
        if (mdrFile.seek(0))
        {
            size_t length = (bufferSectors - firstCount) * SECTOR_SIZE;
            if (mdrFile.read(buffer[firstSlot + firstCount], length) != (int)length)
            {
                error = READ_FAILED;
            }
        } else {
            error = SEEK_FAILED;
        }
    }
    return error;
}

MdrZXTeensy::error_t MdrZXTeensy::saveSectors(uint8_t firstSlot, uint8_t firstSector, uint8_t dirty)
{
    error_t error = NO_ERROR;
    while (dirty && (error == NO_ERROR))
    {
        uint8_t slot = 0;
        while ((dirty & (1U << slot)) == 0)
        {
            ++slot;
        }
        size_t sector = (size_t)firstSector + slot;
        if (sector >= numSectors)
        {
            sector -= numSectors;
        }
        uint8_t count = 1;
        while (((slot + count) < bufferSectors) && ((sector + count) < numSectors) &&
            (dirty & (1U << (slot + count))))
        {
            ++count;
        }
        if (mdrFile.seek(sector * SECTOR_SIZE))
        {
            size_t length = count * SECTOR_SIZE;
            if (mdrFile.write(buffer[firstSlot + slot], length) == length)
            {
                fileNeedsSync = true;
            } else {
                error = WRITE_FAILED;
            }
        } else {
            error = SEEK_FAILED;
        }
        dirty &= ~(((1U << count) - 1U) << slot);
    }
    return error;
}

void MdrZXTeensy::onTick()
{
    if (mdrEnabled)
    {
        error_t ioError = (cartridgeState & CARTRIDGE_STOPPED) ? BUFFER_OVERRUN : NO_ERROR;
        uint8_t index = headSectorIndex;
        uint8_t completed = (uint8_t)(index - sectorIndex);
        uint8_t firstSlot = bufferStart;
        uint8_t firstSector = fileSectorIndex;
        if ((firstSector != NO_SECTOR) &&
            ((cartridgeState == 0) || (ioError != NO_ERROR)) &&
            (completed < bufferSectors) && sectorDirty[firstSlot + completed])
        {
            // Preserve an unfinished block when ejecting or stopping after an error.
            ++completed;
        }
        bool readingOrStopped = (!isMotorOn() || ((controlByte & 0x0C) == 0x0C));
        uint8_t dirty = 0;
        if ((firstSector != NO_SECTOR) && ((completed == bufferSectors) ||
            readingOrStopped || (cartridgeState == 0) || (ioError != NO_ERROR)))
        {
            for (uint8_t slot = 0; slot < completed; ++slot)
            {
                if (sectorDirty[firstSlot + slot])
                {
                    dirty |= (1U << slot);
                }
            }
        }

        // Prepare the other window while retired slots remain untouched for their SD write.
        // Let end drain the withdrawn cartridge without fetching another window.
        if ((cartridgeState != 0) && (ioError == NO_ERROR) &&
            ((cartridgeState & CARTRIDGE_STOPPED) == 0) &&
            ((firstSector == NO_SECTOR) || (completed == bufferSectors)))
        {
            uint8_t nextSlot = (firstSector == NO_SECTOR ? 0 : (firstSlot ^ BATCH_SECTORS));
            size_t nextSector = (firstSector != NO_SECTOR) ?
                (size_t)firstSector + bufferSectors : 0;
            if (nextSector >= numSectors)
            {
                nextSector -= numSectors;
            }
            if ((firstSector != NO_SECTOR) && (numSectors == bufferSectors))
            {
                // A fully resident cartridge already contains its newest bytes.
                memcpy(buffer[nextSlot], buffer[firstSlot], bufferSectors * SECTOR_SIZE);
            } else {
                ioError = loadSectors(nextSlot, (uint8_t)nextSector);
                // Carry pending changes across a short cartridge's physical wrap.
                if ((ioError == NO_ERROR) && (numSectors < 2 * bufferSectors))
                {
                    for (uint8_t oldSlot = 0; oldSlot < bufferSectors; ++oldSlot)
                    {
                        if (dirty & (1U << oldSlot))
                        {
                            size_t oldSector = (size_t)firstSector + oldSlot;
                            if (oldSector >= numSectors)
                            {
                                oldSector -= numSectors;
                            }
                            for (uint8_t slot = 0; slot < bufferSectors; ++slot)
                            {
                                size_t sector = nextSector + slot;
                                if (sector >= numSectors)
                                {
                                    sector -= numSectors;
                                }
                                if (sector == oldSector)
                                {
                                    memcpy(buffer[nextSlot + slot], buffer[firstSlot + oldSlot], SECTOR_SIZE);
                                }
                            }
                        }
                    }
                }
            }
            if ((ioError == NO_ERROR) && ((cartridgeState & CARTRIDGE_STOPPED) == 0))
            {
                // Publish slot ownership before making the new capture window visible to the ISR.
                for (uint8_t slot = 0; slot < bufferSectors; ++slot)
                {
                    sectorDirty[nextSlot + slot] = false;
                }
                fileSectorIndex = (uint8_t)nextSector;
                bufferStart = nextSlot;
                asm volatile ("" ::: "memory");
                sectorIndex = index;
            }
        }

        // Commit retired slots directly; the ISR now captures into different slots.
        if (dirty && !mdrReadOnly)
        {
            error_t writeError = saveSectors(firstSlot, firstSector, dirty);
            if (writeError == NO_ERROR)
            {
                for (uint8_t slot = 0; slot < completed; ++slot)
                {
                    if (dirty & (1U << slot))
                    {
                        sectorDirty[firstSlot + slot] = false;
                    }
                }
            } else {
                ioError = writeError;
            }
        }

        // FORMAT has a fixed inter-sector delay. Defer filesystem sync until writing stops.
        if (fileNeedsSync &&
            (((controlByte & 0x0C) == 0x0C) || !isMotorOn() || (cartridgeState == 0)))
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
