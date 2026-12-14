#include <SD.h>

FLASHMEM __attribute__((noinline)) void saveMldRomFile(const char* filePath)
{
    bool result = false;
    File saveFile = SD.open(filePath, FILE_WRITE_BEGIN);
    if (saveFile)
    {
        if (saveFile.write((uint8_t*)divMmcRamArray[0], (RAM_PAGE_COUNT * RAM_PAGE_SIZE)) >=
            (RAM_PAGE_COUNT * RAM_PAGE_SIZE))
        {
            if (saveFile.write((uint8_t*)divMmcExtRamArray[0],
                (EXT_RAM_PAGE_COUNT * RAM_PAGE_SIZE)) >= (EXT_RAM_PAGE_COUNT * RAM_PAGE_SIZE))
            {
                result = true;
            }
        }
        saveFile.close();
    }
    if (!result)
    {
        menuPrintDebug(false, F_CSTR("Failed to save MLD '%s'"), filePath);
    }
}

inline volatile uint8_t* mldGetSlotPtr(uint8_t page)
{
    page <<= 1;
    if (page >= RAM_PAGE_COUNT)
    {
        return divMmcExtRamArray[page - RAM_PAGE_COUNT];
    }
    return divMmcRamArray[page];
}

uint8_t mldFindHeaderSlot()
{
    for (uint8_t slot = 0; slot < mldSlotCount; ++slot)
    {
        volatile uint8_t* ptr = mldGetSlotPtr(slot);
        if (memcmp((const void*)&(ptr[MLD_SIGNATURE_OFFSET]), "MLD", 3) == 0)
        {
            return slot;
        }
    }
    return 0xFF;
}

bool mldRelocateToSlotZero(uint8_t headerSlot)
{
    // Read the MLD header directly from its ROM slot
    volatile uint8_t* ptr = mldGetSlotPtr(headerSlot);
    uint8_t baseSlot = ptr[MLD_HEADER_OFFSET];
    uint8_t requiredSectors = ptr[MLD_HEADER_OFFSET + 2];
    uint16_t tableOffset = ptr[MLD_HEADER_OFFSET + 7] |
        (ptr[MLD_HEADER_OFFSET + 8] << 8);
    uint16_t tableRowSize = ptr[MLD_HEADER_OFFSET + 9] |
        (ptr[MLD_HEADER_OFFSET + 10] << 8);
    uint16_t tableRows = ptr[MLD_HEADER_OFFSET + 11] |
        (ptr[MLD_HEADER_OFFSET + 12] << 8);
    uint8_t rowSlotOffset = ptr[MLD_HEADER_OFFSET + 13];
    uint8_t tableSlot = tableOffset / ROM_PAGE_SIZE;
    uint16_t tableSlotOffset = tableOffset & (ROM_PAGE_SIZE - 1);
    uint8_t saveSlot = mldSlotCount +
        ((requiredSectors + MLD_SECTORS_PER_SLOT - 1) / MLD_SECTORS_PER_SLOT);

    // The relocation table must fit in a loaded MLD slot
    if ((tableSlot >= mldSlotCount) || (saveSlot > MLD_MAX_SLOT_COUNT) ||
        (requiredSectors > MLD_MAX_SAVE_SECTOR_COUNT))
    {
        return false;
    }

    // Update the relocation table
    volatile uint8_t* tablePtr = mldGetSlotPtr(tableSlot);
    for (uint16_t row = 0; row < tableRows; ++row)
    {
        // Each row contains one slot reference to adjust by the header base slot
        uint32_t rowOffset = tableSlotOffset + ((uint32_t)row * tableRowSize) +
            rowSlotOffset;
        if (rowOffset >= ROM_PAGE_SIZE)
        {
            return false;
        }

        volatile uint8_t* slotPtr = &(tablePtr[rowOffset]);
        uint8_t oldValue = *slotPtr;
        uint8_t oldSlot = oldValue & 0x7F;
        *slotPtr = (oldValue & 0x80) | ((oldSlot - baseSlot) & 0x7F);
    }

    // Store the save slot sectors
    if (requiredSectors > 0)
    {
        uint8_t lastMldSaveSector = (MLD_SECTORS_PER_SLOT * saveSlot) - 1;
        for (uint8_t sector = 0; sector < requiredSectors; ++sector)
        {
            ptr[MLD_HEADER_OFFSET + 3 + sector] = lastMldSaveSector--;
        }
    }

    // Slot zero is now the base slot
    ptr[MLD_HEADER_OFFSET] = 0;
    return true;
}

bool loadMldRomFile(File RomFile)
{
    // The Dandanator cartridge is loaded into the DivMMC RAM area
    if (RomFile)
    {
        size_t count = RomFile.readBytes((char *)divMmcRamArray[0],
            (RAM_PAGE_COUNT * RAM_PAGE_SIZE));
        if (count > 0)
        {
            mldPresent = true;
            divMmcState.extRamEnabled = false;
            romArrayPresent |= BANK_RAM;
            for (uint8_t i_ = 0; i_ < EXT_RAM_PAGE_COUNT; ++i_)
            {
                size_t blk_count_ = RomFile.readBytes((char *)divMmcExtRamArray[i_],
                    RAM_PAGE_SIZE);
                count += blk_count_;
                if (blk_count_ < RAM_PAGE_SIZE)
                {
                    break;
                }
            }
        }
        if (mldPresent)
        {
            // Relocate MLD slots as necessary - assume full ROM images are already
            // laid out from slot zero
            mldSlotCount = (count + ROM_PAGE_SIZE - 1) / ROM_PAGE_SIZE;
            if (mldSlotCount < MLD_MAX_SLOT_COUNT)
            {
                uint8_t headerSlot = mldFindHeaderSlot();
                if ((headerSlot != 0xFF) && !mldRelocateToSlotZero(headerSlot))
                {
                    mldPresent = false;
                    mldSlotCount = 0;
                }
            }
        }
        RomFile.close();
    }
    return mldPresent;
}

inline void mldClearCommand()
{
    mldPulseState = MLD_PULSE_IDLE;
    mldCmdOpcode = 0;
    mldCmdRepeat = 0;
}

inline void mldClearEepProgram()
{
    mldEepProgram = MLD_EEP_IDLE;
    mldEepSector = 0;
    mldEepProgramRemaining = 0;
    zxC3FlashState = ZXC3_FLASH_IDLE;
    zxC3FlashSetup = false;
    zxC3Write = false;
}

void mldPulseCommand(mld_pulse_state_t pulse, const uint32_t cycle)
{
    // The menu stack and scratch RAM are in the lower 16K, so its writes
    // must not complete a Dandanator pulse command left by the program.
    if (IS_ROM_PAGED(ROM_MENU) || mldCmdDisabled ||
        (mldEepProgram != MLD_EEP_IDLE))
    {
        mldClearCommand();
    } else {
        uint32_t timeout;
        if ((pulse == MLD_PULSE_FAST) ||
            (((pulse == MLD_PULSE_DATA1) ||
                (pulse == MLD_PULSE_DATA2)) && (mldCmdRepeat == 0)))
        {
            timeout = MLD_SPECIAL_TIMEOUT_CNT;
        } else {
            timeout = MLD_PULSE_TIMEOUT_CNT;
        }
        if ((cycle - mldPulseCycle) >= timeout)
        {
            switch (pulse)
            {
                case MLD_PULSE_COMMAND :
                    if ((mldCmdRepeat >= 40) && (mldCmdRepeat <= 49))
                    {
                        if (!mldCmdLocked || (mldCmdRepeat == 46))
                        {
                            mldCmdOpcode = mldCmdRepeat;
                            mldCmdRepeat = 0;
                            mldPulseState = MLD_PULSE_DATA1;
                            mldPulseCycle = cycle;
                        } else {
                            mldClearCommand();
                        }
                    } else {
                        uint8_t command = mldCmdRepeat;
                        mldClearCommand();
                        if ((command != 0) && !mldCmdLocked)
                        {
                            mldRunCommand(command);
                        }
                    }
                    break;
                case MLD_PULSE_DATA1 :
                    mldCmdData1 = mldCmdRepeat;
                    mldCmdRepeat = 0;
                    mldPulseState = MLD_PULSE_DATA2;
                    mldPulseCycle = cycle;
                    break;
                case MLD_PULSE_DATA2 :
                    mldCmdData2 = mldCmdRepeat;
                    mldCmdRepeat = 0;
                    mldPulseState = MLD_PULSE_FAST;
                    mldPulseCycle = cycle;
                    break;
                default :
                    mldClearCommand();
                    break;
            }
        }
    }
}

void mldRunCommand(uint8_t command)
{
    if (!mldCmdLocked || (command == 46))
    {
        if ((command >= 1) && (command <= 32))
        {
            // Bank select command
            updateMldSlotPtr(command);
        } else {
            switch (command)
            {
                case 33 :
                    // Page out command
                    updateMldSlotPtr(33);
                    break;
                case 34 :
                    // Page out and lock command
                    updateMldSlotPtr(33);
                    mldCmdLocked = true;
                    break;
                case 36 :
                    // Reset spectrum command
                    mldClearEepProgram();
                    mldPerformReset = true;
                    setState(STATE_RESET);
                    break;
                case 37 :
                    // Trigger NMI command
                    if (!nmiPending)
                    {
                        nmiPending = true;
                        digitalWriteFast(NMI_PIN, 1);
                    }
                    break;
                case 39 :
                    break;
                case 40 :
                    // "Fast" command
                    updateMldSlotPtr(mldCmdData1);
                    if ((mldCmdData2 & 0x08) != 0)
                    {
                        mldCmdDisabled = true;
                        mldCmdLocked = false;
                        mldClearEepProgram();
                    } else if ((mldCmdData2 & 0x04) != 0)
                    {
                        mldCmdLocked = true;
                    } else {
                        mldCmdLocked = false;
                    }
                    if ((mldCmdData2 & 0x02) != 0)
                    {
                        if (!nmiPending)
                        {
                            nmiPending = true;
                            digitalWriteFast(NMI_PIN, 1);
                        }
                    }
                    if ((mldCmdData2 & 0x01) != 0)
                    {
                        mldClearEepProgram();
                        mldPerformReset = true;
                        setState(STATE_RESET);
                    }
                    break;
                case 46 :
                    // Dandanator lock command
                    if (mldCmdData1 == mldCmdData2)
                    {
                        if (mldCmdData1 == 1)
                        {
                            mldCmdLocked = true;
                        } else if (mldCmdData1 == 16)
                        {
                            mldCmdLocked = false;
                            mldCmdDisabled = false;
                            mldClearEepProgram();
                        } else if (mldCmdData1 == 31)
                        {
                            mldCmdDisabled = true;
                            mldCmdLocked = false;
                            mldClearEepProgram();
                        }
                    }
                    break;
                case 48 :
                {
                    // Flash program command
                    if (mldCmdData2 < MLD_SECTOR_COUNT)
                    {
                        mldEepProgram = MLD_EEP_IDLE;
                        if (mldCmdData1 == 1)
                        {
                            mldEepProgram = MLD_EEP_PROGRAM_BYTE;
                            mldEepProgramRemaining = 1;
                        } else if (mldCmdData1 == 16)
                        {
                            mldEepProgram = MLD_EEP_ERASE_SECTOR;
                            mldEepProgramRemaining = 0;
                        } else if (mldCmdData1 == 32)
                        {
                            mldEepProgram = MLD_EEP_PROGRAM_SECTOR;
                            mldEepProgramRemaining = 4096;
                        }
                        if (mldEepProgram != MLD_EEP_IDLE)
                        {
                            zxC3Write = true;
                            mldEepSector = mldCmdData2;
                            updateMldSlotPtr((mldEepSector >> 2) + 1);
                        } else {
                            mldClearEepProgram();
                        }
                    } else {
                        mldClearEepProgram();
                    }
                    break;
                }
                default :
                    break;
            }
        }
    }
}

inline __attribute__((always_inline)) volatile uint8_t* mldBankPtr(uint8_t page)
{
    return (page < RAM_PAGE_COUNT) ? divMmcRamArray[page] :
        divMmcExtRamArray[page - RAM_PAGE_COUNT];
}

void updateMldSlotPtr(uint8_t slot)
{
    if (slot == 35)
    {
        slot = mldPreviousSlot;
    }
    if ((slot >= 1) && (slot <= MLD_MAX_SLOT_COUNT))
    {
        uint8_t page = (slot - 1) << 1;
        if (page < MLD_MAX_PAGE_COUNT)
        {
            if (slot != mldCurrentSlot)
            {
                mldPreviousSlot = mldCurrentSlot;
                mldCurrentSlot = slot;
            }
            zxC2RomBank = page;
            PAGE_IN_ROM(ROM_MLD);
            // Switching banks in the active cartridge changes only the bytes
            // behind ROMCS. Keep the current physical IF1 gate and ROM select.
            if ((romSelected == ROM_MLD) && romEnabled &&
                (romArrayPresent & BANK_RAM) && IS_ROM_HIGHEST(ROM_MLD))
            {
                romPtr = mldBankPtr(page);
                return;
            }
        }
    } else if (slot == 33)
    {
        if (mldCurrentSlot != 33)
        {
            mldPreviousSlot = mldCurrentSlot;
            mldCurrentSlot = 33;
        }
        PAGE_OUT_ROM(ROM_MLD);
    }
    updateRomIndex(true);
}

