// File management is offered only from the main menu, where the HTTP server
// and file manager can share the DivMMC work buffers and filesystem handles.
FsVolume* menuStorageVolume()
{
    return ((fileManagerEnabled && fileManagerState.usb) ? &usbFs.mscfs : &SD.sdfs);
}

bool menuStorageIsActive()
{
    return fileManagerEnabled;
}

bool menuStorageReady(bool usb)
{
    return (usb ? (bool)usbFs : (sdCardPresent && beginSdfsSd()));
}

void menuStorageClose()
{
    if (fileManagerEnabled)
    {
        fileOperations.close();
        strcpy(menuBrowserPath, fileManagerState.browserPath);
        fileManagerEnabled = false;
        menuResetBrowserPage();
    }
}

void menuStorageBegin()
{
    // Release the HTTP server before reusing its buffers.
    httpStopServer();
    memset(&fileManagerState, 0, sizeof(fileManagerState));
    strcpy(fileManagerState.browserPath, menuBrowserPath);
    strcpy(fileManagerState.otherPath, "/");
    strcpy(menuBrowserPath, "/");
    fileManagerState.generation = usbFsGeneration;
    fileManagerEnabled = true;
    menuResetBrowserPage();
    menuCurrent = MENU_TYPE_BROWSER;
    if (!usbEnabled)
    {
        usbHost.begin();
        usbKeyboard.attachPress(usbKeyboardPressed);
        usbKeyboard.attachRelease(usbKeyboardReleased);
        usbEnabled = true;
    }
}

char* menuStorageControls(char* ptr)
{
    ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_SD, ptr,
        MENU_STRINGS[STRING_FILE_MANAGER_SD], !fileManagerState.usb);
    if (usbFs)
    {
        ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_USB, ptr,
            MENU_STRINGS[STRING_FILE_MANAGER_USB], fileManagerState.usb);
    }
    ptr = menuInsertBack(MENU_ACTION_FILE_MANAGER,
        (fileManagerState.pending != FILE_NONE ? FM_CANCEL : FM_EXIT), ptr,
        (fileManagerState.pending != FILE_NONE ?
            MENU_STRINGS[STRING_FILE_MANAGER_CANCEL] :
            MENU_STRINGS[STRING_FILE_MANAGER_EXIT]));
    if (fileManagerState.message)
    {
        ptr = menuInsertSetting(MENU_ACTION_SETTING, SETTING_ACTION_NO_OP, ptr,
            fileManagerState.message, 0);
    }
    return ptr;
}

// Keep storage menu rendering in flash to leave instruction RAM available for bus handling.
FLASHMEM __attribute__((noinline)) char* menuStorageProgressMenu(char* ptr, bool finished)
{
    // Display the progress status
    // Let every status row return to the browser once the operation has ended.
    menu_action_t action = (finished ? MENU_ACTION_FILE_MANAGER : MENU_ACTION_SETTING);
    uint32_t index = (finished ? (uint32_t)FM_CANCEL : (uint32_t)SETTING_ACTION_NO_OP);
    char label[MENU_STR_LEN + 1];
    char kilobytes[MENU_KILOBYTE_TEXT_SIZE];
    menu_string_t status = ((httpWorkspace.phase != FILE_DONE) ?
        (httpWorkspace.phase == FILE_ROLLBACK ?
            STRING_FILE_MANAGER_CLEANING : STRING_FILE_MANAGER_WORKING) :
        (httpWorkspace.aborted ? STRING_FILE_MANAGER_STOPPED :
            (httpWorkspace.failed ? STRING_FILE_MANAGER_FAILED : STRING_FILE_MANAGER_DONE)));
    menuFormatKilobytes(kilobytes, sizeof(kilobytes), httpWorkspace.bytes);
    menu_string_t operation = ((fileManagerState.pending == FILE_COPY) ?
        (fileManagerState.contents ? STRING_FILE_MANAGER_COPY_CONTENTS : STRING_FILE_MANAGER_COPY) :
        (fileManagerState.pending == FILE_MOVE) ?
            (fileManagerState.contents ? STRING_FILE_MANAGER_MOVE_CONTENTS : STRING_FILE_MANAGER_MOVE) :
            STRING_FILE_MANAGER_DELETE);
    menu_string_t direction = ((fileManagerState.pending == FILE_DELETE) ?
        STRING_FILE_MANAGER_CURRENT : (fileManagerState.sourceUsb ?
            (fileManagerState.usb ?
                STRING_FILE_MANAGER_USB_TO_USB : STRING_FILE_MANAGER_USB_TO_SD) :
            (fileManagerState.usb ?
                STRING_FILE_MANAGER_SD_TO_USB : STRING_FILE_MANAGER_SD_TO_SD)));
    snprintf(label, sizeof(label), MENU_STRINGS[STRING_FILE_MANAGER_PROGRESS],
        MENU_STRINGS[direction], MENU_STRINGS[operation], MENU_STRINGS[status]);
    ptr = menuInsertSetting(action, index, ptr, label, 0);
    snprintf(label, sizeof(label), MENU_STRINGS[STRING_FILE_MANAGER_COUNTS],
        (unsigned long)httpWorkspace.entries, kilobytes);
    ptr = menuInsertSetting(action, index, ptr, label, 0);
    if (fileManagerState.pending != FILE_DELETE)
    {
        snprintf(label, sizeof(label), MENU_STRINGS[STRING_FILE_MANAGER_IGNORED],
            (unsigned long)httpWorkspace.ignored);
        ptr = menuInsertSetting(action, index, ptr, label, 0);
    }

    // Display the file
    *ptr++ = CHAR_BORDER;
    ptr = menuInsertExpandedFile(action, ICON_TYPE_NONE, index, ptr, httpWorkspace.tree.path);
    if (fileManagerState.message)
    {
        ptr = menuInsertSetting(action, index, ptr, fileManagerState.message, 0);
    }
    return ptr;
}

FLASHMEM __attribute__((noinline)) char* menuStorageCreateMediaMenu(char* ptr)
{
    ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_CREATE_TAP, ptr,
        MENU_STRINGS[STRING_CREATE_TAP], 0);
    ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_CREATE_MDR, ptr,
        MENU_STRINGS[STRING_CREATE_MDR], 0);
    ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_CREATE_FDD_180, ptr,
        MENU_STRINGS[STRING_CREATE_FDD_180], 0);
    ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_CREATE_FDD_720, ptr,
        MENU_STRINGS[STRING_CREATE_FDD_720], 0);
    return ptr;
}

FLASHMEM __attribute__((noinline)) char* menuStorageDeleteMenu(char* ptr)
{
    ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_CONFIRM_DELETE, ptr,
        MENU_STRINGS[STRING_FILE_MANAGER_CONFIRM_DELETE], 0);
    return ptr;
}

FLASHMEM __attribute__((noinline)) char* menuStoragePasteMenu(char* ptr)
{
    ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_PASTE, ptr,
        (fileManagerState.pending == FILE_COPY) ?
            MENU_STRINGS[STRING_FILE_MANAGER_COPY_HERE] :
            MENU_STRINGS[STRING_FILE_MANAGER_MOVE_HERE], 0);
    ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_OVERWRITE, ptr,
        MENU_STRINGS[STRING_FILE_MANAGER_OVERWRITE], fileManagerState.overwrite);
    if (fileManagerState.copyName[0])
    {
        ptr = menuInsertSetting(MENU_ACTION_SETTING, SETTING_ACTION_NO_OP, ptr,
            fileManagerState.copyName, 0);
    }
    *ptr++ = CHAR_BORDER;
    ptr = menuInsertExpandedFile(MENU_ACTION_SETTING, ICON_TYPE_NONE,
        SETTING_ACTION_NO_OP, ptr, httpURLPath);
    return ptr;
}

FLASHMEM __attribute__((noinline)) char* menuStorageActionsMenu(char* ptr)
{
    FsFile selection = menuStorageVolume()->open(menuBrowserPath, O_RDONLY);
    bool directory = selection.isDirectory();
    bool file = (selection && !directory);
    selection.close();
    if (strcmp(menuBrowserPath, "/") != 0)
    {
        if (file)
        {
            ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_RENAME, ptr,
                MENU_STRINGS[STRING_FILE_MANAGER_RENAME], 0);
        }
        ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_COPY, ptr,
            MENU_STRINGS[STRING_FILE_MANAGER_COPY], 0);
        if (file)
        {
            ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_COPY_RENAME, ptr,
                MENU_STRINGS[STRING_FILE_MANAGER_COPY_RENAME], 0);
        }
        ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_MOVE, ptr,
            MENU_STRINGS[STRING_FILE_MANAGER_MOVE], 0);
    }
    if (directory)
    {
        ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_COPY_CONTENTS, ptr,
            MENU_STRINGS[STRING_FILE_MANAGER_COPY_CONTENTS], 0);
        ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_MOVE_CONTENTS, ptr,
            MENU_STRINGS[STRING_FILE_MANAGER_MOVE_CONTENTS], 0);
    }
    ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_OVERWRITE, ptr,
        MENU_STRINGS[STRING_FILE_MANAGER_OVERWRITE], fileManagerState.overwrite);
    if (strcmp(menuBrowserPath, "/") != 0)
    {
        ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_DELETE, ptr,
            MENU_STRINGS[STRING_FILE_MANAGER_DELETE], 0);
    }
    if (directory && !fileManagerState.usb)
    {
        ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_CREATE_MEDIA, ptr,
            MENU_STRINGS[STRING_CREATE_MEDIA], 0);
    }
    return ptr;
}

FLASHMEM __attribute__((noinline)) char* menuStorageMenu(char* ptr)
{
    bool progress = (menuCurrent == MENU_TYPE_FILE_PROGRESS);
    bool finished = (progress && (httpWorkspace.phase == FILE_DONE));
    ptr = menuInsertBack(MENU_ACTION_FILE_MANAGER,
        (progress ? FM_CANCEL : FM_BACK), ptr,
        (finished ? MENU_STRINGS[STRING_CANCEL] :
            MENU_STRINGS[STRING_FILE_MANAGER_CANCEL]));
    switch (menuCurrent)
    {
        case MENU_TYPE_FILE_PROGRESS :
            ptr = menuStorageProgressMenu(ptr, finished);
            break;
        case MENU_TYPE_CREATE_MEDIA :
            ptr = menuStorageCreateMediaMenu(ptr);
            break;
        case MENU_TYPE_FILE_DELETE :
            ptr = menuStorageDeleteMenu(ptr);
            break;
        default :
            if (fileManagerState.pending != FILE_NONE)
            {
                ptr = menuStoragePasteMenu(ptr);
            } else {
                ptr = menuStorageActionsMenu(ptr);
            }
            break;
    }
    if (fileManagerState.message && !progress)
    {
        ptr = menuInsertSetting(MENU_ACTION_SETTING, SETTING_ACTION_NO_OP, ptr,
            fileManagerState.message, 0);
    }
    return ptr;
}

FLASHMEM __attribute__((noinline)) char* menuStorageInputMenu(char* ptr)
{
    ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_INPUT_CANCEL, ptr,
        MENU_STRINGS[fileManagerState.inputAction == FM_SAVE_CONFIG ? STRING_ENTER_CONFIG_NAME :
            (fileManagerState.inputFileName ? STRING_ENTER_FILE_NAME : STRING_ENTER_VOLUME_NAME)], 0);
    // The ROM plots its editable row from MEM_INPUT, leaving the prompt intact.
    ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_INPUT_DONE, ptr, "", 0);
    ptr = menuInsertSpacer(ptr);
    ptr = menuInsertSetting(MENU_ACTION_SETTING, SETTING_ACTION_NO_OP, ptr,
        MENU_STRINGS[STRING_TEXT_INPUT_HELP], 0);
    if (fileManagerState.message)
    {
        ptr = menuInsertSetting(MENU_ACTION_SETTING, SETTING_ACTION_NO_OP, ptr,
            fileManagerState.message, 0);
    }
    return ptr;
}

FLASHMEM void menuStorageInputBegin(bool fileName)
{
    fileManagerState.inputFileName = fileName;
    menuTxtPtr[MEM_INPUT] = CHAR_BORDER;
    menuTxtPtr[MEM_INPUT + 1] = '|';
    menuTxtPtr[MEM_INPUT + 2] = 0;
    menuTxtPtr[MEM_INPUT_LEN] = 0;
    menuTxtPtr[MEM_INPUT_MAX] = (fileName ? ROM_NAME_LEN :
        (fileManagerState.mediaType == FM_CREATE_MDR ? 10 : 11));
    menuTxtPtr[MEM_INPUT_KIND] = fileName;
    menuCurrent = MENU_TYPE_TEXT_INPUT;
}

FLASHMEM void menuStorageSaveConfiguration()
{
    // Commit menu edits before copying the current configuration into a named preset.
    menuSaveConfiguration();
    menuStorageBegin();
    fileManagerState.inputAction = FM_SAVE_CONFIG;
    strcpy(httpURLPath, ZXTEENSY_CFG_PATH);
    strcpy(menuBrowserPath, "/ZXTEENSY/CONFIGS");
    menuStorageInputBegin(true);
}

// Match Interface 1's end-around-carry checksum, where FF represents zero.
FLASHMEM uint8_t menuMediaChecksum(const uint8_t* data, size_t length)
{
    uint32_t sum = 0;
    for (size_t index = 0; index < length; ++index)
    {
        sum += data[index];
    }
    return sum % 255;
}

FLASHMEM __attribute__((noinline)) bool menuCreateMicrodriveImage(FsFile& file, const char* volume)
{
    uint8_t* sector = httpPacketBuffer;
    memset(sector, 0, 543);
    sector[0] = 1;
    memset(sector + 4, ' ', 10);
    memcpy(sector + 4, volume, strlen(volume));
    // Leave EOF clear and record length zero so every new sector is free to use.
    // NOTE: FORMAT's EOF test records would mark the entire cartridge unusable.
    bool success = true;
    for (unsigned number = 254; success && (number > 0); --number)
    {
        sector[1] = number;
        sector[14] = menuMediaChecksum(sector, 14);
        success = (file.write(sector, 543) == 543);
#ifdef HDMI_CDC_OUTPUT
        hdmiSubLoop();
#endif
    }
    if (success)
    {
        sector[0] = 0; // Leave the new cartridge writable.
        success = (file.write(sector, 1) == 1);
    }
    return success;
}

FLASHMEM __attribute__((noinline)) bool menuCreateFloppyImage(FsFile& file, const char* volume, bool large)
{
    const uint8_t cylinders = (large ? 80 : 40);
    const uint8_t heads = (large ? 2 : 1);
    uint8_t* buffer = httpPacketBuffer;
    memset(buffer, 0, 256);
    memcpy(buffer, "MV - CPCEMU Disk-File\r\nDisk-Info\r\n", 34);
    memset(buffer + 34, ' ', 14);
    memcpy(buffer + 34, "ZXTeensyIF1", 11);
    buffer[48] = cylinders;
    buffer[49] = heads;
    buffer[50] = 0;
    buffer[51] = 19; // 256-byte track header followed by nine 512-byte sectors.
    bool success = (file.write(buffer, 256) == 256);
    for (uint8_t cylinder = 0; success && (cylinder < cylinders); ++cylinder)
    {
        for (uint8_t head = 0; success && (head < heads); ++head)
        {
            memset(buffer, 0, 256);
            memcpy(buffer, "Track-Info\r\n", 12);
            buffer[16] = cylinder;
            buffer[17] = head;
            buffer[20] = 2;
            buffer[21] = 9;
            buffer[22] = 82;
            buffer[23] = 0xE5;
            for (uint8_t sector = 0; sector < 9; ++sector)
            {
                uint8_t* descriptor = buffer + 24 + sector * 8;
                descriptor[0] = cylinder;
                descriptor[1] = head;
                descriptor[2] = sector + 1;
                descriptor[3] = 2;
            }
            success = (file.write(buffer, 256) == 256);
            for (uint8_t sector = 0; success && (sector < 9); ++sector)
            {
                memset(buffer, 0xE5, 512);
                if ((cylinder == 0) && (head == 0) && (sector == 0))
                {
                    // Describe a non-bootable +3/PCW data disk, as in CPM/make_floppy.py.
                    const uint8_t specification[] = { (uint8_t)(large ? 3 : 0),
                        (uint8_t)(large ? 129 : 0), cylinders, 9, 2, 1,
                        (uint8_t)(large ? 4 : 3), (uint8_t)(large ? 4 : 2), 42, 82 };
                    memset(buffer, 0, 16);
                    memcpy(buffer, specification, sizeof(specification));
                    uint8_t sum = 0;
                    for (size_t index = 0; index < 512; ++index)
                    {
                        sum += buffer[index];
                    }
                    buffer[15] = 0 - sum;
                } else if ((cylinder * heads + head == 1) && (sector == 0))
                {
                    // Store the CP/M Plus volume label in the first directory entry.
                    memset(buffer, 0, 32);
                    buffer[0] = 0x20;
                    memset(buffer + 1, ' ', 11);
                    for (size_t index = 0; volume[index]; ++index)
                    {
                        buffer[index + 1] = toupper(volume[index]);
                    }
                    buffer[12] = 1;
                }
                success = (file.write(buffer, 512) == 512);
#ifdef HDMI_CDC_OUTPUT
                hdmiSubLoop();
#endif
            }
        }
    }
    return success;
}

FLASHMEM bool menuMediaNameValid(const char* name, size_t maximum, bool fileName)
{
    size_t length = strnlen(name, maximum + 1);
    bool valid = ((length > 0) && (length <= maximum));
    for (size_t index = 0; valid && (index < length); ++index)
    {
        char value = name[index];
        valid = (((value >= 'a') && (value <= 'z')) ||
            ((value >= 'A') && (value <= 'Z')) || ((value >= '0') && (value <= '9')) ||
            (value == ' ') || (value == '-') || (value == '_') || (fileName && (value == '.')));
    }
    return (valid && (name[0] != ' ') && (name[0] != '.') &&
        (name[length - 1] != ' ') && (name[length - 1] != '.'));
}

FLASHMEM __attribute__((noinline)) void menuCreateMedia()
{
    file_manager_state_t& state = fileManagerState;
    const char* name = menuTxtPtr + MEM_INPUT + 1;
    const char* extension = (state.mediaType == FM_CREATE_TAP ? ".tap" :
        (state.mediaType == FM_CREATE_MDR ? ".mdr" : ".dsk"));
    const char* suffix = strrchr(name, '.');
    int length = snprintf(httpURLPath, MAX_PATH, "%s%s%s%s", menuBrowserPath,
        strcmp(menuBrowserPath, "/") ? "/" : "", name,
        (suffix && !stricmp(suffix, extension) ? "" : extension));
    state.message = MENU_STRINGS[STRING_FILE_MANAGER_INVALID_PATH];
    if (!state.usb && (length > 0) && (length < MAX_PATH) && httpPathIsCanonical(httpURLPath))
    {
        state.message = MENU_STRINGS[STRING_FILE_MANAGER_DISCONNECTED];
        if (menuStorageReady(false))
        {
            FsFile directory = SD.sdfs.open(menuBrowserPath, O_RDONLY);
            bool validDirectory = directory.isDirectory();
            directory.close();
            state.message = MENU_STRINGS[STRING_FILE_MANAGER_INVALID_PATH];
            if (validDirectory)
            {
                state.message = MENU_STRINGS[STRING_FILE_MANAGER_EXISTS];
                if (!SD.sdfs.exists(httpURLPath))
                {
                    state.message = MENU_STRINGS[STRING_MEDIA_FAILED];
                    // Exclusive creation also protects against a file appearing after the check.
                    FsFile file = SD.sdfs.open(httpURLPath, O_WRONLY | O_CREAT | O_EXCL);
                    if (file)
                    {
                        // Leave a new TAP empty so recordings can append their own blocks.
                        bool success = (state.mediaType == FM_CREATE_TAP);
                        if (state.mediaType == FM_CREATE_MDR)
                        {
                            success = menuCreateMicrodriveImage(file, state.volumeName);
                        } else if ((state.mediaType == FM_CREATE_FDD_180) ||
                            (state.mediaType == FM_CREATE_FDD_720))
                        {
                            success = menuCreateFloppyImage(file, state.volumeName,
                                state.mediaType == FM_CREATE_FDD_720);
                        }
                        success = file.sync() && success;
                        file.close();
                        if (success)
                        {
                            state.message = MENU_STRINGS[STRING_MEDIA_CREATED];
                        } else {
                            SD.sdfs.remove(httpURLPath);
                        }
                    }
                }
            }
        }
    }
    menuResetBrowserPage();
    menuCurrent = MENU_TYPE_FILE_ACTIONS;
}

FLASHMEM __attribute__((noinline)) void menuStorageRename()
{
    file_manager_state_t& state = fileManagerState;
    const char* name = menuTxtPtr + MEM_INPUT + 1;
    const char* separator = strrchr(menuBrowserPath, '/');
    size_t parentLength = (separator ? separator - menuBrowserPath : 0);
    int length = snprintf(httpURLPath, MAX_PATH, "%.*s/%s",
        (int)parentLength, menuBrowserPath, name);
    state.message = MENU_STRINGS[STRING_FILE_MANAGER_INVALID_PATH];
    if ((state.pending == FILE_NONE) && menuMediaNameValid(name, ROM_NAME_LEN, true) &&
        separator && (separator[1] != 0) && (length > 0) && (length < MAX_PATH) &&
        httpPathIsCanonical(menuBrowserPath) && httpPathIsCanonical(httpURLPath))
    {
        state.message = MENU_STRINGS[STRING_FILE_MANAGER_DISCONNECTED];
        if (menuStorageReady(state.usb) && (!state.usb || (state.sourceGeneration == usbFsGeneration)))
        {
            FsVolume* volume = menuStorageVolume();
            FsFile selection = volume->open(menuBrowserPath, O_RDONLY);
            bool file = (selection && !selection.isDirectory());
            // Release the old directory entry before the filesystem renames it.
            selection.close();
            state.message = MENU_STRINGS[STRING_FILE_MANAGER_RENAME_FAILED];
            if (file)
            {
                if (strcmp(menuBrowserPath, httpURLPath) == 0)
                {
                    state.message = MENU_STRINGS[STRING_FILE_MANAGER_RENAMED];
                } else {
                    state.message = MENU_STRINGS[STRING_FILE_MANAGER_EXISTS];
                    if (!volume->exists(httpURLPath))
                    {
                        state.message = MENU_STRINGS[STRING_FILE_MANAGER_RENAME_FAILED];
                        if (volume->rename(menuBrowserPath, httpURLPath))
                        {
                            strcpy(menuBrowserPath, httpURLPath);
                            state.message = MENU_STRINGS[STRING_FILE_MANAGER_RENAMED];
                        }
                    }
                }
            }
        }
    }
    menuResetBrowserPage();
    menuCurrent = MENU_TYPE_FILE_ACTIONS;
}

FLASHMEM __attribute__((noinline)) void menuStorageStart(bool remove)
{
    file_manager_state_t& state = fileManagerState;
    bool configuration = (state.inputAction == FM_SAVE_CONFIG);
    if (remove)
    {
        state.copyName[0] = 0;
        strcpy(httpURLPath, menuBrowserPath);
        state.sourceUsb = state.usb;
        state.sourceGeneration = usbFsGeneration;
        state.pending = FILE_DELETE;
        menuUpdateBrowserPath(BROWSER_PARENT_INDEX);
    }
    bool ready = (menuStorageReady(state.usb) && menuStorageReady(state.sourceUsb) &&
        (!state.sourceUsb || (state.sourceGeneration == usbFsGeneration)));
    FsVolume* source = (state.sourceUsb ? &usbFs.mscfs : &SD.sdfs);
    FsVolume* destination = menuStorageVolume();
    if (ready)
    {
        const char* separator = strrchr(httpURLPath, '/');
        const char* name = (state.copyName[0] ? state.copyName : (separator ? separator + 1 : ""));
        int length = snprintf(httpWorkspace.destinationRoot, MAX_PATH, "%s%s%s",
            menuBrowserPath, (!state.contents && strcmp(menuBrowserPath, "/") ? "/" : ""),
            (!state.contents ? name : ""));
        bool valid = ((length > 0) && (length < MAX_PATH) &&
            httpPathIsCanonical(httpWorkspace.destinationRoot) &&
            httpPathIsCanonical(httpURLPath) && (state.contents || (strcmp(httpURLPath, "/") != 0)));
        if (!remove && (source == destination))
        {
            valid = (valid && (stricmp(httpURLPath, httpWorkspace.destinationRoot) != 0) &&
                !httpPathIsDescendant(httpWorkspace.destinationRoot, httpURLPath) &&
                !httpPathIsDescendant(httpURLPath, httpWorkspace.destinationRoot));
        }
        state.message = MENU_STRINGS[STRING_FILE_MANAGER_INVALID_PATH];
        if (valid)
        {
            bool directory = (!configuration || destination->exists(menuBrowserPath) ||
                destination->mkdir(menuBrowserPath));
            if (directory)
            {
                state.message = MENU_STRINGS[STRING_FILE_MANAGER_EXISTS];
                if (!configuration || !destination->exists(httpWorkspace.destinationRoot))
                {
                    state.message = 0;
                    fileOperations.begin(httpWorkspace, source, httpURLPath, destination,
                        state.pending, -1, false, !configuration, !remove && state.contents, state.overwrite);
                    state.lastRedraw = millis();
                    menuCurrent = MENU_TYPE_FILE_PROGRESS;
                }
            }
        }
    } else {
        state.message = MENU_STRINGS[STRING_FILE_MANAGER_DISCONNECTED];
    }
    if (menuCurrent != MENU_TYPE_FILE_PROGRESS)
    {
        if (remove || configuration)
        {
            state.pending = FILE_NONE;
        }
        menuResetBrowserPage();
        if (configuration)
        {
            menuStorageInputBegin(true);
        } else {
            menuCurrent = MENU_TYPE_BROWSER;
        }
    }
}

FLASHMEM void menuStorageCopyRename()
{
    file_manager_state_t& state = fileManagerState;
    const char* name = menuTxtPtr + MEM_INPUT + 1;
    const char* suffix = strrchr(name, '.');
    bool configuration = (state.inputAction == FM_SAVE_CONFIG);
    snprintf(state.copyName, sizeof(state.copyName), "%s%s", name,
        (configuration && (!suffix || stricmp(suffix, ".cfg")) ? ".CFG" : ""));
    state.pending = FILE_COPY;
    state.sourceUsb = state.usb;
    state.contents = false;
    if (configuration)
    {
        menuStorageStart(false);
    } else {
        // Keep the source and new filename while the browser chooses a destination.
        strcpy(httpURLPath, menuBrowserPath);
        menuStartBrowser();
        menuResetBrowserPage();
        menuCurrent = MENU_TYPE_BROWSER;
    }
}

FLASHMEM __attribute__((noinline)) void menuStorageSelect(uint32_t action)
{
    file_manager_state_t& state = fileManagerState;
    state.message = 0;
    switch (action)
    {
        case FM_SD :
        case FM_USB :
            if (((action == FM_SD) || usbFs) && (state.usb != (action == FM_USB)))
            {
                char path[MAX_PATH];
                strcpy(path, menuBrowserPath);
                strcpy(menuBrowserPath, state.otherPath);
                strcpy(state.otherPath, path);
                state.usb = (action == FM_USB);
                menuResetBrowserPage();
            }
            break;
        case FM_CURRENT :
            menuCurrent = MENU_TYPE_FILE_ACTIONS;
            break;
        case FM_CREATE_MEDIA :
            if (!state.usb && (state.pending == FILE_NONE))
            {
                menuCurrent = MENU_TYPE_CREATE_MEDIA;
            }
            break;
        case FM_CREATE_MDR :
        case FM_CREATE_FDD_180 :
        case FM_CREATE_FDD_720 :
        case FM_CREATE_TAP :
            if (!state.usb && (state.pending == FILE_NONE))
            {
                state.mediaType = action;
                state.inputAction = FM_CREATE_MEDIA;
                menuStorageInputBegin(action == FM_CREATE_TAP);
            }
            break;
        case FM_RENAME :
        case FM_COPY_RENAME :
            if ((state.pending == FILE_NONE) && menuStorageReady(state.usb))
            {
                FsFile selection = menuStorageVolume()->open(menuBrowserPath, O_RDONLY);
                bool file = (selection && !selection.isDirectory());
                selection.close();
                if (file)
                {
                    state.inputAction = action;
                    state.sourceGeneration = usbFsGeneration;
                    menuStorageInputBegin(true);
                }
            }
            break;
        case FM_INPUT_CANCEL :
            if (state.inputAction == FM_SAVE_CONFIG)
            {
                menuStorageClose();
                menuCurrent = MENU_TYPE_SETTINGS;
            } else {
                menuCurrent = ((state.inputAction == FM_RENAME) || (state.inputAction == FM_COPY_RENAME) ?
                    MENU_TYPE_FILE_ACTIONS : MENU_TYPE_CREATE_MEDIA);
            }
            break;
        case FM_INPUT_DONE :
        {
            const char* name = menuTxtPtr + MEM_INPUT + 1;
            if (menuMediaNameValid(name, menuTxtPtr[MEM_INPUT_MAX], state.inputFileName))
            {
                if (state.inputFileName)
                {
                    if (state.inputAction == FM_RENAME)
                    {
                        menuStorageRename();
                    } else if ((state.inputAction == FM_COPY_RENAME) || (state.inputAction == FM_SAVE_CONFIG))
                    {
                        menuStorageCopyRename();
                    } else {
                        menuCreateMedia();
                    }
                } else {
                    strcpy(state.volumeName, name);
                    menuStorageInputBegin(true);
                }
            } else {
                state.message = MENU_STRINGS[STRING_MEDIA_INVALID_NAME];
                menuStorageInputBegin(state.inputFileName);
            }
            break;
        }
        case FM_COPY :
        case FM_MOVE :
        case FM_COPY_CONTENTS :
        case FM_MOVE_CONTENTS :
            // Remember the source while the browser chooses its destination.
            strcpy(httpURLPath, menuBrowserPath);
            state.copyName[0] = 0;
            state.inputAction = action;
            state.sourceUsb = state.usb;
            state.sourceGeneration = usbFsGeneration;
            state.pending = ((action == FM_COPY) || (action == FM_COPY_CONTENTS) ? FILE_COPY : FILE_MOVE);
            state.contents = ((action == FM_COPY_CONTENTS) || (action == FM_MOVE_CONTENTS));
            menuStartBrowser();
            menuResetBrowserPage();
            menuCurrent = MENU_TYPE_BROWSER;
            break;
        case FM_OVERWRITE :
            state.overwrite = !state.overwrite;
            break;
        case FM_DELETE :
            state.contents = false;
            menuCurrent = MENU_TYPE_FILE_DELETE;
            break;
        case FM_CONFIRM_DELETE :
            menuStorageStart(true);
            break;
        case FM_PASTE :
            menuStorageStart(false);
            break;
        case FM_BACK :
            if ((menuCurrent == MENU_TYPE_FILE_DELETE) || (menuCurrent == MENU_TYPE_CREATE_MEDIA))
            {
                menuCurrent = MENU_TYPE_FILE_ACTIONS;
            } else {
                menuStartBrowser();
                menuCurrent = MENU_TYPE_BROWSER;
            }
            break;
        case FM_CANCEL :
            if ((menuCurrent == MENU_TYPE_FILE_PROGRESS) && (httpWorkspace.phase != FILE_DONE))
            {
                fileOperations.cancel(httpWorkspace);
            } else {
                if (state.inputAction == FM_SAVE_CONFIG)
                {
                    menuStorageClose();
                    menuCurrent = MENU_TYPE_SETTINGS;
                } else {
                    state.pending = FILE_NONE;
                    state.copyName[0] = 0;
                    menuResetBrowserPage();
                    menuCurrent = MENU_TYPE_BROWSER;
                }
            }
            break;
        case FM_EXIT :
            menuStorageClose();
            menuCurrent = menuTopMenu;
            break;
    }
}

void menuStorageOnTick()
{
    if (fileManagerEnabled)
    {
        file_manager_state_t& state = fileManagerState;
        bool changed = (state.generation != usbFsGeneration);
        if (menuCurrent == MENU_TYPE_FILE_PROGRESS)
        {
            if (httpWorkspace.phase != FILE_DONE)
            {
                if (((state.usb || state.sourceUsb) && changed) ||
                    !menuStorageReady(state.usb) || !menuStorageReady(state.sourceUsb))
                {
                    // Never resume a job against a replacement drive in the same USB slot.
                    state.message = MENU_STRINGS[STRING_FILE_MANAGER_DRIVE_DISCONNECTED];
                    fileOperations.disconnect(httpWorkspace,
                        (state.usb || state.sourceUsb) && (changed || !usbFs) ?
                        &usbFs.mscfs : (FsVolume*)&SD.sdfs);
                }
                fileOperations.step(httpWorkspace, httpPacketBuffer, HTTP_COPY_BLOCK_SIZE);
                if ((httpWorkspace.phase == FILE_DONE) || (millis() - state.lastRedraw >= 500))
                {
                    state.lastRedraw = millis();
                    menuRedraw = true;
                }
            }
        } else if (changed)
        {
            state.generation = usbFsGeneration;
            state.message = (usbFs ? 0 : MENU_STRINGS[STRING_FILE_MANAGER_USB_DISCONNECTED]);
            if (state.usb)
            {
                strcpy(menuBrowserPath, "/");
                menuResetBrowserPage();
                menuCurrent = MENU_TYPE_BROWSER;
            }
            if (menuCurrent != MENU_TYPE_TEXT_INPUT)
            {
                menuRedraw = true;
            }
        }
#ifdef HDMI_CDC_OUTPUT
        // Drain captured video between storage steps, once filesystem work is complete.
        hdmiSubLoop();
#endif
    }
}
