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

// Keep menu rendering in instruction RAM when called by menuGenerate.
FLASHMEM __attribute__((noinline)) char* menuStorageMenu(char* ptr)
{
    bool progress = (menuCurrent == MENU_TYPE_FILE_PROGRESS);
    bool finished = (progress && (httpWorkspace.phase == FILE_DONE));
    ptr = menuInsertBack(MENU_ACTION_FILE_MANAGER,
        (progress ? FM_CANCEL : FM_BACK), ptr,
        (finished ? MENU_STRINGS[STRING_CANCEL] :
            MENU_STRINGS[STRING_FILE_MANAGER_CANCEL]));
    if (progress)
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
    } else if (menuCurrent == MENU_TYPE_FILE_DELETE)
    {
        ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_CONFIRM_DELETE, ptr,
            MENU_STRINGS[STRING_FILE_MANAGER_CONFIRM_DELETE], 0);
    } else if (fileManagerState.pending != FILE_NONE)
    {
        ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_PASTE, ptr,
            (fileManagerState.pending == FILE_COPY) ?
                MENU_STRINGS[STRING_FILE_MANAGER_COPY_HERE] :
                MENU_STRINGS[STRING_FILE_MANAGER_MOVE_HERE], 0);
        ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_OVERWRITE, ptr,
            MENU_STRINGS[STRING_FILE_MANAGER_OVERWRITE], fileManagerState.overwrite);
        *ptr++ = CHAR_BORDER;
        ptr = menuInsertExpandedFile(MENU_ACTION_SETTING, ICON_TYPE_NONE,
            SETTING_ACTION_NO_OP, ptr, httpURLPath);
    } else {
        FsFile selection = menuStorageVolume()->open(menuBrowserPath, O_RDONLY);
        bool directory = selection.isDirectory();
        selection.close();
        if (strcmp(menuBrowserPath, "/") != 0)
        {
            ptr = menuInsertSetting(MENU_ACTION_FILE_MANAGER, FM_COPY, ptr,
                MENU_STRINGS[STRING_FILE_MANAGER_COPY], 0);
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
    }
    return ptr;
}

FLASHMEM __attribute__((noinline)) void menuStorageStart(bool remove)
{
    file_manager_state_t& state = fileManagerState;
    if (remove)
    {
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
        const char* name = strrchr(httpURLPath, '/');
        int length = snprintf(httpWorkspace.destinationRoot, MAX_PATH, "%s%s%s",
            menuBrowserPath, (!state.contents && strcmp(menuBrowserPath, "/") ? "/" : ""),
            (!state.contents && name ? name + 1 : ""));
        bool valid = ((length > 0) && (length < MAX_PATH) &&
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
            state.message = 0;
            fileOperations.begin(httpWorkspace, source, httpURLPath, destination,
                state.pending, -1, false, true, !remove && state.contents, state.overwrite);
            state.lastRedraw = millis();
            menuCurrent = MENU_TYPE_FILE_PROGRESS;
        }
    } else {
        state.message = MENU_STRINGS[STRING_FILE_MANAGER_DISCONNECTED];
    }
    if (menuCurrent != MENU_TYPE_FILE_PROGRESS)
    {
        if (remove)
        {
            state.pending = FILE_NONE;
        }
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
        case FM_COPY :
        case FM_MOVE :
        case FM_COPY_CONTENTS :
        case FM_MOVE_CONTENTS :
            // Remember the source while the browser chooses its destination.
            strcpy(httpURLPath, menuBrowserPath);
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
            if (menuCurrent == MENU_TYPE_FILE_DELETE)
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
                state.pending = FILE_NONE;
                menuResetBrowserPage();
                menuCurrent = MENU_TYPE_BROWSER;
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
            menuRedraw = true;
        }
#ifdef HDMI_CDC_OUTPUT
        // Drain captured video between storage steps, once filesystem work is complete.
        hdmiSubLoop();
#endif
    }
}
