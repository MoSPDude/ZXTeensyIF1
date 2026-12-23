# ZXTeensyIF1 Menu ROM User Guide

The Menu ROM lets you choose a Spectrum ROM, load games and snapshots, mount disk
images, configure peripherals, and save or restore a running session.

The screenshots show example files, configurations and status values, with the
clock set to 21 December 2026. Available options depend on your configuration,
the files on your SD card, and the peripherals connected to your ZXTeensyIF1.

- [Opening and navigating the menu](#opening-and-navigating-the-menu)
- [Main Menu](#main-menu)
- [Browsing the SD card](#browsing-the-sd-card)
- [Managing SD and USB files](#managing-sd-and-usb-files)
- [Creating media images](#creating-media-images)
- [Entering volume names and filenames](#entering-volume-names-and-filenames)
- [Renaming files](#renaming-files)
- [Loading a system ROM](#loading-a-system-rom)
- [Loading a saved configuration](#loading-a-saved-configuration)
- [Editing the configuration](#editing-the-configuration)
- [Saving a named configuration](#saving-a-named-configuration)
- [Setting the clock and timezone](#setting-the-clock-and-timezone)
- [Transferring files over WiFi](#transferring-files-over-wifi)
- [Using the In-Game Menu](#using-the-in-game-menu)
- [Saving and loading states](#saving-and-loading-states)
- [Browsing a tape](#browsing-a-tape)
- [Recording a tape](#recording-a-tape)
- [Applying POK trainers](#applying-pok-trainers)
- [About ZXTeensyIF1](#about-zxteensyif1)
- [Updating the firmware](#updating-the-firmware)

## Opening and navigating the menu

To open the main menu, use one of these methods:

- Enable **Boot into Menu** to open it at power on.
- Hold the ZXTeensyIF1 button while resetting the Spectrum.
- Hold Reset for longer than five seconds.

With **Enable In-game Menu** enabled, press the ZXTeensyIF1 button while a
program is running to open the In-Game Menu.

Use the Spectrum cursor keys to navigate, and Enter to select.

The cyan bar marks the highlighted entry. A tick shows an enabled option or
selected item. The bar on the right shows the current page within the menu.
Moving down past the last entry on a page advances to the next page when one is
available; moving up from the first entry returns to the previous page.

Each page holds up to 22 menu entries on screen lines 2-23. The first line shows
the menu header, and the last line is reserved for the footer.

Select **Back** to return from a submenu. In the file browser, select **..** to
move up a directory; selecting it at the root returns to the main or in-game
menu.

## Main Menu

![Main Menu](Images/main.png)

The Main Menu is the starting point for setting up the machine before running a
program.

| Option | What it does |
|--------|--------------|
| **Save and Reset** | Saves configuration changes and resets into the selected ROM and peripheral configuration. |
| **Browse SD card** | Opens the file browser to load files or mount disk images. |
| **Load ROM** | Selects a system soft ROM or cartridge from the `ROMS` directory. |
| **Load Saved State** | Restores a previously saved session. |
| **HTTP Server** | Starts or stops WiFi access to files on the SD card. |
| **Load Configuration** | Loads a named configuration from `ZXTEENSY/CONFIGS`. |
| **Edit Configuration** | Changes the boot options and enabled peripherals. |
| **Manage SD card** | Copies, moves, renames or deletes files on SD and USB, manages directories, and creates Microdrive, floppy and tape images on SD. |
| **Disable and Reset** | Temporarily disables the ZXTeensyIF1 and resets the Spectrum. |
| **About ZXTeensyIF1** | Displays the firmware version and credits, and offers firmware updates when an update file is present. |

Temperature and clock information appear towards the bottom.

## Browsing the SD card

Choose **Browse SD card** from the Main Menu or In-Game Menu.

![SD card file browser](Images/browser.png)

The header shows the current directory. Long paths are shortened from the left,
with **<** marking omitted text. Select a folder to open it, or **..** to go up one
level. Icons on the right identify cartridges, snapshots, disk images and tapes.

For very large directories, **Next Pages** and **Previous Pages** entries move
between batches of files. Use left and right to move between pages at a time.

| File extension | Browser action |
|----------------|----------------|
| `.rom`, `.bin` | Opens the ROM cartridge type selector |
| `.mld` | Load as a Dandanator cartridge |
| `.z80`, `.sna` | Load as a Spectrum snapshot |
| `.hdf`, `.img` | Load as a DivMMC disk drive image |
| `.dsk` | Load as a Spectrum +3 floppy disk image |
| `.mdr` | Load as a Microdrive cartridge image, when the Interface 1 ROM is available |
| `.tap`, `.tzx` | Load as a tape image |
| `.pok` | Opens the trainer selector when browsing from the In-Game Menu |
| Other | Opens a menu asking how to use the file |

Loading a ROM cartridge or snapshot replaces the running program. Mounting a disk
or Microdrive image attaches it to a drive for use by the Spectrum's software.

### Reading a long filename

A filename ending in **>** has been shortened to fit the list. Select it to
expand the name across additional lines.

![Expanded filename in the file browser](Images/browser-expand.png)

Press **Enter** again to open the file or perform its usual action. Press any
direction key to collapse the name and return to browsing.

### Choosing how to open a file

Files without a recognised extension show the available loading and mounting
actions.

![Actions for a file with an unrecognised extension](Images/browser-open.png)

Choose the action that matches the file's actual format. **Back** returns to the
directory. Some actions appear only when their supporting peripheral or ROM is
available.

For `.rom` and `.bin` files, the shorter cartridge menu lets you choose a ROM
cartridge, ZXC2 cartridge, ZXC3 Flash cartridge, or Dandanator cartridge.

If the ZXC2 or ZXC3 cartridge file name begins with "SPECTRA_" then it will be
enabled as a ZX Interface 1 banking scheme shadow ROM.

![ROM cartridge type selector](Images/browser-open-rom.png)

When browsing in-game with Multiface 128 available, **Load into Multiface 128
RAM** is also offered. This loads the image into Multiface RAM for use with the
Multiface, rather than selecting a system soft ROM.

### Mounting a DivMMC disk image

Select an `.hdf` or `.img` file, then choose **Mount as DivMMC sda** or
**Mount as DivMMC sdb**.

![DivMMC disk image drive selector](Images/browser-mount-hdf.png)

The menu returns to the Main Menu or In-Game Menu after mounting. From the Main
Menu, choose **Save and Reset** to start with the selected image. From the
In-Game Menu, choose **Back** to resume using it.

The physical SD card can also be assigned to a DivMMC drive through
**Edit Configuration**. This allows software to access the SD card and an image
file as separate drives.

### Mounting a Spectrum +3 floppy image

Select a `.dsk` file, then choose **Mount as FDD A:** or **Mount as FDD B:**.

![Spectrum +3 floppy image drive selector](Images/browser-mount-dsk.png)

Use A: for the first drive and B: for the second. When mounting from the Main
Menu, the FDC is enabled automatically; choosing B: also enables the second
drive. In-game mounting requires the FDC and the selected drive to be enabled.

### Using a virtual Microdrive cartridge

Select an existing `.mdr` image, then choose **Mount as Microdrive "m";1** through
**Mount as Microdrive "m";8**. One virtual cartridge can be mounted at a time.

![Virtual Microdrive drive selector](Images/browser-mount-mdr.png)

Use the normal Interface 1 commands, such as `CAT 1`, `SAVE *"m";1;"name"`,
`LOAD *"m";1;"name"` and `FORMAT "m";1;"label"`, substituting the selected drive
number. Writes and formatting update the mounted image on the SD card.

If you select a Microdrive number that physically exists, then the external
drive motor will run whilst the virtual drive is being accessed.

The mounted image's eject entry is labelled with its drive number, such as
**"m";1**, in **Edit Configuration** and the In-Game Menu. The In-Game Menu also
shows its motor and sector status; see [Reading the status lines](#reading-the-status-lines).

## Managing SD and USB files

Choose **Manage SD card**, below **Edit Configuration** in the Main Menu.
This opens a file manager for the SD card and a connected USB drive.

![Manage SD card file browser with a USB drive connected](Images/file-manager.png)

The **SD card** and **USB drive** entries at the top switch between the two
filesystems. A tick marks the selected one; **USB drive** appears only while a
drive is connected. Each filesystem remembers its current directory while the
file manager is open.

Select a directory to enter it, **..** to go up, or **Select Directory** to open
actions for the current directory. Selecting a file opens its actions, including
**Rename**. Choose **Close Browser** to return to the Main Menu.

Use left and right to move through up to 12 pages within the current batch.
**Next Pages** and **Previous Pages** load the next or previous batch, matching
the normal file browser.

### Copying or moving files

1. Select a file, or enter a directory and choose **Select Directory** to act on
   that directory.
2. Choose **Copy** or **Move** to include the selected directory itself, or
   **Copy Contents** or **Move Contents** to transfer everything inside it
   directly into the destination. **Move Contents** keeps the selected source
   directory. Set **Overwrite files** here if existing files should be replaced;
   it is off when the file manager opens.

   For a file, choose **Copy and Rename** to enter a new complete filename,
   including its extension, before browsing to the destination. The source
   keeps its original name and contents. You can choose the source directory
   as the destination when the new name is different. This uses the same
   [text entry controls and 32-character limit](#entering-volume-names-and-filenames)
   as **Rename**; no extension is added automatically. **Caps Shift+Space**
   cancels name entry and returns to the file's actions.

![File actions with Copy and Rename selected](Images/file-actions.png)

![Entering the complete new filename for a copy](Images/file-copy-rename.png)

![SD directory actions including Create Media and contents transfers](Images/file-directory-actions.png)

3. Browse to the destination directory. Select **SD card** or **USB drive** to
   switch filesystems if needed.
4. Choose **Perform Action** in the destination directory.

![Choosing a destination on the USB drive](Images/file-destination.png)

5. Choose **Copy Here** or **Move Here** to start. The source path is shown
   beneath the action; the header shows the destination directory. You can
   also change **Overwrite files** before starting. **Copy and Rename** also
   shows the new filename above the source path.

![Confirming a copy to the destination directory](Images/file-paste.png)

![Copy and Rename confirmation showing Games Backup.hdf above the original source path](Images/file-copy-rename-paste.png)

Directories are transferred recursively, merging into any matching destination
directories. For example, **Copy** of `dsks` into `media` creates or merges into
`media/dsks`; **Copy Contents** puts the files and subdirectories directly into
`media`. Existing files are ignored when **Overwrite files** is off, and the job
continues. The status screen reports the ignored count. With the option on,
matching files are replaced. A file/directory type conflict is ignored, including
the subtree of a blocked directory, and counted as one ignored item.

Moves remove source files after the corresponding destination files have synced.
Ignored files remain in the source with their containing directories. A move
within one filesystem renames the selection when the destination does not exist.
Volume roots offer contents actions, but the roots themselves cannot be copied,
moved or deleted. A directory cannot be copied or moved onto itself or an
overlapping source/destination tree on the same filesystem. To abandon a pending
copy or move before starting it, choose **Cancel Action** in the browser.

### Creating media images

From **Manage SD card**, select **SD card** and enter the directory where you
want the new image. Choose **Select Directory**, then **Create Media**.
Creation is available on SD; finish or cancel a pending copy or move first.

![Create Media menu with Microdrive, 180KB floppy, 720KB floppy and tape choices](Images/create-media.png)

| Action | Image extension | Volume name | Initial contents |
|--------|-----------------|-------------|------------------|
| **Create Microdrive image** | `.mdr` | Up to 10 characters | Formatted, writable cartridge with 254 sectors |
| **Create 180KB FDD image** | `.dsk` | Up to 11 characters | Formatted, single-sided Spectrum +3 disk |
| **Create 720KB FDD image** | `.dsk` | Up to 11 characters | Formatted, double-sided PCW disk |
| **Create tape image** | `.tap` | No volume prompt | Empty tape, ready for recording |

For a Microdrive or floppy image, enter its label at **Enter Volume Name:** and
press **Enter**. This label is stored inside the image, separately from its SD
filename. Floppy volume labels are stored uppercase. The new disks contain no
boot system.

![Entering the volume label for a new disk image](Images/text-input.png)

Next, enter the SD filename at **Enter File Name:** and press **Enter** to create
the image. You can omit the extension: for example, `DemoDisk` becomes
`DemoDisk.dsk` for a floppy image. A matching extension is kept if you include
it, including uppercase extensions such as `.DSK`.

![Entering a new image filename with the end cursor visible](Images/media-file-name.png)

**Create tape image** goes straight to **Enter File Name:**. For example,
`My Saves` creates `My Saves.tap` without asking for a volume name.

![Creating a blank TAP file by entering its filename](Images/tape-file-name.png)

**Media image created** confirms success in the directory's actions menu.
Choose **Cancel Action** to return to the file list and see the new image.
An existing image is never overwritten, even with **Overwrite files** enabled;
choose another filename if **Destination already exists** appears.

Use **Browse SD card** from the Main Menu to load or mount the new image;
the file manager provides file operations. See
[Using a virtual Microdrive cartridge](#using-a-virtual-microdrive-cartridge)
and [Mounting a Spectrum +3 floppy image](#mounting-a-spectrum-3-floppy-image).
To record into a new TAP, load it through **Browse SD card** before choosing
**Record Tape** in the In-Game Menu. An empty TAP has no blocks to play until
you save a recording to it; see [Recording a tape](#recording-a-tape).

### Entering volume names and filenames

Media creation, **Rename**, **Copy and Rename** and **Save As Configuration**
use the same text editor. The `|` marks the end of your text. New characters
are added there; Delete removes the last character. The header and instructions
remain visible while you type or delete.

| Key | Action |
|-----|--------|
| **Enter** | Accept the current non-empty name |
| **Caps Shift+0** (Delete) | Delete the last character |
| **Caps Shift+letter** | Enter an uppercase letter |
| **Symbol Shift+0** | Enter `_` |
| **Symbol Shift+J** | Enter `-` |
| **Symbol Shift+M** | Enter `.` in a filename |
| **Caps Shift+Space** (Break) | Cancel and return to the menu that opened the editor |

Names accept letters, digits, spaces, `-` and `_`. Filenames and configuration
names also accept dots. Other characters are ignored. The volume-name limits
are shown above; filenames and configuration names accept up to 32 typed
characters, including any extension you enter. Media creation and configuration
saving can append their extension after that limit.

Names must not begin with a space or dot, or end with a space or dot. If
**Invalid name** appears, the current prompt is cleared so you can enter a new
name. Enter just the name, without a directory path. Media creation and Rename
use the selected directory; **Copy and Rename** asks you to choose a destination
afterwards, and **Save As Configuration** always uses `ZXTEENSY/CONFIGS`.

### Renaming files

From **Manage SD card**, select a file on SD or USB and choose **Rename**.
Rename is offered for files; directory actions provide the copy, move and
contents operations. Finish or cancel any pending copy or move first.

At **Enter File Name:**, enter the complete new filename, including the extension
you want to keep, then press **Enter**. For example, enter `My Saves 2.tap` to
rename `My Saves.tap`. Rename uses the
[text entry controls and 32-character limit](#entering-volume-names-and-filenames)
above. It does not append an extension for you.

![Entering a new full filename for an existing tape image](Images/file-rename.png)

The file stays in the same directory and keeps its contents. **File renamed**
confirms success, and the header shows the new name. **Caps Shift+Space** cancels
entry and returns to the file's actions with its original name.

An existing destination is never overwritten, even with **Overwrite files**
enabled. If **Destination already exists** appears, choose **Rename** again and
use another name. Removing or replacing a USB drive during name entry cancels
the operation; reconnect it and select the file again.

### Deleting files

Select a file, or enter a directory and choose **Select Directory**, then **Delete**.
Check the path in the header and choose **Confirm Delete** to start.
**Cancel Action** returns to the file's actions without deleting it.

![Delete confirmation for a selected file](Images/file-delete.png)

Deleting a directory removes its contents as well.

### Progress and cancellation

The progress menu refreshes while the job runs, showing the transfer direction,
action, status, item count, ignored count, kilobytes processed and current path. Long paths
wrap across multiple lines.

![File copy progress from SD card to USB drive](Images/file-progress.png)

**Cancel Action** stops the job and cleans up an incomplete copy when the
destination remains connected. **Cleaning up** appears during that cleanup.
Completed transfers are kept, including source removals already completed by a
move. When overwriting a file, cancellation cannot restore its previous contents.
Cancelling deletion leaves any items already removed deleted. A disconnected
drive stops the job; reconnecting a drive does not resume it.

When the status changes to **Done**, **Stopped** or **Failed**, select **Back**
or any status line to return to the browser.

File management and the HTTP server run separately and share their work buffers.
Entering file management stops the HTTP server. The normal **Browse SD card**
menu continues to provide file loading and mounting actions.

## Loading a system ROM

Choose **Load ROM** from the Main Menu. This browser lists files in the SD card's
`ROMS` directory.

![System ROM selector](Images/load-rom.png)

- Select a `.rom` file once to make it the current system soft ROM. A tick marks
  the selection.
- Select the checked ROM again to reset into it immediately, or return to the
  Main Menu and choose **Save and Reset**.
- Select **Internal ROM** to use the Spectrum's own ROM. Selecting it again when
  already checked also resets the machine.

In this menu, `.bin` files are treated as ZXC2 cartridges and other file types
as Interface 2 cartridges. These cartridge selections load immediately. Use
**Browse SD card** when you need to choose a different interpretation for a ROM
or binary file.

## Loading a saved configuration

Choose **Load Configuration** to list the `.CFG` files in
`ZXTEENSY/CONFIGS`. The menu displays each filename without its extension.

![Saved configuration selector](Images/configs.png)

Select a configuration once to load its settings. The tick identifies the
selected configuration. Select that checked entry again to reset into it, or
choose **Back** to review the settings before resetting.

Named configurations provide starting points for different ROM and peripheral
combinations. Subsequent menu changes are stored in the current configuration
file, `ZXTEENSY/ZXTEENSY.CFG`; they do not overwrite the named preset.

## Editing the configuration

Choose **Edit Configuration** from the Main Menu. Select an option to toggle its
tick. Additional options appear beneath a peripheral when it is enabled.

![Edit Configuration, first page](Images/settings-page-1.png)

The first page in this example contains the boot options, HDMI settings,
DivMMC configuration and floppy drives.

| Setting or group | Purpose |
|------------------|---------|
| **Boot into Menu** | Opens the Main Menu at power on. |
| **Enable In-game Menu** | Allows the ZXTeensyIF1 button to open the menu during a program. |
| **Disable 128K Paging** | Starts in 48K mode with 128K paging disabled on a supported 128K machine. |
| **Enable Timex port over HDMI** | Enables Timex video mode control through port `0xFF` for the connected HDMI output. |
| **Play Tape noise over HDMI** | Plays tape image loading noise through the connected HDMI output. Disabled by default. |
| **Enable HDMI OSD** | Shows tape progress and drive activity in the bottom-left HDMI border. Disabled by default. |
| **Enable SpecDrum over HDMI** | Enables Cheetah SpecDrum sound through the connected HDMI output, including the port alias used by the EsxDOS version. |
| **Enable MicroSpeech over HDMI** | Enables Currah MicroSpeech sound through the connected HDMI output. |
| **Enable DivMMC** | Enables the DivMMC interface. Its nested options control 512KB RAM, the AllRAM extension and the DivMMC ROM. |
| **Clear MAPRAM on reset** | Clears DivMMC MAPRAM mode on ordinary resets. It does not erase DivMMC RAM contents. |
| **Clear AllRAM on reset** | Clears the AllRAM control register on ordinary resets. It does not erase DivMMC RAM contents. |
| **Read Only SD card** | Prevents writes through DivMMC to the physical SD card when it is mounted as a drive. |
| **Enable +3 FDC** / **Enable B:** | Enables the floppy controller and, optionally, its second drive. |
| **Enable Interface 1** | Makes the Interface 1 peripheral available. |
| **Enable Multiface 128** | Makes the Multiface available; its nested option can load the Genie 128 disassembler. |
| **Enable Centronics printer** | Enables printer output to files on the SD card. |
| **Enable ZX LPRINT III** | Enables the LPRINT III printer interface when its ROM is available. |

The HDMI settings appear when a Pico 2 HDMI output device is connected.
**Enable MicroSpeech over HDMI** also requires `CURRAH.ROM` and `al2.bin` in
the SD card's `ZXTEENSY` directory. Enable the setting and choose **Save and
Reset** into 48K BASIC to initialise its BASIC speech interface, or load the
supplied **Currah MicroSpeech** preset from **Load Configuration**.

With **Enable HDMI OSD** on, a cassette icon shows the percentage played.
Bracketed icons indicate active floppy and Microdrive motors and DivMMC drive
access. The display refreshes once per second while active and clears when
playback and drive activity stop. The setting can also be enabled in-game or
by setting `hdmiOsdEnabled = 1` in the configuration file. Update both boards
before enabling it. See [Updating the firmware](#updating-the-firmware).

Resetting into the Main Menu clears MAPRAM and the AllRAM control register.
Ordinary resets preserve them unless their respective **Clear ... on reset**
options are enabled.

Drive entries show the mounted filename or **Empty**. Select an entry with the
eject symbol to unmount that disk. Where offered, **Mount SD card as sda** or
**Mount SD card as sdb** assigns the physical card to that drive. Otherwise,
use **Browse SD Card** from the main menu to assign images.

![Edit Configuration, second page](Images/settings-page-2.png)

Further options cover Interface 1, Multiface 128, input, printing, WiFi and
setup tools.

| Setting or group | Purpose |
|------------------|---------|
| **Enable Kempston USB mouse/gamepad** | Enables supported USB input devices. |
| **Enable Fire 2/3/4 buttons** | Enables the extra gamepad fire buttons. |
| **Enable ESP-01S UART** | Enables the ESP-01S serial interface. |
| **Enable VTX5000** | Enables the modem interface; the configured destination is shown beneath it. |
| **Enable eLeMeNt ZX registers** | Offers the alternative register interface when the UART is enabled and VTX5000 is disabled. |
| **Update RTC from WiFi NTP** | Enables clock synchronisation over WiFi. |
| **Load RTC Setup** | Starts the supplied clock setup utility. |
| **Load WiFi Network Manager** | Starts the supplied WiFi configuration utility. |

Xbox 360 wireless controllers use a USB wireless receiver. Switch Pro
controllers connect over USB. See [USB gamepad support](README.md#usb-gamepad-support)
for controller mappings and the extra fire buttons.

The setup utilities appear when their snapshot files are present in `ZXTEENSY`.
After making changes, choose **Back**, then **Save and Reset** to save and start
with the new configuration.

### Saving a named configuration

Choose **Save As Configuration** at the bottom of **Edit Configuration** to
keep the current settings as a preset for **Load Configuration**.

![Entering a name for Save As Configuration](Images/save-config-name.png)

At **Enter Configuration Name:**, enter a name such as `My HDMI Setup` and press
**Enter**. The preset is saved as `/ZXTEENSY/CONFIGS/My HDMI Setup.CFG`;
`CONFIGS` is created if needed. `.CFG` is added unless the name already ends
with that extension. The name can contain up to 32 characters before an
automatically added extension, using the same
[text entry controls](#entering-volume-names-and-filenames) as filenames.
Saving starts immediately after accepting the name.

![Completed Save As Configuration operation](Images/save-config-progress.png)

Existing presets are preserved: if **Destination already exists** appears,
enter another name. **Caps Shift+Space** cancels name entry. The copy progress
screen supports cancellation; select any status row after it finishes to
return to **Edit Configuration**. The new preset is available from
**Load Configuration**.

Opening **Save As Configuration** also saves the current settings to
`/ZXTEENSY/ZXTEENSY.CFG`, even if you then cancel name entry. Loading or saving a
preset does not cause subsequent edits to overwrite it automatically; use a
new preset name to save another version.

## Setting the clock and timezone

For automatic clock setup, configure the ESP-01S WiFi connection with
**Load WiFi Network Manager**, then enable **Update RTC from WiFi NTP** in
**Edit Configuration**.

Choose **Set WiFi NTP timezone** to select the offset used when setting the clock
from NTP.

![WiFi NTP timezone selector, first page](Images/ntp-tz-page-1.png)

The tick marks the selected offset. **+0:00 hours** uses UTC.

![WiFi NTP timezone selector, second page](Images/ntp-tz-page-2.png)

Selecting an offset returns to **Edit Configuration**. Choose **Save and Reset**
after finishing your changes. The clock status shows **Waiting for WiFi NTP**
while synchronisation is pending, or **RTC not set** when no time is available.
Use **Load RTC Setup** if you want to set the clock with the supplied utility.

## Transferring files over WiFi

Choose **HTTP Server** from the Main Menu.

![HTTP Server menu](Images/http-server.png)

1. Select **Start HTTP Server**.
2. Wait for the menu to show the ESP-01S's address.
3. On a computer on the same network, open that address with `http://` in a web
   browser to browse and download files. Use a WebDAV client such as WinSCP to
   upload files.
4. Select **Back and Stop Server** when finished.

Keep the HTTP Server screen open while using WiFi file access. **Back and Stop
Server** stops the server before returning to the Main Menu. During operations,
the screen periodically shows the current path, item count and bytes transferred.
Long paths wrap across multiple lines so the complete filename remains visible,
with a file-type icon on the first line.
The menu pauses while the server shuts down, then returns to the Main Menu.
Stopping an active copy removes its partial destination before shutdown finishes.

Use the address shown on your Spectrum; `192.168.0.254` in the screenshot is an
example. If the status reports that it is waiting for WiFi, an IP address or
NTP, allow that step to complete and select **Start HTTP Server** again.

The server stops when the machine resets. For transfer details, see
[WebDAV class 1 support](README.md#webdav-class-1-support).

## Using the In-Game Menu

Enable **Enable In-game Menu** in the main configuration, then press the
ZXTeensyIF1 button while a program is running.

![In-Game Menu, first page](Images/in-game-page-1.png)

Choose **Back** to resume the program. **Back and Play Tape** resumes it and
starts or continues playback of the loaded tape.

**Record Tape** starts capturing tape output from the running program. While
recording, it changes to **Save Tape**, which stops capture and writes it to the
SD card. See [Recording a tape](#recording-a-tape) for the steps and requirements.

The menu also provides file browsing, save states, tape controls and drive
entries. Select a mounted drive's eject entry to unmount it.

A **>** before a drive icon indicates that the drive is locked in use. Selecting
that entry unlocks the drive controls, after which the eject action can be
selected. Only change disks when the running software is ready for a disk change.

Other actions include:

- **Break into BASIC** attempts to return to the Spectrum's BASIC environment.
- **Reset into Main Menu** resets the machine and ends the current session.
- **Modify Configuration** opens the settings that can be changed in-game.
- **Send NMI to current ROM**, **Send NMI to Multiface 128** and
  **Send NMI to DivMMC ROM** hand control to the corresponding NMI handler when
  available.

![In-Game Menu, second page](Images/in-game-page-2.png)

### Reading the status lines

The status lines show ROM and RAM banking, disk activity, temperature and time.
For example, the screenshot shows `ROM: 0imd----- RAM: 0`.

The first character after **ROM:** identifies the selected system soft ROM bank
(`0` to `3`), or **-** when none is reported. The remaining characters describe
peripheral ROMs:

| Indicator | Peripheral |
|-----------|------------|
| **i / I** | Interface 1 |
| **m / M** | Multiface 128 |
| **d / D** | DivMMC |
| **l / L** | ZX LPRINT III |
| **v / V** | VTX5000 modem |
| **z / Z** | ZXC2 or ZXC3 cartridge |
| **d / D**, after the cartridge indicator | Dandanator cartridge |
| **u / U** | Currah MicroSpeech |
| **s / S** | Snapshot loader |

Lowercase means the peripheral is enabled or present; uppercase means its ROM
is paged in. A dash means no indicator is set for that position. These are paging
flags, so several indicators can appear together even though ROM priority
determines which one is visible to the Spectrum.

**RAM:** shows the bank selected by the Spectrum's 128K paging register,
normally the 16KB bank at `0xC000`. **LOCK** means 128K paging is locked.

Brackets around the SD card, floppy or Microdrive icon indicate drive selection
or motor activity. An unbracketed icon marks an idle drive.

- **ZXC2/ZXC3 cartridge icon:** the cartridge type and selected 16KB bank.
  **LOCK** means cartridge banking is locked.
- **SD card icon** shows the selected DivMMC 8KB RAM bank, or a 16KB AllRAM
  page when prefixed with **D**. **MAPRAM** reports that MAPRAM mode is enabled.
- **Floppy disk icon** shows the current cylinder for drives **A:** and **B:**.
- **Microdrive icon** shows the drive number, such as **"m";1**, followed by
  the current sector in the `.mdr` image.
- **degC:** the Teensy's temperature, followed by the RTC date and time when
  available.

### Changing settings in-game

Choose **Modify Configuration** to change the available settings without
returning to the Main Menu.

![In-game configuration options](Images/in-game-settings.png)

Depending on the current configuration, this menu can switch between Interface 1
and DivMMC, toggle printer output, and change USB input settings. With a Pico 2
connected, you can also toggle **Enable Timex port over HDMI**, **Play Tape noise
over HDMI**, **Enable HDMI OSD** and **Enable SpecDrum over HDMI**. **Enable
MicroSpeech over HDMI** appears when both speech files were loaded at reset.
**Exit and Disable 128K Paging** appears for supported 48K soft ROM
configurations on a 128K machine.

With printer output enabled, **Create new Document** closes the current output
file so that subsequent output starts a new document. Printer files are named
`printer-YYYYMMDD-HHMMSS.txt`, with a numeric suffix if needed.

These files contain raw printer bytes, including any graphics commands. Convert
Epson FX-80-compatible output to PDF with:

```powershell
python tools/fx80_to_pdf.py printer-YYYYMMDD-HHMMSS.txt output.pdf
```

For LPRINT III Epson graphics selected with `LPRINT CHR$ 0;CHR$ 3`, add
`--auto-line-feed` if the captured `COPY` output uses carriage returns without
line feeds. This emulates the printer's auto-feed switch so successive graphics
bands print below one another. Use it only for CR-only captures; input that
already contains CR+LF will be double-spaced.

Choose **Back** to return to the In-Game Menu, then **Back** again to resume.

## Saving and loading states

A saved state records the Spectrum session together with the associated
peripheral state. User save slots are numbered **0 to 14**.

### Saving a session

Choose **Select Save State** from the In-Game Menu.

![Save-state slot selector](Images/save-state-slot.png)

1. If the slot you want is not already checked, select it once. The tick moves
   to it and its label changes to **Save State N**.
2. Select the checked **Save State N** entry to save the session.
3. When saving finishes, return to the In-Game Menu and choose **Back** to resume.

You can also use **Save State N** directly from the In-Game Menu to save to the
currently selected slot. Saving replaces any previous state in that slot.

The files are stored under `ZXTEENSY/STATE/<slot>/`, including a snapshot and a
screen image. Keep the slot's files together when copying a saved state.

### Loading a session

Choose **Load Saved State** from either the Main Menu or In-Game Menu.

![Saved-state load selector](Images/load-state-slot.png)

Only populated slots are listed. Select **Load State N** to preview the saved
Spectrum screen. The preview fills the display and hides the menu text:

- Press **Enter** to confirm and restore the session.
- Press any direction key to return without loading.

Loading replaces the current session. A successfully saved or loaded state is
also selected for restoration at power on. Hold the ZXTeensyIF1 button during
power on to bypass automatic restoration.

## Browsing a tape

Load a `.tap` or `.tzx` file through **Browse SD card**, then open
**Browse Tape** from the In-Game Menu.

![Tape block browser](Images/tape-browser.png)

Select **Start of Tape** to rewind, or select a named block to seek to it. The
menu returns to the In-Game Menu. Choose **Back and Play Tape** to resume the
program and play from that position.

Tape progress appears as a percentage beside the tape's eject entry. Selecting
that entry removes the loaded tape. Tape playback overdrives the ULA and locks
the keyboard while playing; use the ZXTeensyIF1 button to pause playback and
access the menu.

With a tape loaded, the standard Spectrum ROM tape loader starts playback
automatically, including when DivMMC is enabled. To hear the loading noise
through an attached HDMI output, turn on **Play Tape noise over HDMI** in
**Edit Configuration** or the In-Game Menu's **Modify Configuration**. The
option is off by default.

## Recording a tape

Use **Record Tape** in the In-Game Menu to capture standard-speed Spectrum tape
saves as a `.tap` file on the SD card.

1. To append to an existing tape, load its `.tap` file through **Browse SD card**
   first. This also works with an empty TAP created using
   [Create Media](#creating-media-images), letting you choose its directory and
   filename before recording. To start a new tape with an automatic filename,
   eject any loaded TAP using its tape eject entry.
2. Choose **Record Tape**, then **Back** to resume the program. The recording
   action stays in the menu as **Save Tape**.
3. Use the program's tape-save option, or a BASIC tape `SAVE` command, such as
   `SAVE "DEMO"` on a 48K Spectrum. Wait until the whole save has finished before
   opening the menu again. You can capture several saves before writing the file.
4. Press the ZXTeensyIF1 button and choose **Save Tape** to stop recording and
   write the captured blocks to the SD card.

![In-Game Menu while recording, with Save Tape selected](Images/in-game-recording-page-1.png)

After saving, the tape is loaded for playback. Use **Browse Tape** to choose a
block, then **Back and Play Tape** to play it. Choosing **Record Tape** again
appends further saves to this TAP file.

With a TAP loaded when recording starts, new blocks are appended to the end of
that file, regardless of its playback position. Otherwise, a new file is created
in the SD card's root directory as `tape-YYYYMMDD-HHMMSS.tap`, using the RTC time.
A numeric suffix is added if that name already exists. A loaded `.tzx` also
starts a new TAP recording; the TZX file is left unchanged.

A newly created empty TAP stays selected for recording. It gains its first
blocks when you choose **Save Tape** after capturing a complete save. If no
valid blocks were captured, that file stays empty.

### Availability and recording limits

**Record Tape** appears when the shared tape RAM is available for recording.
DivMMC's **Enable 512KB RAM** must be off when DivMMC is in use, and a cartridge
or snapshot loader must not be using that RAM. The HTTP server must be stopped
and **Enable VTX5000** must be off. Change these settings in the Main Menu before
starting the session if needed.

Recording uses the same RAM as tape playback. While recording, **Back and Play
Tape**, **Browse Tape** and the tape eject entry are hidden, and another tape
cannot be loaded. Choose **Save Tape** before switching tapes.

The recording is buffered in RAM until **Save Tape** is selected. If that buffer
fills, capture stops; choose **Save Tape** to keep the complete blocks already
captured. Only complete, checksum-valid blocks with standard Spectrum ROM timing
are saved. Turbo saves, other tones and incomplete blocks are discarded. If no
valid blocks were captured, no new file is created.

If saving fails, the menu retains the recording buffer. Resolve the SD card
problem and choose **Save Tape** again to retry.

## Applying POK trainers

Open **Browse SD card** from the In-Game Menu and select a `.pok` file for the
running game.

![POK trainer selector](Images/pok-browser.png)

1. Select each trainer you want to enable. A tick marks a selected trainer;
   selecting it again clears the tick.
2. Choose **Apply Selected POKEs**. If a selected trainer asks for a value, enter
   a decimal number from **0 to 255** at its **trainer name:** prompt and press
   **Enter**. Each value is requested separately. **Caps Shift + Space** cancels
   and returns to the trainer selector without applying any POKEs.
   After all requested values are accepted, the checked trainers are applied and
   the session resumes.
3. Choose **Back** if you want to leave without applying them.

The apply option appears when at least one trainer is selected. POK value `256`
asks for a value when applying the selected trainers.

![Value entry for a POK trainer](Images/pok-input.png)

Slot **15** is reserved for applying trainers and is not a user save slot.

## About ZXTeensyIF1

Choose **About ZXTeensyIF1** from the Main Menu to view the firmware version,
included components and project credits.

![About ZXTeensyIF1](Images/about-page-1.png)

Use left and right to move through additional credit pages. Press **Enter** on
a version or credit entry to return to the Main Menu. When an update file is
present, the first page also offers **Update Firmware and Reset**.

## Updating the firmware

1. Copy `ZXTEENSY.HEX` to the root of the SD card.
2. From the Main Menu, choose **About ZXTeensyIF1**.
3. Select **Update Firmware and Reset** on the first About page. This option
   appears only when the update file is present.

The update takes about a minute. Keep the power on until it finishes and the
Spectrum resets. Copy the matching `MENU.ROM` into the SD card's `ZXTEENSY`
directory as part of the update.

To update the Pico 2 HDMI firmware, hold **BOOTSEL** while connecting the Pico 2
to a computer, then copy `PICOHDMI.uf2` to the `RP2350` drive. You can also
update from the ZXTeensyIF1 SD card. See the [firmware instructions](README.md#firmware).

[Return to the README](README.md#using-the-menu-rom)
