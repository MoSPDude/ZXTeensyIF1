
#include <SD.h>
#include <SdFat.h>
#include "USBHost_t36.h"
#include "WriteDataTable.h"
#include "RingBuffer.h"
#include "PrintableString.h"
#include "SdHdfZXTeensy.h"
#include "SdSdioZXTeensy.h"
#include "UartZXTeensy.h"
#include "RtcZXTeensy.h"
#include "EspNtpZXTeensy.h"
#include "TzxPlayerZXTeensy.h"
#include "TapRecorderZXTeensy.h"
#include "Dsk765ZXTeensy.h"
#include "MdrZXTeensy.h"
#include "PrinterZXTeensy.h"
#include "DefinesZXTeensy.h"
#include "FileOperationsZXTeensy.h"

extern "C" volatile uint32_t systick_millis_count;
extern "C" uint32_t set_arm_clock(uint32_t frequency);
extern volatile bool httpEnabled;

static const char PROGMEM VERSION_STR[9] = ZXTEENSY_VERSION;

typedef enum {
    MENU_ACTION_TOP_MENU,
    MENU_ACTION_SETTING,
    MENU_ACTION_LOAD_CFG,
    MENU_ACTION_LOAD_ROM,
    MENU_ACTION_LOAD_CART,
    MENU_ACTION_UPDATE_FW,
    MENU_ACTION_NTP_TZ,
    MENU_ACTION_LOAD_NETMAN,
    MENU_ACTION_LOAD_RTC_SETUP,
    MENU_ACTION_BROWSER_CD,
    MENU_ACTION_BROWSER_PAGE,
    MENU_ACTION_BROWSER_EXPAND,
    MENU_ACTION_BROWSER_OPEN,
    MENU_ACTION_BROWSER_OPEN_ROM,
    MENU_ACTION_BROWSER_OPEN_HDF,
    MENU_ACTION_BROWSER_OPEN_DSK,
    MENU_ACTION_BROWSER_OPEN_MDR,
    MENU_ACTION_BROWSER_LOAD_CART,
    MENU_ACTION_BROWSER_LOAD_ZXC2,
    MENU_ACTION_BROWSER_LOAD_ZXC3,
    MENU_ACTION_BROWSER_LOAD_MLD,
    MENU_ACTION_BROWSER_LOAD_Z80,
    MENU_ACTION_BROWSER_LOAD_TZX,
    MENU_ACTION_BROWSER_LOAD_MF128,
    MENU_ACTION_BROWSER_OPEN_POK,
    MENU_ACTION_FILE_MANAGER,
    MENU_ACTION_FILE_OPEN,
    MENU_ACTION_MOUNT_SD_SDA,
    MENU_ACTION_MOUNT_SD_SDB,
    MENU_ACTION_BROWSER_MOUNT_SDA,
    MENU_ACTION_BROWSER_MOUNT_SDB,
    MENU_ACTION_BROWSER_MOUNT_FDA,
    MENU_ACTION_BROWSER_MOUNT_FDB,
    MENU_ACTION_BROWSER_MOUNT_MDR,
    MENU_ACTION_UNMOUNT_SDA,
    MENU_ACTION_UNMOUNT_SDB,
    MENU_ACTION_UNMOUNT_FDA,
    MENU_ACTION_UNMOUNT_FDB,
    MENU_ACTION_UNMOUNT_MDR,
    MENU_ACTION_START_SERVER,
    MENU_ACTION_STOP_SERVER,
    MENU_ACTION_SELECT_LOAD_SLOT,
    MENU_ACTION_SELECT_SAVE_SLOT,
    MENU_ACTION_LOAD_STATE_SLOT,
    MENU_ACTION_POK_TOGGLE_TRAINER,
    MENU_ACTION_IN_GAME_EXIT,
    MENU_ACTION_IN_GAME_EXIT_TAPE,
    MENU_ACTION_IN_GAME_EXIT_BASIC,
    MENU_ACTION_IN_GAME_EXIT_48K,
    MENU_ACTION_IN_GAME_SEEK_TAPE,
    MENU_ACTION_IN_GAME_SAVE_STATE,
    MENU_ACTION_IN_GAME_APPLY_POK,
    MENU_ACTION_IN_GAME_EJECT_TAPE,
    MENU_ACTION_IN_GAME_NMI,
    MENU_ACTION_IN_GAME_MF128,
    MENU_ACTION_IN_GAME_DIVMMC,
    MENU_ACTION_IN_GAME_RESET,
    MENU_ACTION_IN_GAME_RECORD_TAPE
} menu_action_t;

typedef enum {
    ICON_TYPE_NONE,
    ICON_TYPE_DSK,
    ICON_TYPE_USD,
    ICON_TYPE_ZXC2,
    ICON_TYPE_CART,
    ICON_TYPE_Z80,
    ICON_TYPE_TZX,
    ICON_TYPE_MDR
} icon_type_t;

typedef enum {
    POKE_PARSE_METADATA,
    POKE_PARSE_PREPARE,
    POKE_PARSE_APPLY
} poke_parse_op_t;

typedef enum {
    STATE_ROM_DISABLE = 0x00,
    STATE_ROM_ENABLE  = 0x01,
    STATE_RESET       = 0x02,
    STATE_RESET_MENU  = 0x03,
    STATE_RESET_HARD  = 0x07
} run_state_t;

typedef enum {
    TRIGGER_ACTIVE,
    TRIGGER_HOLD,
    TRIGGER_DELAY,
    TRIGGER_READY
} trigger_state_t;

typedef enum {
    BANK_ROM0   = 0x0001,
    BANK_ROM1   = 0x0002,
    BANK_ROM2   = 0x0004,
    BANK_ROM3   = 0x0008,
    BANK_IF1    = 0x0010,
    BANK_MF128  = 0x0020,
    BANK_DIVMMC = 0x0040,
    BANK_LPRINT = 0x0080,
    BANK_MENU   = 0x0100,
    BANK_RAM    = 0x0200
} bank_select_t;

// NOTE: This also defines the priority for active paged ROMs
typedef enum {
    // 16KB ROMs
    ROM_ROM0,
    ROM_ROM1,
    ROM_ROM2,
    ROM_ROM3,
    ROM_IF1,
    // 8KB ROM and 8KB RAM
    ROM_MF128,
    // 8KB ROMs
    ROM_DIVMMC,
    // ROM_LPRINT uses separate 2KB ROM array
    ROM_LPRINT,
    // "Dynamic ROMs" that use DivMMC RAM
    ROM_MODEM,
    ROM_ZXC2,
    ROM_MLD,
    ROM_SNA,
    // Menu ROM as highest priority
    ROM_MENU
} rom_select_t;

typedef enum {
    ROM_PAGE_ROM0      = 0,
    ROM_PAGE_ROM1      = 2,
    ROM_PAGE_ROM2      = 4,
    ROM_PAGE_ROM3      = 6,
    ROM_PAGE_IF1       = 8,
    ROM_PAGE_MF128     = 10,
    ROM_PAGE_DIVMMC    = 12,
    ROM_PAGE_MENU      = 13,
    ROM_PAGE_COUNT
} rom_page_t;

typedef enum {
    TYPE_ROM,
    TYPE_ZXC2,
    TYPE_ZXC3,
    TYPE_CART,
    TYPE_Z80,
    TYPE_SNA,
    TYPE_MLD
} rom_type_t;

typedef enum {
    SD_SPI_WRITE,
    SD_SPI_SELECT
} sd_spi_action_t;

typedef enum {
    DIVMMC_NONE,
    DIVMMC_SDHC,
    DIVMMC_HDF_A,
    DIVMMC_HDF_B
} divmmc_spi_t;

typedef enum {
    ZXC3_FLASH_IDLE,
    ZXC3_FLASH_UNLOCK,
    ZXC3_FLASH_CMD,
    ZXC3_FLASH_WRITE
} zxc3_flash_state_t;

typedef enum {
    MLD_PULSE_IDLE,
    MLD_PULSE_COMMAND,
    MLD_PULSE_DATA1,
    MLD_PULSE_DATA2,
    MLD_PULSE_FAST,
    MLD_COMMAND_READY
} mld_pulse_state_t;

typedef enum {
    MLD_EEP_IDLE,
    MLD_EEP_PROGRAM_BYTE,
    MLD_EEP_ERASE_SECTOR,
    MLD_EEP_PROGRAM_SECTOR
} mld_eep_program_t;

typedef enum {
    MENU_ROM_CMD_IDLE = 0,
    MENU_ROM_CMD_REDRAW = 1,
    MENU_ROM_CMD_IN_GAME_EXIT = 2,
    MENU_ROM_CMD_STATE_CAPTURE_48 = 3,
    MENU_ROM_CMD_STATE_CAPTURE_128 = 4,
    MENU_ROM_CMD_STATE_BLOCK_DONE = 5,
    MENU_ROM_CMD_STATE_COMPLETE = 6,
    MENU_ROM_CMD_STATE_FAILED = 7,
    MENU_ROM_CMD_STATE_PREVIEW = 8,
    MENU_ROM_CMD_BROWSER_EXPAND = 9,
    MENU_ROM_CMD_TEXT_INPUT = 10
} menu_rom_action_t;

typedef struct {
    char cfgName[MAX_PATH];
    char romName[MAX_PATH];
    char divMmcSdaPath[MAX_PATH];
    char divMmcSdbPath[MAX_PATH];
    char dskFdaPath[MAX_PATH];
    char dskFdbPath[MAX_PATH];
    char mdrPath[MAX_PATH];
    char modemUrl[MAX_PATH];
    char tapeFileName[MAX_PATH];
} cfg_data_t;

typedef struct __attribute__((packed)) {
    // Saved-record metadata.
    char magic[4];
    uint16_t version;
    uint16_t size;

    // Configuration normally loaded from ZXTEENSY.cfg.
    uint8_t divMmcPresent;
    uint8_t divMmcExtRamPresent;
    uint8_t divMmcRomPresent;
    uint8_t divMmcSdReadOnly;
    uint8_t interface1Present;
    uint8_t mf128Present;
    uint8_t uartPresent;
    uint8_t elementRegistersPresent;
    uint8_t usbPresent;
    uint8_t gamepadButtons;
    uint8_t wifiNtpPresent;
    uint8_t wifiNtpTz;
    uint8_t dskPresent;
    uint8_t dskEnableDriveB;
    uint8_t modemPresent;
    uint8_t printerPresent;
    uint8_t lprintPresent;
    uint8_t bootIntoMenu;
    uint8_t menuEnableInGame;
    cfg_data_t cfgData;

    // Runtime device state.
    uint32_t romPaged;
    uint16_t romArrayPresent;
    uint8_t spectrumBankM;
    uint8_t spectrumBank678;
    uint8_t spectrumBorder;
    uint8_t rom1Paged;
    uint8_t rom23Paged;
    uint8_t interface1Enabled;
    uint8_t divMmcEnabled;
    uint8_t divMmcRomEnabled;
    uint8_t divMmcToggle;
    uint8_t divMmcAutoMap;
    uint8_t divMmcConMem;
    uint8_t divMmcMapRam;
    uint8_t divMmcRamBank;
    uint8_t divMmcExtRamEnabled;
    uint8_t divMmcAllRamPresent;
    uint8_t divMmcAllRam;
    uint8_t divMmcWriteLock;
    uint8_t divMmcMapDisable;
    uint8_t divMmcMapRamPage;
    uint8_t divMmcAllRamBankRom23;
    uint8_t divMmcAllRamBankRom01;
    uint8_t divMmcAllRamBankRom01Locked;
    uint8_t mf128Enabled;
    uint8_t mf128ActiveNMI;
    uint8_t mf128LoadGenie;
    uint8_t zxC2Present;
    uint8_t zxC3Present;
    uint8_t zxC2Lock;
    uint8_t zxC2ShadowRom;
    uint8_t zxC2RomBank;
    uint8_t zxC3Write;
    uint8_t zxC3FlashState;
    uint8_t zxC3FlashSetup;
    uint8_t mdrDrive;
    char menuBrowserPath[MAX_PATH];
    uint8_t tzxPresent;
    uint8_t tzxEnabled;
    uint8_t dskEnabled;
    uint8_t printerEnabled;
    uint8_t lprintEnabled;
    uint8_t uartEnabled;
    uint8_t elementRegistersEnabled;
    uint8_t modemEnabled;
    uint8_t modemOnReset;
    uint8_t usbEnabled;
    uint8_t mousePresent;
    uint8_t joystickPresent;
    uint8_t printerStrobe;
    uint8_t printerByte;
    uint8_t divMmcSpiSdIdle;
    uint8_t divMmcHdfSdIdle;
    uint8_t divMmcSecondHdfSdIdle;
    uint32_t mouseX;
    uint32_t mouseY;
    uint32_t tapePosition;
    uint32_t tapeBufferPosition;
    uint32_t tapeFillPosition;
    uint32_t tapeBufferFillPosition;
    uint32_t tapeLength;
    uint8_t mldPresent;
    uint8_t mldSlotCount;
    uint8_t mldCmdLocked;
    uint8_t mldCmdDisabled;
    uint8_t mldCurrentSlot;
    uint8_t mldPreviousSlot;
} state_device_data_t;

typedef struct {
    uint16_t address;
    uint8_t value;
    uint8_t trainer;
    uint8_t bank;
    uint8_t sourceBank;
    uint8_t selected;
} poke_record_t;

typedef struct {
    uint32_t dirIndex;
    char sortKey[ROM_NAME_LEN];
    bool isDirectory;
} browser_sort_entry_t;

// Menu dynamic lists and menu specific behaviours can share the same scratch RAM
// buffers as they do not overlap, so share their RAM2 allocation
// NOTE: The HTTP menu owns this storage until its server has stopped.
typedef union {
    char dynamicList[BROWSER_SORT_ENTRY_LIMIT][MENU_STR_LEN];
    state_device_data_t restoreDevice;
    poke_record_t trainerRecords[POKE_MAX_RECORDS];
    browser_sort_entry_t sortEntries[BROWSER_SORT_ENTRY_LIMIT];
    http_workspace_t http;
} menu_scratch_storage_t;

static_assert(sizeof(http_workspace_t) <= sizeof(browser_sort_entry_t) * BROWSER_SORT_ENTRY_LIMIT,
    "File jobs must fit the existing browser scratch allocation");

DMAMEM menu_scratch_storage_t menuScratchStorage;

#define menuDynamicList menuScratchStorage.dynamicList
#define stateRestoreDevice menuScratchStorage.restoreDevice
#define pokeTrainerRecords menuScratchStorage.trainerRecords
#define browserSortEntries menuScratchStorage.sortEntries
#define httpWorkspace menuScratchStorage.http

// I/O pin assignments
static const uint8_t LED_PIN = 13;
static const uint8_t DATA_DIS_PIN = 29;
static const uint8_t DATA_OUT_PIN = 36;  // 1 = output, 0 = input
static const uint8_t RESET_PIN = 31;
static const uint8_t RESET_IN_PIN = 2;
static const uint8_t BUTTON_PIN = 33;
static const uint8_t ROMCS_PIN = 37;
static const uint8_t ROMCS_IN_PIN = 3;
static const uint8_t IF1_DIS_PIN = 5;
static const uint8_t NMI_PIN = 30;
static const uint8_t RD_PIN = 1;
static const uint8_t WR_PIN = 0;
static const uint8_t MREQ_PIN = 24;
static const uint8_t IOREQ_PIN = 25;
static const uint8_t M1_PIN = 4;
static const uint8_t ESP_ENABLE = 28;
static const uint8_t SD_CS_PIN = 46;

static const uint8_t INPUT_PINS[] = {
    RESET_IN_PIN, MREQ_PIN, RD_PIN, IOREQ_PIN, WR_PIN, M1_PIN, ROMCS_IN_PIN,
    19, 18, 14, 15, 40, 41, 17, 16, 22, 23, 20, 21, 38, 39, 26, 27, // Address bus
    BUTTON_PIN, ESP_ENABLE
};

static const uint32_t RD_PIN_BITMASK = CORE_PIN1_BITMASK;
static const uint32_t WR_PIN_BITMASK = CORE_PIN0_BITMASK;
static const uint32_t M1_PIN_BITMASK = CORE_PIN4_BITMASK;
static const uint32_t IOREQ_PIN_BITMASK = CORE_PIN25_BITMASK;
static const uint32_t MREQ_PIN_BITMASK = CORE_PIN24_BITMASK;
static const uint32_t A15_PIN_BITMASK = CORE_PIN27_BITMASK;
static const uint32_t A14_PIN_BITMASK = CORE_PIN26_BITMASK;
static const uint32_t A13_PIN_BITMASK = CORE_PIN39_BITMASK;
static const uint32_t A12_PIN_BITMASK = CORE_PIN38_BITMASK;
static const uint32_t ROMCS_IN_PIN_BITMASK = CORE_PIN3_BITMASK;
static const uint32_t DATA_OUT_PIN_BITMASK = CORE_PIN36_BITMASK;
static constexpr WriteDataTable writeDataTable(DATA_OUT_PIN_BITMASK);

static const uint8_t DATA_PINS[] = { 6, 7, 8, 9, 10, 11, 12, 32 };

static const uint32_t GPIO7_DATA_MASK = (CORE_PIN6_BITMASK | CORE_PIN7_BITMASK |
    CORE_PIN8_BITMASK | CORE_PIN9_BITMASK |
    CORE_PIN10_BITMASK | CORE_PIN11_BITMASK |
    CORE_PIN12_BITMASK | CORE_PIN32_BITMASK);

static const uint8_t OUTPUT_PINS[] = {
    LED_PIN, ROMCS_PIN, NMI_PIN, IF1_DIS_PIN
};

// Mask for A15 and A14 and ^MREQ
static const uint32_t ROM_ADDRESS_MASK = (A15_PIN_BITMASK | A14_PIN_BITMASK | MREQ_PIN_BITMASK);

// Number of SD detection retries
static const uint8_t NUM_SD_RETRIES = 5;

// Global state
volatile bool bootIntoMenu = false;
volatile bool afterFirstReset = false;
volatile bool isDeviceDisabled = false;
volatile bool loadRomSets = false;
volatile bool sdCardPresent = false;
volatile bool sdioEnabled = false;
volatile run_state_t globalState = STATE_RESET;
// The RD or WR pin mask identifies the one strobe already serviced.
volatile uint32_t busActiveStrobe = 0;
volatile bool if1ControlWriteActive = false;
volatile bool nmiPending = false;
volatile rom_select_t nmiRomTarget = ROM_ROM0;

// State save and load
volatile int8_t stateActiveSlot = -1;
volatile uint8_t stateSaveSlot = 0;
volatile bool stateStartLoad = false;

// Reset and NMI debouncing
volatile trigger_state_t resetTrigState = TRIGGER_ACTIVE;
volatile uint32_t resetTrigExitCount = TRIGGER_DELAY_CNT;
volatile uint32_t resetHardTrigCount = HARD_RESET_DELAY_CNT;
volatile bool resetHardTrigArmed = false;
volatile trigger_state_t buttonTrigState = TRIGGER_READY;
volatile uint32_t buttonTrigExitCount = 0;

// Soft ROM storage
// NOTE: Workaround for LTO optimisation placing PROGMEM/FLASHMEM into RAM1.
// The built-in ROMs had been constant arrays marked for Flash memory, but the
// LTO optimisation places them back into RAM1 - so, given RAM1 is already
// initialised, move to doing a direct initialisation with the built-in ROMs
static const uint16_t RAM_PAGE_SIZE = 0x2000;
static const uint16_t ROM_PAGE_SIZE = (RAM_PAGE_SIZE * 2);
static const uint16_t LPRINT_ROM_SIZE = 0x800;
volatile uint8_t lprintRom[LPRINT_ROM_SIZE] __attribute__((aligned(16)));
volatile uint8_t romArray[ROM_PAGE_COUNT][RAM_PAGE_SIZE] __attribute__((aligned(16))) = {
    {}, // ROM_PAGE_ROM0
    {},
    {}, // ROM_PAGE_ROM1
    {},
    {}, // ROM_PAGE_ROM2
    {},
    {}, // ROM_PAGE_ROM3
    {},
    // ROM_PAGE_IF1
#ifdef ENABLE_BUILTIN_ROM_IF1
#include "if1-2_rom.h"
#else
    {},
#endif
    {},
    // ROM_PAGE_MF128
#ifdef ENABLE_BUILTIN_ROM_MF128
#include "mf128_rom.h"
#else
    {},
#endif
    {}, // (Multiface 128 RAM)
    {}, // ROM_PAGE_DIVMMC
    {}  // ROM_PAGE_MENU
};

// Soft ROM banking
volatile rom_select_t romSelected = ROM_ROM0;
volatile bank_select_t romArraySelected = BANK_ROM0;
volatile uint32_t romPaged = 0x01;
volatile uint8_t* romPtr = romArray[0];
volatile uint16_t romArrayPresent = 0;
volatile bool romEnabled = false;
volatile bool romCsPending = false;
volatile bool romCsEnable = false;

// Spectrum 128k/+3 ROMs
volatile bool rom1Present = false;
volatile bool rom23Present = false;
volatile bool rom1Paged = false;
volatile bool rom23Paged = false;

// DivMMC with total 512KB of RAM
static const uint16_t RAM_PAGE_COUNT = 16;
static const uint16_t EXT_RAM_PAGE_COUNT = 48;
volatile uint8_t divMmcRamArray[RAM_PAGE_COUNT][RAM_PAGE_SIZE] __attribute__((aligned(16)));
volatile DMAMEM uint8_t divMmcExtRamArray[EXT_RAM_PAGE_COUNT][RAM_PAGE_SIZE] __attribute__((aligned(16)));
typedef struct {
    bool present;
    bool romPresent;
    bool enabled;
    bool extRamPresent;
    bool romEnabled;
    bool sdReadOnly;
    bool toggle;
    bool autoMap;
    bool conMem;
    bool mapRam;
    bool allRamPresent;
    bool allRamEnabled;
    bool allRam;
    bool allRamActive;
    bool writeLock;
    bool mapDisable;
    bool mapRamPage;
    bool bankRom23;
    bool bankRom01;
    bool bankRom01Locked;
    uint8_t ramBank;
    bool ramBankMapRam;
    bool preserveRam;
    bool extRamEnabled;
    bool allRamClearOnReset;
    bool inGameUnmount;
    bool mapRamClearOnReset;
} div_mmc_state_t;
volatile div_mmc_state_t divMmcState = {};
volatile uint8_t* divMmcRomPtr = romArray[ROM_PAGE_DIVMMC];
volatile uint8_t* divMmcRamPtr = divMmcRamArray[0];

// Multiface 128
volatile bool mf128Present = false;
volatile bool mf128Enabled = false;
volatile bool mf128ActiveNMI = false;
volatile bool mf128LoadGenie = false;
volatile bool mf128GeniePending = true;

// Interface 1
volatile bool interface1Present = false;
volatile bool interface1Enabled = false;
volatile bool interface1Removed = false;

// ZXC2 cartridge
volatile bool zxC2Present = false;
volatile bool zxC2Lock = false;
volatile bool zxC2ShadowRom = false;
volatile uint8_t zxC2RomBank = 0x00;

// Dandanator Mini flash cartridge
static const uint16_t MLD_HEADER_OFFSET = 0x3FEA;
static const uint16_t MLD_SIGNATURE_OFFSET = 0x3FFC;
static const uint8_t MLD_MAX_PAGE_COUNT = RAM_PAGE_COUNT + EXT_RAM_PAGE_COUNT;
static const uint8_t MLD_MAX_SLOT_COUNT = MLD_MAX_PAGE_COUNT / 2;
static const uint8_t MLD_SECTORS_PER_SLOT = 4;
static const uint8_t MLD_MAX_SAVE_SECTOR_COUNT = 4;
static const uint8_t MLD_SECTOR_COUNT = MLD_MAX_PAGE_COUNT * 2;
static const uint32_t MLD_PULSE_TIMEOUT_CNT =
    (uint32_t)((TEENSY_CLK_FREQ / 1000000ULL) * 32ULL);
static const uint32_t MLD_SPECIAL_TIMEOUT_CNT =
    (uint32_t)((TEENSY_CLK_FREQ / 1000000ULL) * 512ULL);
volatile bool mldPresent = false;
volatile uint8_t mldSlotCount = 0;
volatile bool mldCmdLocked = false;
volatile bool mldCmdDisabled = false;
volatile uint8_t mldCurrentSlot = 1;
volatile uint8_t mldPreviousSlot = 1;
volatile mld_eep_program_t mldEepProgram = MLD_EEP_IDLE;
volatile uint8_t mldEepSector = 0x00;
volatile uint16_t mldEepProgramRemaining = 0;
volatile uint8_t mldCmdOpcode = 0x00;
volatile uint8_t mldCmdData1 = 0x00;
volatile uint8_t mldCmdData2 = 0x00;
volatile uint16_t mldCmdRepeat = 0x0000;
volatile mld_pulse_state_t mldPulseState = MLD_PULSE_IDLE;
volatile uint32_t mldPulseCycle = 0;

// ZXC3 flash cartridge
static const uint16_t ZXC3_PAGE_COUNT = 16;
static const size_t ZXC3_ERASE_BUSY_SECTORS_SIZE = (MLD_SECTOR_COUNT + 7) / 8;
volatile bool zxC3Present = false;
volatile bool zxC3Write = false;
volatile bool zxC3EraseBusy = false;
volatile uint8_t zxC3EraseBusySectors[ZXC3_ERASE_BUSY_SECTORS_SIZE];
volatile zxc3_flash_state_t zxC3FlashState = ZXC3_FLASH_IDLE;
volatile bool zxC3FlashSetup = false;
volatile trigger_state_t zxC3WriteTrigState = TRIGGER_READY;
volatile uint32_t zxC3WriteTrigExitCount = 0;
volatile trigger_state_t zxC3EraseTrigState = TRIGGER_READY;
volatile uint32_t zxC3EraseTrigExitCount = 0;
RingBuffer<MLD_SECTOR_COUNT> zxC3EraseBuffer;

// Virtual Microdrive cartridge
MdrZXTeensy mdrCartridge;
uint8_t mdrDrive = 1;

// Z80 snapshot loader banking
static const size_t SNA_LOADER_FIRST_SIZE = 236;
static const size_t SNA_LOADER_FINAL_SIZE = 12;
static const uint32_t SNA_LOADER_BANK_5_SIZE =
    (ROM_PAGE_SIZE - (SNA_LOADER_FIRST_SIZE + SNA_LOADER_FINAL_SIZE + 1));
volatile bool snaLoaderPresent = false;
volatile uint8_t snaLoaderBanks = 0;
volatile bool snaLoader48k = false;

// Boot menu ROM
static const uint16_t MENU_PAGE_COUNT = 4;
static const uint16_t MENU_BUFFER_SIZE = 16;
volatile bool menuEnableInGame = false;
volatile bool menuEnterOnReset = false;
volatile bool menuSelected = false;
volatile bool menuRedraw = false;
volatile bool menuTriggerNMI = false;
volatile bool menuTriggerExitNMI = false;
volatile bool menuBootstrap = false;
volatile bool menuDisable128k = false;
volatile uint8_t menuSelectedIndex = 0;
RingBuffer<MENU_BUFFER_SIZE> menuBuffer;
volatile DMAMEM uint8_t menuRamArray[MENU_PAGE_COUNT][RAM_PAGE_SIZE] __attribute__((aligned(16)));
volatile uint8_t* menuRamPtr;
volatile rom_select_t menuPrevRomSelected = ROM_ROM0;
volatile uint8_t* menuPrevRomPtr;

// DivMMC SPI/SD
static const size_t READ_BUFFER_SIZE = 1024;
static const size_t WRITE_BUFFER_SIZE = 16;
RingBuffer<WRITE_BUFFER_SIZE> sdSpiWriteBuffer;
RingBuffer<WRITE_BUFFER_SIZE> sdSpiFlagsBuffer;
SdSdioZXTeensy<READ_BUFFER_SIZE> divMmcSpi;
SdHdfZXTeensy<READ_BUFFER_SIZE> divMmcHdf;
SdHdfZXTeensy<READ_BUFFER_SIZE> divMmcSecondHdf;
volatile divmmc_spi_t divMmcDrive = DIVMMC_NONE;
volatile divmmc_spi_t divMmcDriveSlot[2];

// MB03+ UART
static const size_t UART_BUFFER_SIZE = ROM_PAGE_SIZE;
DMAMEM uint8_t uartBuffer[UART_BUFFER_SIZE] __attribute__((aligned(16)));
volatile bool uartPresent = false;
volatile bool uartEnabled = false;
UartZXTeensy espUart;

// eLeMeNt ZXi registers
volatile bool elementRegistersPresent = false;
volatile bool elementRegistersEnabled = false;
volatile uint8_t elementRegister = 0x00;
volatile uint8_t elementCpuSpeed = 0x00;
volatile uint8_t generalZxiRegister = 0x00;

// VTX5000
volatile bool modemPresent = false;
volatile bool modemEnabled = false;
volatile bool modemOnReset = true;

// RTC module
volatile bool wifiNtpPresent = false;
volatile bool wifiNtpEnabled = false;
volatile bool rtcHasTime = false;
volatile uint8_t wifiNtpTz = 48;
RtcZXTeensy rtcTeensy;
EspNtpZXTeensy wifiNtp;

// USB Kempston mouse and gamepad
USBHost usbHost;
USBHub usbHub1(usbHost);
USBHub usbHub2(usbHost);
USBHIDParser usbHidParser1(usbHost);
USBHIDParser usbHidParser2(usbHost);
MouseController usbMouse(usbHost);
JoystickController usbJoystick(usbHost);
KeyboardController usbKeyboard(usbHost);
USBDrive usbDrive(usbHost);
USBFilesystem usbFs(usbHost);
volatile bool usbPresent = false;
volatile bool usbEnabled = false;
volatile bool gamepadButtons = false;
volatile bool mousePresent = false;
volatile uint32_t mouseX = 0;
volatile uint32_t mouseY = 0;
volatile uint8_t mouseBtn = 0;
volatile bool joystickPresent = false;
volatile uint8_t joystickData = 0;
uint8_t usbKeyboardData = 0;
uint8_t usbGamepadData = 0;
volatile bool usbFsInserted = false;
uint32_t usbFsGeneration = 0;

// Tape player
TzxPlayerZXTeensy tzxPlayer;
DMAMEM TapRecorderZXTeensy::PulseBuffer tapRecorderPulses;
TapRecorderZXTeensy tapRecorder(tapRecorderPulses);
volatile bool tzxPresent = false;
volatile bool tzxEnabled = false;

// uPD765 disk controller
Dsk765ZXTeensy dskController;
volatile bool dskPresent = false;
volatile bool dskEnabled = false;
volatile bool dskEnableDriveB = false;

// Centronics printer port
PrinterZXTeensy printerPort;
volatile bool printerPresent = false;
volatile bool printerEnabled = false;
volatile bool lprintPresent = false;
volatile bool lprintEnabled = false;
volatile bool printerStrobe = true;
volatile uint8_t printerByte = 0x00;

// Spectrum read-only port state
volatile uint8_t spectrumBorder = 0x00;
volatile uint8_t spectrumBankM = 0x00;
volatile uint8_t spectrumBank678 = 0x00;
volatile uint8_t spectrumAyReg = 0x00;

// HDMI A/V over USB Serial (USB CDC)
#ifdef HDMI_CDC_OUTPUT
// NOTE: Pico2 TinyUSB CDC uses 64-byte full-speed bulk endpoints
static const uint8_t CDC_PACKET_SIZE = 64;
static const size_t CDC_BUFFER_SIZE = (6912 * 4);
static const uint8_t CDC_EXTENSION_INCREMENTAL = 0x01;
static const uint8_t CDC_EXTENSION_DECREMENTING = 0x04;
static const uint8_t CDC_ESCAPE = 0xB6;
static const uint8_t CDC_RUN_END = 0xE0;
static const uint16_t CDC_FRAME_MARKER_ADDRESS = 0xFFFC;
static const uint16_t CDC_BORDER_PHASE_BASE = 0xFD00;
static const uint16_t CDC_BORDER_PHASE_ADDRESS_MASK = 0xFF80;
static const uint16_t CDC_AUDIO_BLOCK_ADDRESS = 0xFFFA;
static const uint16_t CDC_SPECDRUM_BLOCK_ADDRESS = 0xFFF9;
static const uint16_t CDC_SPECDRUM_ENABLE_ADDRESS = 0xFFF8;
static const uint16_t CDC_AUDIO_REPEAT_ADDRESS = 0xFFF6;
static const uint16_t CDC_SPECDRUM_REPEAT_ADDRESS = 0xFFF7;
static const uint16_t CDC_TIMEX_CONTROL_ADDRESS = 0xFFFB;
static const uint16_t CDC_ULAPLUS_SELECT_ADDRESS = 0xBF3B;
static const uint16_t CDC_ULAPLUS_DATA_ADDRESS = 0xFF3B;
static const uint16_t CDC_RASTER_SOURCE_LINES = 312;
static const uint8_t CDC_RASTER_PHASE_BITS = 7;
static const uint16_t CDC_RASTER_128_TIMING = 0x01;
static const uint16_t CDC_RASTER_LEFT_BORDER_TSTATES = 26;
static const uint16_t CDC_RASTER_TIMESTAMP_INVALID = UINT16_MAX;
static const uint32_t CDC_AUDIO_SAMPLE_RATE = 44100;
static const size_t CDC_AUDIO_BUFFER_SIZE = 256;
static const size_t CDC_AUDIO_BLOCK_SAMPLES = CDC_PACKET_SIZE - 4;

// Read captured addresses directly while retaining the byte ring's aliasing
// and unaligned layout. Producers still publish complete three-byte records.
struct __attribute__((packed, may_alias)) HdmiCdcCommand {
    uint16_t address;
    uint8_t data;

    // Combine all three bytes for one address-and-data comparison.
    inline __attribute__((always_inline)) uint32_t value() const volatile
    {
        return address | (uint32_t)data << 16;
    }
};
static_assert(sizeof(HdmiCdcCommand) == 3, "CDC capture records are three bytes");
static_assert((CDC_AUDIO_BUFFER_SIZE & (CDC_AUDIO_BUFFER_SIZE - 1)) == 0,
    "Audio sample buffer size must be a power of two");

#ifdef HDMI_CDC_ULA_128K
static const uint16_t CDC_ULA_SOURCE_LINES = 311;
static const uint16_t CDC_ULA_TSTATES_PER_LINE = 228;
static const uint16_t CDC_ULA_LINE_BIAS = 1;
static const uint16_t CDC_ULA_TIMING_FLAG = CDC_RASTER_128_TIMING;
static const uint32_t CDC_FRAME_DEFAULT_CYCLES = (TEENSY_CLK_FREQ * 70908ULL / 3546900ULL);
#else
static const uint16_t CDC_ULA_SOURCE_LINES = 312;
static const uint16_t CDC_ULA_TSTATES_PER_LINE = 224;
static const uint16_t CDC_ULA_LINE_BIAS = 0;
static const uint16_t CDC_ULA_TIMING_FLAG = 0;
static const uint32_t CDC_FRAME_DEFAULT_CYCLES = (TEENSY_CLK_FREQ * 69888ULL / 3500000ULL);
#endif
static const uint32_t CDC_FRAME_MIN_ACK_CYCLES = (TEENSY_CLK_FREQ / 100);
// Approximate 50 Hz timing constants for the required 720 MHz build. Keep
// live period division and grace calculations out of the GPIO ISR.
static const uint32_t CDC_FRAME_APPROX_PERIOD_CYCLES = CDC_FRAME_DEFAULT_CYCLES;
static const uint32_t CDC_FRAME_APPROX_PHASE_TOLERANCE_CYCLES = (CDC_FRAME_APPROX_PERIOD_CYCLES / 8);
static const uint32_t CDC_FRAME_APPROX_LONG_ACK_CYCLES = CDC_FRAME_APPROX_PERIOD_CYCLES * 4;
static const uint32_t CDC_FRAME_APPROX_GRACE_CYCLES = 2 * (CDC_FRAME_APPROX_PERIOD_CYCLES / CDC_ULA_SOURCE_LINES);
static const uint32_t CDC_FRAME_APPROX_MISSED_ACK_CYCLES = CDC_FRAME_APPROX_PERIOD_CYCLES + CDC_FRAME_APPROX_GRACE_CYCLES;
static const uint8_t CDC_FRAME_SETTLING_COUNT = 2;

// HDMI A/V over USB Serial (CDC) buffers
USBSerial hdmiCdc(usbHost);
DMAMEM RingBuffer<CDC_BUFFER_SIZE> hdmiCdcBuffer;
alignas(4) uint8_t hdmiCdcOutputPacket[CDC_PACKET_SIZE] = {};

// Beeper over HDMI CDC
volatile bool hdmiTapeFeedback = false;
volatile uint8_t hdmiCdcUlaBeeper = 0;
volatile uint8_t hdmiCdcUlaBorder = 0;
volatile uint32_t hdmiCdcBeeperLastCycle = 0;
volatile uint32_t hdmiCdcBeeperEarHighCycles = 0;
volatile uint32_t hdmiCdcBeeperMicHighCycles = 0;

// Beeper sampling over HDMI CDC
alignas(4) DMAMEM uint8_t hdmiCdcAudioBuffer[CDC_AUDIO_BUFFER_SIZE];
uint16_t hdmiCdcAudioRead = 0;
uint16_t hdmiCdcAudioWrite = 0;
uint16_t hdmiCdcAudioCount = 0;
uint32_t hdmiCdcAudioCycleCount = 0;
uint32_t hdmiCdcAudioEarHighCycles = 0;
uint32_t hdmiCdcAudioMicHighCycles = 0;
uint32_t hdmiCdcAudioRemainder = 0;
uint32_t hdmiCdcAudioWaitCycles = 0;
volatile uint32_t hdmiCdcAudioOverflows = 0;
volatile uint32_t hdmiCdcAudioLateSamples = 0;
bool hdmiCdcLastPacketWasAudio = false;

// SpecDrum over HDMI CDC
volatile bool specDrumPresent = false;
volatile bool specDrumEnabled = false;
volatile uint8_t specDrumData = 0x80;
alignas(4) DMAMEM uint8_t hdmiCdcSpecDrumBuffer[CDC_AUDIO_BUFFER_SIZE];
uint16_t hdmiCdcSpecDrumRead = 0;
uint16_t hdmiCdcSpecDrumWrite = 0;
uint16_t hdmiCdcSpecDrumCount = 0;
volatile uint32_t hdmiCdcSpecDrumOverflows = 0;
bool hdmiCdcSpecDrumStreaming = false;
bool hdmiCdcLastAudioWasSpecDrum = false;

// ULA/ULAPlus/Timex over HDMI CDC
bool hdmiCdcYieldActive = false;
volatile bool hdmiCdcConnected = false;
volatile uint8_t hdmiCdcUlaPlusRegister = 0;
volatile uint8_t hdmiCdcUlaPlusMode = 0;
volatile uint8_t hdmiCdcUlaPlusPalette[64] = {};
volatile uint8_t hdmiCdcTimexControl = 0;
volatile bool hdmiCdcTimexControlValid = false;
volatile bool hdmiCdcTimexEnabled = false;
volatile bool hdmiCdcFrameSyncValid = false;
volatile uint32_t hdmiCdcFrameStartCycle = 0;
volatile uint32_t hdmiCdcPreviousFrameAckCycle = 0;
volatile uint32_t hdmiCdcFrameAckCycle = 0;
volatile bool hdmiCdcFrameAckCycleValid = false;
volatile uint32_t hdmiCdcFramePeriodCycles = CDC_FRAME_DEFAULT_CYCLES;
volatile uint32_t hdmiCdcFrameLineCycles = (CDC_FRAME_DEFAULT_CYCLES / CDC_ULA_SOURCE_LINES);
volatile uint16_t hdmiCdcLastTimestamp = CDC_RASTER_TIMESTAMP_INVALID;
volatile uint8_t hdmiCdcFrameSequence = 0;
volatile bool hdmiCdcFrameHasDisplayWrites = false;
volatile uint8_t hdmiCdcSettlingFrameCount = 0;
volatile uint32_t hdmiCdcPeriodGeneration = 0;
uint32_t hdmiCdcAppliedPeriodGeneration = 0;
#endif

// SPI and UART tick cycle counter
volatile uint32_t globalCycleCount;

// Optimised ISR functions
FASTRUN void isrFastGpios() __attribute__((hot, optimize("O3")));
FASTRUN void isrPinReset() __attribute__((hot, optimize("O3")));
FASTRUN void isrPinButton() __attribute__((hot, optimize("O3")));
inline void isrRdEvent(uint32_t gpioSix) __attribute__((always_inline, hot, optimize("O3")));
FASTRUN void isrWrEvent(uint32_t gpioSix) __attribute__((noinline, hot, optimize("O3")));
FASTRUN void isrPendingRomCs() __attribute__((noinline, hot, optimize("O3")));
FASTRUN void isrRomReadEvent(uint16_t address, uint32_t gpioNine) __attribute__((noinline, hot, optimize("O3")));
FASTRUN void isrCartridgeReadEvent(uint16_t address, uint32_t gpioNine) __attribute__((noinline, hot, optimize("O3")));
FASTRUN void isrCartridgePageEvent(uint16_t address) __attribute__((noinline, hot, optimize("O3")));
FASTRUN void isrNmiReadEvent() __attribute__((noinline, hot, optimize("O3")));
FASTRUN void isrNmiPageEvent(rom_select_t target, bool dataDriven) __attribute__((noinline, hot, optimize("O3")));
inline void isrPortReadEvent(uint32_t gpioSix) __attribute__((always_inline, hot, optimize("O3")));
FASTRUN void isrDivMmcM1Event(uint16_t address) __attribute__((noinline, hot, optimize("O3")));

// Optimised task loop functions
FASTRUN void loop() __attribute__((hot, optimize("O3")));
inline void sdSpiOnTick() __attribute__((always_inline, hot, optimize("O3")));
inline void zxC3OnTick() __attribute__((always_inline, hot, optimize("O3")));
inline void stateOnTick() __attribute__((always_inline, optimize("O3")));
#ifdef HDMI_CDC_OUTPUT
FASTRUN void subLoop() __attribute__((noinline, hot, optimize("O3")));
FASTRUN void hdmiSubLoop() __attribute__((hot, optimize("O3")));
FASTRUN void hdmiCdcOnTick() __attribute__((hot, optimize("O3")));
void hdmiOnYield() __attribute__((noinline));
#endif

// Optimised functions used by ISR
void updateDivMmcRamPtrs() __attribute__((noinline, optimize("O3")));
FASTRUN void divMmcUpdateInterfaceOne(bool passControl = false) __attribute__((noinline, hot, optimize("O3")));
inline void mldClearCommand() __attribute__((always_inline, optimize("O3")));
inline void mldClearEepProgram() __attribute__((always_inline, optimize("O3")));
void mldRunCommand(uint8_t command) __attribute__((hot, optimize("O3")));
FASTRUN void mldPulseCommand(mld_pulse_state_t pulse, uint32_t cycle) __attribute__((noinline, hot, optimize("O3")));
void updateMldSlotPtr(uint8_t slot) __attribute__((hot, optimize("O3")));
FASTRUN void setState(run_state_t state_) __attribute__((optimize("O3")));
#ifdef HDMI_CDC_OUTPUT
void hdmiCdcResolveFrameMarker() __attribute__((optimize("O3")));
inline bool hdmiCdcSendData(uint16_t address, uint8_t data) __attribute__((optimize("O3")));
inline void hdmiCdcOnReadTick(uint32_t cycle) __attribute__((always_inline, hot, optimize("O3")));
FASTRUN void hdmiCdcOnInterruptAcknowledge(const bool isAck, uint32_t cycle) __attribute__((noinline, hot, optimize("O3")));
#endif

// Optimised read ISR ROM functions
inline void updateRomPtr(bool pageNow) __attribute__((always_inline, hot, optimize("O3")));
inline void updateRomIndex(bool pageNow) __attribute__((always_inline, hot, optimize("O3")));
inline void writeRomData(uint16_t address) __attribute__((always_inline, hot, optimize("O3")));
inline void writePagedRomData(uint16_t address) __attribute__((always_inline, hot, optimize("O3")));
inline void writeDivMmcRomData(uint16_t address) __attribute__((always_inline, hot, optimize("O3")));
inline void writeZXC2RomData(uint16_t address) __attribute__((always_inline, hot, optimize("O3")));
inline uint8_t getZXC3EraseSector(uint16_t address) __attribute__((always_inline, hot, optimize("O3")));
inline bool isZXC3EraseBusyAddress(uint16_t address) __attribute__((always_inline, hot, optimize("O3")));
inline void setZXC3EraseBusySector(uint8_t sector) __attribute__((always_inline, hot, optimize("O3")));
inline void clearZXC3EraseBusySector(uint8_t sector) __attribute__((always_inline, hot, optimize("O3")));
inline void clearZXC3EraseBusySectors() __attribute__((always_inline, hot, optimize("O3")));
inline void stateLoaderFinished(bool onPageOut) __attribute__((always_inline, optimize("O3")));

#ifdef DEBUG_OUTPUT

// Debug data buffer
const size_t DEBUG_BUFFER_SIZE = (64 * 1024);
RingBuffer<DEBUG_BUFFER_SIZE> debugBuffer;
volatile bool debugTraceOn = false;
volatile uint8_t debugTraceData = 0;

inline __attribute__((always_inline, optimize("O3"))) bool writeDebugData(uint8_t data)
{
    if (debugBuffer.canWrite())
    {
        debugBuffer.write(data);
        return true;
    }
    return false;
}

inline __attribute__((always_inline, optimize("O3"))) uint8_t readDebugData()
{
    uint8_t data;
    if (debugBuffer.read(&data))
    {
        return data;
    }
    return 0xFF;
}

inline __attribute__((always_inline, optimize("O3"))) bool hasDebugData()
{
    return debugBuffer.canRead();
}

inline __attribute__((always_inline, optimize("O3"))) void traceDebug(uint16_t address)
{
    if (debugTraceOn)
    {
        debugBuffer.write(romSelected);
        debugBuffer.write(address >> 8);
        debugBuffer.write(address);
        debugBuffer.write(debugTraceData);
        /*if (!writeDebugData(romSelected) ||
            !writeDebugData(address >> 8) ||
            !writeDebugData(address) ||
            !writeDebugData(debugTraceData))
        {
            debugTraceOn = false;
        }*/
    }
}

#endif

extern unsigned long _heap_start;
extern unsigned long _heap_end;
extern char *__brkval;

uint32_t freeRAMTeensy()
{
    return (char *)&_heap_end - __brkval;
}

uint32_t freeStackTeensy()
{
    extern char _ebss[];
    auto sp = (char*) __builtin_frame_address(0);
    const uint32_t stack = sp - _ebss;
    return stack;
}

inline __attribute__((always_inline, optimize("O3"))) void writeData(uint8_t data)
{
    // Release clears the data latch while the pins are inputs, so a single
    // SET can present the new byte and direction before enabling the outputs.
    CORE_PIN10_PORTSET = writeDataTable.pins[data];
    CORE_PIN10_DDRREG |= GPIO7_DATA_MASK;
#ifdef DEBUG_OUTPUT
    debugTraceData = data;
#endif
}

inline __attribute__((always_inline, optimize("O3"))) uint8_t readData()
{
    // Decode D[7:0] from GPIO2/7
    uint32_t gpioSeven = (*(volatile uint32_t *)IMXRT_GPIO7_ADDRESS);
    uint32_t data = ((gpioSeven & 0x07) | ((gpioSeven & 0x1c00) >> 7) |
        ((gpioSeven & 0x30000) >> 10));
    return data;
}

inline __attribute__((always_inline, optimize("O3"))) void clearReadData()
{
    // Set data direction to input
    CORE_PIN29_PORTSET = CORE_PIN29_BITMASK;
    CORE_PIN10_DDRREG &= ~GPIO7_DATA_MASK;
    CORE_PIN34_PORTCLEAR = DATA_OUT_PIN_BITMASK | GPIO7_DATA_MASK;
    CORE_PIN29_PORTCLEAR = CORE_PIN29_BITMASK;
}

inline __attribute__((always_inline, optimize("O3"))) void finishControlWrite()
{
    if (if1ControlWriteActive)
    {
        // The temporary pass bypassed only the virtual-drive inhibit. Other
        // owners kept their gate throughout this write.
        if1ControlWriteActive = false;
        if (mdrCartridge.isDriveSelected())
        {
            digitalWriteFast(IF1_DIS_PIN, 1);
        }
    }
}

inline __attribute__((always_inline, optimize("O3"))) void disableData()
{
    // Set data direction to input, and high impedance
    CORE_PIN29_PORTSET = CORE_PIN29_BITMASK;
    CORE_PIN10_DDRREG &= ~GPIO7_DATA_MASK;
    CORE_PIN34_PORTCLEAR = DATA_OUT_PIN_BITMASK | GPIO7_DATA_MASK;
    busActiveStrobe = 0;
    finishControlWrite();
}

inline __attribute__((always_inline, optimize("O3"))) uint16_t decodeAddress(uint32_t gpioSix)
{
    // Decode A[15:0] from GPIO1/6
    return (gpioSix >> 16);
}

inline __attribute__((always_inline, optimize("O3"))) uint16_t decodeRamAddress(uint32_t gpioSix)
{
    // Decode A[12:0] from GPIO1/6
    return ((gpioSix & 0x1fff0000) >> 16);
}

inline __attribute__((always_inline, optimize("O3"))) uint8_t decodeLowAddress(uint32_t gpioSix)
{
    // Decode A[7:0] from GPIO1/6
    return ((gpioSix & 0x00ff0000) >> 16);
}

inline __attribute__((always_inline, optimize("O3"))) uint8_t decodeHighAddress(uint32_t gpioSix)
{
    // Decode A[15:8] from GPIO1/6
    return ((gpioSix & 0xff000000) >> 24);
}

inline __attribute__((always_inline, optimize("O3"))) void writeSdSpiWriteBuffer(sd_spi_action_t spiAction,
    uint8_t data)
{
    sdSpiFlagsBuffer.write((uint8_t)spiAction);
    sdSpiWriteBuffer.write(data);
}

inline __attribute__((always_inline, optimize("O3"))) sd_spi_action_t readSdSpiWriteBuffer(uint8_t* data)
{
    sd_spi_action_t spiAction = (sd_spi_action_t)sdSpiFlagsBuffer.readRaw();
    *data = sdSpiWriteBuffer.readRaw();
    return spiAction;
}

inline __attribute__((always_inline, optimize("O3"))) void resetSdSpi()
{
    divMmcDrive = DIVMMC_NONE;
    sdSpiFlagsBuffer.clear();
    sdSpiWriteBuffer.clear();
    divMmcSpi.reset(false);
    divMmcHdf.reset(false);
    divMmcSecondHdf.reset(false);
}

inline bool isTzxRamAvailable()
{
    return ((!divMmcState.present || !divMmcState.extRamEnabled) &&
        ((romArrayPresent & BANK_RAM) == 0) && !tapRecorder.ownsBuffer());
}

inline bool isTapRecorderRamAvailable()
{
    return (isTzxRamAvailable() && !httpEnabled && !modemPresent);
}

FLASHMEM bool beginTapRecording()
{
    bool success = false;
    if (isTapRecorderRamAvailable())
    {
        const char* appendFileName = ((tzxEnabled && !tzxPlayer.isTzxFile()) ?
            menuGetTapeFileName() : 0);
        // Release the player before publishing the shared buffer to the recorder.
        tzxEnabled = false;
        tzxPlayer.end();
        success = tapRecorder.begin(divMmcExtRamArray[0], sizeof(divMmcExtRamArray),
            appendFileName);
        if (success)
        {
            menuClearTapeFileName();
        }
    }
    return success;
}

FLASHMEM void updateTapRecording(const bool isStateReset)
{
    if (tapRecorder.ownsBuffer())
    {
        // Stop capture even when the SD filesystem cannot be reopened.
        tapRecorder.stop();
        bool success = (beginSdfsSd() && tapRecorder.end());
        if (success)
        {
            const char* fileName = tapRecorder.getOutputPath();
            if (fileName[0] != 0)
            {
                // Keep the saved tape selected for playback and subsequent appends.
                menuSetTapeFileName(fileName);

                // Load the tape into the player after save
                if (!isStateReset)
                {
                    tzxPresent = isTzxRamAvailable();
                    if (tzxPresent)
                    {
                        tzxEnabled = tzxPlayer.begin(menuGetTapeFileName(),
                            divMmcExtRamArray[0], 0, menuMachineIs48k());
                        if (tzxEnabled)
                        {
                            divMmcState.extRamEnabled = false;
                        } else {
                            menuPrintDebug(false, F_CSTR("TAP reload failed"));
                        }
                    }
                }
            }
        } else {
            if (isStateReset)
            {
                tapRecorder.discard();
                menuPrintDebug(false, F_CSTR("TAP save failed; recording discarded"));
            } else {
                menuPrintDebug(false, F_CSTR("TAP save failed; buffer retained"));
            }
        }
        if (tapRecorder.hasOverrun())
        {
            menuPrintDebug(false, F_CSTR("TAP pulse overrun: blocks skipped"));
        }
    } else if (!isStateReset)
    {
        if (!beginTapRecording())
        {
            menuPrintDebug(false, F_CSTR("TAP recording failed"));
        }
    }
}

// NOTE: sdSpiOnTick is main loop, so optimize
inline void sdSpiOnTick()
{
    if (sdSpiWriteBuffer.canRead())
    {
        uint8_t data;
        switch (readSdSpiWriteBuffer(&data))
        {
            case SD_SPI_SELECT :
                switch (data & 0x03)
                {
                    case 0x01 :
                        divMmcDrive = divMmcDriveSlot[1];
                        break;
                    case 0x02 :
                        divMmcDrive = divMmcDriveSlot[0];
                        break;
                    default :
                        divMmcDrive = DIVMMC_NONE;
                        break;
                }
                switch (divMmcDrive)
                {
                    case DIVMMC_SDHC :
                        if (!beginDivMmcSd())
                        {
                            divMmcDrive = DIVMMC_NONE;
                        }
                        break;
                    case DIVMMC_HDF_A :
                    case DIVMMC_HDF_B :
                        if (!beginSdfsSd())
                        {
                            divMmcDrive = DIVMMC_NONE;
                        }
                        break;
                    default :
                        break;
                }
                break;
            default :
                switch (divMmcDrive)
                {
                    case DIVMMC_SDHC :
                        divMmcSpi.performTick(data);
                        break;
                    case DIVMMC_HDF_A :
                        divMmcHdf.performTick(data);
                        break;
                    case DIVMMC_HDF_B :
                        divMmcSecondHdf.performTick(data);
                        break;
                    default :
                        break;
                }
                break;
        }
    }
}

// NOTE: sdSpiOnTick is main loop, so optimize
inline void zxC3OnTick()
{
    if (zxC3Present)
    {
        if (zxC3EraseBuffer.canRead())
        {
            switch (zxC3EraseTrigState)
            {
                case TRIGGER_HOLD :
                    if (!zxC3Write)
                    {
                        zxC3EraseTrigState = TRIGGER_DELAY;
                        zxC3EraseTrigExitCount = (mldPresent ?
                            MLD_ERASE_DELAY_CNT : ZXC3_ERASE_DELAY_CNT);
                    }
                    break;
                case TRIGGER_DELAY :
                    if (!zxC3Write)
                    {
                        --zxC3EraseTrigExitCount;
                        if (zxC3EraseTrigExitCount == 0)
                        {
                            uint8_t count = zxC3EraseBuffer.getSize();
                            while ((count > 0) && zxC3EraseBuffer.canRead())
                            {
                                uint8_t sector = zxC3EraseBuffer.readRaw();
                                if (mldPresent)
                                {
                                    // Dandandator 512KB flash uses 4KB sectors
                                    if (sector < 0xFF)
                                    {
                                        uint16_t address = (sector & 0x0001) ? 0x1000 : 0x0000;
                                        sector >>= 1;
                                        if (sector >= RAM_PAGE_COUNT)
                                        {
                                            memset((void*)&(divMmcExtRamArray[(sector - RAM_PAGE_COUNT)][address]),
                                                0xFF, (RAM_PAGE_SIZE / 2));
                                        } else {
                                            memset((void*)&(divMmcRamArray[sector][address]),
                                                0xFF, (RAM_PAGE_SIZE / 2));
                                        }
                                    } else {
                                        memset((void*)&(divMmcRamArray[0][0]),
                                            0xFF, (RAM_PAGE_COUNT * RAM_PAGE_SIZE));
                                        memset((void*)&(divMmcExtRamArray[0][0]),
                                            0xFF, (EXT_RAM_PAGE_COUNT * RAM_PAGE_SIZE));
                                    }
                                } else {
                                    // ZXC3 128KB flash uses 16KB sectors
                                    if (sector < 0xFF)
                                    {
                                        memset((void*)&(divMmcExtRamArray[sector][0]),
                                            0xFF, ROM_PAGE_SIZE);
                                    } else {
                                        memset((void*)&(divMmcExtRamArray[0][0]),
                                            0xFF, (ZXC3_PAGE_COUNT * RAM_PAGE_SIZE));
                                    }
                                }
                                if (sector < 0xFF)
                                {
                                    clearZXC3EraseBusySector(sector);
                                }
                                --count;
                            }
                            if (zxC3EraseBuffer.canRead())
                            {
                                zxC3EraseTrigExitCount = (mldPresent ?
                                    MLD_ERASE_DELAY_CNT : ZXC3_ERASE_DELAY_CNT);
                            } else {
                                zxC3EraseTrigState = TRIGGER_READY;
                                clearZXC3EraseBusySectors();
                            }
                        }
                    } else {
                        zxC3EraseTrigExitCount = (mldPresent ?
                            MLD_ERASE_DELAY_CNT : ZXC3_ERASE_DELAY_CNT);
                    }
                    break;
                default :
                    if (!zxC3Write)
                    {
                        zxC3EraseTrigState = TRIGGER_HOLD;
                    }
                    break;
            }
        }

        switch (zxC3WriteTrigState)
        {
            case TRIGGER_ACTIVE :
                if (!zxC3Write)
                {
                    zxC3WriteTrigState = TRIGGER_HOLD;
                }
                break;
            case TRIGGER_HOLD :
                if (!zxC3Write)
                {
                    zxC3WriteTrigState = TRIGGER_DELAY;
                    zxC3WriteTrigExitCount = TRIGGER_DELAY_CNT;
                }
                break;
            case TRIGGER_DELAY :
                if (!zxC3Write)
                {
                    --zxC3WriteTrigExitCount;
                    if (zxC3WriteTrigExitCount == 0)
                    {
                        if (mldPresent)
                        {
                            saveMldRomFile(menuGetBrowserPath());
                        } else {
                            saveZXC3RomFile(menuGetBrowserPath());
                        }
                        zxC3WriteTrigState = TRIGGER_READY;
                    }
                } else {
                    zxC3WriteTrigExitCount = TRIGGER_DELAY_CNT;
                }
                break;
            default :
                break;
        }
    }
}

inline __attribute__((always_inline, optimize("O3"))) bool isGlobalStateReset()
{
    return ((globalState & 0x02) != 0);
}

inline __attribute__((always_inline, optimize("O3"))) bool isDivMmcSelected()
{
    return (divMmcState.enabled && ((romArraySelected & (BANK_MF128 | BANK_IF1)) == 0));
}

void updateDivMmcRamPtrs()
{
    uint8_t ramBank = divMmcState.ramBank;
    uint8_t mapRamBank = (divMmcState.allRamEnabled &&
        divMmcState.mapRamPage) ?
        (divMmcState.extRamEnabled ? 59 : 11) : 3;
    divMmcState.ramBankMapRam = (divMmcState.ramBank == mapRamBank);
    if (divMmcState.allRamEnabled && divMmcState.allRam)
    {
        uint8_t page;
        if (!divMmcState.mapDisable)
        {
            // Automapping restricts AllRAM to the top two 16KB pages
            page = divMmcState.extRamEnabled ? 0x1E : 0x06;
        } else {
            // I/O 0xE3 bits 5-3, 0x1FFD bit 2 and 0x7FFD bit 4 select the 16KB page
            page = ((divMmcState.ramBank >> 1) & 0x1C) |
                (divMmcState.bankRom23 ? 0x02 : 0x00);
        }
        page |= (divMmcState.bankRom01 ? 0x01 : 0x00);
        uint8_t romBank = page << 1;
        divMmcRomPtr = (divMmcState.extRamEnabled && (romBank >= RAM_PAGE_COUNT)) ?
            divMmcExtRamArray[romBank - RAM_PAGE_COUNT] :
            divMmcRamArray[romBank & (RAM_PAGE_COUNT - 1)];
        ramBank = romBank + 1;
    } else if (divMmcState.mapRam && !divMmcState.conMem)
    {
        divMmcRomPtr = (divMmcState.extRamEnabled && (mapRamBank >= RAM_PAGE_COUNT)) ?
            divMmcExtRamArray[mapRamBank - RAM_PAGE_COUNT] :
            divMmcRamArray[mapRamBank & (RAM_PAGE_COUNT - 1)];
    } else {
        divMmcRomPtr = romArray[ROM_PAGE_DIVMMC];
    }
    divMmcRamPtr = (divMmcState.extRamEnabled && (ramBank >= RAM_PAGE_COUNT)) ?
        divMmcExtRamArray[ramBank - RAM_PAGE_COUNT] :
        divMmcRamArray[ramBank & (RAM_PAGE_COUNT - 1)];
}

FASTRUN void divMmcUpdateInterfaceOne(bool passControl)
{
    if (!interface1Present || isDivMmcSelected() || IS_ROM_PAGED(ROM_MENU) ||
        (!passControl && mdrCartridge.isDriveSelected()))
    {
        digitalWriteFast(IF1_DIS_PIN, 1);
    } else {
        digitalWriteFast(IF1_DIS_PIN, 0);
    }
}

inline __attribute__((always_inline, optimize("O3"))) void disableInternalRom()
{
    digitalWriteFast(ROMCS_PIN, 1);
    romEnabled = true;
}

inline __attribute__((always_inline, optimize("O3"))) void enableInternalRom()
{
    digitalWriteFast(ROMCS_PIN, 0);
    romEnabled = false;
}

inline __attribute__((always_inline, optimize("O3"))) void writeMultifaceReadData(uint8_t data)
{
    // Multiface can release a DivMMC inhibit. A missing physical IF1 or a
    // selected virtual drive already holds the gate closed on the old page.
    if (interface1Present && !mdrCartridge.isDriveSelected())
    {
        digitalWriteFast(IF1_DIS_PIN, 0);
    }
    digitalWriteFast(ROMCS_PIN, 1);
    writeData(data);
}

FASTRUN void isrPendingRomCs()
{
    if (!isGlobalStateReset())
    {
        romCsPending = false;
        if (romCsEnable)
        {
            disableInternalRom();
        } else {
            enableInternalRom();
        }
        divMmcUpdateInterfaceOne();
    }
}

inline __attribute__((always_inline, optimize("O3"))) void finishBusStrobe(uint32_t active)
{
    if (active == RD_PIN_BITMASK)
    {
        clearReadData();
        if (romCsPending)
        {
            isrPendingRomCs();
        }
    } else {
        finishControlWrite();
    }
    busActiveStrobe = 0;
}

inline __attribute__((always_inline, optimize("O3"))) void releaseEndedBusStrobe()
{
    const uint32_t active = busActiveStrobe;
    if (active && (GPIO6_DR & active))
    {
        finishBusStrobe(active);
    }
}

#ifdef HDMI_CDC_OUTPUT
struct HdmiCdcBeeperSnapshot
{
    uint32_t cycle;
    uint32_t earHighCycles;
    uint32_t micHighCycles;
};

inline __attribute__((always_inline, optimize("O3"))) HdmiCdcBeeperSnapshot hdmiCdcReadBeeperSnapshot();

inline __attribute__((always_inline, optimize("O3"))) HdmiCdcBeeperSnapshot hdmiCdcReadBeeperSnapshot()
{
    // Synchronise with the ISR to get latest beeper values
    HdmiCdcBeeperSnapshot snapshot;
    uint32_t lastCycle;
    uint8_t levels;
    do
    {
        lastCycle = hdmiCdcBeeperLastCycle;
        snapshot.earHighCycles = hdmiCdcBeeperEarHighCycles;
        snapshot.micHighCycles = hdmiCdcBeeperMicHighCycles;
        levels = hdmiCdcUlaBeeper;
        snapshot.cycle = ARM_DWT_CYCCNT;
    } while (lastCycle != hdmiCdcBeeperLastCycle);

    // Calculate the beeper snapshot
    const uint32_t elapsed = snapshot.cycle - lastCycle;
    if (levels & 0x10)
    {
        snapshot.earHighCycles += elapsed;
    }
    if (levels & 0x08)
    {
        snapshot.micHighCycles += elapsed;
    }
    return snapshot;
}

__attribute__((noinline, optimize("O3"))) void hdmiCdcWritePacket()
{
    for (size_t i = 0; i < CDC_PACKET_SIZE; ++i)
    {
        hdmiCdc.write(hdmiCdcOutputPacket[i]);

        // Perform regular work
        // NOTE: Keep foreground services running between USB bytes
        // Yielded service must not re-enter filesystem or USB host tasks.
        if (hdmiCdcYieldActive)
        {
            hdmiCdcSampleAudio();
        } else {
            subLoop();
        }
    }
}

inline __attribute__((optimize("O3"))) void hdmiCdcBegin()
{
    hdmiCdcConnected = false;
    hdmiCdc.writeTimeOut(0);
    hdmiCdc.begin(115200);
    hdmiCdcBuffer.clear();
    const HdmiCdcBeeperSnapshot snapshot = hdmiCdcReadBeeperSnapshot();
    hdmiCdcAudioCycleCount = snapshot.cycle;
    hdmiCdcAudioEarHighCycles = snapshot.earHighCycles;
    hdmiCdcAudioMicHighCycles = snapshot.micHighCycles;
    hdmiCdcAudioRemainder = 0;
    hdmiCdcAudioWaitCycles =
        (TEENSY_CLK_FREQ + CDC_AUDIO_SAMPLE_RATE - 1) / CDC_AUDIO_SAMPLE_RATE;
    hdmiCdcAudioRead = 0;
    hdmiCdcAudioWrite = 0;
    hdmiCdcAudioCount = 0;
    hdmiCdcSpecDrumRead = 0;
    hdmiCdcSpecDrumWrite = 0;
    hdmiCdcSpecDrumCount = 0;
    hdmiCdcSpecDrumStreaming = false;
    hdmiCdcLastAudioWasSpecDrum = false;
    hdmiCdcLastPacketWasAudio = false;
    hdmiCdcFrameSyncValid = false;
    hdmiCdcLastTimestamp = CDC_RASTER_TIMESTAMP_INVALID;
    hdmiCdcFrameHasDisplayWrites = false;
    hdmiCdcSettlingFrameCount = 0;
    hdmiCdcFrameAckCycleValid = false;
    hdmiCdcAppliedPeriodGeneration = hdmiCdcPeriodGeneration;

    // Reset the Pico HDMI over USB Serial
    hdmiCdcOutputPacket[0] = 0xFF;
    hdmiCdcOutputPacket[1] = 0xFF;
    hdmiCdcOutputPacket[2] = 0xFF;
    hdmiCdcOutputPacket[3] = 0x00;

    // Restore the current border after reset, before any queued writes
    hdmiCdcOutputPacket[4] = 0xFE;
    hdmiCdcOutputPacket[5] = 0xFF;
    hdmiCdcOutputPacket[6] = hdmiCdcUlaBorder;
    hdmiCdcOutputPacket[7] = 0x00;

    // Terminate packet
    hdmiCdcOutputPacket[8] = 0xFF;
    hdmiCdcOutputPacket[9] = 0xFF;
    hdmiCdcOutputPacket[10] = 0x00;
    hdmiCdcOutputPacket[11] = 0x00;

    // Capture may start now: writes queue behind this reset packet. Keep
    // session setup out of subLoop, and do not clear captured state afterward.
    hdmiCdcConnected = true;
    menuRedraw = true;
    hdmiCdc.write(hdmiCdcOutputPacket, CDC_PACKET_SIZE);
}

__attribute__((noinline, optimize("O3"))) void hdmiCdcSampleAudio()
{
    if (!hdmiCdcConnected ||
        ((ARM_DWT_CYCCNT - hdmiCdcAudioCycleCount) < hdmiCdcAudioWaitCycles))
    {
        return;
    }

    const HdmiCdcBeeperSnapshot snapshot = hdmiCdcReadBeeperSnapshot();
    const uint32_t elapsed = snapshot.cycle - hdmiCdcAudioCycleCount;
    const uint64_t phase = (uint64_t)elapsed * CDC_AUDIO_SAMPLE_RATE +
        hdmiCdcAudioRemainder;
    uint32_t sampleCount = phase / TEENSY_CLK_FREQ;
    hdmiCdcAudioRemainder = phase % TEENSY_CLK_FREQ;
    hdmiCdcAudioWaitCycles = (TEENSY_CLK_FREQ - hdmiCdcAudioRemainder +
        CDC_AUDIO_SAMPLE_RATE - 1) / CDC_AUDIO_SAMPLE_RATE;

    const uint32_t earCycles = snapshot.earHighCycles - hdmiCdcAudioEarHighCycles;
    const uint32_t micCycles = snapshot.micHighCycles - hdmiCdcAudioMicHighCycles;
    hdmiCdcAudioCycleCount = snapshot.cycle;
    hdmiCdcAudioEarHighCycles = snapshot.earHighCycles;
    hdmiCdcAudioMicHighCycles = snapshot.micHighCycles;

    // Match the Pico's 55:14 EAR/MIC resistor weighting. All normalization is
    // foreground-only; the ISR just accumulates unsigned cycle counts.
    const uint64_t weightedCycles = (uint64_t)earCycles * 55 +
        (uint64_t)micCycles * 14;
    const uint64_t fullScale = (uint64_t)elapsed * 69;
    const uint8_t sample = (weightedCycles * 255 + fullScale / 2) / fullScale;

    // Sample the independent DAC on the same clock without adding GPIO ISR
    // work. Start only after the Pico has been told to enable this stream.
    const bool sampleSpecDrum = specDrumEnabled && hdmiCdcSpecDrumStreaming;
    const uint8_t drumSample = specDrumData;

    // A late snapshot preserves total pulse area but cannot reconstruct past
    // sample boundaries. Spread its average across the elapsed periods.
    if (sampleCount > 1)
    {
        hdmiCdcAudioLateSamples += sampleCount - 1;
    }
    if (sampleCount > CDC_AUDIO_BUFFER_SIZE)
    {
        hdmiCdcAudioOverflows += sampleCount - CDC_AUDIO_BUFFER_SIZE;
        if (sampleSpecDrum)
        {
            hdmiCdcSpecDrumOverflows += sampleCount - CDC_AUDIO_BUFFER_SIZE;
        }
        sampleCount = CDC_AUDIO_BUFFER_SIZE;
    }
    if (hdmiCdcAudioCount + sampleCount > CDC_AUDIO_BUFFER_SIZE)
    {
        const uint32_t discard = hdmiCdcAudioCount + sampleCount - CDC_AUDIO_BUFFER_SIZE;
        hdmiCdcAudioRead = (hdmiCdcAudioRead + discard) & (CDC_AUDIO_BUFFER_SIZE - 1);
        hdmiCdcAudioCount -= discard;
        hdmiCdcAudioOverflows += discard;
    }
    if (sampleSpecDrum && hdmiCdcSpecDrumCount + sampleCount > CDC_AUDIO_BUFFER_SIZE)
    {
        const uint32_t discard = hdmiCdcSpecDrumCount + sampleCount - CDC_AUDIO_BUFFER_SIZE;
        hdmiCdcSpecDrumRead = (hdmiCdcSpecDrumRead + discard) & (CDC_AUDIO_BUFFER_SIZE - 1);
        hdmiCdcSpecDrumCount -= discard;
        hdmiCdcSpecDrumOverflows += discard;
    }
    while (sampleCount-- != 0)
    {
        hdmiCdcAudioBuffer[hdmiCdcAudioWrite] = sample;
        hdmiCdcAudioWrite = (hdmiCdcAudioWrite + 1) & (CDC_AUDIO_BUFFER_SIZE - 1);
        ++hdmiCdcAudioCount;
        if (sampleSpecDrum)
        {
            hdmiCdcSpecDrumBuffer[hdmiCdcSpecDrumWrite] = drumSample;
            hdmiCdcSpecDrumWrite = (hdmiCdcSpecDrumWrite + 1) & (CDC_AUDIO_BUFFER_SIZE - 1);
            ++hdmiCdcSpecDrumCount;
        }
    }
}

inline __attribute__((optimize("O3"))) bool hdmiCdcSendData(uint16_t address, uint8_t data)
{
    if (hdmiCdcConnected && (hdmiCdcBuffer.getFree() >= 3))
    {
        uint8_t buffer[3];
        buffer[0] = address & 0xFF;
        buffer[1] = address >> 8;
        buffer[2] = data;
        hdmiCdcBuffer.writeFixedBlock(buffer);
        return true;
    }
    return false;
}

FASTRUN void hdmiCdcOnInterruptAcknowledge(const bool isAck, uint32_t cycle)
{
    if (isAck && hdmiCdcFrameSyncValid)
    {
        const uint32_t elapsed = cycle - hdmiCdcFrameStartCycle;
        const uint32_t phaseLowerBound =
            CDC_FRAME_APPROX_PERIOD_CYCLES -
            CDC_FRAME_APPROX_PHASE_TOLERANCE_CYCLES;
        const uint32_t phaseUpperBound =
            CDC_FRAME_APPROX_PERIOD_CYCLES +
            CDC_FRAME_APPROX_PHASE_TOLERANCE_CYCLES;
        if ((elapsed < CDC_FRAME_MIN_ACK_CYCLES) ||
            ((elapsed <= CDC_FRAME_APPROX_LONG_ACK_CYCLES) &&
            ((elapsed < phaseLowerBound) ||
            (elapsed > phaseUpperBound))))
        {
            return;
        }
    }

    const bool frameChanged =
        (hdmiCdcLastTimestamp != CDC_RASTER_TIMESTAMP_INVALID) ||
        hdmiCdcFrameHasDisplayWrites;
    const bool markerNeeded = !hdmiCdcFrameSyncValid || frameChanged ||
        (hdmiCdcSettlingFrameCount != 0);
    if (markerNeeded)
    {
        if (hdmiCdcBuffer.getFree() < 3)
        {
            return;
        }

        const uint8_t sequence = hdmiCdcFrameSequence + 1;
        uint8_t marker[3];
        marker[0] = CDC_FRAME_MARKER_ADDRESS & 0xFF;
        marker[1] = CDC_FRAME_MARKER_ADDRESS >> 8;
        marker[2] = sequence;
        hdmiCdcBuffer.writeFixedBlock(marker);
        hdmiCdcFrameSequence = sequence;
        hdmiCdcLastTimestamp = CDC_RASTER_TIMESTAMP_INVALID;
        hdmiCdcFrameHasDisplayWrites = false;
        if (frameChanged || !hdmiCdcFrameSyncValid)
        {
            // Complete both fields after display changes and initial sync.
            hdmiCdcSettlingFrameCount = CDC_FRAME_SETTLING_COUNT;
        } else if (hdmiCdcSettlingFrameCount != 0)
        {
            --hdmiCdcSettlingFrameCount;
        }
    }

    if (isAck)
    {
        if (hdmiCdcFrameAckCycleValid)
        {
            hdmiCdcPreviousFrameAckCycle = hdmiCdcFrameAckCycle;
            hdmiCdcFrameAckCycle = cycle;
            ++hdmiCdcPeriodGeneration;
        } else {
            hdmiCdcFrameAckCycle = cycle;
            hdmiCdcFrameAckCycleValid = true;
        }
    } else {
        hdmiCdcFrameAckCycleValid = false;
    }

    hdmiCdcFrameStartCycle = cycle;
    hdmiCdcFrameSyncValid = true;
}

inline void hdmiCdcOnReadTick(uint32_t cycle)
{
    if (hdmiCdcFrameSyncValid)
    {
        // Generate a frame marker if one looks to have been missed eg.
        // interrupts disabled
        const uint32_t elapsed = cycle - hdmiCdcFrameStartCycle;
        if (elapsed >= CDC_FRAME_APPROX_MISSED_ACK_CYCLES)
        {
            hdmiCdcOnInterruptAcknowledge(false,
                hdmiCdcFrameStartCycle + hdmiCdcFramePeriodCycles);
        }
    }
}

inline __attribute__((always_inline, optimize("O3"))) uint16_t hdmiCdcRasterTimestamp(
    const bool isBorderWrite, uint32_t cycle, uint16_t* address)
{
    if (hdmiCdcFrameSyncValid)
    {
        const uint32_t lineCycles = hdmiCdcFrameLineCycles;
        if (lineCycles != 0)
        {
            // A source line begins at the visible left border, 52 pixel times
            // before the ULA's display fetch. Keep all writes on this same grid
            // so a border wrapping into the next line cannot move RAM backwards.
            const uint32_t lineOffset =
                lineCycles * CDC_RASTER_LEFT_BORDER_TSTATES / CDC_ULA_TSTATES_PER_LINE;
            const uint32_t elapsed = cycle - hdmiCdcFrameStartCycle + lineOffset;
            uint32_t sourceLine = elapsed / lineCycles;
            if (isBorderWrite)
            {
                // Carry horizontal border timing in the write itself so normal
                // writes can continue sharing one timestamp per source line.
                const uint32_t remainder = elapsed - sourceLine * lineCycles;
                const uint8_t borderPhase = (remainder << CDC_RASTER_PHASE_BITS) / lineCycles;
                *address = (CDC_BORDER_PHASE_BASE | borderPhase);
            }
            // Keep display line zero at protocol line 64 for both PAL models.
            // The 128K ULA starts it one physical line earlier than the 48K.
            sourceLine += CDC_ULA_LINE_BIAS;
            if (sourceLine >= CDC_RASTER_SOURCE_LINES)
            {
                sourceLine = CDC_RASTER_SOURCE_LINES - 1;
            }
            return (uint16_t)((sourceLine << CDC_RASTER_PHASE_BITS) |
                CDC_ULA_TIMING_FLAG);
        }
    }
    return 0;
}

inline __attribute__((optimize("O3"))) bool hdmiCdcSendTimedData(uint16_t address,
    uint8_t data, uint32_t cycle)
{
    if (hdmiCdcConnected)
    {
        if (!hdmiCdcFrameSyncValid)
        {
            return hdmiCdcSendData(address, data);
        } else {
            const uint16_t timestamp = hdmiCdcRasterTimestamp(
                (address == 0xFFFE), cycle, &address);
            const bool timestampChanged =
                (timestamp != hdmiCdcLastTimestamp);
            const size_t required = timestampChanged ? 6 : 3;
            if (hdmiCdcBuffer.getFree() >= required)
            {
                // Write timestamp marker first
                uint8_t buffer[3];
                if (timestampChanged)
                {
                    buffer[0] = timestamp & 0xFF;
                    buffer[1] = 0xFC;
                    buffer[2] = timestamp >> 8;
                    hdmiCdcBuffer.writeFixedBlock(buffer);
                    hdmiCdcLastTimestamp = timestamp;
                }

                // Write data
                buffer[0] = address & 0xFF;
                buffer[1] = address >> 8;
                buffer[2] = data;
                hdmiCdcBuffer.writeFixedBlock(buffer);
                return true;
            }
        }
    }
    return false;
}

void hdmiCdcResolveFrameMarker()
{
    // Synchronise with the ISR to get latest frame values
    uint32_t generation;
    uint32_t previousCycle;
    uint32_t lastCycle;
    do
    {
        generation = hdmiCdcPeriodGeneration;
        previousCycle = hdmiCdcPreviousFrameAckCycle;
        lastCycle = hdmiCdcFrameAckCycle;
    } while (generation != hdmiCdcPeriodGeneration);

    // Calculate the frame periods
    if (generation != hdmiCdcAppliedPeriodGeneration)
    {
        const uint32_t measuredPeriod = lastCycle - previousCycle;
        uint32_t period = hdmiCdcFramePeriodCycles;
        const uint32_t measurementError =
            (measuredPeriod >= period) ?
            (measuredPeriod - period) : (period - measuredPeriod);
        if (measurementError <= (period / 8))
        {
            const int32_t error = (int32_t)(measuredPeriod - period);
            period = (uint32_t)((int32_t)period + (error / 8));

            // Publish the measured line period to the GPIO capture interrupt
            // with one aligned word store, keeping bus capture enabled.
            // NOTE: GPIO capture must never be masked while foreground timing is updated
            hdmiCdcFrameLineCycles = period / CDC_ULA_SOURCE_LINES;
            hdmiCdcFramePeriodCycles = period;
        }
        hdmiCdcAppliedPeriodGeneration = generation;
    }
}

// Count equal data at consecutive addresses without consuming the ring.
// The result includes the preceding copy already emitted into the packet.
// Keep the repeat scanner separate so its tight loop does not spill the
// packet encoder's live state on every captured byte.
FASTRUN __attribute__((noinline, hot, optimize("O3"))) size_t hdmiCdcCountRepeats(
    const volatile uint8_t* input, uint32_t value, int32_t addressStep, size_t remainingBytes)
{
    // NOTE: input/value identify the first queued match, already checked by
    // the caller; remainingBytes includes it and excludes the emitted copy.
    const size_t address = value & 0xFFFF;
    const volatile uint8_t* const bufferStart = hdmiCdcBuffer.getBufferPointer();
    const volatile uint8_t* const bufferEnd = bufferStart + CDC_BUFFER_SIZE;
    // Reject short repeats before calculating the limits of a longer scan.
    #pragma GCC unroll 2
    for (size_t copies = 1; copies < 3; ++copies)
    {
        if (remainingBytes < (copies + 1) * 3)
        {
            return copies + 1;
        }
        value += addressStep;
        if ((value & 0xFFFF) >= 0xFF00)
        {
            return copies + 1;
        }
        input += 3;
        if (input == bufferEnd)
        {
            input = bufferStart;
        }
        if (reinterpret_cast<const volatile HdmiCdcCommand*>(input)->value() != value)
        {
            return copies + 1;
        }
    }
    // Allow at most 126 queued copies, keeping the total count within 0x7F.
    size_t limit = remainingBytes / 3;
    if (limit > 126)
    {
        limit = 126;
    }
    // Bound the scan once instead of testing reserved addresses in the loop.
    // NOTE: Ascending runs stop before 0xFF00; descending runs stop after zero.
    const size_t addressLimit = (addressStep > 0) ? (0xFF00 - address) : (address + 1);
    if (limit > addressLimit)
    {
        limit = addressLimit;
    }
    // The first queued match and both short probes have now matched.
    size_t copies = 3;
    if (copies == limit)
    {
        return copies + 1;
    }
    input += 3;
    if (input == bufferEnd)
    {
        input = bufferStart;
    }
    // Count by pointer distance on exit, and inspect four records per loop.
    // Each contiguous span is bounded before any loads, including at wrap.
    for (;;)
    {
        const volatile uint8_t* const spanStart = input;
        size_t spanCount = (bufferEnd - input) / 3;
        if (spanCount > (limit - copies))
        {
            spanCount = limit - copies;
        }
        const volatile uint8_t* const groupedEnd = input + (spanCount & ~size_t(3)) * 3;
        while (input != groupedEnd)
        {
            value += addressStep;
            if (reinterpret_cast<const volatile HdmiCdcCommand*>(input)->value() != value)
            {
                return copies + (input - spanStart) / 3 + 1;
            }
            value += addressStep;
            if (reinterpret_cast<const volatile HdmiCdcCommand*>(input + 3)->value() != value)
            {
                return copies + (input - spanStart) / 3 + 2;
            }
            value += addressStep;
            if (reinterpret_cast<const volatile HdmiCdcCommand*>(input + 6)->value() != value)
            {
                return copies + (input - spanStart) / 3 + 3;
            }
            value += addressStep;
            if (reinterpret_cast<const volatile HdmiCdcCommand*>(input + 9)->value() != value)
            {
                return copies + (input - spanStart) / 3 + 4;
            }
            input += 12;
        }
        // Check any remaining one to three records in this contiguous span.
        const volatile uint8_t* const spanEnd = spanStart + spanCount * 3;
        while (input != spanEnd)
        {
            value += addressStep;
            if (reinterpret_cast<const volatile HdmiCdcCommand*>(input)->value() != value)
            {
                return copies + (input - spanStart) / 3 + 1;
            }
            input += 3;
        }
        // Continue at the ring start only if the bounded scan has more to read.
        copies += spanCount;
        if (copies == limit)
        {
            return copies + 1;
        }
        input = bufferStart;
    }
}

// Pack captured commands into one video packet, preserving their order.
// NOTE: captured is the first command, already removed by hdmiCdcOnTick;
// remainingBytes bounds the queued snapshot and excludes that command.
FASTRUN __attribute__((noinline, hot, optimize("O3"))) void hdmiCdcPackVideoPacket(
    uint32_t captured, size_t remainingBytes, size_t outputSize)
{
    // Captured commands are complete three-byte records, so each record
    // is contiguous even when the read cursor reaches the ring boundary.
    static_assert((CDC_BUFFER_SIZE % 3) == 0, "CDC commands must not straddle the ring end");
    const volatile uint8_t* const bufferStart = hdmiCdcBuffer.getBufferPointer();
    const volatile uint8_t* const bufferEnd = bufferStart + CDC_BUFFER_SIZE;
    const volatile uint8_t* input = hdmiCdcBuffer.getReadPointer();
    for (;;)
    {
        // Keep run arithmetic native-width; reserved addresses stop a run
        // before it could wrap through the 16-bit address boundary.
        uint32_t address = captured & 0xFFFF;
        uint8_t data = captured >> 16;
        // Detect frame marker, and update frame timings
        if (address == CDC_FRAME_MARKER_ADDRESS)
        {
            hdmiCdcResolveFrameMarker();
        }

        uint8_t extension = 0x00;

        bool isRun = false;
        int32_t addressStep = 1;
        uint32_t nextAddress = 0;
        uint8_t nextData = 0;
        size_t nextDataSize = 0;
        // Peek ahead to choose a run direction outside the reserved controls.
        // Reserve its header, first escaped value and two-byte run terminator.
        if ((address < 0xFF00) && (remainingBytes >= 3))
        {
            const volatile HdmiCdcCommand* command =
                reinterpret_cast<const volatile HdmiCdcCommand*>(input);
            nextAddress = command->address;
            nextData = command->data;
            nextDataSize = (nextData == CDC_ESCAPE) ? 2 : 1;
            if (nextAddress == (address - 1))
            {
                addressStep = -1;
            }
            isRun = (nextAddress < 0xFF00) &&
                (nextAddress == (address + addressStep)) &&
                ((outputSize + 4 + nextDataSize + 2) <= CDC_PACKET_SIZE);
            if (isRun)
            {
                extension |= CDC_EXTENSION_INCREMENTAL;
                if (addressStep < 0)
                {
                    // Stack-based screen fills arrive in descending
                    // address order. Preserve that order on the wire.
                    extension |= CDC_EXTENSION_DECREMENTING;
                }
            }
        }

        // Emit the address, first data byte and run flags as one four-byte header.
        const uint32_t message = captured | (uint32_t)extension << 24;
        __builtin_memcpy(hdmiCdcOutputPacket + outputSize, &message, sizeof(message));
        outputSize += sizeof(message);

        if (isRun)
        {
            do
            {
                // Collapse repeated values within this address run.
                // The count includes the last byte already emitted;
                // only use a marker when it saves packet space.
                size_t repeatCount = 1;
                if ((nextData == data) &&
                    ((outputSize + 4) <= CDC_PACKET_SIZE))
                {
                    repeatCount = hdmiCdcCountRepeats(input,
                        nextAddress | (uint32_t)data << 16, addressStep, remainingBytes);
                }
                // A two-byte token saves space for at least four ordinary
                // copies, or three escaped B6 copies, including the first byte.
                if ((repeatCount + nextDataSize) > 4)
                {
                    // Emit B6/count in place of the additional equal values.
                    hdmiCdcOutputPacket[outputSize++] = CDC_ESCAPE;
                    hdmiCdcOutputPacket[outputSize++] = repeatCount;
                    // Advance over those records together, wrapping if needed,
                    // then publish the freed space for the GPIO producer.
                    const size_t repeatBytes = (repeatCount - 1) * 3;
                    const size_t contiguous = bufferEnd - input;
                    input = (repeatBytes >= contiguous) ?
                        bufferStart + (repeatBytes - contiguous) : input + repeatBytes;
                    hdmiCdcBuffer.setReadPointer(input);
                    address += (repeatCount - 1) * addressStep;
                    remainingBytes -= repeatBytes;
                } else if (repeatCount == 3) {
                    // Two ordinary copies tie a repeat marker. Emit both now
                    // instead of scanning this short group a second time.
                    hdmiCdcOutputPacket[outputSize++] = nextData;
                    hdmiCdcOutputPacket[outputSize++] = nextData;
                    const size_t contiguous = bufferEnd - input;
                    input = (contiguous <= 6) ? bufferStart + (6 - contiguous) : input + 6;
                    hdmiCdcBuffer.setReadPointer(input);
                    address = nextAddress + addressStep;
                    data = nextData;
                    remainingBytes -= 6;
                } else {
                    // Emit one literal, doubling B6 to distinguish it from a marker.
                    hdmiCdcOutputPacket[outputSize++] = nextData;
                    if (nextData == CDC_ESCAPE)
                    {
                        hdmiCdcOutputPacket[outputSize++] = CDC_ESCAPE;
                    }
                    address = nextAddress;
                    data = nextData;
                    input += 3;
                    if (input == bufferEnd)
                    {
                        input = bufferStart;
                    }
                    hdmiCdcBuffer.setReadPointer(input);
                    remainingBytes -= 3;
                }
                // Stop at the snapshot boundary; later ISR writes wait for a
                // subsequent packet. Otherwise peek without consuming yet.
                if (remainingBytes < 3)
                {
                    break;
                }

                const volatile HdmiCdcCommand* command =
                    reinterpret_cast<const volatile HdmiCdcCommand*>(input);
                nextAddress = command->address;
                nextData = command->data;
                nextDataSize = (nextData == CDC_ESCAPE) ? 2 : 1;
            } while ((nextAddress < 0xFF00) &&
                (nextAddress == (address + addressStep)) &&
                ((outputSize + nextDataSize + 2) <= CDC_PACKET_SIZE));
            // Close every incremental run before another header or packet end.
            hdmiCdcOutputPacket[outputSize++] = CDC_ESCAPE;
            hdmiCdcOutputPacket[outputSize++] = CDC_RUN_END;
        }
        // Start another header only when a complete command and header fit.
        if ((remainingBytes < 3) || ((outputSize + 4) > CDC_PACKET_SIZE))
        {
            break;
        }
        const volatile HdmiCdcCommand* command =
            reinterpret_cast<const volatile HdmiCdcCommand*>(input);
        captured = command->address | (uint32_t)command->data << 16;
        input += 3;
        if (input == bufferEnd)
        {
            input = bufferStart;
        }
        hdmiCdcBuffer.setReadPointer(input);
        remainingBytes -= 3;
    }
    // Append a stop header when it fits so the receiver ignores stale filler.
    // NOTE: With fewer than four bytes left, no further header can be read.
    if (outputSize + 4 <= CDC_PACKET_SIZE)
    {
        const uint32_t terminator = 0x0000FFFF;
        __builtin_memcpy(hdmiCdcOutputPacket + outputSize, &terminator, sizeof(terminator));
    }
}

FASTRUN void hdmiCdcOnTick()
{
    // Experimentally send only complete 64-byte full-speed bulk packets. After
    // encoding commands and incremental runs, append one packet terminator.
    // The Pico ignores that header and every remaining filler byte.
    // Snapshot queued input and wait until USB has room for the entire packet.
    size_t remainingBytes = hdmiCdcBuffer.getSize();
    const bool videoReady = (remainingBytes >= 3);
    const bool audioReady = (hdmiCdcAudioCount >= CDC_AUDIO_BLOCK_SAMPLES);
    const bool drumEnabled = specDrumEnabled;
    const bool drumChanged = (drumEnabled != hdmiCdcSpecDrumStreaming);
    const bool drumReady = drumEnabled && !drumChanged &&
        (hdmiCdcSpecDrumCount >= CDC_AUDIO_BLOCK_SAMPLES);
    if ((videoReady || audioReady || drumReady || drumChanged) &&
        (hdmiCdc.availableForWrite() >= CDC_PACKET_SIZE))
    {
        // subLoop can replenish audio during a send. Give queued video the
        // next turn after audio so a continuous PCM backlog cannot starve it.
        if (drumChanged)
        {
            // Drop old samples across enable changes and explicitly mute the
            // Pico when sampling stops, even when no video is being sent.
            hdmiCdcSpecDrumRead = 0;
            hdmiCdcSpecDrumWrite = 0;
            hdmiCdcSpecDrumCount = 0;
            hdmiCdcSpecDrumStreaming = drumEnabled;
            hdmiCdcOutputPacket[0] = CDC_SPECDRUM_ENABLE_ADDRESS & 0xFF;
            hdmiCdcOutputPacket[1] = CDC_SPECDRUM_ENABLE_ADDRESS >> 8;
            hdmiCdcOutputPacket[2] = drumEnabled ? 1 : 0;
            hdmiCdcOutputPacket[3] = 0;
            const uint32_t terminator = 0x0000FFFF;
            __builtin_memcpy(hdmiCdcOutputPacket + 4, &terminator, sizeof(terminator));
            hdmiCdcLastPacketWasAudio = true;
        } else if ((audioReady || drumReady) && (!videoReady || !hdmiCdcLastPacketWasAudio))
        {
            // One header plus 60 PCM bytes, rather than one padded packet per
            // changed level. Sampling continues even while CDC is backpressured.
            // Alternate the audio sources as well as giving video its turn.
            const bool sendSpecDrum = drumReady && (!audioReady || !hdmiCdcLastAudioWasSpecDrum);
            const uint16_t address = sendSpecDrum ? CDC_SPECDRUM_BLOCK_ADDRESS : CDC_AUDIO_BLOCK_ADDRESS;
            const uint8_t* const audioBuffer = sendSpecDrum ? hdmiCdcSpecDrumBuffer : hdmiCdcAudioBuffer;
            uint16_t& audioRead = sendSpecDrum ? hdmiCdcSpecDrumRead : hdmiCdcAudioRead;
            uint16_t& audioCount = sendSpecDrum ? hdmiCdcSpecDrumCount : hdmiCdcAudioCount;
            hdmiCdcOutputPacket[0] = address & 0xFF;
            hdmiCdcOutputPacket[1] = address >> 8;
            hdmiCdcOutputPacket[2] = CDC_AUDIO_BLOCK_SAMPLES;
            hdmiCdcOutputPacket[3] = 0x00;
            const size_t first = CDC_AUDIO_BUFFER_SIZE - audioRead;
            if (first >= CDC_AUDIO_BLOCK_SAMPLES)
            {
                // Copy the whole PCM block directly when it does not wrap.
                memcpy(hdmiCdcOutputPacket + 4, audioBuffer + audioRead,
                    CDC_AUDIO_BLOCK_SAMPLES);
            } else if ((audioRead & 3) == 0) {
                // Normal packet reads remain word aligned. Keep wrapped
                // copies word-sized too; overflow-discard offsets fall back
                // to the general byte-aligned copy below.
                size_t offset = audioRead;
                #pragma GCC unroll 15
                for (size_t i = 0; i < CDC_AUDIO_BLOCK_SAMPLES; i += 4)
                {
                    uint32_t samples;
                    __builtin_memcpy(&samples, audioBuffer + offset, sizeof(samples));
                    __builtin_memcpy(hdmiCdcOutputPacket + 4 + i, &samples, sizeof(samples));
                    offset = (offset + 4) & (CDC_AUDIO_BUFFER_SIZE - 1);
                }
            } else {
                // Split an unaligned wrapped block between ring end and start.
                memcpy(hdmiCdcOutputPacket + 4, audioBuffer + audioRead, first);
                memcpy(hdmiCdcOutputPacket + 4 + first, audioBuffer,
                    CDC_AUDIO_BLOCK_SAMPLES - first);
            }
            // Consume all 60 samples once the packet owns a copy of them.
            audioRead = (audioRead + CDC_AUDIO_BLOCK_SAMPLES) &
                (CDC_AUDIO_BUFFER_SIZE - 1);
            audioCount -= CDC_AUDIO_BLOCK_SAMPLES;
            hdmiCdcLastPacketWasAudio = true;
            hdmiCdcLastAudioWasSpecDrum = sendSpecDrum;
            // Encode held levels with their full duration, reclaiming the
            // remaining packet space for captured video without assuming a
            // silence midpoint or changing the reconstructed audio waveform.
            const uint8_t heldSample = hdmiCdcOutputPacket[4];
            const uint32_t repeated = (uint32_t)heldSample * 0x01010101u;
            bool held = true;
            for (size_t i = 4; i < CDC_PACKET_SIZE; i += 4)
            {
                uint32_t samples;
                __builtin_memcpy(&samples, hdmiCdcOutputPacket + i, sizeof(samples));
                if (samples != repeated)
                {
                    held = false;
                    break;
                }
            }
            if (held)
            {
                const uint16_t repeatAddress = sendSpecDrum ?
                    CDC_SPECDRUM_REPEAT_ADDRESS : CDC_AUDIO_REPEAT_ADDRESS;
                hdmiCdcOutputPacket[0] = repeatAddress & 0xFF;
                hdmiCdcOutputPacket[1] = repeatAddress >> 8;
                hdmiCdcOutputPacket[2] = heldSample;
                hdmiCdcOutputPacket[3] = CDC_AUDIO_BLOCK_SAMPLES;
                if (videoReady)
                {
                    // Publish space for GPIO capture before packing video
                    // after the audio header, using the same queued snapshot.
                    const volatile uint8_t* const start = hdmiCdcBuffer.getBufferPointer();
                    const volatile uint8_t* input = hdmiCdcBuffer.getReadPointer();
                    const volatile HdmiCdcCommand* command =
                        reinterpret_cast<const volatile HdmiCdcCommand*>(input);
                    const uint32_t captured = command->address | (uint32_t)command->data << 16;
                    input += 3;
                    if (input == (start + CDC_BUFFER_SIZE))
                    {
                        input = start;
                    }
                    hdmiCdcBuffer.setReadPointer(input);
                    hdmiCdcPackVideoPacket(captured, remainingBytes - 3, 4);
                    hdmiCdcLastPacketWasAudio = false;
                } else {
                    const uint32_t terminator = 0x0000FFFF;
                    __builtin_memcpy(hdmiCdcOutputPacket + 4, &terminator, sizeof(terminator));
                }
            }
        } else {
            // Free the first record before entering the encoder so a full ring
            // can accept GPIO-captured writes throughout packet construction.
            const volatile uint8_t* const start = hdmiCdcBuffer.getBufferPointer();
            const volatile uint8_t* input = hdmiCdcBuffer.getReadPointer();
            const volatile HdmiCdcCommand* command =
                reinterpret_cast<const volatile HdmiCdcCommand*>(input);
            const uint32_t captured = command->address | (uint32_t)command->data << 16;
            input += 3;
            if (input == (start + CDC_BUFFER_SIZE))
            {
                input = start;
            }
            hdmiCdcBuffer.setReadPointer(input);
            remainingBytes -= 3;
            // Send an isolated command directly. Frame markers still go through
            // the encoder so their timing state is updated before transmission.
            if ((remainingBytes == 0) && ((captured & 0xFFFF) != CDC_FRAME_MARKER_ADDRESS))
            {
                __builtin_memcpy(hdmiCdcOutputPacket, &captured, sizeof(captured));
                const uint32_t terminator = 0x0000FFFF;
                __builtin_memcpy(hdmiCdcOutputPacket + 4, &terminator, sizeof(terminator));
            } else {
                hdmiCdcPackVideoPacket(captured, remainingBytes, 0);
            }
            // Hand the completed video packet to the byte-wise USB sender.
            hdmiCdcLastPacketWasAudio = false;
        }
        hdmiCdcWritePacket();
    }
}
#endif

void setState(run_state_t state_)
{
    switch (state_)
    {
        case STATE_RESET_HARD :
            resetHardTrigArmed = false;
        case STATE_RESET :
        case STATE_RESET_MENU :
            resetTrigState = TRIGGER_ACTIVE;
            disableData();
            digitalWriteFast(RESET_PIN, 1);
            digitalWriteFast(LED_PIN, 1);
            enableInternalRom();
            break;
        case STATE_ROM_ENABLE :
            resetTrigState = TRIGGER_HOLD;
            resetHardTrigCount = HARD_RESET_DELAY_CNT;
            digitalWriteFast(DATA_DIS_PIN, 0);
            digitalWriteFast(RESET_PIN, 0);
            digitalWriteFast(LED_PIN, 1);
            break;
        case STATE_ROM_DISABLE :
            resetTrigState = TRIGGER_HOLD;
            resetHardTrigCount = HARD_RESET_DELAY_CNT;
            disableData();
            digitalWriteFast(RESET_PIN, 0);
            digitalWriteFast(LED_PIN, 0);
            enableInternalRom();
            break;
    }
    globalState = state_;
}

void sdFatDateTime(uint16_t* date, uint16_t* time)
{
  // Return date using FS_DATE macro to format fields.
  *date = FS_DATE(year(), month(), day());

  // Return time using FS_TIME macro to format fields.
  *time = FS_TIME(hour(), minute(), second());
}

FLASHMEM void startup_early_hook()
{
    // Force initial reset
    IOMUXC_GPR_GPR28 = 0xFFFFFFFF;
    pinMode(RESET_PIN, OUTPUT);
    digitalWriteFast(RESET_PIN, 1);

    // Set the data bus to high impedance
    IOMUXC_GPR_GPR29 = 0xFFFFFFFF;
    pinMode(DATA_DIS_PIN, OUTPUT);
    digitalWriteFast(DATA_DIS_PIN, 1);
}

FLASHMEM void startup_middle_hook()
{
    // Force millis() to be 300 to skip startup delays - see cores/teensy4/startup.c
    // ResetHandler2
    systick_millis_count = 300;
}

FLASHMEM __attribute__((noinline)) void setup()
{
    // Apply slight overclock
    set_arm_clock(TEENSY_CLK_FREQ);

    // Force initial reset
    pinMode(RESET_PIN, OUTPUT);
    digitalWriteFast(RESET_PIN, 1);

    // Set the data bus to high speed and high impedance
    pinMode(DATA_DIS_PIN, OUTPUT);
    CORE_PIN29_PADCONFIG |= IOMUXC_PAD_SRE | IOMUXC_PAD_SPEED(3);
    digitalWriteFast(DATA_DIS_PIN, 1);

    // Configure DIR pin to high speed
    pinMode(DATA_OUT_PIN, OUTPUT);
    CORE_PIN36_PADCONFIG |= IOMUXC_PAD_SRE | IOMUXC_PAD_SPEED(3);

    // Configure spectrum I/Os
    for (uint8_t i_ = 0; i_ < sizeof(OUTPUT_PINS); i_++) pinMode(OUTPUT_PINS[i_], OUTPUT);
    for (uint8_t i_ = 0; i_ < sizeof(INPUT_PINS); i_++) pinMode(INPUT_PINS[i_], INPUT_PULLUP);
    for (uint8_t i_ = 0; i_ < sizeof(DATA_PINS); i_++) pinMode(DATA_PINS[i_], OUTPUT);

    // Set data bus to high speed
    CORE_PIN6_PADCONFIG |= IOMUXC_PAD_SRE | IOMUXC_PAD_SPEED(3);
    CORE_PIN7_PADCONFIG |= IOMUXC_PAD_SRE | IOMUXC_PAD_SPEED(3);
    CORE_PIN8_PADCONFIG |= IOMUXC_PAD_SRE | IOMUXC_PAD_SPEED(3);
    CORE_PIN9_PADCONFIG |= IOMUXC_PAD_SRE | IOMUXC_PAD_SPEED(3);
    CORE_PIN10_PADCONFIG |= IOMUXC_PAD_SRE | IOMUXC_PAD_SPEED(3);
    CORE_PIN11_PADCONFIG |= IOMUXC_PAD_SRE | IOMUXC_PAD_SPEED(3);
    CORE_PIN12_PADCONFIG |= IOMUXC_PAD_SRE | IOMUXC_PAD_SPEED(3);
    CORE_PIN32_PADCONFIG |= IOMUXC_PAD_SRE | IOMUXC_PAD_SPEED(3);

    // Force the spectrum into reset
    globalCycleCount = ARM_DWT_CYCCNT;
    setState(STATE_RESET);

    // Detect debug and crashes
    menuClearDebug();
    if (CrashReport)
    {
        PrintableString report;
        CrashReport.printTo(report);
        menuPrintDebug(false, "%s", report.c_str());
    }
#ifdef DEBUG_OUTPUT
    Serial.begin(115200);
#endif

    // Configure UART
    Serial8.addMemoryForRead(uartBuffer, UART_BUFFER_SIZE);

    // Set SdFat date and time callback
    FsDateTime::setCallback(sdFatDateTime);

    // Setup RD, WR, ROMCS, reset and button ISRs
    // NOTE: Set GPIO interrupt as high priority, to avoid misses
    // Bus strobes on GPIO6
    attachInterrupt(digitalPinToInterrupt(RD_PIN), isrFastGpios, CHANGE);
    attachInterrupt(digitalPinToInterrupt(WR_PIN), isrFastGpios, CHANGE);
#ifdef HDMI_CDC_OUTPUT
    attachInterrupt(digitalPinToInterrupt(IOREQ_PIN), isrFastGpios, FALLING);
#endif
    // Interrupts on GPIO9
    attachInterrupt(digitalPinToInterrupt(ROMCS_IN_PIN), isrFastGpios, CHANGE);
    attachInterrupt(digitalPinToInterrupt(RESET_IN_PIN), isrPinReset, FALLING);
    attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), isrPinButton, FALLING);
    attachInterruptVector(IRQ_GPIO6789, &isrFastGpios);
    NVIC_SET_PRIORITY(IRQ_GPIO6789, 16);

#ifdef HDMI_CDC_OUTPUT
    // Enable the USB host
    usbHost.begin();
    usbKeyboard.attachPress(usbKeyboardPressed);
    usbKeyboard.attachRelease(usbKeyboardReleased);
    usbEnabled = true;

    // Refill the USB driver's two transmit buffers as soon as they complete.
    // Coalescing completion interrupts can leave a direct full-speed link idle
    // while captured video fills the ring. Protect only the USB register update;
    // the higher-priority Spectrum GPIO interrupt must remain enabled.
    const bool usbIrqWasEnabled = NVIC_IS_ENABLED(IRQ_USBHS);
    NVIC_DISABLE_IRQ(IRQ_USBHS);
    USBHS_USBCMD &= ~USBHS_USBCMD_ITC(0xFF);
    if (usbIrqWasEnabled)
    {
        NVIC_ENABLE_IRQ(IRQ_USBHS);
    }

    // Delay to allow USB devices to initialise
    delay(100);
#endif
}

bool beginSdCard()
{
    // Quick detect the presence of the SD card
    pinMode(SD_CS_PIN, INPUT_PULLDOWN);
    delayMicroseconds(5);
    if (digitalReadFast(SD_CS_PIN))
    {
        // Permit a number of retries to enable the SD card
        int retries_ = 0;
        while (!SD.sdfs.begin(SdioConfig(FIFO_SDIO)))
        {
            if (++retries_ >= NUM_SD_RETRIES)
            {
                return false;
            }
        }
        return true;
    }
    return false;
}

bool beginSdfsSd()
{
    if (sdioEnabled)
    {
        // Ensure SDIO accesses are finished before continuing
        divMmcSpi.end();
        while (SD.sdfs.card()->isBusy()) { yield(); };
        sdioEnabled = false;
    }
    return !sdioEnabled;
}

bool beginDivMmcSd()
{
    if (!sdioEnabled)
    {
        // Close disk images
        divMmcHdf.end();
        divMmcSecondHdf.end();

        // Commit the virtual cartridge before handing the card to raw SDIO.
        mdrCartridge.end();

        // Ensure sdfs accesses are finished before continuing
        while (SD.sdfs.card()->isBusy()) { yield(); };

        // Enable DivMMC over SDIO
        divMmcSpi.begin(SD.sdfs.card(), divMmcState.sdReadOnly);
        sdioEnabled = true;
    }
    return sdioEnabled;
}

uint16_t loadRomImage(const char* filename, char* ptr, const uint16_t size)
{
    uint16_t count = 0;
    File RomFile = SD.open(filename, FILE_READ);
    if (RomFile)
    {
        count = RomFile.readBytes(ptr, size);
        RomFile.close();
    }
    return count;
}

void loadSpectrumRomFile()
{
    // Attempt to load four 16KB ROM banks
    File RomFile = menuGetSpectrumRomFile();
    if (RomFile)
    {
        size_t count = RomFile.readBytes((char *)romArray[ROM_PAGE_ROM0], ROM_PAGE_SIZE);
        if (count > 0)
        {
            romArrayPresent |= BANK_ROM0;
            if (count >= ROM_PAGE_SIZE)
            {
                count = RomFile.readBytes((char *)romArray[ROM_PAGE_ROM1], ROM_PAGE_SIZE);
                if (count > 0)
                {
                    rom1Present = true;
                    romArrayPresent |= BANK_ROM1;
                    if (count >= ROM_PAGE_SIZE)
                    {
                        count = RomFile.readBytes((char *)romArray[ROM_PAGE_ROM2],
                            ROM_PAGE_SIZE);
                        if (count > 0)
                        {
                            rom23Present = true;
                            romArrayPresent |= (BANK_ROM2 | BANK_ROM3);
                            count = RomFile.readBytes((char *)romArray[ROM_PAGE_ROM3],
                                ROM_PAGE_SIZE);
                        }
                    }
                }
            }
        }
        RomFile.close();
    }
}

bool loadZXC2RomFile(File RomFile)
{
    // The ZXC2 cartridge is loaded into the DivMMC RAM area
    if (RomFile)
    {
        size_t count = RomFile.readBytes((char *)divMmcExtRamArray[0], RAM_PAGE_SIZE);
        if (count > 0)
        {
            zxC2Present = true;
            zxC2ShadowRom = (strncmp("SPECTRA_", RomFile.name(), 8) == 0);
            divMmcState.extRamEnabled = false;
            romArrayPresent |= BANK_RAM;
            for (uint8_t i_ = 1; i_ < EXT_RAM_PAGE_COUNT; ++i_)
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
        RomFile.close();
    }
    return zxC2Present;
}

FLASHMEM __attribute__((noinline)) void saveZXC3RomFile(const char* filePath)
{
    bool result = false;
    File saveFile = SD.open(filePath, FILE_WRITE_BEGIN);
    if (saveFile)
    {
        result = true;
        for (uint8_t i_ = 0; i_ < ZXC3_PAGE_COUNT; ++i_)
        {
            if (saveFile.write((uint8_t*)divMmcExtRamArray[i_], RAM_PAGE_SIZE) < RAM_PAGE_SIZE)
            {
                result = false;
                break;
            }
        }
        saveFile.close();
    }
    if (!result)
    {
        menuPrintDebug(false, F_CSTR("Failed to save ZXC3 '%s'"), filePath);
    }
}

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

FLASHMEM __attribute__((noinline)) bool loadSnapshotFile(File RomFile, bool isSnaFile)
{
    // Convert the Z80 snapshot into a loader ROM, in the DivMMC RAM area
    if (RomFile)
    {
        snaLoaderBanks = convertZ80toROM(RomFile, (uint8_t*)divMmcExtRamArray[0],
            (uint8_t*)divMmcExtRamArray[RAM_PAGE_COUNT], isSnaFile);
        if (snaLoaderBanks > 0)
        {
            snaLoader48k = (snaLoaderBanks <= 3) ? true : false;
            snaLoaderBanks <<= 1;
            snaLoaderPresent = true;
            divMmcState.extRamEnabled = false;
            romArrayPresent |= BANK_RAM;

            // Copy the loader for final stage into scratch RAM
            memcpy((void*)menuRamArray[2], (void*)divMmcExtRamArray[0], ROM_PAGE_SIZE);
        }
        RomFile.close();
    }
    return snaLoaderPresent;
}

bool loadForegroundRom()
{
    // Enable the DivMMC RAM
    divMmcState.extRamEnabled = divMmcState.extRamPresent;

    // Open and load the foreground ROM, if present
    rom_type_t romType;
    File RomFile = menuGetForegroundRomFile(&romType);
    switch (romType)
    {
        case TYPE_CART :
            // Interface 2 cartridge is ZXC2 with paging locked
            zxC2Lock = true;
        case TYPE_ZXC2 :
            return loadZXC2RomFile(RomFile);
        case TYPE_ZXC3 :
            if (loadZXC2RomFile(RomFile))
            {
                zxC3Present = true;
            } else {
                return false;
            }
            break;
        case TYPE_MLD :
            if (loadMldRomFile(RomFile))
            {
                zxC3Present = true;
            } else {
                return false;
            }
            break;
        case TYPE_Z80 :
        case TYPE_SNA :
            return loadSnapshotFile(RomFile, (romType != TYPE_Z80));
        default :
            break;
    }
    return true;
}

void resetEspWifi()
{
    // Disable the ESP-01S
    pinMode(ESP_ENABLE, OUTPUT);
    digitalWriteFast(ESP_ENABLE, 0);

    // Delay to allow ESP-01S reset to take effect
    delay(1);

    // Clear the UART
    wifiNtp.end();
    espUart.end(true);
    wifiNtpEnabled = false;
}

FLASHMEM __attribute__((noinline)) void handleStateResetEntry()
{
#ifdef DEBUG_OUTPUT
    if (afterFirstReset)
    {
        // Stop the trace
        debugTraceOn = false;

        // Dump the debug buffer
        Serial.printf("START\n");
        Serial.printf("Trace %db\n", debugBuffer.getSize());
        while (hasDebugData())
        {
            while ( (uint) Serial.availableForWrite() <  0x400);
            //Serial.printf("%02x:%02x%02x@%02x, ", readDebugData(), readDebugData(),
            //    readDebugData(), readDebugData());
            Serial.printf("%02x:%02x, ", readDebugData(), readDebugData());
        }
        Serial.printf("\nEND\n");
        while ( (uint) Serial.availableForWrite() <  0x400);

        // Dump the RAM banks
        /*for (uint8_t i_ = 0; i_ < RAM_PAGE_COUNT; ++i_)
        {
            for (uint16_t j_ = 0; j_ < RAM_PAGE_SIZE; j_ += 0x400)
            {
                while ( (uint) Serial.availableForWrite() <  0x400);
                Serial.write((char*)&divMmcRamArray[i_][j_], 0x400);
            }
        }
        for (uint8_t i_ = 0; i_ < EXT_RAM_PAGE_COUNT; ++i_)
        {
            for (uint16_t j_ = 0; j_ < RAM_PAGE_SIZE; j_ += 0x400)
            {
                while ( (uint) Serial.availableForWrite() <  0x400);
                Serial.write((char*)&divMmcExtRamArray[i_][j_], 0x400);
            }
        }*/

        // Reset the trace buffer
        debugBuffer.clear();
    }
#endif

    // Detect first reset, or button being pressed, for menu ROM
    bool isButtonHeld = false;
    if (!digitalReadFast(BUTTON_PIN))
    {
        isButtonHeld = true;
        menuEnterOnReset = true;

        // Wait for button release
        while (!digitalReadFast(BUTTON_PIN))
        {
            delay(75);
        }
    }

    // Reset the soft ROM detection state
    bool initialiseRam = false;
    if (menuEnterOnReset || (stateActiveSlot >= 0))
    {
        // Reset and reload the configuration to enter the menu, or load state
        afterFirstReset = false;
        isDeviceDisabled = false;
    }
    if (!afterFirstReset || loadRomSets || divMmcState.allRamClearOnReset)
    {
        // Reset the DivMMC AllRAM control register
        // NOTE: The DivMMC AllRAM control register (optionally) survives
        // ordinary Spectrum resets
        divMmcState.allRam = false;
        divMmcState.writeLock = false;
        divMmcState.mapDisable = false;
        divMmcState.mapRamPage = false;
    }
    if (!afterFirstReset || loadRomSets || divMmcState.mapRamClearOnReset)
    {
        // Preserve MAPRAM only across ordinary resets when configured.
        divMmcState.mapRam = false;
    }
    if (!afterFirstReset || loadRomSets)
    {
        // Full menu and hard resets start each card's protocol from idle.
        divMmcHdf.reset(true);
        divMmcSecondHdf.reset(true);
        divMmcSpi.reset(true);
    }
    if (!afterFirstReset)
    {
        zxC2Present = false;
        zxC3Present = false;
        mldPresent = false;
        snaLoaderPresent = false;
        tzxPresent = false;
        menuClearConfiguration();

        // Load the ROMs, and clear RAMs
        loadRomSets = true;
        initialiseRam = true;
        divMmcState.preserveRam = false;

        // Clear the menu action
        menuResetAction();
    }

    // Initialise the RAM banks
    if (loadRomSets || !divMmcState.preserveRam)
    {
        romArrayPresent &= ~(BANK_RAM);
        memset((void*)divMmcRamArray, 0xFF, (RAM_PAGE_COUNT * RAM_PAGE_SIZE));
        memset((void*)divMmcExtRamArray, 0xFF, (EXT_RAM_PAGE_COUNT * RAM_PAGE_SIZE));
    }
    if (initialiseRam)
    {
        // NOTE: Preserve Multiface 128 RAM across Spectrum resets and menu exits
        memset((void*)&(romArray[ROM_PAGE_MF128][RAM_PAGE_SIZE]), 0xFF, RAM_PAGE_SIZE);
        menuInitialiseRam();
        mf128GeniePending = true;
    }

    // Update the RTC registers, if necessary
    rtcTeensy.updateRtc();

    // Initialise the device soft ROMs
    if (loadRomSets)
    {
        // Reset the soft ROM state
        romArrayPresent = 0;
        rom1Present = false;
        rom23Present = false;
        loadRomSets = false;

        // Reset the "dynamic ROM" state
        zxC2Present = false;
        zxC3Present = false;
        mldPresent = false;
        zxC2ShadowRom = false;
        snaLoaderPresent = false;

        // Load configuration and soft ROMs
        if (!isDeviceDisabled)
        {
            // Load the built-in Interface 1 soft ROM
#ifdef ENABLE_BUILTIN_ROM_IF1
            romArrayPresent |= BANK_IF1;
#endif
#ifdef ENABLE_BUILTIN_ROM_MF128
            romArrayPresent |= BANK_MF128;
#endif

            // Detect the SD card
            if (!sdCardPresent)
            {
                sdCardPresent = beginSdCard();
            }

            // Load ROMs from the SD card
            if (sdCardPresent && beginSdfsSd())
            {
                // Load initial configuration
                if (!afterFirstReset)
                {
                    // NOTE: Restore the active save slot, if loading
                    int8_t prevStateActiveSlot = stateActiveSlot;
                    menuLoadConfiguration(0);
                    if (prevStateActiveSlot >= 0)
                    {
                        stateActiveSlot = prevStateActiveSlot;
                    }
                }

                // Load Interface 1 ROM
                if (loadRomImage(IF1_ROM_PATH, (char *)romArray[ROM_PAGE_IF1],
                    ROM_PAGE_SIZE) > 0)
                {
                    romArrayPresent |= BANK_IF1;
                } else if ((romArrayPresent & BANK_IF1) == 0)
                {
                    interface1Present = false;
                }

                // Load DivMMC Esxdos ROM
                if (loadRomImage(ESXMMC_BIN_PATH, (char *)romArray[ROM_PAGE_DIVMMC],
                    RAM_PAGE_SIZE) > 0)
                {
                    romArrayPresent |= BANK_DIVMMC;
                } else {
                    divMmcState.romPresent = false;
                }

                // Load Multiface 128 ROM
                if (loadRomImage(MF128_ROM_PATH, (char *)romArray[ROM_PAGE_MF128],
                    RAM_PAGE_SIZE) > 0)
                {
                    romArrayPresent |= BANK_MF128;
                } else if ((romArrayPresent & BANK_MF128) == 0)
                {
                    mf128Present = false;
                }

                // Load ZX LPrint III ROM
                if (loadRomImage(LPRINT_ROM_PATH, (char *)lprintRom,
                    LPRINT_ROM_SIZE) > 0)
                {
                    romArrayPresent |= BANK_LPRINT;
                } else {
                    lprintPresent = false;
                }

                // Load menu ROM
                if (loadRomImage(MENU_ROM_PATH, (char *)romArray[ROM_PAGE_MENU],
                    RAM_PAGE_SIZE) > 0)
                {
                    romArrayPresent |= BANK_MENU;

                    // Initialise the menu
                    menuInitialise(romArray[ROM_PAGE_MENU], menuRamArray[0]);
                } else {
                    menuEnableInGame = false;
                }

                // Attempt to restore directly into any active saved state
                if (!isButtonHeld && !menuEnterOnReset && (stateActiveSlot >= 0) &&
                    !digitalReadFast(ROMCS_IN_PIN))
                {
                    stateStartLoad = stateLoadOnStartup();
                }

                // Load Spectrum ROM
                loadSpectrumRomFile();
                if (!stateStartLoad)
                {
                    // Load the configured foreground ROM
                    if (!loadForegroundRom() && afterFirstReset)
                    {
                        menuEnterOnReset = true;
                        afterFirstReset = false;
                        handleStateResetEntry();
                        return;
                    }

                    // Page in the menu ROM on startup
                    if ((menuEnterOnReset || (!afterFirstReset && bootIntoMenu)) &&
                        !digitalReadFast(ROMCS_IN_PIN) &&
                        ((romArrayPresent & BANK_MENU) != 0))
                    {
                        menuPrevRomPtr = romArray[ROM_ROM0];
                        menuPrevRomSelected = romSelected;
                        PAGE_IN_ROM(ROM_MENU);
                        menuRamPtr = menuRamArray[0];
                    }
                }
            } else if (isButtonHeld)
            {
                isDeviceDisabled = true;
            } else {
                // Load non-SD-card configuration
                menuLoadBuiltinConfiguration();
            }
        }
    } else {
        // Unlock 128K paging when ROM present
        rom1Present = ((romArrayPresent & BANK_ROM1) != 0);
    }
}

void handleStateResetMenu()
{
    // Perform the menu action
    menuPerformAction();

    // Perform a full reset
    handleStateResetEntry();
}

void handleWarmStateReset()
{
    if (IS_ROM_PRIORITY(ROM_MENU))
    {
        // Ensure menu actions are performed on reset from menu
        if (globalState != STATE_RESET_MENU)
        {
            menuResetAction();
            setState(STATE_RESET_MENU);
        }
    } else {
        if ((romArrayPresent & BANK_RAM) != 0)
        {
            // Reload the menu after ZXC2 cartridge
            menuEnterOnReset = true;
        } else {
            // Preserve DivMMC RAM when present
            divMmcState.preserveRam = divMmcState.present;
        }

        // Reset the ESP-01S
        resetEspWifi();
    }
}

void handleHardStateReset()
{
    // Reset the ESP-01S
    resetEspWifi();

    // Perform reset into menu
    afterFirstReset = false;
    isDeviceDisabled = false;
    menuEnterOnReset = true;
}

FLASHMEM __attribute__((noinline)) void handleStateReset()
{
    // Clear any pending NMI
    nmiPending = false;
    nmiRomTarget = ROM_ROM0;
    digitalWriteFast(NMI_PIN, 0);
    romCsPending = false;
    romCsEnable = false;
    menuSelected = false;
    menuSelectedIndex = 0;
    menuTriggerNMI = false;
    menuTriggerExitNMI = false;

    // Commit tape and file manager writes
    updateTapRecording(true);
    menuStorageClose();

    // Close any partially saved or restored slots
    stateResetOperations();

    // Commit cartridge writes before reset can reopen the SD filesystem.
    mdrCartridge.end();

    // Handle actions before warm reset
    if (globalState == STATE_RESET_HARD)
    {
        handleHardStateReset();
    } else if (afterFirstReset)
    {
        handleWarmStateReset();
    }

    // Enable the ESP-01S
    pinMode(ESP_ENABLE, INPUT_PULLUP);

    // Reset the UART state, and clear buffers
    httpStopServer();
    if (!wifiNtpEnabled)
    {
        // NOTE: wifiNtpEnabled persists UART across reset
        espUart.end(false);
    }

    // Stop the tape
    if (tzxEnabled)
    {
        tzxPlayer.end();
    }

    // Stop the disk
    if (dskEnabled)
    {
        dskController.end();
    }

    // Stop the printer
    printerPort.end();

    // Reset the banking state
    romPaged = 0x01;
    rom1Paged = false;
    rom23Paged = false;
    interface1Enabled = false;
    divMmcState.enabled = false;
    divMmcState.allRamActive = false;
    divMmcState.romEnabled = false;
    divMmcState.toggle = false;
    divMmcState.conMem = false;
    divMmcState.autoMap = false;
    divMmcState.ramBank = 0;
    divMmcRamPtr = divMmcRamArray[0];
    divMmcState.ramBankMapRam = false;
    mf128Enabled = false;
    mf128ActiveNMI = false;
    zxC2Lock = false;
    zxC2RomBank = 0x00;
    zxC2ShadowRom = false;
    zxC3Write = false;
    clearZXC3EraseBusySectors();
    zxC3FlashState = ZXC3_FLASH_IDLE;
    zxC3FlashSetup = false;
    zxC3WriteTrigState = TRIGGER_READY;
    mldCmdLocked = false;
    mldCmdDisabled = false;
    mldCurrentSlot = 1;
    mldPreviousSlot = 1;
    mldClearCommand();
    mldCmdData1 = 0;
    mldCmdData2 = 0;
    mldEepProgram = MLD_EEP_IDLE;
    mldEepSector = 0;
    mldEepProgramRemaining = 0;
    uartEnabled = false;
    elementRegistersEnabled = false;
    elementRegister = 0x00;
    elementCpuSpeed = 0x00;
    generalZxiRegister = 0x00;
    tzxEnabled = false;
    dskEnabled = false;
    modemEnabled = false;
    printerEnabled = false;
    printerStrobe = true;
    printerByte = 0x00;
    lprintEnabled = false;
    romSelected = ROM_ROM0;
    romArraySelected = BANK_ROM0;
    spectrumBorder = 0x00;
    spectrumBankM = 0x00;
    spectrumBank678 = 0x00;
    divMmcState.bankRom23 = false;
    divMmcState.bankRom01 = false;
    divMmcState.bankRom01Locked = false;
    spectrumAyReg = 0x00;
#ifdef HDMI_CDC_OUTPUT
    specDrumEnabled = false;
    specDrumData = 0x80;
    hdmiCdcUlaPlusRegister = 0;
    hdmiCdcUlaPlusMode = 0;
    memset((void*)hdmiCdcUlaPlusPalette, 0,
        sizeof(hdmiCdcUlaPlusPalette));
    hdmiCdcTimexControl = 0;
    hdmiCdcTimexControlValid = false;
    hdmiCdcFrameSyncValid = false;
    hdmiCdcLastTimestamp = CDC_RASTER_TIMESTAMP_INVALID;
    hdmiCdcFramePeriodCycles = CDC_FRAME_DEFAULT_CYCLES;
    hdmiCdcFrameLineCycles = CDC_FRAME_DEFAULT_CYCLES / CDC_ULA_SOURCE_LINES;
    hdmiCdcFrameHasDisplayWrites = false;
    hdmiCdcSettlingFrameCount = 0;
#endif
    stateStartLoad = false;

    // Reset the USB detection state
    mousePresent = false;
    mouseX = 0;
    mouseY = 0;
    mouseBtn = 0xFF;
    usbMouse.mouseDataClear();
    joystickPresent = false;
    joystickData = 0;
    usbGamepadData = 0;
    usbFsInserted = false;

    // Reset the SD SPI state
    resetSdSpi();
    divMmcDriveSlot[0] = DIVMMC_NONE;
    divMmcDriveSlot[1] = DIVMMC_NONE;

    // Reset the menu and ZXC3 buffer
    menuRedraw = false;
    menuBootstrap = false;
    menuBuffer.clear();
    zxC3EraseBuffer.clear();

    // Perform specific actions
    switch (globalState)
    {
        case STATE_RESET_MENU :
            handleStateResetMenu();
            break;
        default :
            handleStateResetEntry();
            break;
    }

    // Detect if RTC is set
    if (!rtcHasTime && (year() >= 2026))
    {
        rtcHasTime = true;
    }

    // Start to get time over WiFi, when not already sync'd
    // NOTE: wifiNtpEnabled persists UART across reset
    espUart.begin(0, 0);
    if (wifiNtpPresent && !rtcHasTime && !wifiNtpEnabled)
    {
        wifiNtp.begin(&espUart);
        wifiNtpEnabled = true;
    }

    // Flag that reset has occurred
    afterFirstReset = true;
    menuEnterOnReset = false;

    // Populate the menu when active
    if (IS_ROM_PAGED(ROM_MENU))
    {
        menuBeginMain();
    } else {
        // Enable DSK, MDR and TZX peripherals
        if (dskPresent && beginSdfsSd())
        {
            dskEnabled = true;
            dskController.begin(menuGetFdcFdaPath(), dskEnableDriveB,
                menuGetFdcFdbPath());
        }
        if (interface1Present && beginSdfsSd())
        {
            mdrCartridge.begin(menuGetMdrPath(), mdrDrive);
        }
        if (tzxPresent && isTzxRamAvailable() && beginSdfsSd())
        {
            if (tzxPlayer.begin(menuGetTapeFileName(), divMmcExtRamArray[0], 0,
                menuMachineIs48k()))
            {
                tzxEnabled = true;
                divMmcState.extRamEnabled = false;
            } else {
                tzxEnabled = false;
            }
        }

        // Load Genie 128 disassembler into the Multiface 128
        if (mf128Present && mf128LoadGenie && mf128GeniePending)
        {
            if (loadRomImage(GENIE128_ROM_PATH,
                (char*)&(romArray[ROM_PAGE_MF128][RAM_PAGE_SIZE]),
                RAM_PAGE_SIZE) == RAM_PAGE_SIZE)
            {
                mf128GeniePending = false;
            }
        }

        // Enable the DivMMC
        if (divMmcState.present)
        {
            divMmcState.enabled = true;
            divMmcState.romEnabled = divMmcState.romPresent;
            char* sdaPath = menuGetDivMmcSdaPath();
            char* sdbPath = menuGetDivMmcSdbPath();
            if (sdaPath == 0)
            {
                divMmcDriveSlot[0] = DIVMMC_NONE;
            } else if (stricmp("/", sdaPath) != 0)
            {
                divMmcDriveSlot[0] = (divMmcHdf.begin(sdaPath) ?
                    DIVMMC_HDF_A : DIVMMC_NONE);
            } else {
                divMmcDriveSlot[0] = DIVMMC_SDHC;
            }
            if (sdbPath == 0)
            {
                divMmcDriveSlot[1] = DIVMMC_NONE;
            } else if (stricmp("/", sdbPath) != 0)
            {
                divMmcDriveSlot[1] = (divMmcSecondHdf.begin(sdbPath) ?
                    DIVMMC_HDF_B : DIVMMC_NONE);
            } else {
                divMmcDriveSlot[1] = ((divMmcDriveSlot[0] != DIVMMC_SDHC) ?
                    DIVMMC_SDHC : DIVMMC_NONE);
            }
        } else {
            divMmcState.extRamEnabled = false;
        }

        // Enable the Interface 1 when DivMMC is not enabled
        if (!divMmcState.enabled && interface1Present)
        {
            interface1Enabled = true;
        }

        // If UART is present and ready, then enable
        if (uartPresent)
        {
            // Load the modem ROM, if possible
            if (modemPresent)
            {
                divMmcState.extRamEnabled = false;
                if (((romArrayPresent & BANK_RAM) == 0) &&
                    (loadRomImage(MODEM_ROM_PATH, (char*)divMmcExtRamArray[0],
                        RAM_PAGE_SIZE) >= RAM_PAGE_SIZE))
                {
                    romArrayPresent |= BANK_RAM;
                    PAGE_IN_ROM(ROM_MODEM);
                }
            }

            // Wait for WiFi NTP before enabling UART
            if (!wifiNtpEnabled)
            {
                espUart.end(false);
                if (modemPresent)
                {
                    espUart.begin(0, menuGetModemUrl());
                    modemOnReset = true;
                    modemEnabled = true;
                } else {
                    espUart.begin(0, 0);
                    uartEnabled = true;
                    elementRegistersEnabled = elementRegistersPresent;
                }
            }
        }

        // Indicate if TZX files can be loaded into DivMMC RAM
        tzxPresent = isTzxRamAvailable();

        // Page in the ZXC2 cartridge, or snapshot loader ROM
        if (stateStartLoad)
        {
            PAGE_IN_ROM(ROM_SNA);
            stateStartLoad = false;
        } else if (zxC2Present)
        {
            if (!zxC2ShadowRom)
            {
                PAGE_IN_ROM(ROM_ZXC2);
            }
        } else if (snaLoaderPresent)
        {
            PAGE_IN_ROM(ROM_SNA);
        } else if (mldPresent)
        {
            PAGE_IN_ROM(ROM_MLD);
        }

        // If printer port is present, then enable
        if (printerPresent)
        {
            printerPort.begin();
            if (lprintPresent)
            {
                lprintEnabled = true;
            } else {
                printerEnabled = true;
            }
        }

#ifdef HDMI_CDC_OUTPUT
        // If SpecDrum is present, then enable
        if (specDrumPresent)
        {
            specDrumEnabled = true;
        }
#endif

        // Disable 128K paging via bootstrap, when enabled
        if (menuDisable128k && !isDeviceDisabled)
        {
            menuExitDisable128k();
        }

        // If USB mouse/gamepad is present, then enable the USB host
        if (usbPresent && !usbEnabled)
        {
            usbHost.begin();
            usbKeyboard.attachPress(usbKeyboardPressed);
            usbKeyboard.attachRelease(usbKeyboardReleased);
            usbEnabled = true;

            // Delay to allow USB devices to initialise
            delay(100);
        }
    }

    // Page in the DivMMC AllRam as required
    // NOTE: The DivMMC AllRAM control register (optionally) survives ordinary
    // Spectrum resets
    divMmcState.allRamEnabled = divMmcState.present && divMmcState.allRamPresent;
    divMmcState.allRamActive = divMmcState.enabled &&
        divMmcState.allRamEnabled && divMmcState.allRam;
    updateDivMmcRamPtrs();
    if (divMmcState.allRamActive)
    {
        PAGE_IN_ROM(ROM_DIVMMC);
    }

#ifdef HDMI_CDC_OUTPUT
    if (usbEnabled)
    {
        hdmiCdcUlaBeeper = 0;
        hdmiCdcBeeperEarHighCycles = 0;
        hdmiCdcBeeperMicHighCycles = 0;
        hdmiCdcBeeperLastCycle = ARM_DWT_CYCCNT;
        hdmiCdcUlaBorder = 0;
        if (!hdmiCdcConnected)
        {
            // Allow time for HDMI CDC enumeration when not already present
            elapsedMillis usbWait;
            while (!hdmiCdc && (usbWait < 400))
            {
                usbHost.Task();
                delay(1);
            }
        }
        if (hdmiCdc)
        {
            hdmiCdcBegin();
        } else {
            hdmiCdcBuffer.clear();
            hdmiCdcConnected = false;
        }
    }
#endif

    // Leave reset via a bootstrap in Menu RAM
    if (menuBootstrap)
    {
        PAGE_IN_ROM(ROM_MENU);
    }

    // Enable the soft ROM, if present
    if ((romArrayPresent != 0) || divMmcState.allRamActive || menuBootstrap)
    {
        updateRomIndex(true);
        setState(STATE_ROM_ENABLE);
    } else {
        setState(STATE_ROM_DISABLE);
    }
}

#ifdef HDMI_CDC_OUTPUT
// Drain captured video while libraries yield to foreground services.
void hdmiOnYield()
{
    if (hdmiCdcConnected && !hdmiCdcYieldActive)
    {
        hdmiCdcYieldActive = true;
        hdmiSubLoop();
        hdmiCdcYieldActive = false;
    }
}

FASTRUN void hdmiSubLoop()
{
    // NOTE: Reset handling and HDMI sends stay outside subLoop so a packet
    // cannot be restarted while it is yielding to foreground services
    // NOTE: Menu Start/Stop Server actions can yield here from subLoop.
    static bool active = false;
    if (usbEnabled && !isGlobalStateReset() && !active)
    {
        active = true;
        if (!hdmiCdcYieldActive)
        {
            usbHost.Task();
        }
        if (hdmiCdc)
        {
            if (hdmiCdcConnected)
            {
                hdmiCdcSampleAudio();
                hdmiCdcOnTick();
            } else {
                hdmiCdcBegin();
            }
        } else if (hdmiCdcConnected)
        {
            hdmiCdcConnected = false;
            hdmiCdcBuffer.clear();
            menuRedraw = true;
        }
        active = false;
    }
}

FASTRUN void loop()
{
    // Detect reset entry, and perform actions in reset
    if (isGlobalStateReset())
    {
        handleStateReset();
    }

    // Perform regular work
    subLoop();

    // Perform HDMI CDC work
    hdmiSubLoop();

    // Run HTTP server actions
    httpOnTick();
    menuStorageOnTick();
}

FASTRUN void subLoop()
{
    // The outer loop owns reset handling, which can initialise HDMI output
    if (isGlobalStateReset())
    {
        return;
    } else {
        hdmiCdcSampleAudio();
    }
#else
FASTRUN void loop()
{
    // Detect reset entry, and perform actions in reset
    if (isGlobalStateReset())
    {
        handleStateReset();
    }
#endif

    // Run actions (eg. SD SPI) on regular ticks
    uint32_t cycle_ = ARM_DWT_CYCCNT;
    if ((cycle_ - globalCycleCount) >= TICK_CYCCNT)
    {
        globalCycleCount = cycle_;

        // Perform tick updates at TICK_FREQ
        sdSpiOnTick();
        espUart.onTick();
        tzxPlayer.onTick();
        tapRecorder.onTick();
        zxC3OnTick();
        printerPort.onTick();
        rtcTeensy.onTick();
        if (wifiNtpEnabled && wifiNtp.onTick())
        {
            // Update the RTC now time has been received
            wifiNtpEnabled = false;
            rtcTeensy.setAscTime(wifiNtp.getAscTime(), wifiNtpTz);
            rtcHasTime = true;
            menuRedraw = true;
            wifiNtp.end();

            // Enable the UART when not in menu, now time is updated
            if (uartPresent && (IS_ROM_PAGED(ROM_MENU) == 0))
            {
                espUart.end(false);
                if (modemPresent)
                {
                    espUart.begin(0, menuGetModemUrl());
                    modemOnReset = true;
                    modemEnabled = true;
                } else {
                    espUart.begin(0, 0);
                    uartEnabled = true;
                    elementRegistersEnabled = elementRegistersPresent;
                }
            }
        }

        // Trigger NMI to enter the menu, when requested
        if (!isStateOperationActive() && menuTriggerNMI &&
            (divMmcDrive == DIVMMC_NONE))
        {
            menuTriggerNMI = false;
            if ((romArrayPresent & BANK_MENU) != 0)
            {
                // Prepare the in-game menu
                menuBeginInGame();

                // Trigger NMI to page in the menu ROM
                nmiRomTarget = ROM_MENU;
                nmiPending = true;
                digitalWriteFast(NMI_PIN, 1);
            }
        }

        // Trigger exit from menu with NMI, when requested
        if (menuTriggerExitNMI && IS_ROM_PAGED(ROM_MENU))
        {
            menuSelected = false;
            menuTriggerExitNMI = false;
            nmiRomTarget = (divMmcState.romEnabled ? ROM_DIVMMC : ROM_MF128);
            menuBuffer.write(MENU_ROM_CMD_IN_GAME_EXIT);
        }

        // Perform menu actions
        if (menuSelected)
        {
            menuSelected = false;
            if (menuPerformSelection(menuSelectedIndex))
            {
                bool exitMenu = true;
                switch (menuGetMenuAction())
                {
                    case MENU_ACTION_IN_GAME_EXIT_BASIC :
                        menuInGameExitBasic();
                        nmiRomTarget = ROM_ROM0;
                        break;
                    case MENU_ACTION_IN_GAME_EXIT_48K :
                        menuInGameExitDisable128k();
                        nmiRomTarget = ROM_ROM0;
                        break;
                    case MENU_ACTION_IN_GAME_EXIT_TAPE :
                        if (tzxEnabled)
                        {
                            if (tzxPlayer.isTapePaused())
                            {
                                tzxPlayer.unpause();
                            } else {
                                tzxPlayer.play();
                            }
                        }
                        nmiRomTarget = ROM_ROM0;
                        break;
                    case MENU_ACTION_IN_GAME_SAVE_STATE :
                        exitMenu = false;
                        if (!stateBeginSave(stateSaveSlot))
                        {
                            menuRedraw = true;
                            menuBuffer.write(MENU_ROM_CMD_STATE_FAILED);
                        }
                        break;
                    case MENU_ACTION_IN_GAME_APPLY_POK :
                        exitMenu = false;
                        stateActiveSlot = -1;
                        if (!stateBeginSave(STATE_POKE_SLOT))
                        {
                            pokeFinishApply();
                            menuRedraw = true;
                            menuBuffer.write(MENU_ROM_CMD_STATE_FAILED);
                        }
                        break;
                    case MENU_ACTION_IN_GAME_EXIT :
                        nmiRomTarget = ROM_ROM0;
                        break;
                    case MENU_ACTION_IN_GAME_NMI :
                        nmiRomTarget = ROM_ROM3;
                        break;
                    case MENU_ACTION_IN_GAME_MF128 :
                        nmiRomTarget = ROM_MF128;
                        break;
                    case MENU_ACTION_IN_GAME_DIVMMC :
                        nmiRomTarget = ROM_DIVMMC;
                        break;
                    case MENU_ACTION_IN_GAME_RESET :
                        // Hard reset into the main menu
                        menuCancelStateLoad();
                        setState(STATE_RESET_HARD);
                        break;
                    case MENU_ACTION_LOAD_STATE_SLOT :
                        // Reset to load the active state slot
                        setState(STATE_RESET_MENU);
                        break;
                    default :
                        // The menu needs the Spectrum in reset to access the SD card,
                        // reload ROMs, update FW etc.
                        stateActiveSlot = -1;
                        setState(STATE_RESET_MENU);
                        break;
                }

                // Update ROM indexes, and exit the menu
                if (exitMenu && !isGlobalStateReset())
                {
                    updateRomIndex(true);
                    menuBuffer.write(MENU_ROM_CMD_IN_GAME_EXIT);
                }
            } else {
                // Refresh the menu, by default
                menuRedraw = true;

                // Perform in-game actions
                switch (menuGetMenuAction())
                {
                    case MENU_ACTION_SELECT_LOAD_SLOT :
                        // The menu ROM is waiting for the preview command
                        menuGenerate();
                        menuBuffer.write(MENU_ROM_CMD_STATE_PREVIEW);
                        menuRedraw = false;
                        break;
                    case MENU_ACTION_BROWSER_EXPAND :
                        // The menu ROM is waiting for the expanded-name command
                        menuGenerate();
                        menuBuffer.write(MENU_ROM_CMD_BROWSER_EXPAND);
                        menuRedraw = false;
                        break;
                    case MENU_ACTION_BROWSER_LOAD_TZX :
                        if (isTzxRamAvailable() && beginSdfsSd())
                        {
                            tzxEnabled = tzxPlayer.begin(menuGetTapeFileName(),
                                divMmcExtRamArray[0], 0, menuMachineIs48k());
                        }
                        break;
                    case MENU_ACTION_IN_GAME_EJECT_TAPE :
                        tzxPlayer.end();
                        menuClearTapeFileName();
                        tzxEnabled = false;
                        break;
                    case MENU_ACTION_IN_GAME_RECORD_TAPE :
                        updateTapRecording(false);
                        break;
                    case MENU_ACTION_BROWSER_LOAD_MF128 :
                        if (mf128Present && beginSdfsSd())
                        {
                            mf128GeniePending = false;
                            memset((void*)&(romArray[ROM_PAGE_MF128][RAM_PAGE_SIZE]),
                                0xFF, RAM_PAGE_SIZE);
                            loadRomImage(menuGetBrowserPath(),
                                (char*)&(romArray[ROM_PAGE_MF128][RAM_PAGE_SIZE]),
                                RAM_PAGE_SIZE);
                        }
                        break;
                    case MENU_ACTION_BROWSER_MOUNT_SDA :
                    case MENU_ACTION_MOUNT_SD_SDA :
                    case MENU_ACTION_UNMOUNT_SDA :
                        if (divMmcState.enabled && beginSdfsSd())
                        {
                            divMmcHdf.reset(true);
                            divMmcDriveSlot[0] = DIVMMC_NONE;
                            char* path = menuGetDivMmcSdaPath();
                            if (path != 0)
                            {
                                if (stricmp("/", path) == 0)
                                {
                                    if (divMmcDriveSlot[1] != DIVMMC_SDHC)
                                    {
                                        divMmcDriveSlot[0] = DIVMMC_SDHC;
                                    }
                                } else if (divMmcHdf.begin(path))
                                {
                                    divMmcDriveSlot[0] = DIVMMC_HDF_A;
                                }
                            }
                        }
                        break;
                    case MENU_ACTION_BROWSER_MOUNT_SDB :
                    case MENU_ACTION_MOUNT_SD_SDB :
                    case MENU_ACTION_UNMOUNT_SDB :
                        if (divMmcState.enabled && beginSdfsSd())
                        {
                            divMmcSecondHdf.reset(true);
                            divMmcDriveSlot[1] = DIVMMC_NONE;
                            char* path = menuGetDivMmcSdbPath();
                            if (path != 0)
                            {
                                if (stricmp("/", path) == 0)
                                {
                                    if (divMmcDriveSlot[0] != DIVMMC_SDHC)
                                    {
                                        divMmcDriveSlot[1] = DIVMMC_SDHC;
                                    }
                                } else if (divMmcSecondHdf.begin(path))
                                {
                                    divMmcDriveSlot[1] = DIVMMC_HDF_B;
                                }
                            }
                        }
                        break;
                    case MENU_ACTION_BROWSER_MOUNT_FDA :
                    case MENU_ACTION_BROWSER_MOUNT_FDB :
                    case MENU_ACTION_UNMOUNT_FDA :
                    case MENU_ACTION_UNMOUNT_FDB :
                        if (dskEnabled && beginSdfsSd())
                        {
                            dskController.insertDisks(menuGetFdcFdaPath(),
                                menuGetFdcFdbPath());
                        }
                        break;
                    case MENU_ACTION_BROWSER_MOUNT_MDR :
                    case MENU_ACTION_UNMOUNT_MDR :
                        if (interface1Present && beginSdfsSd())
                        {
                            mdrCartridge.begin(menuGetMdrPath(), mdrDrive);
                        }
                        break;
                    default :
                        break;
                }
            }
        }

        // Re-generate and re-draw the menu, when requested
        if (!isStateOperationActive() && !menuBootstrap && menuRedraw)
        {
            menuRedraw = false;
            if (IS_ROM_PAGED(ROM_MENU) && !nmiPending)
            {
                menuGenerate();
                menuBuffer.write(menuGetRedrawCommand());
            }
        }

        // Debounce the reset detection
        switch (resetTrigState)
        {
            case TRIGGER_HOLD :
                if (digitalReadFast(RESET_IN_PIN))
                {
                    resetTrigState = TRIGGER_DELAY;
                    resetTrigExitCount = TRIGGER_DELAY_CNT;
                } else if (resetHardTrigArmed) {
                    --resetHardTrigCount;
                    if (resetHardTrigCount == 0)
                    {
                        setState(STATE_RESET_HARD);
                        return;
                    }
                }
                break;
            case TRIGGER_DELAY :
                if (digitalReadFast(RESET_IN_PIN))
                {
                    --resetTrigExitCount;
                    if (resetTrigExitCount == 0)
                    {
                        resetHardTrigArmed = false;
                        resetTrigState = TRIGGER_READY;
                    }
                } else {
                    resetTrigState = TRIGGER_HOLD;
                    resetHardTrigCount = HARD_RESET_DELAY_CNT;
                }
                break;
            default :
                break;
        }

        // Debounce the button detection
        switch (buttonTrigState)
        {
            case TRIGGER_ACTIVE :
                if (!nmiPending && digitalReadFast(BUTTON_PIN))
                {
                    buttonTrigState = TRIGGER_HOLD;
                }
                break;
            case TRIGGER_HOLD :
                if (digitalReadFast(BUTTON_PIN))
                {
                    buttonTrigState = TRIGGER_DELAY;
                    buttonTrigExitCount = BUTTON_DELAY_CNT;
                }
                break;
            case TRIGGER_DELAY :
                if (digitalReadFast(BUTTON_PIN))
                {
                    --buttonTrigExitCount;
                    if (buttonTrigExitCount == 0)
                    {
                        buttonTrigState = TRIGGER_READY;
                    }
                } else {
                    buttonTrigExitCount = BUTTON_DELAY_CNT;
                }
                break;
            default :
                break;
        }
    }

#ifndef HDMI_CDC_OUTPUT
    // Run HTTP server actions
    httpOnTick();
#endif

    // Run virtual disk actions outside the GPIO ISR.
    dskController.onTick();
    mdrCartridge.onTick();

    // Run save/restore state actions
    stateOnTick();

    // Perform USB host functions
    if (usbEnabled)
    {
        usbHost.Task();

        // Process USB mouse/gamepad updates
        if (usbPresent)
        {
            if (static_cast<USBHIDInput&>(usbMouse))
            {
                mousePresent = true;
                if (usbMouse.available())
                {
                    mouseX += (uint32_t)usbMouse.getMouseX();
                    mouseY -= (uint32_t)usbMouse.getMouseY();
                    mouseBtn = ~(usbMouse.getButtons());
                    usbMouse.mouseDataClear();
                }
            } else if (mousePresent)
            {
                mouseX = 0;
                mouseY = 0;
                mouseBtn = 0xFF;
                mousePresent = false;
            }
            if (usbJoystick)
            {
                joystickPresent = true;
                if (usbJoystick.available())
                {
                    uint8_t data = 0;
                    uint32_t dpadButtons;
                    uint32_t buttons = usbJoystick.getButtons();
                    switch (usbJoystick.joystickType())
                    {
                        case JoystickController::PS3 :
                            // D-Pad
                            dpadButtons = (buttons & 0x00F0) >> 4;
                            if (dpadButtons != 0)
                            {
                                const static uint8_t dpadMap[16] = { 0x00,
                                    0x08, 0x01, 0x09, 0x04, 0x0C, 0x05, 0x0D,
                                    0x02, 0x0A, 0x03, 0x0B, 0x06, 0x0E, 0x07, 0x0F };
                                data |= dpadMap[dpadButtons];
                            }
                            if (gamepadButtons)
                            {
                                // NOTE: Button mapping is reversed
                                if (buttons & 0x8000)
                                {
                                    data |= 0x10;
                                }
                                if (buttons & 0x4000)
                                {
                                    data |= 0x20;
                                }
                                if (buttons & 0x2000)
                                {
                                    data |= 0x40;
                                }
                                if (buttons & 0x1000)
                                {
                                    data |= 0x80;
                                }
                            } else if (buttons & 0xF000)
                            {
                                data |= 0x10;
                            }
                            break;
                        case JoystickController::PS4 :
                            // D-Pad
                            dpadButtons = (uint8_t)usbJoystick.getAxis(9);
                            if (dpadButtons < 0x08)
                            {
                                // PS4 D-Pad returns as compass points on Axis 9 eg.
                                // North, NE, East etc.
                                const static uint8_t dpadMap[8] = { 0x08, 0x09, 0x01,
                                    0x05, 0x04, 0x06, 0x02, 0x0A };
                                data |= dpadMap[dpadButtons];
                            }
                            if (gamepadButtons)
                            {
                                data |= (buttons & 0x0F) << 4;
                            } else if (buttons & 0x0F)
                            {
                                data |= 0x10;
                            }
                            break;
                        default :
                            // D-Pad
                            dpadButtons = (buttons & 0xF00) >> 8;
                            if (dpadButtons != 0)
                            {
                                const static uint8_t dpadMap[16] = { 0x00,
                                    0x08, 0x04, 0x0C, 0x02, 0x0A, 0x06, 0x0E,
                                    0x01, 0x09, 0x05, 0x0D, 0x03, 0x0B, 0x07, 0x0F };
                                data |= dpadMap[dpadButtons];
                            }
                            if (gamepadButtons)
                            {
                                data |= (buttons & 0xF0);
                            } else if (buttons & 0xF0)
                            {
                                data |= 0x10;
                            }
                            break;
                    }
#ifdef ENABLE_JOYSTICK_DEBUG
                    if (menuIsDebugging() && (joystickData != data))
                    {
                        menuRedraw = menuPrintDebug(true, F_CSTR("joystickData %0d"), data);
                    }
#endif
                    usbGamepadData = data;
                    joystickData = (usbGamepadData | usbKeyboardData);
                    usbJoystick.joystickDataClear();
                }
            } else if (joystickPresent)
            {
                usbGamepadData = 0;
                if (!usbKeyboard)
                {
                    usbKeyboardData = 0;
                    joystickPresent = false;
                }
                joystickData = (usbGamepadData | usbKeyboardData);
            }
        }

        // Storage stays available independently of Kempston input settings.
        // Count the driver's connection changes even when removal and insertion
        // occur between polls, so a job cannot continue on replacement media.
        if (usbFs.stateChanged() || ((bool)usbFs != usbFsInserted))
        {
            usbFs.stateChanged(0);
            usbFsInserted = (bool)usbFs;
            ++usbFsGeneration;
            if (IS_ROM_PAGED(ROM_MENU))
            {
                // Update the Pico in BOOTSEL mode without competing with file jobs.
                if (usbFs && !menuStorageIsActive() &&
                    (usbFs.idVendor() == 0x2E8A) && (usbFs.idProduct() == 0x000F))
                {
                    usbPicoUpdate();
                }
                menuRedraw = true;
            }
        }
    }
}

void usbKeyboardUpdate(int key, bool pressed)
{
    uint8_t mask = 0;
    switch (key)
    {
        case 'q' :
        case KEYD_UP :
            mask = 0x08;
            break;
        case 'a' :
        case KEYD_DOWN :
            mask = 0x04;
            break;
        case 'o' :
        case KEYD_LEFT :
            mask = 0x02;
            break;
        case 'p' :
        case KEYD_RIGHT :
            mask = 0x01;
            break;
        case ' ' :
        case 'm' :
        case '\n' :
            mask = 0x10;
            break;
        case 'n' :
            mask = 0x20;
            break;
    }
    // Track physical key changes while Kempston input is disabled or resetting.
    usbKeyboardData = pressed ? (usbKeyboardData | mask) : (usbKeyboardData & ~mask);
    if (usbPresent)
    {
        joystickData = usbKeyboardData | usbGamepadData;
        joystickPresent = true;
    }
}

void usbKeyboardPressed(int key)
{
    usbKeyboardUpdate(key, true);
}

void usbKeyboardReleased(int key)
{
    usbKeyboardUpdate(key, false);
}

void usbPicoUpdate()
{
    // Copy the Pico2Hdmi firmware over to the Pico2
    File inFile = SD.open(PICOUPDATE_UF2_PATH, FILE_READ);
    if (inFile)
    {
        File outFile = usbFs.open(PICOUPDATE_UF2_PATH, FILE_WRITE_BEGIN);
        if (outFile)
        {
            uint8_t buf[512];
            while (inFile.available())
            {
                size_t n = inFile.read(buf, sizeof(buf));
                outFile.write(buf, n);
            }
            outFile.close();

            // Wait for the Pico2 to disconnect
            elapsedMillis usbWait;
            while (usbFs && (usbWait < 400))
            {
                usbHost.Task();
                delay(1);
            }

            // Done
            menuPrintDebug(false, F_CSTR("Pico2 updated"));
        }
        inFile.close();
    }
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

inline void updateRomPtr(bool pageNow)
{
    // Enable soft ROM when page is present
    // NOTE: The bootstrap supplies its own code in RAM, independently of MENU.ROM.
    if (((romArrayPresent & romArraySelected) != 0) ||
        ((romSelected == ROM_MENU) && menuBootstrap) ||
        ((romSelected == ROM_DIVMMC) && divMmcState.allRamActive))
    {
        switch (romSelected)
        {
            case ROM_DIVMMC :
                romPtr = divMmcRomPtr;
                break;
            case ROM_LPRINT :
                // Special handling for 2KB ROM
                romPtr = lprintRom;
                break;
            case ROM_MODEM :
            case ROM_ZXC2 :
                romPtr = divMmcExtRamArray[zxC2RomBank];
                break;
            case ROM_MLD :
                romPtr = mldBankPtr(zxC2RomBank);
                break;
            case ROM_SNA :
                if (snaLoaderBanks > 0)
                {
                    romPtr = divMmcExtRamArray[zxC2RomBank];
                } else {
                    romPtr = menuRamArray[2];
                }
                break;
            case ROM_MENU :
                if (menuBootstrap)
                {
                    romPtr = menuRamArray[2];
                } else {
                    romPtr = romArray[ROM_PAGE_MENU];
                }
                break;
            default :
                // 16KB ROMs are two ROM pages
                romPtr = romArray[(romSelected * 2)];
                break;
        }
        if (!romEnabled)
        {
            // Page in the soft ROM
            if (pageNow)
            {
                disableInternalRom();
            } else {
                romCsEnable = true;
                romCsPending = true;
            }
        }
    } else if (romEnabled)
    {
        // Fall back to internal ROM
        if (pageNow)
        {
            enableInternalRom();
        } else {
            romCsEnable = false;
            romCsPending = true;
        }
    }

    // Update Interface 1 gating on change of ROM
    // NOTE: IF1_DIS gates IORQ independently of ROMCS. When switching between
    // two soft ROMs there may be no pending ROMCS edge to update the ULA.
    if (pageNow || !romCsPending)
    {
        divMmcUpdateInterfaceOne();
    }
}

inline void updateRomIndex(bool pageNow)
{
    // ROM priority follows bit position. Resolve the whole page mask once so
    // a paging write takes the same lookup path for every ROM.
    static constexpr bank_select_t banks[] = {
        BANK_ROM0, BANK_ROM1, BANK_ROM2, BANK_ROM3, BANK_IF1, BANK_MF128,
        BANK_DIVMMC, BANK_LPRINT, BANK_RAM, BANK_RAM, BANK_RAM, BANK_RAM, BANK_MENU };
    static_assert(sizeof(banks) / sizeof(banks[0]) == ROM_MENU + 1, "Missing ROM bank");
    const unsigned highest = 31U - __builtin_clz(romPaged | 1U);
    const rom_select_t selected = (highest < ROM_MENU) ? (rom_select_t)highest : ROM_MENU;
    romArraySelected = banks[selected];
    romSelected = selected;

    // Enable soft ROM when page is present
    updateRomPtr(pageNow);
}

inline void writePagedRomData(uint16_t address)
{
    if (romEnabled)
    {
        // Transfer soft ROM data to the bus
        writeData(romPtr[address]);
    }
}

inline __attribute__((always_inline, optimize("O3"))) uint8_t getZXC3EraseSector(uint16_t address)
{
    return (mldPresent ? ((zxC2RomBank << 1) | (address >> 12)) : zxC2RomBank);
}

inline __attribute__((always_inline, optimize("O3"))) uint8_t getZXC3EraseBusySectorMask(uint8_t sector)
{
    return (uint8_t)(1U << (sector & 0x07));
}

inline __attribute__((always_inline, optimize("O3"))) bool isZXC3EraseBusySector(uint8_t sector)
{
    return ((zxC3EraseBusySectors[sector >> 3] & getZXC3EraseBusySectorMask(sector)) != 0);
}

inline __attribute__((always_inline, optimize("O3"))) bool isZXC3EraseBusyAddress(uint16_t address)
{
    return zxC3EraseBusy && isZXC3EraseBusySector(getZXC3EraseSector(address));
}

inline __attribute__((always_inline, optimize("O3"))) bool hasZXC3EraseBusySectors()
{
    for (size_t i = 0; i < ZXC3_ERASE_BUSY_SECTORS_SIZE; ++i)
    {
        if (zxC3EraseBusySectors[i] != 0)
        {
            return true;
        }
    }
    return false;
}

inline __attribute__((always_inline, optimize("O3"))) void setZXC3EraseBusySector(uint8_t sector)
{
    if (sector < 0xFF)
    {
        zxC3EraseBusySectors[sector >> 3] |= getZXC3EraseBusySectorMask(sector);
    } else {
        memset((void*)zxC3EraseBusySectors, 0xFF, sizeof(zxC3EraseBusySectors));
    }
    zxC3EraseBusy = true;
}

inline __attribute__((always_inline, optimize("O3"))) void clearZXC3EraseBusySector(uint8_t sector)
{
    if (sector < 0xFF)
    {
        zxC3EraseBusySectors[sector >> 3] &=
            (uint8_t)~getZXC3EraseBusySectorMask(sector);
        zxC3EraseBusy = hasZXC3EraseBusySectors();
    } else {
        clearZXC3EraseBusySectors();
    }
}

inline __attribute__((always_inline, optimize("O3"))) void clearZXC3EraseBusySectors()
{
    memset((void*)zxC3EraseBusySectors, 0, sizeof(zxC3EraseBusySectors));
    zxC3EraseBusy = false;
}

inline void writeZXC2RomData(uint16_t address)
{
    if (romEnabled)
    {
        // Transfer soft ROM data to the bus
        writeData(isZXC3EraseBusyAddress(address) ? 0x08 : romPtr[address]);
    }
}

inline void writeDivMmcRomData(uint16_t address)
{
    // A restored or absent DivMMC image can leave the native ROM owning RD.
    if (romEnabled)
    {
        if (address >= RAM_PAGE_SIZE)
        {
            writeData(divMmcRamPtr[address & (RAM_PAGE_SIZE - 1)]);
        } else {
            writeData(romPtr[address]);
        }
    }
}

inline void writeLprintRomData(uint16_t address)
{
    if (romEnabled)
    {
        writeData(romPtr[address & (LPRINT_ROM_SIZE - 1)]);
    }
}

inline void writeMenuRomData(uint16_t address)
{
    if (romEnabled)
    {
        if (address >= RAM_PAGE_SIZE)
        {
            // Tranfer menu RAM data to the bus
            writeData(menuRamPtr[address & (RAM_PAGE_SIZE - 1)]);
        } else {
            // Transfer soft ROM data to the bus
            writeData(romPtr[address]);
        }
    }
}

inline void writeRomData(uint16_t address)
{
    switch (romSelected)
    {
        case ROM_DIVMMC :
            writeDivMmcRomData(address);
            break;
        case ROM_LPRINT :
            writeLprintRomData(address);
            break;
        case ROM_ZXC2 :
        case ROM_MLD :
            writeZXC2RomData(address);
            break;
        case ROM_MENU :
            writeMenuRomData(address);
            break;
        default :
            writePagedRomData(address);
            break;
    }
}

inline __attribute__((always_inline, optimize("O3"))) void serviceBusStrobes(uint32_t gpioSix)
{
    const uint32_t active = busActiveStrobe;
    // End the preceding cycle before using the bus, including the temporary
    // physical IF1 gate opened for a selection write.
    if (active)
    {
        if (gpioSix & active)
        {
            finishBusStrobe(active);
        } else {
            // A queued IRQ during the same low strobe cannot consume another byte.
            if (isGlobalStateReset())
            {
                disableData();
            } else if ((active == RD_PIN_BITMASK) && ((gpioSix & ROM_ADDRESS_MASK) == 0) &&
                (GPIO9_DR & ROMCS_IN_PIN_BITMASK))
            {
                clearReadData();
                // Allow ROMCS to return this read to us. A pending page-out
                // already supplied its byte and must wait for the real RD rise.
                if (!romCsPending)
                {
                    busActiveStrobe = 0;
                }
            }
            return;
        }
    }

    // Always perform RD and WR behaviour, including ROMCS behaviour
    if (isGlobalStateReset())
    {
        disableData();
    } else if ((gpioSix & RD_PIN_BITMASK) == 0)
    {
        isrRdEvent(gpioSix);
    } else if ((gpioSix & WR_PIN_BITMASK) == 0)
    {
        busActiveStrobe = WR_PIN_BITMASK;
        isrWrEvent(gpioSix);
    }
#ifdef HDMI_CDC_OUTPUT
    else if (hdmiCdcConnected)
    {
        if ((gpioSix & IOREQ_PIN_BITMASK) == 0)
        {
            // On IORQ falling interrupt for detection of a maskable IRQ ACK.
            // M1 and IORQ low, whilst MREQ, RD and WR remain high.
            if ((gpioSix & MREQ_PIN_BITMASK) && !(GPIO9_DR & M1_PIN_BITMASK))
            {
                hdmiCdcOnInterruptAcknowledge(true, ARM_DWT_CYCCNT);
            }
        } else {
            // Use the idle strobes to recover missed frame markers after data release.
            hdmiCdcOnReadTick(ARM_DWT_CYCCNT);
        }
    }
#endif
}

FASTRUN __attribute__((noinline, optimize("O3"))) void isrRomCsEdge()
{
    // ROMCS may have changed after the front sampled it. Reconcile a live
    // ROM read after acknowledging that edge on the shared vector.
    const uint32_t pins = GPIO6_DR;
    if ((pins & (ROM_ADDRESS_MASK | RD_PIN_BITMASK)) == 0)
    {
        serviceBusStrobes(pins);
    }
}

FASTRUN void isrFastGpios()
{
    // Clear flags before sampling so subsequent edges can pend another IRQ.
#ifdef HDMI_CDC_OUTPUT
    GPIO6_ISR = (RD_PIN_BITMASK | WR_PIN_BITMASK | IOREQ_PIN_BITMASK);
#else
    GPIO6_ISR = (RD_PIN_BITMASK | WR_PIN_BITMASK);
#endif
    serviceBusStrobes(GPIO6_DR);

    // Handle reset and button interrupts on GPIO9
    uint32_t status = (GPIO9_ISR & GPIO9_IMR);
    if (status)
    {
        GPIO9_ISR = status;
        if (status & CORE_PIN33_BITMASK)
        {
            isrPinButton();
        }
        if (status & CORE_PIN2_BITMASK)
        {
            isrPinReset();
        }
        if (status & ROMCS_IN_PIN_BITMASK)
        {
            isrRomCsEdge();
        }
    }

    // Re-sync regular ticks after ISR
    const uint32_t cycle = ARM_DWT_CYCCNT;
    globalCycleCount = cycle - TICK_CYCCNT;

    // Commit timed Dandanator commands between strobes. Changing the ROM
    // while RD is low can enable the Spectrum ROM while we still drive data.
    const mld_pulse_state_t pulse = mldPulseState;
    if ((pulse != MLD_PULSE_IDLE) && mldPresent)
    {
        const uint32_t pins = GPIO6_DR;
        const uint32_t active = busActiveStrobe;
        if (pins & active)
        {
            finishBusStrobe(active);
        }
        if (pulse == MLD_COMMAND_READY)
        {
            // A decoded write selects the bank for the very next bus cycle.
            if (!isGlobalStateReset())
            {
                mldRunCommand(mldCmdOpcode);
            }
            mldClearCommand();
            releaseEndedBusStrobe();
        } else if (((pins & (RD_PIN_BITMASK | WR_PIN_BITMASK)) ==
            (RD_PIN_BITMASK | WR_PIN_BITMASK)) && !isGlobalStateReset())
        {
            mldPulseCommand(pulse, cycle);
        }
    } else {
        // Catch the rising edge even if the next IRQ samples a new low pulse.
        releaseEndedBusStrobe();
    }

    asm volatile ("dsb":::"memory");
}

FASTRUN void isrPinReset()
{
    // Perform entry to reset when not debouncing reset
    if ((resetTrigState == TRIGGER_READY) && !digitalReadFast(RESET_IN_PIN))
    {
        setState(STATE_RESET);
        resetHardTrigArmed = true;
    }
}

FASTRUN void isrPinButton()
{
    // Perform NMI when not debouncing button
    if ((buttonTrigState == TRIGGER_READY) && !digitalReadFast(BUTTON_PIN))
    {
        buttonTrigState = TRIGGER_ACTIVE;

        // Pause the tape
        bool wasTapePlaying = (tzxEnabled && tzxPlayer.isTapePlaying());
        if (wasTapePlaying)
        {
            tzxPlayer.pause();
        }

        // Perform NMI when not already handling a previous NMI. Re-entering
        // the Multiface menu overwrites its saved return state.
        if (!isGlobalStateReset() && !nmiPending &&
            !menuTriggerNMI && !menuTriggerExitNMI)
        {
            if (globalState != STATE_ROM_ENABLE)
            {
                nmiPending = true;
                digitalWriteFast(NMI_PIN, 1);
            } else if (IS_ROM_PAGED(ROM_MENU))
            {
                if (menuIsInGameMenu() && !mf128ActiveNMI &&
                    (!divMmcState.conMem || !divMmcState.allRamEnabled))
                {
                    menuTriggerExitNMI = true;
                } else {
                    menuRedraw = true;
                }
            } else if (menuEnableInGame)
            {
                menuTriggerNMI = true;
            } else if (!wasTapePlaying && !mf128ActiveNMI &&
                (!divMmcState.conMem || !divMmcState.allRamEnabled))
            {
                nmiPending = true;
                digitalWriteFast(NMI_PIN, 1);
            }
        }
    }
}

FASTRUN void isrWrEvent(uint32_t gpioSix)
{
    uint8_t data = readData();
    if ((gpioSix & ROM_ADDRESS_MASK) == 0x00000000)
    {
        // Perform "ROM" write access
        uint32_t gpioNine = (*(volatile uint32_t *)IMXRT_GPIO9_ADDRESS);
        if ((gpioNine & ROMCS_IN_PIN_BITMASK) != 0)
        {
            // External ROM is active
            return;
        }

        // Perform MLD, or ZXC2 address based paging
        uint16_t address = decodeAddress(gpioSix);
        if (mldPresent && !IS_ROM_PAGED(ROM_MENU))
        {
            // Handle Dandanator command modes, when not programming
            if ((mldEepProgram == MLD_EEP_IDLE) && !mldCmdDisabled &&
                (zxC3FlashState != ZXC3_FLASH_WRITE))
            {
                bool hasCommand = false;
                switch (address)
                {
                    case 0x0001 :
                        mldPulseState = MLD_PULSE_IDLE;
                        if (data < 40)
                        {
                            if ((data != 0) && !mldCmdLocked)
                            {
                                if (mldCmdOpcode != data)
                                {
                                    mldCmdOpcode = data;
                                    mldCmdRepeat = 1;
                                } else if (mldCmdRepeat < 0x100)
                                {
                                    ++mldCmdRepeat;
                                }
                                if (mldCmdRepeat == data)
                                {
                                    hasCommand = true;
                                }
                            } else {
                                mldCmdOpcode = 0;
                                mldCmdRepeat = 0;
                            }
                        } else {
                            if (!mldCmdLocked || (data == 46))
                            {
                                mldCmdOpcode = data;
                            } else {
                                mldCmdOpcode = 0;
                            }
                            mldCmdRepeat = 0;
                        }
                        break;
                    case 0x0002 :
                        mldPulseState = MLD_PULSE_IDLE;
                        mldCmdData1 = data;
                        break;
                    case 0x0003 :
                        mldPulseState = MLD_PULSE_IDLE;
                        mldCmdData2 = data;
                        break;
                    default :
                        if ((mldCmdOpcode >= 40) &&
                            (address == 0x0000) &&
                            ((mldPulseState == MLD_PULSE_IDLE) ||
                                (mldPulseState == MLD_PULSE_FAST)))
                        {
                            hasCommand = true;
                        } else {
                            switch (mldPulseState)
                            {
                                case MLD_PULSE_IDLE :
                                    mldCmdOpcode = 0;
                                    mldCmdRepeat = 1;
                                    mldPulseState = MLD_PULSE_COMMAND;
                                    mldPulseCycle = ARM_DWT_CYCCNT;
                                    break;
                                case MLD_PULSE_COMMAND :
                                case MLD_PULSE_DATA1 :
                                case MLD_PULSE_DATA2 :
                                    if (mldCmdRepeat < 0x100)
                                    {
                                        ++mldCmdRepeat;
                                    }
                                    mldPulseCycle = ARM_DWT_CYCCNT;
                                    break;
                                default :
                                    break;
                            }
                        }
                        break;
                }
                if (hasCommand)
                {
                    mldPulseState = MLD_COMMAND_READY;
                    return;
                }
            }
        } else if (zxC2Present && !zxC2Lock && !nmiPending &&
            (!zxC2ShadowRom || IS_ROM_PAGED(ROM_ZXC2)) &&
            IS_ROM_HIGHEST(ROM_ZXC2) &&
            ((address & 0xffc0) == 0x3fc0))
        {
            if (zxC3Present)
            {
                zxC3Write = ((address & 0x08) != 0);
                zxC2RomBank = ((address & 0x07) << 1);
            } else {
                zxC2RomBank = ((address & 0x0f) << 1);
            }
            if ((address & 0x10) == 0)
            {
                PAGE_IN_ROM(ROM_ZXC2);
            } else {
                PAGE_OUT_ROM(ROM_ZXC2);
            }
            zxC2Lock = ((address & 0x20) != 0);
            updateRomIndex(true);
        }

        switch (romSelected)
        {
            case ROM_MF128 :
                // Perform Multiface 128 RAM write
                if (address >= RAM_PAGE_SIZE)
                {
                    romPtr[address] = data;
                }
                break;
            case ROM_DIVMMC :
                // Perform DivMMC RAM write
                if ((!divMmcState.allRamEnabled || !divMmcState.writeLock) &&
                    (divMmcState.allRamActive || ((address >= RAM_PAGE_SIZE) &&
                      (!divMmcState.mapRam || divMmcState.conMem || !divMmcState.ramBankMapRam))))
                {
                    volatile uint8_t* ptr = (address >= RAM_PAGE_SIZE) ?
                        divMmcRamPtr : romPtr;
                    ptr[address & (RAM_PAGE_SIZE - 1)] = data;
                }
                break;
            case ROM_ZXC2 :
            case ROM_MLD :
                if (zxC3Write)
                {
                    bool mldEepActive = (mldEepProgram != MLD_EEP_IDLE);
                    switch (zxC3FlashState)
                    {
                        case ZXC3_FLASH_UNLOCK :
                            if (((zxC2RomBank == 0) || mldEepActive) &&
                                (address == 0x2AAA) && (data == 0x55))
                            {
                                zxC3FlashState = ZXC3_FLASH_CMD;
                            } else if (mldEepActive)
                            {
                                mldClearEepProgram();
                            }
                            break;
                        case ZXC3_FLASH_CMD :
                            zxC3FlashState = ZXC3_FLASH_IDLE;
                            switch (data)
                            {
                                case 0x10 :
                                    // Chip erase
                                    if (!mldEepActive && (zxC2RomBank == 2) &&
                                        (address == 0x1555) && zxC3FlashSetup)
                                    {
                                        zxC3EraseBuffer.write(0xFF);
                                        setZXC3EraseBusySector(0xFF);
                                        zxC3WriteTrigState = TRIGGER_ACTIVE;
                                    }
                                    zxC3FlashSetup = false;
                                    if (mldEepActive)
                                    {
                                        mldClearEepProgram();
                                    }
                                    break;
                                case 0x30 :
                                    // Sector erase
                                    if (zxC3FlashSetup &&
                                        (!mldEepActive ||
                                            (mldEepProgram == MLD_EEP_ERASE_SECTOR)))
                                    {
                                        // Dandandator 512KB flash uses 4KB sectors,
                                        // ZXC3 128KB flash uses 16KB sectors
                                        uint8_t sector = getZXC3EraseSector(address);
                                        zxC3EraseBuffer.write(sector);
                                        setZXC3EraseBusySector(sector);
                                        zxC3WriteTrigState = TRIGGER_ACTIVE;
                                        if (mldEepActive)
                                        {
                                            mldClearEepProgram();
                                        }
                                    } else if (mldEepActive)
                                    {
                                        mldClearEepProgram();
                                    }
                                    zxC3FlashSetup = false;
                                    break;
                                case 0x80 :
                                    // Setup command
                                    if (((zxC2RomBank == 2) || mldEepActive) &&
                                        (address == 0x1555) &&
                                        (!mldEepActive ||
                                            (mldEepProgram == MLD_EEP_ERASE_SECTOR)))
                                    {
                                        zxC3FlashSetup = true;
                                    } else if (mldEepActive)
                                    {
                                        mldClearEepProgram();
                                    }
                                    break;
                                case 0xA0 :
                                    // Program byte
                                    if (((zxC2RomBank == 2) || mldEepActive) &&
                                        (address == 0x1555) &&
                                        (!mldEepActive ||
                                            (mldEepProgram == MLD_EEP_PROGRAM_BYTE) ||
                                            (mldEepProgram == MLD_EEP_PROGRAM_SECTOR)))
                                    {
                                        zxC3FlashState = ZXC3_FLASH_WRITE;
                                    } else if (mldEepActive)
                                    {
                                        mldClearEepProgram();
                                    }
                                    break;
                                default :
                                    zxC3FlashSetup = false;
                                    if (mldEepActive)
                                    {
                                        mldClearEepProgram();
                                    }
                                    break;
                            }
                            break;
                        case ZXC3_FLASH_WRITE :
                            // Program byte
                            romPtr[address] = data;
                            zxC3FlashState = ZXC3_FLASH_IDLE;
                            zxC3WriteTrigState = TRIGGER_ACTIVE;
                            if (mldEepActive)
                            {
                                if ((mldEepProgram == MLD_EEP_PROGRAM_SECTOR) &&
                                    (mldEepProgramRemaining > 1))
                                {
                                    --mldEepProgramRemaining;
                                } else {
                                    mldClearEepProgram();
                                }
                            }
                            break;
                        default :
                            if (((zxC2RomBank == 2) || mldEepActive) &&
                                (address == 0x1555) && (data == 0xAA))
                            {
                                zxC3FlashState = ZXC3_FLASH_UNLOCK;
                            } else if (mldEepActive)
                            {
                                mldClearEepProgram();
                            }
                            break;
                    }
                }
                break;
            case ROM_SNA :
                // Detect snapshot loader paging
                if (address == 0x3FFF)
                {
                    if (snaLoaderBanks > 0)
                    {
                        zxC2RomBank += 2;
                        if (zxC2RomBank >= snaLoaderBanks)
                        {
                            zxC2RomBank = 0;
                            snaLoaderBanks = 0;
                            stateLoaderFinished(false);
                        }
                    } else {
                        PAGE_OUT_ROM(ROM_SNA);
                        stateLoaderFinished(true);
                        snaLoaderPresent = false;
                    }
                    updateRomIndex(true);
                }
                break;
            case ROM_MENU :
                // Perform menu RAM write
                if (address >= RAM_PAGE_SIZE)
                {
                    menuRamPtr[address & (RAM_PAGE_SIZE - 1)] = data;
                }
                break;
            default :
                break;
        }
#ifdef HDMI_CDC_OUTPUT
    } else if ((gpioSix & MREQ_PIN_BITMASK) == 0x00000000)
    {
        // Capture video memory writes for HDMI CDC
        uint16_t address = decodeAddress(gpioSix);
        if (((address >= 0x4000) && (address < 0x5B00)) ||
            ((address >= 0x6000) && (address < 0x7B00)))
        {
            if (hdmiCdcSendTimedData((address - 0x4000), data, ARM_DWT_CYCCNT))
            {
                hdmiCdcFrameHasDisplayWrites = true;
            }
        } else if (((address >= 0xC000) && (address < 0xDB00)) ||
            ((address >= 0xE000) && (address < 0xFB00)))
        {
            uint8_t bank = spectrumBankM & 0x07;
            if (bank == 0x05)
            {
                if (hdmiCdcSendTimedData((address - 0xC000), data, ARM_DWT_CYCCNT))
                {
                    hdmiCdcFrameHasDisplayWrites = true;
                }
            } else if (bank == 0x07)
            {
                if (hdmiCdcSendTimedData((address - 0x4000), data, ARM_DWT_CYCCNT))
                {
                    hdmiCdcFrameHasDisplayWrites = true;
                }
            }
        }
#endif
    } else if ((gpioSix & IOREQ_PIN_BITMASK) == 0x00000000)
    {
        // Perform I/O write access
        uint8_t port_ = decodeLowAddress(gpioSix);
        if ((port_ & 0x01) == 0)
        {
            // Perform I/O 0bXXXXXXX0 (0xfffe) write access
            tapRecorder.writeData(data, ARM_DWT_CYCCNT);
            const uint8_t border = data & 0x07;
#ifdef HDMI_CDC_OUTPUT
            const uint8_t previous = hdmiCdcUlaBeeper;
            const uint8_t levels = data & 0x18;
            if (levels != previous)
            {
                // Accumulate H:L cycle time at the previous levels only on audio
                // edge - keep heavy code out of the time-critical GPIO ISR
                const uint32_t now = ARM_DWT_CYCCNT;
                const uint32_t elapsed = now - hdmiCdcBeeperLastCycle;
                if (previous & 0x10)
                {
                    hdmiCdcBeeperEarHighCycles += elapsed;
                }
                if (previous & 0x08)
                {
                    hdmiCdcBeeperMicHighCycles += elapsed;
                }
                hdmiCdcUlaBeeper = levels;
                hdmiCdcBeeperLastCycle = now;
            }
            if (border != hdmiCdcUlaBorder)
            {
                hdmiCdcSendTimedData(0xFFFE, border, ARM_DWT_CYCCNT);
                hdmiCdcUlaBorder = border;
            }
#endif
            if (!IS_ROM_PAGED(ROM_MENU))
            {
                // Capture last border colour
                spectrumBorder = border;
            }
        }
        if ((port_ & 0x02) == 0)
        {
            // Perform I/O 0bXXXXXX0X (0x1ffd, 0x3ffd or 0x7ffd) write access
            if ((gpioSix & A15_PIN_BITMASK) == 0x00000000)
            {
                bool mappingChanged = false;
                bool isPort7F = ((gpioSix & A14_PIN_BITMASK) != 0x0);
                bool captureBankM = (!IS_ROM_PAGED(ROM_MENU) || menuBootstrap);
                if (!rom1Present)
                {
                    // Record 0x7ffd write access for Internal ROMs
                    if (captureBankM && ((spectrumBankM & 0x20) == 0))
                    {
                        spectrumBankM = data;
                    }
                } else if (!rom23Present || isPort7F)
                {
                    // Detect 0x7ffd write access for 128k ROMs
                    if (captureBankM)
                    {
                        spectrumBankM = data;
                    }
                    if ((data & 0x20) != 0)
                    {
                        rom1Present = false;
                    }
                    rom1Paged = ((data & 0x10) != 0);
                    romPaged &= ~(0x0F);
                    if (rom23Paged)
                    {
                        romPaged |= (rom1Paged ? 0x08 : 0x04);
                    } else {
                        romPaged |= (rom1Paged ? 0x02 : 0x01);
                    }
                    mappingChanged = true;
                }
                if (isPort7F)
                {
                    if (divMmcState.allRamEnabled &&
                        !divMmcState.bankRom01Locked &&
                        captureBankM)
                    {
                        // Detect 0x7ffd write access for DivMMC AllRAM
                        divMmcState.bankRom01 = ((data & 0x10) != 0);
                        divMmcState.bankRom01Locked = ((data & 0x20) != 0);
                        updateDivMmcRamPtrs();
                        mappingChanged = true;
                    }
                    if (divMmcState.enabled && IS_ROM_PAGED(ROM_DIVMMC) &&
                        !divMmcState.allRamActive &&
                        (divMmcState.allRamEnabled ? !divMmcState.bankRom01 :
                            ((data & 0x10) == 0x0)))
                    {
                        // Detect 0x7ffd write access to disable DivMMC
                        divMmcState.toggle = true;
                    }
#ifdef HDMI_CDC_OUTPUT
                    hdmiCdcSendTimedData(0x7FFD, data, ARM_DWT_CYCCNT);
#endif
                } else if ((gpioSix & A13_PIN_BITMASK) != 0x0)
                {
                    if (dskEnabled && ((gpioSix & A12_PIN_BITMASK) != 0x0))
                    {
                        // Detect 0x3ffd write access for disk
                        dskController.writeData(Dsk765ZXTeensy::WRITE_DATA, data);
                    }
                } else if ((gpioSix & A12_PIN_BITMASK) != 0x0)
                {
                    // Detect 0x1ffd write access for +3 ROMs
                    if (captureBankM)
                    {
                        if (divMmcState.allRamEnabled)
                        {
                            // Detect 0x1ffd write access for DivMMC AllRAM
                            divMmcState.bankRom23 = ((data & 0x04) != 0);
                        }
                        spectrumBank678 = data;
                        if (!rom1Present || !rom23Present)
                        {
                            spectrumBank678 &= 0xF8;
                        }
                    }
                    if (divMmcState.allRamEnabled)
                    {
                        updateDivMmcRamPtrs();
                    }
                    if (rom1Present && rom23Present)
                    {
                        rom23Paged = ((data & 0x04) != 0);
                        romPaged &= ~(0x0F);
                        if (rom23Paged)
                        {
                            romPaged |= (rom1Paged ? 0x08 : 0x04);
                        } else {
                            romPaged |= (rom1Paged ? 0x02 : 0x01);
                        }
                        mappingChanged = true;
                    } else if (divMmcState.allRamEnabled)
                    {
                        mappingChanged = true;
                    }
                    if (dskEnabled)
                    {
                        dskController.setMotor((data & 0x08) != 0);
                    }
                    if (printerEnabled)
                    {
                        if ((data & 0x10) == 0)
                        {
                            if (!printerStrobe)
                            {
                                printerPort.writeData(printerByte);
                                printerStrobe = true;
                            }
                        } else {
                            printerStrobe = false;
                        }
                    }
                } else if (printerEnabled)
                {
                    // Detect 0x0ffd write access for Centronics printer
                    printerByte = data;
                }
                // Publish one final mapping for all devices decoded by this write.
                if (mappingChanged)
                {
                    updateRomIndex(true);
                }
            } else if ((gpioSix & A14_PIN_BITMASK) != 0x0)
            {
                // Capture 0xfffd last selected AY register
                if (!IS_ROM_PAGED(ROM_MENU))
                {
                    spectrumAyReg = data;
                }
#ifdef HDMI_CDC_OUTPUT
                hdmiCdcSendData(0xFFFD, data);
            } else {
                // Capture AY register data for HDMI CDC
                hdmiCdcSendData(0xBFFD, data);
#endif
            }
        } else {
            switch (port_)
            {
                case 0x3b :
                    {
                        uint8_t highPort = decodeHighAddress(gpioSix);
#ifdef HDMI_CDC_OUTPUT
                        if (highPort == 0xbf)
                        {
                            // Capture ULAplus 0xBF3B register select port
                            hdmiCdcUlaPlusRegister = data;
                            hdmiCdcSendData(CDC_ULAPLUS_SELECT_ADDRESS, data);
                        } else if (highPort == 0xff)
                        {
                            // Capture ULAplus 0xFF3B data port
                            const uint8_t selected = hdmiCdcUlaPlusRegister;
                            if (selected < 64)
                            {
                                hdmiCdcUlaPlusPalette[selected] = data;
                            } else if ((selected & 0xc0) == 0x40)
                            {
                                hdmiCdcUlaPlusMode = data;
                                hdmiCdcTimexControl = selected & 0x3f;
                                hdmiCdcTimexControlValid = true;
                            }
                            hdmiCdcSendTimedData(CDC_ULAPLUS_DATA_ADDRESS,
                                data, ARM_DWT_CYCCNT);
                        } else
#endif
                        if (divMmcState.allRamEnabled && divMmcState.enabled &&
                            (highPort == 0x0F))
                        {
                            // DivMMC AllRAM extension control: ALLRAM, WRLOCK,
                            // MAPDISABLE and MAPRAM_PAGE in bits 7-4.
                            divMmcState.allRam = ((data & 0x80) != 0);
                            divMmcState.allRamActive = divMmcState.allRam;
                            divMmcState.writeLock = ((data & 0x40) != 0);
                            divMmcState.mapDisable = ((data & 0x20) != 0);
                            divMmcState.mapRamPage = ((data & 0x10) != 0);
                            if (divMmcState.mapDisable)
                            {
                                divMmcState.autoMap = false;
                            }
                            if (divMmcState.allRam)
                            {
                                divMmcState.toggle = false;
                            }
                            updateDivMmcRamPtrs();
                            if (divMmcState.allRam ||
                                divMmcState.conMem || divMmcState.autoMap)
                            {
                                PAGE_IN_ROM(ROM_DIVMMC);
                            } else {
                                PAGE_OUT_ROM(ROM_DIVMMC);
                            }
                            updateRomIndex(true);
                        } else if (elementRegistersEnabled &&
                            ((highPort & 0xf0) == 0x70))
                        {
                            switch (highPort)
                            {
                                case 0x78 :
                                    elementRegister = data;
                                    break;
                                case 0x79 :
                                    if (elementRegister == 0x30)
                                    {
                                        elementCpuSpeed = data;
                                    }
                                    break;
                                case 0x7c :
                                    generalZxiRegister = data;
                                    break;
                                case 0x7d :
                                    if ((generalZxiRegister == 0x30) && (data == 0x01))
                                    {
                                        espUart.writeData(UartZXTeensy::UART_CLEAR_RECEIVE, 0x00);
                                    }
                                    break;
                            }
                        } else if (divMmcState.enabled && ((highPort & 0xf0) == 0x70))
                        {
                            rtcTeensy.write((highPort & 0x0f), data);
                        } else if (uartEnabled)
                        {
                            switch (highPort)
                            {
                                case 0x13 :
                                    espUart.writeData(UartZXTeensy::UART_WRITE, data);
                                    break;
                                case 0x14 :
                                    espUart.writeData(UartZXTeensy::UART_SET_BAUD, data);
                                    break;
                            }
                        }
                    }
                    break;
                case 0x3f :
                    mf128ActiveNMI = false;
                    if (mf128Enabled)
                    {
                        mf128Enabled = false;
                        divMmcState.enabled = divMmcState.present;
                        const bool allRamActive = divMmcState.enabled &&
                            divMmcState.allRamEnabled && divMmcState.allRam;
                        if (allRamActive)
                        {
                            PAGE_IN_ROM(ROM_DIVMMC);
                        }
                        divMmcState.allRamActive = allRamActive;
                        divMmcState.romEnabled = (divMmcState.enabled && divMmcState.romPresent);
                        interface1Enabled = (interface1Present && !divMmcState.enabled);
                    }
#ifdef HDMI_CDC_OUTPUT
                    // SpecDrum port alias used by the EsxDOS version
                    if (specDrumEnabled)
                    {
                        specDrumData = data;
                    }
#endif
                    break;
                case 0x7b :
                    if (lprintEnabled)
                    {
                        printerByte = data;
                        printerPort.writeData(printerByte);
                    }
                    break;
                case 0x7f :
                    if (modemEnabled)
                    {
                        espUart.writeData(UartZXTeensy::UART_WRITE, data);
                    }
                    break;
                case 0xbf :
                    if (IS_ROM_PAGED(ROM_MENU))
                    {
                        if (data < MENU_PAGE_COUNT)
                        {
                            menuRamPtr = menuRamArray[data];
                        } else {
                            // Menu scratch RAM page 4 is "paged out" to capture
                            // PC in stack in peripheral RAM
                            switch (menuPrevRomSelected)
                            {
                                case ROM_DIVMMC :
                                    menuRamPtr = divMmcRamPtr;
                                    break;
                                case ROM_LPRINT :
                                case ROM_MENU:
                                    break;
                                default :
                                    menuRamPtr = &(menuPrevRomPtr[RAM_PAGE_SIZE]);
                                    break;
                            }
                        }
                    } else {
                        mf128ActiveNMI = false;
                    }
                    break;
#ifdef HDMI_CDC_OUTPUT
                case 0xdf :
                    if (specDrumEnabled)
                    {
                        specDrumData = data;
                    }
                    break;
#endif
                case 0xe3 :
                    if (isDivMmcSelected())
                    {
                        // DivMMC control
                        divMmcState.conMem = ((data & 0x80) != 0);
                        if (divMmcState.allRamEnabled && divMmcState.mapRam &&
                            ((data & 0xC0) == 0xC0))
                        {
                            // The AllRAM extension permits MAPRAM to be cleared.
                            divMmcState.mapRam = false;
                        } else if ((data & 0x40) != 0)
                        {
                            divMmcState.mapRam = true;
                        }
                        if (divMmcState.allRamActive ||
                            divMmcState.conMem || divMmcState.autoMap)
                        {
                            PAGE_IN_ROM(ROM_DIVMMC);
                        } else {
                            PAGE_OUT_ROM(ROM_DIVMMC);
                        }

                        // DivMMC RAM banking. The effective pointers also
                        // account for AllRAM and the alternate MAPRAM page.
                        data &= (EXT_RAM_PAGE_COUNT + RAM_PAGE_COUNT - 1);
                        divMmcState.ramBank = divMmcState.extRamEnabled ?
                            data : (data & (RAM_PAGE_COUNT - 1));
                        updateDivMmcRamPtrs();
                        updateRomIndex(true);
                    }
                    break;
                case 0xe7 :
                    if (interface1Enabled && mdrCartridge.isDriveSelected())
                    {
                        mdrCartridge.writeData(data);
                    } else if (isDivMmcSelected())
                    {
                        // DivMMC card select
                        writeSdSpiWriteBuffer(SD_SPI_SELECT, data);
                        if ((data & 0x01) != 0)
                        {
                            digitalWriteFast(LED_PIN, 1);
                        } else {
                            digitalWriteFast(LED_PIN, 0);
                        }
                    }
                    break;
                case 0xef :
                    if (interface1Enabled && mdrCartridge.isMounted())
                    {
                        // Share read-mode selection clocks with the physical drive chain.
                        // Keep erase and write controls isolated when the virtual drive owns them.
                        const bool passControl = ((data & 0x0C) == 0x0C);
                        if1ControlWriteActive = passControl;
                        if (passControl)
                        {
                            divMmcUpdateInterfaceOne(true);
                        }
                        mdrCartridge.writeControl(data);
                        if (!passControl)
                        {
                            divMmcUpdateInterfaceOne();
                        }
                    }
                    break;
                case 0xeb :
                    if (IS_ROM_PAGED(ROM_MENU))
                    {
                        if (isStateSaveActive() && ((data & 0x80) != 0))
                        {
                            stateSaveBlock(data);
                        } else if (!menuSelected)
                        {
                            menuSelected = true;
                            menuSelectedIndex = data;
                        }
                    } else if (isDivMmcSelected())
                    {
                        // DivMMC write
                        writeSdSpiWriteBuffer(SD_SPI_WRITE, data);
                    }
                    break;
                case 0xfb :
                    if (lprintEnabled)
                    {
                        printerByte = data;
                    }
                    break;
                case 0xff :
                    if (modemEnabled)
                    {
                        if (modemOnReset)
                        {
                            modemOnReset = false;
                        } else {
                            if ((data & 0x20) == 0)
                            {
                                PAGE_IN_ROM(ROM_MODEM);
                            } else {
                                PAGE_OUT_ROM(ROM_MODEM);
                            }
                            modemOnReset = ((data & 0x40) != 0);
                            updateRomIndex(true);
                        }
                    }
#ifdef HDMI_CDC_OUTPUT
                    else if (hdmiCdcTimexEnabled)
                    {
                        // Capture Timex ULA port for HDMI CDC
                        hdmiCdcTimexControl = data;
                        hdmiCdcTimexControlValid = true;
                        hdmiCdcSendTimedData(CDC_TIMEX_CONTROL_ADDRESS,
                            data, ARM_DWT_CYCCNT);
                    }
#endif
                    break;
            }
        }
    }
}

FASTRUN void isrDivMmcM1Event(uint16_t address)
{
    // Detect M1 cycle for DivMMC paging
    if (((address & 0xff00) == 0x3d00) && divMmcState.romEnabled &&
        (!divMmcState.allRamEnabled ||
            !divMmcState.mapDisable))
    {
        divMmcState.autoMap = true;
    }

    // Detect post-M1 cycle for DivMMC paging
    // NOTE: Avoid paging out on MAPRAM to allow DivMMC
    // loaded ROM images to behave correctly
    if (((address & 0xfff8) == 0x1ff8) && !divMmcState.mapRam)
    {
        divMmcState.autoMap = false;
        if (!divMmcState.conMem && !divMmcState.allRamActive)
        {
            PAGE_OUT_ROM(ROM_DIVMMC);
        }
        // Disable the DivMMC, and enable the Interface 1
        if (divMmcState.toggle && !divMmcState.allRamActive)
        {
            divMmcState.toggle = false;
            divMmcState.enabled = false;
            divMmcState.allRamActive = false;
            divMmcState.romEnabled = false;
            interface1Enabled = interface1Present;
        }
        updateRomIndex(false);
    }
}

FASTRUN void isrCartridgePageEvent(uint16_t address)
{
    if (zxC3Present)
    {
        zxC3Write = ((address & 0x08) != 0);
    }
    zxC2RomBank = ((address & (zxC3Present ? 0x07 : 0x0f)) << 1);
    if ((address & 0x10) == 0)
    {
        PAGE_IN_ROM(ROM_ZXC2);
    } else {
        PAGE_OUT_ROM(ROM_ZXC2);
    }
    zxC2Lock = ((address & 0x20) != 0);
    updateRomIndex(true);
}

FASTRUN void isrCartridgeReadEvent(uint16_t address, uint32_t gpioNine)
{
    // Perform ZXC2 address based paging
    const uint32_t pages = romPaged;
    if (zxC2Present && !(zxC2Lock | nmiPending) &&
        (pages < (1UL << (ROM_ZXC2 + 1))) &&
        (!zxC2ShadowRom || ((pages & (1UL << ROM_ZXC2)) != 0)))
    {
        const bool pageIn = ((address & 0x10) == 0);
        const bool driveFirst = pageIn && ((romArrayPresent & BANK_RAM) != 0);
        if (driveFirst)
        {
            // The paging window is in the upper 8KB of the new 16KB bank.
            uint8_t bank = (address & 0x0f) << 1;
            if ((address & 0x08) && zxC3Present)
            {
                bank &= 0x0e;
            }
            volatile uint8_t* cartridge = (volatile uint8_t*)divMmcExtRamArray;
            uint8_t data = cartridge[(bank * RAM_PAGE_SIZE) + address];
            if (zxC3EraseBusy)
            {
                const uint8_t sector = mldPresent ? ((bank << 1) | (address >> 12)) : bank;
                if (isZXC3EraseBusySector(sector))
                {
                    data = 0x08;
                }
            }
            // IF1 and Multiface allow the physical IF1 underneath DivMMC.
            // Inhibit it when this cartridge displaces one of those pages.
            if ((pages < (1UL << ROM_DIVMMC)) && divMmcState.enabled)
            {
                digitalWriteFast(IF1_DIS_PIN, 1);
            }
            digitalWriteFast(ROMCS_PIN, 1);
            writeData(data);
            isrCartridgePageEvent(address);
            return;
        }
        if (!pageIn && (romSelected < ROM_MODEM))
        {
            // Removing an unselected cartridge leaves this ROM/RAM byte and
            // its bus ownership unchanged. Commit bank/lock state afterward.
            writeRomData(address);
            isrCartridgePageEvent(address);
            return;
        }
        if (!pageIn && (pages & (1UL << ROM_ZXC2)))
        {
            // Present the underlying Spectrum ROM byte before committing the
            // cartridge's bank and lock bits. All four system ROMs use the
            // same physical IF1 gate as the outgoing cartridge.
            const uint32_t underlying = (pages & ~(1UL << ROM_ZXC2)) | 1U;
            if (underlying < (1UL << ROM_IF1))
            {
                const unsigned systemRom = 31U - __builtin_clz(underlying);
                if (romArrayPresent & (1U << systemRom))
                {
                    digitalWriteFast(ROMCS_PIN, 1);
                    writeData(romArray[systemRom * 2 + 1][address & (RAM_PAGE_SIZE - 1)]);
                    isrCartridgePageEvent(address);
                    return;
                }
            }
        }
        isrCartridgePageEvent(address);
        writeRomData(address);
        return;
    }
    isrRomReadEvent(address, gpioNine);
}

FASTRUN void isrNmiPageEvent(rom_select_t target, bool dataDriven)
{
    if (target == ROM_MENU)
    {
        // Send the NMI to the menu, and set scratch RAM
        // to store existing Spectrum state
        mldClearCommand();
        menuRamPtr = menuRamArray[1];

        // Directly page in the menu from any ROM, as highest
        // priority
        menuPrevRomPtr = romPtr;
        menuPrevRomSelected = romSelected;
        PAGE_IN_ROM(ROM_MENU);
        romSelected = ROM_MENU;
        romArraySelected = BANK_MENU;
        updateRomPtr(true);
    } else {
        // Send the NMI to the Multiface 128
        mf128Enabled = true;
        mf128ActiveNMI = true;
        divMmcState.enabled = false;
        divMmcState.allRamActive = false;
        divMmcState.romEnabled = false;
        interface1Enabled = interface1Present;

        // Directly page in the Multiface 128 from ROM 0/1/3
        PAGE_IN_ROM(ROM_MF128);
        romSelected = ROM_MF128;
        romArraySelected = BANK_MF128;
        updateRomPtr(true);
    }
    if (!dataDriven)
    {
        writeRomData(0x66);
    }
    nmiPending = false;
    nmiRomTarget = ROM_ROM0;
    digitalWriteFast(NMI_PIN, 0);
}

FASTRUN void isrNmiReadEvent()
{
    // Send the NMI to the menu ROM, or Multiface 128
    const rom_select_t target = nmiRomTarget;
    if (nmiPending)
    {
        if (target == ROM_MENU)
        {
            if ((romArrayPresent & BANK_MENU) != 0)
            {
                digitalWriteFast(IF1_DIS_PIN, 1);
                digitalWriteFast(ROMCS_PIN, 1);
                writeData(romArray[ROM_PAGE_MENU][0x66]);
                isrNmiPageEvent(ROM_MENU, true);
                return;
            }
        } else if ((mf128Present & !mf128ActiveNMI) &&
            (target != ROM_DIVMMC) && (target != ROM_ROM3) &&
            ((romArraySelected & (BANK_ROM0 | BANK_ROM1 | BANK_ROM3 |
                BANK_MF128)) != 0))
        {
            if ((romArrayPresent & BANK_MF128) != 0)
            {
                writeMultifaceReadData(romArray[ROM_PAGE_MF128][0x66]);
                isrNmiPageEvent(ROM_MF128, true);
                return;
            }
            isrNmiPageEvent(ROM_MF128, false);
            return;
        }
    }

    // Write ROM data to bus
    writeRomData(0x66);

    // Send the NMI to the DivMMC, if not Multiface 128
    if (divMmcState.romEnabled && !divMmcState.conMem &&
        !mf128ActiveNMI && (target != ROM_ROM3) &&
        (!divMmcState.allRamEnabled ||
            !divMmcState.mapDisable) &&
        ((romArraySelected & (BANK_ROM0 | BANK_ROM1 | BANK_ROM3)) != 0))
    {
        divMmcState.autoMap = true;

        // Directly page in the DivMMC from ROM 0/1/3
        PAGE_IN_ROM(ROM_DIVMMC);
        romSelected = ROM_DIVMMC;
        romArraySelected = BANK_DIVMMC;
        updateRomPtr(false);
    }

    // Release NMI on entry to interrupt handler
    nmiPending = false;
    nmiRomTarget = ROM_ROM0;
    digitalWriteFast(NMI_PIN, 0);
}

FASTRUN void isrRomReadEvent(uint16_t address, uint32_t gpioNine)
{
    // Detect M1 cycle for ROM paging
    if ((gpioNine & M1_PIN_BITMASK) != 0)
    {
        // Non-M1 cycle - write ROM data to bus
        writeRomData(address);
    } else {
        switch (romSelected)
        {
            case ROM_ROM0 :
            case ROM_ROM1 :
            case ROM_ROM3 :
            {
                // Detect M1 cycle for Multiface 128 paging
                if ((address == 0x67) && mf128ActiveNMI)
                {
                    const bool driveFirst = ((romArrayPresent & BANK_MF128) != 0);
                    if (driveFirst)
                    {
                        writeMultifaceReadData(romArray[ROM_PAGE_MF128][0x67]);
                    }

                    // Directly page in the Multiface 128 from ROM 0/1/3
                    PAGE_IN_ROM(ROM_MF128);
                    romSelected = ROM_MF128;
                    romArraySelected = BANK_MF128;
                    updateRomPtr(true);
                    if (driveFirst)
                    {
                        break;
                    }
                }

                // Only the immediate DivMMC window can change this byte.
                const bool immediate = ((address & 0xff00) == 0x3d00);
                if (!immediate)
                {
                    writePagedRomData(address);
                }
                if (divMmcState.romEnabled &&
                    (!divMmcState.allRamEnabled ||
                        !divMmcState.mapDisable))
                {
                    // Detect M1 cycle for DivMMC paging
                    if (immediate)
                    {
                        const bool driveFirst = ((romArrayPresent & BANK_DIVMMC) != 0) ||
                            divMmcState.allRamActive;
                        if (driveFirst)
                        {
                            // System ROM and DivMMC use the same IF1 gate state.
                            digitalWriteFast(ROMCS_PIN, 1);
                            writeData(divMmcRamPtr[address & (RAM_PAGE_SIZE - 1)]);
                        }
                        divMmcState.autoMap = true;

                        // Directly page in the DivMMC from ROM 0/1/3
                        PAGE_IN_ROM(ROM_DIVMMC);
                        romSelected = ROM_DIVMMC;
                        romArraySelected = BANK_DIVMMC;
                        updateRomPtr(true);
                    }

                    // Detect post-M1 cycle for DivMMC paging
                    if ((address == 0x00) || (address == 0x08) ||
                        (address == 0x38) || (address == 0x4c6) ||
                        (address == 0x562))
                    {
                        divMmcState.autoMap = true;

                        // Directly page in the DivMMC from ROM 0/1/3
                        PAGE_IN_ROM(ROM_DIVMMC);
                        romSelected = ROM_DIVMMC;
                        romArraySelected = BANK_DIVMMC;
                        updateRomPtr(false);
                    }
                } else {
                    if (immediate)
                    {
                        writePagedRomData(address);
                    }

                    // Detect post-M1 cycle for Interface 1 paging
                    if ((interface1Enabled || zxC2ShadowRom) &&
                        ((address == 0x08) || (address == 0x1708)))
                    {
                        if (zxC2ShadowRom)
                        {
                            // Directly page in the shadow ROM from ROM 0/1/3
                            PAGE_IN_ROM(ROM_ZXC2);
                            romSelected = ROM_ZXC2;
                            romArraySelected = BANK_RAM;
                        } else {
                            // Directly page in the Interface 1 from ROM 0/1/3
                            PAGE_IN_ROM(ROM_IF1);
                            romSelected = ROM_IF1;
                            romArraySelected = BANK_IF1;
                        }
                        updateRomPtr(false);
                    }
                }

                // Detect LD-START to start tape
                if ((address == 0x56c) && tzxEnabled)
                {
                    tzxPlayer.play();
                }
                break;
            }
            case ROM_IF1 :
                // Write ROM data to bus
                writePagedRomData(address);

                // Detect post-M1 cycle for Interface 1 paging
                if (address == 0x700)
                {
                    PAGE_OUT_ROM(ROM_IF1);
                    updateRomIndex(false);
                }
                break;
            case ROM_MF128 :
                // Write ROM data to bus
                writePagedRomData(address);

                // Detect post-M1 cycle for Interface 1 paging
                if (interface1Enabled &&
                    ((address == 0x08) || (address == 0x1708)))
                {
                    // M1 cycle for Interface 1 paging
                    // NOTE: ROM_MF128 is higher priority than ROM_IF1,
                    // so do NOT page now
                    PAGE_IN_ROM(ROM_IF1);
                }
                break;
            case ROM_DIVMMC :
                // Drive data before automap and page-out bookkeeping.
                writeDivMmcRomData(address);
                isrDivMmcM1Event(address);
                break;
            case ROM_LPRINT :
                // Write ROM data to bus
                writeLprintRomData(address);
                break;
            case ROM_ZXC2 :
                // Write ROM data to bus
                writeZXC2RomData(address);

                // Detect post-M1 cycle for shadow ROM paging
                if (zxC2ShadowRom && (address == 0x700))
                {
                    PAGE_OUT_ROM(ROM_ZXC2);
                    updateRomIndex(false);
                }
                break;
            case ROM_MLD :
                // Write ROM data to bus
                writeZXC2RomData(address);
                break;
            case ROM_MENU :
                // Write ROM data to bus
                writeMenuRomData(address);

                // Detect post-M1 cycle for menu paging
                if (address == 0x003B)
                {
                    PAGE_OUT_ROM(ROM_MENU);
                    updateRomIndex(false);
                    menuBootstrap = false;

                    // Trigger NMI directly for given target
                    if (nmiRomTarget != ROM_ROM0)
                    {
                        nmiPending = true;
                        digitalWriteFast(NMI_PIN, 1);
                    }
                }
                break;
            default :
                // Write ROM data to bus
                writePagedRomData(address);
                break;
        }
    }

    // Detect snapshot loader paging
    if (IS_ROM_PAGED(ROM_SNA) && (address == 0x3FFF))
    {
        if (snaLoaderBanks > 0)
        {
            zxC2RomBank += 2;
            if (zxC2RomBank >= snaLoaderBanks)
            {
                zxC2RomBank = 0;
                snaLoaderBanks = 0;
                stateLoaderFinished(false);
            }
            updateRomPtr(false);
        } else {
            PAGE_OUT_ROM(ROM_SNA);
            stateLoaderFinished(true);
            snaLoaderPresent = false;
            updateRomIndex(false);
        }
    }

#ifdef DEBUG_OUTPUT
    // Debug instruction tracing
    if ((gpioNine & M1_PIN_BITMASK) == 0)
    {
        //traceDebug(address);
    }
#endif
}

inline void isrPortReadEvent(uint32_t gpioSix)
{
    // Perform I/O read access
    uint8_t port = decodeLowAddress(gpioSix);
    switch (port)
    {
        case 0x1f :
            if (joystickPresent)
            {
                writeData(joystickData);
            }
            break;
        case 0x3b :
            {
                uint8_t highPort = decodeHighAddress(gpioSix);
                // UART ports cannot overlap the 0x7x3B registers or ULAplus.
                // Read them before testing those independent devices.
                if ((highPort == 0x13) || (highPort == 0x14))
                {
                    if (uartEnabled)
                    {
                        writeData((highPort == 0x13) ? espUart.getUartStatusByte() :
                            espUart.readData(0x00));
                    }
                } else
#ifdef HDMI_CDC_OUTPUT
                if (hdmiCdcConnected && (highPort == 0xff))
                {
                    // ULAplus 0xFF3B data port
                    const uint8_t selected = hdmiCdcUlaPlusRegister;
                    if (selected < 64)
                    {
                        writeData(hdmiCdcUlaPlusPalette[selected]);
                    } else if ((selected & 0xc0) == 0x40)
                    {
                        writeData(hdmiCdcUlaPlusMode);
                    } else {
                        writeData(0xff);
                    }
                } else
#endif
                if (elementRegistersEnabled && ((highPort & 0xf0) == 0x70))
                {
                    uint8_t data = 0xff;
                    switch (highPort)
                    {
                        case 0x79 :
                            if (elementRegister == 0x30)
                            {
                                data = elementCpuSpeed;
                            } else if (elementRegister == 0xff)
                            {
                                data = 0xe1;
                            }
                            break;
                        case 0x7d :
                            if (generalZxiRegister == 0x30)
                            {
                                data = espUart.getBaudCode();
                            }
                            break;
                    }
                    writeData(data);
                } else if (divMmcState.enabled && ((highPort & 0xf0) == 0x70))
                {
                    writeData(rtcTeensy.read(highPort & 0x0f));
                }
            }
            break;
        case 0x3f :
            if (mf128Enabled)
            {
                writeData(((spectrumBankM & 0x08) != 0) ? 0x80 : 0x00);
            }
            if (IS_ROM_PAGED(ROM_MF128))
            {
                PAGE_OUT_ROM(ROM_MF128);
                updateRomIndex(true);
            }
            break;
        case 0x7b :
            if (lprintEnabled)
            {
                writeData(printerPort.getBusy() ? 0xC0 : 0x40);
                PAGE_OUT_ROM(ROM_LPRINT);
                updateRomIndex(true);
            }
            break;
        case 0x7f :
            if (modemEnabled)
            {
                writeData(espUart.readData(0x00));
            }
            break;
        case 0xbf :
            if (mf128Enabled)
            {
                writeData(((spectrumBankM & 0x08) != 0) ? 0x80 : 0x00);
                if (IS_ROM_PAGED(ROM_MF128) == 0)
                {
                    PAGE_IN_ROM(ROM_MF128);
                    updateRomIndex(true);
                }
            }
            break;
        case 0xdf :
            if (mousePresent)
            {
                switch (decodeHighAddress(gpioSix))
                {
                    case 0xfa :
                        writeData(mouseBtn);
                        break;
                    case 0xfb :
                        writeData(mouseX >> 1);
                        break;
                    case 0xff :
                        writeData(mouseY >> 1);
                        break;
                }
            }
            break;
        case 0xe7 :
            if (interface1Enabled)
            {
                uint8_t data;
                if (mdrCartridge.readData(data))
                {
                    writeData(data);
                }
            }
            break;
        case 0xef :
            if (interface1Enabled)
            {
                uint8_t data;
                if (mdrCartridge.getStatusByte(data))
                {
                    writeData(data);
                }
            }
            break;
        case 0xeb :
            if (IS_ROM_PAGED(ROM_MENU))
            {
                writeData(menuBuffer.readOr(MENU_ROM_CMD_IDLE));
            } else if (isDivMmcSelected())
            {
                // Transfer SD SPI read data to bus
                uint8_t data;
                switch (divMmcDrive)
                {
                    case DIVMMC_SDHC :
                        data = divMmcSpi.readData();
                        break;
                    case DIVMMC_HDF_A :
                        data = divMmcHdf.readData();
                        break;
                    case DIVMMC_HDF_B :
                        data = divMmcSecondHdf.readData();
                        break;
                    default :
                        data = 0xFF;
                        break;
                }
                writeData(data);
            }
            break;
        case 0xfb :
            if (lprintEnabled)
            {
                writeData(printerPort.getBusy() ? 0xC0 : 0x40);
                PAGE_IN_ROM(ROM_LPRINT);
                updateRomIndex(true);
            }
            break;
        case 0xfd :
            switch (decodeHighAddress(gpioSix))
            {
                case 0x0f :
                    if (printerEnabled)
                    {
                        writeData(printerPort.getBusy() ? 0x01 : 0x00);
                    }
                    break;
                case 0x2f :
                    if (dskEnabled)
                    {
                        writeData(dskController.getStatusByte());
                    }
                    break;
                case 0x3f :
                    if (dskEnabled)
                    {
                        writeData(dskController.readData());
                    }
                    break;
            }
            break;
        case 0xfe :
            if (tzxEnabled && tzxPlayer.isTapePlaying())
            {
                const uint8_t tapeData = tzxPlayer.getTapeByte();
                const uint8_t data = ((readData() & 0xBF) | tapeData);
                writeData(data);
#ifdef HDMI_CDC_OUTPUT
                if (hdmiTapeFeedback)
                {
                    // Drive tape audio over HDMI as beeper sound
                    const uint8_t previous = hdmiCdcUlaBeeper;
                    const uint8_t levels = tapeData >> 2;
                    if (levels != previous)
                    {
                        // Accumulate H:L cycle time at the previous levels only on audio
                        // edge - keep heavy code out of the time-critical GPIO ISR
                        const uint32_t now = ARM_DWT_CYCCNT;
                        const uint32_t elapsed = now - hdmiCdcBeeperLastCycle;
                        if (previous & 0x10)
                        {
                            hdmiCdcBeeperEarHighCycles += elapsed;
                        }
                        if (previous & 0x08)
                        {
                            hdmiCdcBeeperMicHighCycles += elapsed;
                        }
                        hdmiCdcUlaBeeper = levels;
                        hdmiCdcBeeperLastCycle = now;
                    }
                }
#endif
            }
            break;
        case 0xff :
            if (modemEnabled)
            {
                writeData(modemOnReset ? 0x00 : espUart.getModemStatusByte());
            }
#ifdef HDMI_CDC_OUTPUT
            else if (hdmiCdcConnected && hdmiCdcTimexEnabled &&
                hdmiCdcTimexControlValid)
            {
                // Timex ULA port
                writeData(hdmiCdcTimexControl);
            }
#endif
            break;
    }
}

inline void isrRdEvent(uint32_t gpioSix)
{
    if ((gpioSix & ROM_ADDRESS_MASK) == 0)
    {
        const uint32_t gpioNine = (*(volatile uint32_t *)IMXRT_GPIO9_ADDRESS);
        if ((gpioNine & ROMCS_IN_PIN_BITMASK) == 0)
        {
            const uint16_t address = decodeAddress(gpioSix);
            // These reads cannot change cartridge banks or finish a snapshot.
            // NMI entry and the 0x3FC0-0x3FFF cartridge window use the full path.
            if (address >= 0x3fc0)
            {
                isrCartridgeReadEvent(address, gpioNine);
            } else if ((address == 0x66) && ((gpioNine & M1_PIN_BITMASK) == 0))
            {
                isrNmiReadEvent();
            } else if (romSelected == ROM_DIVMMC)
            {
                writeDivMmcRomData(address);
                if ((gpioNine & M1_PIN_BITMASK) == 0)
                {
                    isrDivMmcM1Event(address);
                }
            } else {
                isrRomReadEvent(address, gpioNine);
            }
            busActiveStrobe = RD_PIN_BITMASK;
        }
    } else if ((gpioSix & IOREQ_PIN_BITMASK) == 0)
    {
        isrPortReadEvent(gpioSix);
        // This vector cannot re-enter itself. Latch after driving data so the
        // next queued edge cannot replay a read, without delaying its byte.
        busActiveStrobe = RD_PIN_BITMASK;
    }
}
