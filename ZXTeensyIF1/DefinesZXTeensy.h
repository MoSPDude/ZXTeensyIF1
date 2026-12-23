
#ifndef DEFINES_ZX_TEENSY_H
#define DEFINES_ZX_TEENSY_H

#define ZXTEENSY_VERSION "20261223"

#define ENABLE_BUILTIN_ROM_IF1
#define ENABLE_BUILTIN_ROM_MF128
//define ENABLE_BUILTIN_USB

#define HDMI_CDC_OUTPUT

// Select the hardware ULA timing; comment out for a 48K ULA.
#define HDMI_CDC_ULA_128K

//define DEBUG_OUTPUT
//define ENABLE_JOYSTICK_DEBUG

#define MAX_PATH 256

#define F_CSTR(string) ((const char*)F(string))

#define ESXMMC_BIN_PATH ((const char*)F("/ZXTEENSY/esxmmc.bin"))
#define MF128_ROM_PATH ((const char*)F("/ZXTEENSY/mf128.rom"))
#define GENIE128_ROM_PATH ((const char*)F("/ZXTEENSY/genie128.rom"))
#define LPRINT_ROM_PATH ((const char*)F("/ZXTEENSY/lprint32.rom"))
#define USPEECH_ROM_PATH ((const char*)F("/ZXTEENSY/CURRAH.ROM"))
#define USPEECH_AL2_PATH ((const char*)F("/ZXTEENSY/al2.bin"))
#define MODEM_ROM_PATH ((const char*)F("/ZXTEENSY/vtx.rom"))
#define IF1_ROM_PATH ((const char*)F("/ZXTEENSY/if1.rom"))
#define MENU_ROM_PATH ((const char*)F("/ZXTEENSY/menu.rom"))
#define ZXTEENSY_CFG_PATH ((const char*)F("/ZXTEENSY/ZXTEENSY.CFG"))
#define NETMAN_Z80_PATH ((const char*)F("/ZXTEENSY/netman.z80"))
#define RTC_SETUP_Z80_PATH ((const char*)F("/ZXTEENSY/rtc_setup.z80"))
#define ABOUT_TEXT_PATH ((const char*)F("/ZXTEENSY/about.txt"))
#define STATE_ROOT_PATH ((const char*)F("/ZXTEENSY/STATE"))

#define STATE_SLOT_COUNT 16
#define STATE_POKE_SLOT (STATE_SLOT_COUNT - 1)

#define FWUPDATE_HEX_PATH "ZXTEENSY.HEX"
#define PICOUPDATE_UF2_PATH "PICOHDMI.UF2"
#define MODEM_URL_PATH ((const char*)F("\"glasstty.com\",6502"))

// Run the Teensy 4.1 with slight overclock at 720MHz
#define TEENSY_CLK_FREQ 720000000ULL

// Tick the SD and Serial at 7MHz
#define TICK_FREQ 7000000ULL
#define TICK_CYCCNT (TEENSY_CLK_FREQ / TICK_FREQ)

// Allow ~500ms for reset to debounce
#define TRIGGER_DELAY_MS 500
#define TRIGGER_DELAY_CNT ((TRIGGER_DELAY_MS * TEENSY_CLK_FREQ) / (TICK_CYCCNT * 1000))

// Allow ~125ms for button to debounce
#define BUTTON_DELAY_MS 125
#define BUTTON_DELAY_CNT ((BUTTON_DELAY_MS * TEENSY_CLK_FREQ) / (TICK_CYCCNT * 1000))

// If reset is held for an additional 2 seconds, then perform a hard reset
#define HARD_RESET_DELAY_MS 2000
#define HARD_RESET_DELAY_CNT ((HARD_RESET_DELAY_MS * TEENSY_CLK_FREQ) / (TICK_CYCCNT * 1000))

// ZXC3 flash erasure delay
#define ZXC3_ERASE_DELAY_MS 100
#define ZXC3_ERASE_DELAY_CNT ((ZXC3_ERASE_DELAY_MS * TEENSY_CLK_FREQ) / (TICK_CYCCNT * 1000))

// MLD flash erasure delay
#define MLD_ERASE_DELAY_MS 25
#define MLD_ERASE_DELAY_CNT ((MLD_ERASE_DELAY_MS * TEENSY_CLK_FREQ) / (TICK_CYCCNT * 1000))

// Give cartridge-requested Spectrum resets a deliberate hold time
#define MLD_RESET_HOLD_MS 150

// Tape T-state delay
#define TAPE_DELAY_CNT (TEENSY_CLK_FREQ / 3500000ULL)

// VTX5000 read data rate to 120 bps (~1200 baud)
#define MODEM_DELAY_CNT (TEENSY_CLK_FREQ / 120ULL)

// Maximum length of a visible file name
#define ROM_NAME_LEN 32

// Maximum length of ROM_NAME_LEN, tab and 2 x right icons
#define MENU_TXT_LEN (ROM_NAME_LEN + 3)

// Maximum length of menu entry
// NOTE: Allow for left icon, ROM_NAME_LEN, tab, 2 x right icons, and new-line
#define MENU_STR_LEN (ROM_NAME_LEN + 5)

// Buffer size for a 64-bit byte count in kilobytes, including the terminator.
#define MENU_KILOBYTE_TEXT_SIZE 24

// Leave room for the file row's right-hand icons.
#define BROWSER_PIXEL_WIDTH (247 - (3 * 8))

// Maximum number of trainer records
#define POKE_MAX_RECORDS 256

// Maximum file browser entries
#define BROWSER_SORT_ENTRY_LIMIT 255

#define PAGE_IN_ROM(bit) (romPaged |= (1UL << (bit)))
#define PAGE_OUT_ROM(bit) (romPaged &= ~(1UL << (bit)))
#define IS_ROM_PAGED(bit) ((romPaged >> (bit)) & 0x01)
#define IS_ROM_PRIORITY(bit) ((romPaged >= (1UL << (bit))))
#define IS_ROM_HIGHEST(bit) ((romPaged < (1UL << (bit + 1))))

#endif
