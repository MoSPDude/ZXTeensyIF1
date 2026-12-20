#include <Arduino.h>

#include <Adafruit_TinyUSB.h>
#define DVHSTX_NO_DEFAULT_PINOUT_WARNING
#include <Adafruit_dvhstx.h>
#include <hardware/timer.h>

#include "AudioSynth.h"
#include "Sp0256.h"
#include "CommandProtocol.h"
#include "EmulationState.h"
#include "HdmiOsd.h"
#include "RasterEvents.h"
#include "UlaVideo.h"

#ifndef USE_TINYUSB
#error "Select Adafruit TinyUSB as the Arduino USB stack"
#endif

#if !defined(ARDUINO_RASPBERRY_PI_PICO_2)
#error "Select Raspberry Pi Pico 2 as the Arduino board"
#endif

namespace {

constexpr size_t kAudioServiceBatch = 16;  // Must be a multiple of four.
constexpr size_t kAudioBatchesPerService = 4;
constexpr size_t kAudioQueueTargetFrames = 256;  // About 5.8 ms at 44.1 kHz.
constexpr size_t kUsbPacketSize = 64;
constexpr size_t kUsbPacketsPerService = 4;
constexpr size_t kUsbStagingBufferSize = 4096;  // Must be a power of two.
static_assert((kUsbStagingBufferSize & (kUsbStagingBufferSize - 1)) == 0,
              "USB staging buffer size must be a power of two");
static_assert((kUsbStagingBufferSize % kUsbPacketSize) == 0,
              "USB staging buffer must hold complete packets");
static_assert((kAudioServiceBatch & 3) == 0,
              "HSTX audio is queued in four-frame packets");
static_assert((kAudioQueueTargetFrames & 3) == 0,
              "HSTX audio target must contain whole four-frame packets");
constexpr uint32_t kCommandLedPulseMs = 30;

DVHSTXPinout pinConfig = ADAFRUIT_HSTXDVIBELL_CFG;
DVHSTXScanline display(pinConfig, DVHSTX_RESOLUTION_360x288);

int16_t audioBuffer[kAudioServiceBatch * 2];
size_t audioQueueCapacityFrames = 0;
uint32_t displayedCommandCount = 0;
uint32_t commandLedOffAt = 0;
bool commandLedOn = false;
uint8_t usbStagingBuffer[kUsbStagingBufferSize];
size_t usbStagingHead = 0;
size_t usbStagingTail = 0;
size_t usbStagingCount = 0;
volatile bool machineStateReady = false;
volatile int8_t displayStartupStatus = 0;

struct HdmiTimingCounters {
  uint32_t longestScanlineUs;
  uint32_t scanlinesOverBudget;
  uint32_t audioQueueUnderruns;
};
// Inspect in a debugger; never print into the binary CDC command stream.
volatile HdmiTimingCounters hdmiTimingCounters = {};

// The HSTX scanline callback supplies a complete 720-pixel RGB565 line. The
// ULA renderer writes two packed 16-bit output pixels in each 32-bit word;
// they are duplicates in 256-pixel modes and distinct in Timex hi-res. Weave
// consecutive Spectrum frames into the even and odd physical output lines.
static void __not_in_flash_func(drawVideoScanline)(uint32_t vScanline,
                                                    uint32_t activeLine,
                                                    uint32_t *destination) {
  const uint32_t started = time_us_32();
  (void)vScanline;
  const size_t field = activeLine & 1;
  const size_t logicalLine = activeLine >> 1;
  static bool frameHandoffPending = false;
  if (activeLine == 0) {
    frameHandoffPending = true;
    zx::beginHdmiOsdFrame();
  }
  // Source and HDMI boundaries can repeatedly coincide. If core 0 holds the
  // buffer lock at line zero, retry on later line pairs in the top border.
  // Never wait in the DMA interrupt or change fields within the pixel area.
  if (frameHandoffPending && field == 0 && logicalLine < zx::kBorderTop) {
    frameHandoffPending = !zx::beginRasterOutputFrame();
  }
  if (zx::applyRasterEventsForOutputLine(logicalLine, field)) {
    zx::renderUlaScanline(destination, logicalLine, display.getFrameCount(),
                          field);
    zx::finishRasterOutputLine(logicalLine, field);
  } else {
    volatile uint32_t *output = destination;
    for (size_t x = 0; x < zx::kVideoWidth; ++x) {
      output[x] = 0;
    }
  }
  if (logicalLine >= zx::kHdmiOsdTop &&
      logicalLine < zx::kHdmiOsdTop + zx::kHdmiOsdHeight) {
    zx::drawHdmiOsdLine(destination, logicalLine - zx::kHdmiOsdTop);
  }
  const uint32_t elapsed = time_us_32() - started;
  if (elapsed > hdmiTimingCounters.longestScanlineUs) {
    hdmiTimingCounters.longestScanlineUs = elapsed;
  }
  // 720x576p50 has a 32 us physical line period. This measures our callback,
  // not the remaining DMA handler work or delays before interrupt entry.
  if (elapsed >= 32) {
    hdmiTimingCounters.scanlinesOverBudget =
        hdmiTimingCounters.scanlinesOverBudget + 1;
  }
}

size_t serviceAudio() {
  hdmiTimingCounters.audioQueueUnderruns = display.audioUnderruns();
  const size_t available = display.audioAvailableForWrite();
  if (audioQueueCapacityFrames == 0 || available > audioQueueCapacityFrames) {
    return 0;
  }

  const size_t queued = audioQueueCapacityFrames - available;
  if (queued >= kAudioQueueTargetFrames) {
    return 0;
  }

  size_t count = kAudioQueueTargetFrames - queued;
  if (count > available) {
    count = available;
  }
  if (count > kAudioServiceBatch) {
    count = kAudioServiceBatch;
  }
  count &= ~static_cast<size_t>(3);
  if (count == 0) {
    return 0;
  }

  for (size_t i = 0; i < count; ++i) {
    const zx::StereoSample sample = zx::renderAudioSample();
    audioBuffer[i * 2] = sample.left;
    audioBuffer[i * 2 + 1] = sample.right;
  }

  // Only this function produces audio. Space can increase while samples are
  // rendered, so audioWrite() accepts every frame advertised above.
  return display.audioWrite(audioBuffer, count);
}

void primeAudio() {
  while (serviceAudio() != 0) {
  }
}

void drainUsbInput() {
  const int available = Serial.available();
  if (available <= 0) {
    return;
  }

  size_t remaining = static_cast<size_t>(available);
  size_t free = kUsbStagingBufferSize - usbStagingCount;

  // Leave excess data in TinyUSB so its endpoint applies USB backpressure;
  // never discard a byte merely because the application staging ring is full.
  if (remaining > free) {
    remaining = free;
  }
  if (remaining == 0) {
    return;
  }

  while (remaining != 0) {
    size_t contiguous = kUsbStagingBufferSize - usbStagingHead;
    if (contiguous > remaining) {
      contiguous = remaining;
    }
    const size_t received =
        Serial.read(usbStagingBuffer + usbStagingHead, contiguous);
    if (received == 0) {
      break;
    }

    usbStagingHead =
        (usbStagingHead + received) & (kUsbStagingBufferSize - 1);
    usbStagingCount += received;
    remaining -= received;
    if (received < contiguous) {
      break;
    }
  }
}

void serviceQueuedAudio() {
  // Retain up to 64 frames of catch-up after expensive video packets, while
  // giving USB a drain between every 16-frame synthesis/encoding batch.
  size_t batches = 0;
  while (batches < kAudioBatchesPerService && serviceAudio() != 0) {
    ++batches;
    drainUsbInput();
  }
}

void serviceUsbCommands() {
  // The experimental Teensy sender pads every transmission to one complete
  // full-speed CDC packet. Retain a partial packet until all 64 bytes arrive.
  // Bound each pass so a burst cannot starve HDMI audio generation or contend
  // with the core-1 scanline callback for an unbounded interval.
  size_t packets = 0;
  while (usbStagingCount >= kUsbPacketSize &&
         packets < kUsbPacketsPerService) {
    const uint8_t *packet = usbStagingBuffer + usbStagingTail;
    const bool reset = packet[0] == 0xff && packet[1] == 0xff && packet[2] == 0xff;
    const bool speechReset = packet[0] == (zx::kUspeechControlAddress & 0xff) &&
        packet[1] == (zx::kUspeechControlAddress >> 8) && packet[2] <= zx::kUspeechBeginRom;
    // Bound queued speech without dropping allophones during USB bursts.
    // Reset packets can always clear a stalled or invalid speech stream.
    if (!zx::uspeech.canAcceptPacket() && !reset && !speechReset) {
      break;
    }
    // The staging buffer and tail are packet-aligned, so a packet never wraps.
    zx::commandParser.pushPacket(usbStagingBuffer + usbStagingTail,
                                 kUsbPacketSize);
    usbStagingTail =
        (usbStagingTail + kUsbPacketSize) & (kUsbStagingBufferSize - 1);
    usbStagingCount -= kUsbPacketSize;
    ++packets;
    // Re-arm reception before mixing or parsing another packet. TinyUSB's
    // 256-byte FIFO must keep draining even while the staging ring has data.
    drainUsbInput();
    // Keep audio queued when one compressed packet expands into thousands
    // of screen writes before the next USB service pass.
    serviceQueuedAudio();
  }
}

void updateCommandLed() {
  const uint32_t completedCommands = zx::protocolCounters.completedCommands;
  if (completedCommands != displayedCommandCount) {
    displayedCommandCount = completedCommands;
    digitalWrite(LED_BUILTIN, HIGH);
    commandLedOn = true;
    commandLedOffAt = millis() + kCommandLedPulseMs;
  }

  // Signed subtraction keeps the deadline comparison correct across the
  // millis() counter wrapping roughly every 49 days.
  if (commandLedOn &&
      static_cast<int32_t>(millis() - commandLedOffAt) >= 0) {
    digitalWrite(LED_BUILTIN, LOW);
    commandLedOn = false;
  }
}

}  // namespace

// Give core 1 an independent 8 KiB stack. HSTX initialization and the video
// DMA interrupt stay on that core, leaving TinyUSB and command handling on
// core 0.
bool core1_separate_stack = true;

void setup() {
  zx::resetMachineState();
  zx::initializeRasterEvents();
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  __dmb();
  machineStateReady = true;

  while (displayStartupStatus == 0) {
    tight_loop_contents();
  }
  __dmb();
  if (displayStartupStatus < 0) {
    panic("Unable to start 720x576p50 HSTX video and audio");
  }
}

void setup1() {
  while (!machineStateReady) {
    tight_loop_contents();
  }
  __dmb();

  display.enableAudio(zx::kAudioSampleRate);
  if (!display.begin(drawVideoScanline) ||
      display.width() != zx::kOutputWidth ||
      display.height() != zx::kOutputHeight) {
    displayStartupStatus = -1;
    return;
  }
  audioQueueCapacityFrames = display.audioAvailableForWrite();
  primeAudio();

  __dmb();
  displayStartupStatus = 1;
}

void loop1() {
  // HSTX scanlines are produced by the core-1 DMA interrupt.
  tight_loop_contents();
}

void loop() {
  // Core 1 handles HSTX scanline interrupts. Core 0 keeps HDMI audio queued
  // while draining and applying every USB command already staged in RAM.
  drainUsbInput();
  serviceUsbCommands();
  drainUsbInput();
  serviceQueuedAudio();
  if (usbStagingCount == 0 && Serial.available() == 0) {
    zx::serviceRasterRecovery(time_us_32());
  }
  updateCommandLed();
}
