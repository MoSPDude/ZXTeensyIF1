#include "RasterEvents.h"

#include <pico.h>
#include <pico/sync.h>
#include <string.h>

#include "EmulationState.h"
#include "UlaVideo.h"

namespace zx {
namespace {

// Keep two playing fields, one ready frame in reserve, room for two arrivals
// and one frame under construction.
constexpr size_t kRasterBufferCount = 2 * kRasterOutputFieldCount + 2;
constexpr size_t kRasterEventsPerFrame = 6144;
constexpr size_t kOutputLockAttempts = 64;
constexpr uint32_t kRasterRecoveryQuietUs = 100000;
constexpr int8_t kNoBuffer = -1;

enum class BufferState : uint8_t {
  kFree,
  kCollecting,
  kReady,
  kPlaying,
};

enum class OutputPacing : uint8_t {
  kIdle,
  kPriming,
  kPlaying,
};

enum class EventType : uint8_t {
  kUlaPlus,
  kTimex,
  kBorder,
  kMemoryControl,
};

struct RasterEvent {
  uint16_t timestamp;
  EventType type;
  uint8_t selectedRegister;
  uint8_t data;
};

struct RasterVideoState {
  uint8_t palette[kUlaPlusPaletteSize];
  uint16_t paletteRgb565[kUlaPlusPaletteSize];
  uint8_t modeRegister;
  uint8_t mode;
  TimexState timex;
  uint8_t borderColour;
  uint8_t memoryControl;
};

struct RasterFrameBuffer {
  RasterEvent events[kRasterEventsPerFrame];
  RasterDisplayLine displayLines[kSpectrumHeight];
  RasterVideoState visibleStartState;
  RasterVideoState endState;
  size_t count;
  size_t firstVisibleEvent;
  uint16_t linePixels;
  uint32_t ordinal;
  uint8_t sequence;
  BufferState state;
};

struct RasterPlayback {
  RasterVideoState videoState;
  RasterBorderLine borderLine;
  size_t borderOutputLine;
  int8_t buffer;
  size_t event;
};

static_assert((sizeof(RasterVideoState) & 3) == 0,
              "Raster video state must be word aligned");

RasterFrameBuffer frameBuffers[kRasterBufferCount];
critical_section_t frameBufferLock;
int8_t collectingBuffer = 0;
RasterPlayback playingFields[kRasterOutputFieldCount];
OutputPacing outputPacing = OutputPacing::kIdle;
uint16_t currentTimestamp = 0;
uint16_t sourceLinePixels = 448;
size_t nextDisplayLine = 0;
uint32_t nextFrameOrdinal = 0;
volatile bool sourceTimingActive = false;
volatile uint32_t resetGeneration = 0;
uint32_t playingResetGeneration = 0;
bool fieldSequenceValid = false;
uint8_t fieldSequenceOrigin = 0;
uint8_t sourcePalette[kUlaPlusPaletteSize] = {};
uint8_t sourceModeRegister = 0x40;
uint8_t sourceMode = 0;
TimexState sourceTimex = {};
uint8_t sourceBorderColour = 0;
uint8_t sourceMemoryControl = 0;
uint8_t sourceSequence = 0;
bool recoveryPending = false;
bool recoveryIdle = false;
uint32_t recoveryIdleSinceUs = 0;
uint8_t recoveryFramesRemaining = kRasterOutputFieldCount;

void noteSourceActivity() {
  recoveryIdle = false;
  recoveryFramesRemaining = kRasterOutputFieldCount;
}

bool __not_in_flash_func(tryEnterFrameBufferLock)() {
  const uint32_t savedInterruptState = save_and_disable_interrupts();
  for (size_t attempt = 0; attempt < kOutputLockAttempts; ++attempt) {
    if (spin_try_lock_unsafe(frameBufferLock.spin_lock)) {
      frameBufferLock.save = savedInterruptState;
      return true;
    }
  }
  restore_interrupts_from_disabled(savedInterruptState);
  return false;
}

int8_t findFreeBuffer() {
  for (size_t i = 0; i < kRasterBufferCount; ++i) {
    if (frameBuffers[i].state == BufferState::kFree) {
      return static_cast<int8_t>(i);
    }
  }
  return kNoBuffer;
}

int8_t __not_in_flash_func(findOldestReadyBuffer)() {
  int8_t oldest = kNoBuffer;
  for (size_t i = 0; i < kRasterBufferCount; ++i) {
    if (frameBuffers[i].state != BufferState::kReady) {
      continue;
    }
    if (oldest == kNoBuffer ||
        frameBuffers[i].ordinal < frameBuffers[oldest].ordinal) {
      oldest = static_cast<int8_t>(i);
    }
  }
  return oldest;
}

bool __not_in_flash_func(isPlayingBuffer)(size_t buffer) {
  for (size_t field = 0; field < kRasterOutputFieldCount; ++field) {
    if (playingFields[field].buffer == static_cast<int8_t>(buffer)) {
      return true;
    }
  }
  return false;
}

size_t __not_in_flash_func(timestampSourceLine)(uint16_t timestamp) {
  size_t line = timestamp >> kRasterPhaseBits;
  // The first implementation schedules at line boundaries. Preserve the
  // sub-line field on the wire and round a future non-zero phase forward.
  if ((timestamp & kRasterPhaseMask) != 0) {
    ++line;
  }
  return line;
}

size_t __not_in_flash_func(eventSourceLine)(const RasterEvent &event) {
  if (event.type == EventType::kBorder) {
    return event.timestamp >> kRasterPhaseBits;
  }
  return timestampSourceLine(event.timestamp);
}

void __not_in_flash_func(applyEvent)(const RasterEvent &event) {
  switch (event.type) {
    case EventType::kUlaPlus:
      applyUlaPlusRegister(event.selectedRegister, event.data);
      break;

    case EventType::kTimex:
      applyTimexControl(event.data);
      break;

    case EventType::kBorder:
      applyBorderColour(event.data);
      break;

    case EventType::kMemoryControl:
      applyMemoryControl(event.data);
      break;
  }
}

void captureSourceState(RasterVideoState &state) {
  for (size_t i = 0; i < kUlaPlusPaletteSize; ++i) {
    state.palette[i] = sourcePalette[i];
    // Decode on core 0, never rebuild 64 colours in the video DMA interrupt.
    state.paletteRgb565[i] = ulaPlusColourRgb565(sourcePalette[i]);
  }
  state.modeRegister = sourceModeRegister;
  state.mode = sourceMode;
  state.timex = sourceTimex;
  state.borderColour = sourceBorderColour;
  state.memoryControl = sourceMemoryControl;
}

void __not_in_flash_func(copyRasterVideoState)(RasterVideoState &destination,
                                                const RasterVideoState &source) {
  volatile uint32_t *output =
      reinterpret_cast<volatile uint32_t *>(&destination);
  const volatile uint32_t *input =
      reinterpret_cast<const volatile uint32_t *>(&source);
  for (size_t i = 0; i < sizeof(RasterVideoState) / sizeof(uint32_t); ++i) {
    output[i] = input[i];
  }
}

void __not_in_flash_func(capturePlaybackState)(RasterVideoState &state) {
  volatile uint8_t *palette = state.palette;
  const volatile uint8_t *machinePalette = machineState.ulaPlus.palette;
  volatile uint16_t *paletteRgb565 = state.paletteRgb565;
  const volatile uint16_t *machinePaletteRgb565 =
      machineState.ulaPlus.paletteRgb565;
  for (size_t i = 0; i < kUlaPlusPaletteSize; ++i) {
    palette[i] = machinePalette[i];
    paletteRgb565[i] = machinePaletteRgb565[i];
  }
  state.modeRegister = machineState.ulaPlus.modeRegister;
  state.mode = machineState.ulaPlus.mode;
  state.timex = machineState.timex;
  state.borderColour = machineState.ula.borderColour;
  state.memoryControl = machineState.memoryControl;
}

void captureSourceDisplayLine(RasterDisplayLine &line, size_t y) {
  const size_t screen = sourceTimex.active
                            ? sourceTimex.screen
                            : ((sourceMemoryControl & 0x08) != 0 ? 1 : 0);
  const uint8_t *display = machineState.displayFile[screen];
  const size_t bitmap = ((y & 0xc0) << 5) | ((y & 0x07) << 8) |
                        ((y & 0x38) << 2);
  const size_t attributes = kBitmapSize + (y >> 3) * (kSpectrumWidth / 8);
  for (size_t file = 0; file < 2; ++file) {
    const size_t base = file * kTimexSecondDisplayOffset;
    memcpy(line.bitmap[file], display + base + bitmap,
           sizeof(line.bitmap[file]));
    memcpy(line.attributes[file], display + base + attributes,
           sizeof(line.attributes[file]));
  }
}

void captureSourceDisplayBefore(size_t sourceLine) {
  if (collectingBuffer == kNoBuffer) {
    return;
  }

  constexpr size_t kFirstDisplayLine = kRasterFirstRenderedLine + kBorderTop;
  while (nextDisplayLine < kSpectrumHeight &&
         kFirstDisplayLine + nextDisplayLine < sourceLine) {
    const size_t y = nextDisplayLine++;
    RasterDisplayLine &line = frameBuffers[collectingBuffer].displayLines[y];
    captureSourceDisplayLine(line, y);
  }
}

void __not_in_flash_func(applySourceState)(const RasterVideoState &state) {
  for (size_t i = 0; i < kUlaPlusPaletteSize; ++i) {
    machineState.ulaPlus.palette[i] = state.palette[i];
    machineState.ulaPlus.paletteRgb565[i] = state.paletteRgb565[i];
  }
  machineState.ulaPlus.modeRegister = state.modeRegister;
  machineState.ulaPlus.mode = state.mode;
  machineState.timex = state.timex;
  applyBorderColour(state.borderColour);
  applyMemoryControl(state.memoryControl);
}

void updateSourceState(uint8_t selectedRegister, uint8_t data) {
  if (selectedRegister < kUlaPlusPaletteSize) {
    sourcePalette[selectedRegister] = data;
  } else if ((selectedRegister & 0xc0) == 0x40) {
    sourceModeRegister = selectedRegister;
    sourceMode = data;
    sourceTimex = decodeTimexControl(selectedRegister, true);
  }
}

void updateSourceTimexState(uint8_t data) {
  sourceTimex = decodeTimexControl(data, false);
}

void updateSourceBorderState(uint8_t data) {
  sourceBorderColour = data & 0x07;
}

void updateSourceMemoryControlState(uint8_t data) {
  sourceMemoryControl = data;
}

bool sameEventTarget(const RasterEvent &left, EventType rightType,
                     uint8_t rightSelectedRegister) {
  if (left.type != rightType) {
    return false;
  }
  if (rightType != EventType::kUlaPlus) {
    return true;
  }

  constexpr uint8_t kUlaPlusModeGroup = 0x40;
  constexpr uint8_t kUlaPlusGroupMask = 0xc0;
  const bool leftIsMode =
      (left.selectedRegister & kUlaPlusGroupMask) == kUlaPlusModeGroup;
  const bool rightIsMode =
      (rightSelectedRegister & kUlaPlusGroupMask) == kUlaPlusModeGroup;
  return (leftIsMode && rightIsMode) ||
         (left.selectedRegister == rightSelectedRegister);
}

bool queueRasterEvent(EventType type, uint8_t selectedRegister, uint8_t data,
                      uint8_t phase = 0) {
  noteSourceActivity();
  switch (type) {
    case EventType::kUlaPlus:
      updateSourceState(selectedRegister, data);
      break;

    case EventType::kTimex:
      updateSourceTimexState(data);
      break;

    case EventType::kBorder:
      updateSourceBorderState(data);
      break;

    case EventType::kMemoryControl:
      updateSourceMemoryControlState(data);
      break;
  }
  if (!sourceTimingActive) {
    return false;
  }

  const uint16_t timestamp = type == EventType::kBorder
      ? (currentTimestamp & ~kRasterPhaseMask) | (phase & kRasterPhaseMask)
      : currentTimestamp;

  critical_section_enter_blocking(&frameBufferLock);
  if (collectingBuffer == kNoBuffer) {
    recoveryPending = true;
    rasterEventCounters.eventOverflows =
        rasterEventCounters.eventOverflows + 1;
    critical_section_exit(&frameBufferLock);
    return true;
  }

  RasterFrameBuffer &collecting = frameBuffers[collectingBuffer];
  for (size_t i = collecting.count; i != 0; --i) {
    const size_t existingIndex = i - 1;
    const RasterEvent &existing = collecting.events[existingIndex];
    if ((existing.timestamp >> kRasterPhaseBits) !=
        (timestamp >> kRasterPhaseBits)) {
      break;
    }
    if (existing.timestamp != timestamp ||
        !sameEventTarget(existing, type, selectedRegister)) {
      continue;
    }

    // Move the replacement to the end so its ordering relative to other
    // state targets at this timestamp remains the same as the source writes.
    for (size_t move = existingIndex; move + 1 < collecting.count; ++move) {
      collecting.events[move] = collecting.events[move + 1];
    }
    --collecting.count;
    rasterEventCounters.coalescedEvents =
        rasterEventCounters.coalescedEvents + 1;
    break;
  }

  if (collecting.count == kRasterEventsPerFrame) {
    recoveryPending = true;
    rasterEventCounters.eventOverflows =
        rasterEventCounters.eventOverflows + 1;
    critical_section_exit(&frameBufferLock);
    return true;
  }

  RasterEvent &event = collecting.events[collecting.count++];
  event.timestamp = timestamp;
  event.type = type;
  event.selectedRegister = selectedRegister;
  event.data = data;
  rasterEventCounters.queuedEvents = rasterEventCounters.queuedEvents + 1;
  if (eventSourceLine(event) < kRasterFirstRenderedLine) {
    // Top-cropped writes only establish the state for the first visible line.
    // Capture that state on core 0 so core 1 never has to replay the cropped
    // prefix in its HSTX DMA interrupt.
    captureSourceState(collecting.visibleStartState);
    collecting.firstVisibleEvent = collecting.count;
  }
  critical_section_exit(&frameBufferLock);
  return true;
}

void __not_in_flash_func(stopPlayingAfterReset)(size_t field) {
  if (playingResetGeneration != resetGeneration &&
      field < kRasterOutputFieldCount) {
    RasterPlayback &playing = playingFields[field];
    if (playing.buffer != kNoBuffer) {
      playing.event = frameBuffers[playing.buffer].count;
    }
  }
}

void __not_in_flash_func(restartPlayingFields)() {
  if (playingResetGeneration != resetGeneration) {
    return;
  }
  for (size_t field = 0; field < kRasterOutputFieldCount; ++field) {
    RasterPlayback &playing = playingFields[field];
    playing.borderOutputLine = kVideoHeight;
    if (playing.buffer == kNoBuffer) {
      continue;
    }
    const RasterFrameBuffer &frame = frameBuffers[playing.buffer];
    playing.event = frame.firstVisibleEvent;
    copyRasterVideoState(playing.videoState, frame.visibleStartState);
  }
}

}  // namespace

volatile RasterEventCounters rasterEventCounters = {};

void initializeRasterEvents() {
  critical_section_init(&frameBufferLock);
  for (size_t i = 0; i < kRasterBufferCount; ++i) {
    frameBuffers[i].count = 0;
    frameBuffers[i].linePixels = 448;
    frameBuffers[i].ordinal = 0;
    frameBuffers[i].sequence = 0;
    frameBuffers[i].state = BufferState::kFree;
  }
  collectingBuffer = 0;
  frameBuffers[collectingBuffer].state = BufferState::kCollecting;
  for (size_t field = 0; field < kRasterOutputFieldCount; ++field) {
    playingFields[field].buffer = kNoBuffer;
    playingFields[field].event = 0;
    playingFields[field].borderOutputLine = kVideoHeight;
  }
  currentTimestamp = 0;
  sourceLinePixels = 448;
  nextDisplayLine = 0;
  nextFrameOrdinal = 0;
  sourceTimingActive = false;
  sourceSequence = 0;
  recoveryPending = false;
  noteSourceActivity();
  resetGeneration = 0;
  playingResetGeneration = 0;
  outputPacing = OutputPacing::kIdle;
  fieldSequenceValid = false;
  fieldSequenceOrigin = 0;
  for (size_t i = 0; i < kUlaPlusPaletteSize; ++i) {
    sourcePalette[i] = 0;
  }
  sourceModeRegister = 0x40;
  sourceMode = 0;
  sourceTimex = {};
  sourceBorderColour = 0;
  sourceMemoryControl = 0;
}

void resetRasterEvents() {
  critical_section_enter_blocking(&frameBufferLock);
  ++resetGeneration;
  sourceTimingActive = false;
  sourceSequence = 0;
  recoveryPending = false;
  noteSourceActivity();
  currentTimestamp = 0;
  sourceLinePixels = 448;
  nextDisplayLine = 0;
  for (size_t i = 0; i < kUlaPlusPaletteSize; ++i) {
    sourcePalette[i] = 0;
  }
  sourceModeRegister = 0x40;
  sourceMode = 0;
  sourceTimex = {};
  sourceBorderColour = 0;
  sourceMemoryControl = 0;
  fieldSequenceValid = false;
  fieldSequenceOrigin = 0;

  for (size_t i = 0; i < kRasterBufferCount; ++i) {
    if (!isPlayingBuffer(i)) {
      frameBuffers[i].count = 0;
      frameBuffers[i].state = BufferState::kFree;
    }
  }

  collectingBuffer = findFreeBuffer();
  if (collectingBuffer != kNoBuffer) {
    frameBuffers[collectingBuffer].count = 0;
    frameBuffers[collectingBuffer].firstVisibleEvent = 0;
    frameBuffers[collectingBuffer].state = BufferState::kCollecting;
  }
  critical_section_exit(&frameBufferLock);
}

void beginRasterSourceFrame(uint8_t sequence) {
  noteSourceActivity();
  sourceSequence = sequence;
  // Complete the remaining source lines before publishing the frame. This
  // work stays on core 0, outside the video interrupt and cross-core lock.
  if (sourceTimingActive) {
    captureSourceDisplayBefore(kRasterSourceLineCount);
  }
  nextDisplayLine = 0;
  critical_section_enter_blocking(&frameBufferLock);
  rasterEventCounters.frameMarkers = rasterEventCounters.frameMarkers + 1;
  currentTimestamp = 0;

  if (!sourceTimingActive) {
    sourceTimingActive = true;
    if (collectingBuffer == kNoBuffer) {
      collectingBuffer = findFreeBuffer();
    }
    if (collectingBuffer != kNoBuffer) {
      RasterFrameBuffer &collecting = frameBuffers[collectingBuffer];
      collecting.count = 0;
      collecting.firstVisibleEvent = 0;
      collecting.sequence = sequence;
      collecting.linePixels = sourceLinePixels;
      captureSourceState(collecting.visibleStartState);
      collecting.state = BufferState::kCollecting;
    }
    critical_section_exit(&frameBufferLock);
    return;
  }

  if (collectingBuffer != kNoBuffer) {
    RasterFrameBuffer &completed = frameBuffers[collectingBuffer];
    const uint8_t sequenceDelta =
        static_cast<uint8_t>(sequence - completed.sequence);
    if (sequenceDelta == 1) {
      captureSourceState(completed.endState);
      completed.ordinal = nextFrameOrdinal++;
      completed.state = BufferState::kReady;
    } else {
      // Without every marker, the collected writes cannot be assigned to one
      // source frame. A later frame snapshot restores their persistent state.
      completed.count = 0;
      completed.state = BufferState::kFree;
      recoveryPending = true;
      rasterEventCounters.droppedFrames =
          rasterEventCounters.droppedFrames + 1;
    }
    collectingBuffer = kNoBuffer;
  } else {
    recoveryPending = true;
    rasterEventCounters.droppedFrames =
        rasterEventCounters.droppedFrames + 1;
  }

  collectingBuffer = findFreeBuffer();
  if (collectingBuffer == kNoBuffer) {
    // Keep collecting when USB catches up in a burst. Reuse the oldest
    // unplayed frame to keep newer frames available for playback.
    // The source image still includes every write made in the skipped frame.
    collectingBuffer = findOldestReadyBuffer();
    if (collectingBuffer != kNoBuffer) {
      rasterEventCounters.droppedFrames = rasterEventCounters.droppedFrames + 1;
    }
  }
  if (collectingBuffer != kNoBuffer) {
    RasterFrameBuffer &collecting = frameBuffers[collectingBuffer];
    collecting.count = 0;
    collecting.firstVisibleEvent = 0;
    collecting.sequence = sequence;
    collecting.linePixels = sourceLinePixels;
    captureSourceState(collecting.visibleStartState);
    collecting.state = BufferState::kCollecting;
  }
  critical_section_exit(&frameBufferLock);
}

void setRasterTimestamp(uint16_t timestamp) {
  noteSourceActivity();
  sourceLinePixels = (timestamp & kRaster128TimingFlag) != 0 ? 456 : 448;
  timestamp &= ~kRaster128TimingFlag;
  if (collectingBuffer != kNoBuffer) {
    frameBuffers[collectingBuffer].linePixels = sourceLinePixels;
  }
  if (sourceTimingActive) {
    // All writes in the preceding timestamp bucket have now arrived. Fetch
    // its scanline before applying writes belonging to the new bucket.
    captureSourceDisplayBefore(timestampSourceLine(timestamp));
  }
  currentTimestamp = timestamp;
}

bool queueRasterDisplayWrite(uint16_t address, uint8_t data) {
  size_t screen;
  size_t offset;
  if (!resolveDisplayFileAddress(address, screen, offset) ||
      !sourceTimingActive) {
    return false;
  }

  // Keep a complete source-side image so a later buffer can recover after a
  // marker gap or temporary lack of a free frame buffer.
  noteSourceActivity();
  machineState.displayFile[screen][offset] = data;

  if (collectingBuffer == kNoBuffer) {
    recoveryPending = true;
    rasterEventCounters.eventOverflows =
        rasterEventCounters.eventOverflows + 1;
  }
  // setRasterTimestamp() captures each completed line from this source RAM.
  // Later erases cannot alter that line, and memory writes need no event slots.
  return true;
}

void serviceRasterRecovery(uint32_t nowUs) {
  if (!sourceTimingActive || !recoveryPending) {
    return;
  }
  if (!recoveryIdle) {
    recoveryIdle = true;
    recoveryIdleSinceUs = nowUs;
    return;
  }
  if (nowUs - recoveryIdleSinceUs < kRasterRecoveryQuietUs) {
    return;
  }

  critical_section_enter_blocking(&frameBufferLock);
  const int8_t buffer = findFreeBuffer();
  if (buffer != kNoBuffer) {
    frameBuffers[buffer].state = BufferState::kCollecting;
  }
  critical_section_exit(&frameBufferLock);
  if (buffer == kNoBuffer) {
    return;
  }

  // Reserve a free buffer, then do the full copy outside the lock on core 0.
  // Playing buffers remain immutable until the normal HDMI-boundary handoff.
  RasterFrameBuffer &recovered = frameBuffers[buffer];
  for (size_t y = 0; y < kSpectrumHeight; ++y) {
    captureSourceDisplayLine(recovered.displayLines[y], y);
  }
  captureSourceState(recovered.visibleStartState);
  recovered.endState = recovered.visibleStartState;
  recovered.count = 0;
  recovered.firstVisibleEvent = 0;
  recovered.linePixels = sourceLinePixels;
  recovered.sequence = static_cast<uint8_t>(
      sourceSequence + kRasterOutputFieldCount - recoveryFramesRemaining);

  critical_section_enter_blocking(&frameBufferLock);
  recovered.ordinal = nextFrameOrdinal++;
  recovered.state = BufferState::kReady;
  // Restart any unfinished collection from the recovered final state too.
  if (collectingBuffer == kNoBuffer) {
    collectingBuffer = findFreeBuffer();
  }
  if (collectingBuffer != kNoBuffer) {
    RasterFrameBuffer &collecting = frameBuffers[collectingBuffer];
    collecting.state = BufferState::kCollecting;
    collecting.sequence = sourceSequence;
    collecting.count = 0;
    collecting.firstVisibleEvent = 0;
    collecting.visibleStartState = recovered.visibleStartState;
    collecting.linePixels = sourceLinePixels;
    nextDisplayLine = 0;
    currentTimestamp = 0;
  }
  --recoveryFramesRemaining;
  recoveryPending = recoveryFramesRemaining != 0;
  rasterEventCounters.recoveredFrames = rasterEventCounters.recoveredFrames + 1;
  critical_section_exit(&frameBufferLock);
}

bool queueRasterUlaPlusWrite(uint8_t selectedRegister, uint8_t data) {
  return queueRasterEvent(EventType::kUlaPlus, selectedRegister, data);
}

bool queueRasterTimexWrite(uint8_t data) {
  return queueRasterEvent(EventType::kTimex, 0, data);
}

bool queueRasterBorderWrite(uint8_t data, uint8_t phase) {
  return queueRasterEvent(EventType::kBorder, 0, data, phase);
}

bool queueRasterMemoryControlWrite(uint8_t data) {
  return queueRasterEvent(EventType::kMemoryControl, 0, data);
}

bool __not_in_flash_func(beginRasterOutputFrame)() {
  // This runs in the core-1 HSTX scanline interrupt. Waiting for core 0 here
  // can miss a DMA deadline and make the HSTX driver restart the HDMI stream.
  // The source and output frame boundaries are both 50 Hz and can repeatedly
  // coincide, so allow a short fixed retry window for the normal handoff. If
  // core 0 is doing longer USB work, keep the current immutable frame instead
  // of waiting without a deadline.
  if (!tryEnterFrameBufferLock()) {
    rasterEventCounters.outputLockMisses =
        rasterEventCounters.outputLockMisses + 1;
    restartPlayingFields();
    return false;
  }
  if (playingResetGeneration != resetGeneration) {
    outputPacing = OutputPacing::kIdle;
    for (size_t field = 0; field < kRasterOutputFieldCount; ++field) {
      RasterPlayback &playing = playingFields[field];
      if (playing.buffer != kNoBuffer) {
        frameBuffers[playing.buffer].count = 0;
        frameBuffers[playing.buffer].state = BufferState::kFree;
        playing.buffer = kNoBuffer;
        playing.event = 0;
      }
    }
  }
  playingResetGeneration = resetGeneration;

  size_t readyCount = 0;
  for (const RasterFrameBuffer &frame : frameBuffers) {
    if (frame.state == BufferState::kReady) {
      ++readyCount;
    }
  }

  // Build a reserve on startup and after a stall. Give a lone frame one
  // refresh to gain a successor, then show it so quiet screens can settle.
  // With three ready, catch up once and keep a frame to cover late arrivals.
  size_t framesToPlay;
  if (readyCount >= 2) {
    outputPacing = OutputPacing::kPlaying;
    framesToPlay = readyCount >= 3 ? 2 : 1;
  } else if (readyCount == 1) {
    framesToPlay = outputPacing == OutputPacing::kIdle ? 0 : 1;
    if (outputPacing != OutputPacing::kPlaying) {
      outputPacing = (outputPacing == OutputPacing::kIdle)
          ? OutputPacing::kPriming : OutputPacing::kIdle;
    }
  } else {
    framesToPlay = 0;
    outputPacing = OutputPacing::kIdle;
  }
  for (size_t played = 0; played < framesToPlay; ++played) {
    const int8_t ready = findOldestReadyBuffer();
    if (ready == kNoBuffer) {
      break;
    }

    RasterFrameBuffer &frame = frameBuffers[ready];
    if (!fieldSequenceValid) {
      fieldSequenceOrigin = frame.sequence;
      fieldSequenceValid = true;
    }
    const size_t field =
        static_cast<uint8_t>(frame.sequence - fieldSequenceOrigin) & 1;
    RasterPlayback &playing = playingFields[field];
    const int8_t previous = playing.buffer;
    playing.buffer = ready;
    // Startup shares the first complete frame between both output fields.
    // Release it only after neither field uses it anymore.
    if (previous != kNoBuffer && !isPlayingBuffer(previous)) {
      frameBuffers[previous].count = 0;
      frameBuffers[previous].state = BufferState::kFree;
    }
    playing.event = frame.firstVisibleEvent;
    copyRasterVideoState(playing.videoState, frame.visibleStartState);
    frame.state = BufferState::kPlaying;
    rasterEventCounters.playedFrames = rasterEventCounters.playedFrames + 1;
  }
  // A single complete source frame can already fill the entire HDMI output.
  // Each field still has its own playback cursor and video-control state.
  for (size_t field = 0; field < kRasterOutputFieldCount; ++field) {
    if (playingFields[field].buffer == kNoBuffer) {
      playingFields[field].buffer = playingFields[field ^ 1].buffer;
    }
  }
  critical_section_exit(&frameBufferLock);
  // Held fields must replay their controls from the beginning too.
  restartPlayingFields();
  return true;
}

bool __not_in_flash_func(applyRasterEventsForOutputLine)(size_t outputLine,
                                                         size_t field) {
  if (field >= kRasterOutputFieldCount) {
    return false;
  }
  playingFields[field].borderOutputLine = kVideoHeight;
  stopPlayingAfterReset(field);
  // RAM testing and ESXDOS startup can run before the first IRQ/frame marker.
  // Keep rendering live RAM until a completed frame is handed off at an HDMI
  // boundary; the first marker only starts collection and has nothing to play.
  if (!sourceTimingActive) {
    return true;
  }
  RasterPlayback &playing = playingFields[field];
  if (playing.buffer == kNoBuffer ||
      playingResetGeneration != resetGeneration) {
    return true;
  }

  RasterFrameBuffer &frame = frameBuffers[playing.buffer];
  applySourceState(playing.videoState);

  const size_t sourceLine = kRasterFirstRenderedLine + outputLine;
  bool stateChanged = false;
  while (playing.event < frame.count &&
         eventSourceLine(frame.events[playing.event]) < sourceLine) {
    applyEvent(frame.events[playing.event++]);
    stateChanged = true;
  }
  RasterBorderLine &borderLine = playing.borderLine;
  borderLine.linePixels = frame.linePixels;
  borderLine.initialColour = machineState.ula.borderColour;
  borderLine.count = 0;
  while (playing.event < frame.count &&
         eventSourceLine(frame.events[playing.event]) <= sourceLine) {
    const RasterEvent &event = frame.events[playing.event++];
    if (event.type == EventType::kBorder) {
      const uint8_t phase = event.timestamp & kRasterPhaseMask;
      // Keep spans ordered even when a legacy phase-zero restore follows a
      // timed border write in the same line.
      size_t index = borderLine.count;
      while (index != 0 && borderLine.changes[index - 1].phase > phase) {
        borderLine.changes[index] = borderLine.changes[index - 1];
        --index;
      }
      borderLine.changes[index] = {phase, event.data};
      ++borderLine.count;
    }
    applyEvent(event);
    stateChanged = true;
  }
  playing.borderOutputLine = outputLine;
  if (stateChanged) {
    capturePlaybackState(playing.videoState);
  }
  return true;
}

void __not_in_flash_func(finishRasterOutputLine)(size_t outputLine,
                                                 size_t field) {
  if (field >= kRasterOutputFieldCount) {
    return;
  }
  stopPlayingAfterReset(field);
  RasterPlayback &playing = playingFields[field];
  if (playing.buffer == kNoBuffer ||
      playingResetGeneration != resetGeneration ||
      outputLine + 1 != kVideoHeight) {
    return;
  }

  // Writes from the final cropped/blank source lines are not visible. Restore
  // their already captured final state in bounded time rather than replaying
  // an arbitrary number of events in the HSTX DMA interrupt.
  RasterFrameBuffer &frame = frameBuffers[playing.buffer];
  if (playing.event < frame.count) {
    copyRasterVideoState(playing.videoState, frame.endState);
    applySourceState(playing.videoState);
    playing.event = frame.count;
  }
}

const RasterDisplayLine *__not_in_flash_func(rasterDisplayLine)(size_t y,
                                                                size_t field) {
  if (!sourceTimingActive || playingResetGeneration != resetGeneration) {
    return nullptr;
  }
  if (field < kRasterOutputFieldCount &&
      playingFields[field].buffer != kNoBuffer) {
    return &frameBuffers[playingFields[field].buffer].displayLines[y];
  }
  return nullptr;
}

const RasterBorderLine *__not_in_flash_func(rasterBorderLine)(size_t y,
                                                               size_t field) {
  if (sourceTimingActive && playingResetGeneration == resetGeneration &&
      field < kRasterOutputFieldCount &&
      playingFields[field].buffer != kNoBuffer &&
      playingFields[field].borderOutputLine == y) {
    return &playingFields[field].borderLine;
  }
  return nullptr;
}

}  // namespace zx
