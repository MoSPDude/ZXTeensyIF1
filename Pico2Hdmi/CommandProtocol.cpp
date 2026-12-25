#include "CommandProtocol.h"
#include "Sp0256.h"

#include "EmulationState.h"
#include "HdmiOsd.h"
#include "RasterEvents.h"

namespace zx {

volatile ProtocolCounters protocolCounters = {};
CommandParser commandParser;

void CommandParser::push(const uint8_t *data, size_t size) {
  while (size-- != 0) {
    push(*data++);
  }
}

void CommandParser::pushPacket(const uint8_t *data, size_t size) {
  while (size != 0) {
    if (state_ == State::kMessage && pendingByteCount_ == 0) {
      // FF FF 00 00 terminates this fixed-size packet. Count but do not parse
      // it or any following filler bytes. Audio-bearing no-ops have a nonzero
      // extension byte, so they remain ordinary messages.
      if (size >= kMessageSize && data[0] == 0xff && data[1] == 0xff &&
          data[2] == 0x00 && data[3] == 0x00) {
        protocolCounters.receivedBytes =
            protocolCounters.receivedBytes + size;
        break;
      }

      // Ignore one to three final filler bytes rather than carrying a partial
      // header into the next packet.
      if (size < kMessageSize) {
        protocolCounters.receivedBytes =
            protocolCounters.receivedBytes + size;
        break;
      }

      if (data[0] == (kHdmiOsdAddress & 0xff) &&
          data[1] == (kHdmiOsdAddress >> 8)) {
        const size_t length = data[2];
        const uint8_t *text = data + kMessageSize;
        bool valid = length <= kHdmiOsdTextLimit && length <= size - kMessageSize &&
                     data[3] == 0;
        for (size_t i = 0; valid && i < length; ++i) {
          valid = isHdmiOsdGlyph(text[i]);
        }
        if (!valid) {
          protocolCounters.framingErrors = protocolCounters.framingErrors + 1;
          protocolCounters.receivedBytes = protocolCounters.receivedBytes + size;
          break;
        }
        setHdmiOsdText(text, length);
        protocolCounters.completedCommands = protocolCounters.completedCommands + 1;
        const size_t consumed = kMessageSize + length;
        protocolCounters.receivedBytes = protocolCounters.receivedBytes + consumed;
        data += consumed;
        size -= consumed;
        continue;
      }

      if ((data[0] == 0xf6 || data[0] == 0xf7) && data[1] == 0xff &&
          data[3] == 0) {
        protocolCounters.framingErrors = protocolCounters.framingErrors + 1;
        protocolCounters.receivedBytes = protocolCounters.receivedBytes + size;
        break;
      }

      // A PCM block is packet-local, like an incremental run. Reject an
      // invalid length before any payload/filler can be parsed as commands.
      if ((data[0] == 0xfa || data[0] == 0xf9) && data[1] == 0xff &&
          (data[2] == 0 || data[2] > 60 || data[2] > size - kMessageSize ||
           data[3] != 0)) {
        protocolCounters.framingErrors = protocolCounters.framingErrors + 1;
        protocolCounters.receivedBytes = protocolCounters.receivedBytes + size;
        break;
      }
      if (data[0] == 0xf8 && data[1] == 0xff &&
          (data[2] > 1 || data[3] != 0)) {
        protocolCounters.framingErrors = protocolCounters.framingErrors + 1;
        protocolCounters.receivedBytes = protocolCounters.receivedBytes + size;
        break;
      }
      if ((data[0] == 0xfa || data[0] == 0xf9) && data[1] == 0xff) {
        // PCM is already validated and packet-local. Copy it as a block so
        // audio traffic leaves more core-0 time for video and USB draining.
        const uint8_t count = data[2];
        if (data[0] == 0xf9) {
          queueSpecDrumSamples(data + kMessageSize, count);
          protocolCounters.specDrumSamples = protocolCounters.specDrumSamples + count;
        } else {
          queueBeeperSamples(data + kMessageSize, count);
          protocolCounters.audioSamples = protocolCounters.audioSamples + count;
        }
        const size_t consumed = kMessageSize + count;
        protocolCounters.receivedBytes = protocolCounters.receivedBytes + consumed;
        data += consumed;
        size -= consumed;
        continue;
      }
    }
    push(*data++);
    --size;
  }

  // Incremental runs must terminate within their packet. Bound any damaged
  // packet to that packet instead of allowing it to corrupt the next one.
  if (state_ != State::kMessage || pendingByteCount_ != 0) {
    protocolCounters.framingErrors = protocolCounters.framingErrors + 1;
    pendingByteCount_ = 0;
    pcmRemaining_ = 0;
    state_ = State::kMessage;
  }
}

void CommandParser::push(uint8_t byte) {
  constexpr uint8_t kIncrementalFlag = 0x01;
  constexpr uint8_t kDecrementingFlag = 0x04;
  constexpr uint8_t kAudioValidFlag = 0x02;
  constexpr uint8_t kEscape = 0xb6;
  constexpr uint8_t kRunEnd = 0xe0;
  constexpr uint16_t kAudioOnlyAddress = 0xffff;
  constexpr uint16_t kBeeperPcmAddress = 0xfffa;
  constexpr uint16_t kSpecDrumPcmAddress = 0xfff9;
  constexpr uint16_t kSpecDrumEnableAddress = 0xfff8;
  constexpr uint16_t kBeeperRepeatAddress = 0xfff6;
  constexpr uint16_t kSpecDrumRepeatAddress = 0xfff7;
  constexpr uint8_t kAudioOnlyData = 0x00;
  constexpr uint8_t kMicMask = 0x08;
  constexpr uint8_t kEarMask = 0x10;
  constexpr uint8_t kBeeperMask = kMicMask | kEarMask;

  protocolCounters.receivedBytes = protocolCounters.receivedBytes + 1;
  switch (state_) {
    case State::kMessage:
      message_[pendingByteCount_++] = byte;
      if (pendingByteCount_ == kMessageSize) {
        incrementalAddress_ = static_cast<uint16_t>(message_[0]) |
                              (static_cast<uint16_t>(message_[1]) << 8);
        const uint8_t extension = message_[3];
        if (incrementalAddress_ == kBeeperRepeatAddress ||
            incrementalAddress_ == kSpecDrumRepeatAddress) {
          // Preserve elapsed sample time at any held DAC code. These four
          // bytes leave the rest of the packet available for video commands.
          pendingByteCount_ = 0;
          if (extension != 0) {
            if (incrementalAddress_ == kSpecDrumRepeatAddress) {
              repeatSpecDrumSample(message_[2], extension);
              protocolCounters.specDrumSamples = protocolCounters.specDrumSamples + extension;
            } else {
              repeatBeeperSample(message_[2], extension);
              protocolCounters.audioSamples = protocolCounters.audioSamples + extension;
            }
          } else {
            protocolCounters.framingErrors = protocolCounters.framingErrors + 1;
          }
          break;
        }
        if (incrementalAddress_ == kBeeperPcmAddress ||
            incrementalAddress_ == kSpecDrumPcmAddress) {
          pendingByteCount_ = 0;
          if (message_[2] == 0 || message_[2] > 60 || extension != 0) {
            protocolCounters.framingErrors = protocolCounters.framingErrors + 1;
          } else {
            pcmRemaining_ = message_[2];
            pcmSpecDrum_ = incrementalAddress_ == kSpecDrumPcmAddress;
            state_ = State::kPcmData;
          }
          break;
        }
        if (incrementalAddress_ == kSpecDrumEnableAddress) {
          pendingByteCount_ = 0;
          if (message_[2] <= 1 && extension == 0) {
            setSpecDrumEnabled(message_[2] != 0);
            protocolCounters.completedCommands =
                protocolCounters.completedCommands + 1;
          } else {
            protocolCounters.framingErrors = protocolCounters.framingErrors + 1;
          }
          break;
        }
        const bool audioOnly = incrementalAddress_ == kAudioOnlyAddress &&
                               message_[2] == kAudioOnlyData;
        if (!audioOnly) {
          dispatchWrite(incrementalAddress_, message_[2]);
        }
        if ((extension & kAudioValidFlag) != 0) {
          // Retain decoding of legacy EAR/MIC level extensions. New senders
          // use PCM blocks, including repeated values to preserve duration.
          const uint8_t levels = extension & kBeeperMask;
          const uint16_t amplitude = ((levels & kEarMask) ? 55 : 0) +
                                     ((levels & kMicMask) ? 14 : 0);
          queueBeeperSample((amplitude * 255 + 34) / 69);
          machineState.ula.beeperSampleReady = true;
          protocolCounters.audioSamples = protocolCounters.audioSamples + 1;
        }
        pendingByteCount_ = 0;
        if (!audioOnly && (extension & kIncrementalFlag) != 0) {
          incrementalAddressStep_ = (extension & kDecrementingFlag) != 0 ? -1 : 1;
          incrementalData_ = message_[2];
          state_ = State::kIncrementalData;
        }
      }
      break;

    case State::kIncrementalData:
      if (byte == kEscape) {
        state_ = State::kIncrementalEscape;
      } else {
        incrementalAddress_ = static_cast<uint16_t>(
            incrementalAddress_ + incrementalAddressStep_);
        incrementalData_ = byte;
        dispatchWrite(incrementalAddress_, byte);
      }
      break;

    case State::kIncrementalEscape:
      if (byte == kEscape) {
        incrementalAddress_ = static_cast<uint16_t>(
            incrementalAddress_ + incrementalAddressStep_);
        incrementalData_ = kEscape;
        dispatchWrite(incrementalAddress_, kEscape);
        state_ = State::kIncrementalData;
      } else if (byte <= 0x7f) {
        // Count the preceding byte as the first copy. Resolve a timed screen
        // span once, and dispatch writes individually if it crosses a display
        // file boundary or targets another device.
        const uint16_t first = static_cast<uint16_t>(
            incrementalAddress_ + incrementalAddressStep_);
        const uint16_t last = static_cast<uint16_t>(
            incrementalAddress_ + incrementalAddressStep_ * (byte - 1));
        if (byte > 2 &&
            queueRasterDisplayRepeat(first, last, incrementalData_)) {
          incrementalAddress_ = last;
          protocolCounters.completedCommands =
              protocolCounters.completedCommands + byte - 1;
        } else {
          for (uint8_t copy = 1; copy < byte; ++copy) {
            incrementalAddress_ = static_cast<uint16_t>(
                incrementalAddress_ + incrementalAddressStep_);
            dispatchWrite(incrementalAddress_, incrementalData_);
          }
        }
        state_ = State::kIncrementalData;
      } else if (byte == kRunEnd) {
        state_ = State::kMessage;
      } else {
        // Bound an invalid escape to this packet. Treat the unexpected byte
        // as the first byte of a new message to retain stream recovery.
        protocolCounters.framingErrors =
            protocolCounters.framingErrors + 1;
        message_[0] = byte;
        pendingByteCount_ = 1;
        state_ = State::kMessage;
      }
      break;

    case State::kPcmData:
      if (pcmSpecDrum_) {
        queueSpecDrumSample(byte);
        protocolCounters.specDrumSamples = protocolCounters.specDrumSamples + 1;
      } else {
        queueBeeperSample(byte);
        protocolCounters.audioSamples = protocolCounters.audioSamples + 1;
      }
      if (--pcmRemaining_ == 0) {
        state_ = State::kMessage;
      }
      break;
  }
}

void CommandParser::dispatchWrite(uint16_t address, uint8_t data) {
  constexpr uint16_t kRasterTimestampMask = 0xff00;
  constexpr uint16_t kRasterTimestampBase = 0xfc00;
  constexpr uint16_t kBorderPhaseMask = 0xff80;
  constexpr uint16_t kBorderPhaseBase = 0xfd00;
  constexpr uint16_t kFrameMarkerAddress = 0xfffc;
  constexpr uint16_t kTimexControlAddress = 0xfffb;
  constexpr uint16_t kMemoryControlAddress = 0x7ffd;
  constexpr uint16_t kUlaPlusSelectAddress = 0xbf3b;
  constexpr uint16_t kUlaPlusDataAddress = 0xff3b;
  constexpr uint16_t kUlaPortAddress = 0xfffe;
  constexpr uint16_t kResetAddress = 0xffff;
  constexpr uint8_t kResetData = 0xff;

  protocolCounters.completedCommands =
      protocolCounters.completedCommands + 1;

  if ((address & kRasterTimestampMask) == kRasterTimestampBase) {
    const uint16_t timestamp = static_cast<uint16_t>(address & 0x00ff) |
                               (static_cast<uint16_t>(data) << 8);
    setRasterTimestamp(timestamp);
    return;
  }

  if (address == kFrameMarkerAddress) {
    beginRasterSourceFrame(data);
    return;
  }

  if ((address & kBorderPhaseMask) == kBorderPhaseBase) {
    if (!queueRasterBorderWrite(data, address & kRasterPhaseMask)) {
      applyBorderColour(data);
    }
    return;
  }

  if (queueRasterDisplayWrite(address, data)) {
    return;
  }

  if (address == kTimexControlAddress) {
    if (!queueRasterTimexWrite(data)) {
      applyTimexControl(data);
    }
    return;
  }

  if (address == kMemoryControlAddress) {
    if (!queueRasterMemoryControlWrite(data)) {
      applyMemoryControl(data);
    }
    return;
  }

  if (address == kUlaPortAddress) {
    if (!queueRasterBorderWrite(data)) {
      applyBorderColour(data);
    }
    return;
  }

  if (address == kUlaPlusSelectAddress) {
    ulaPlusSelectedRegister_ = data;
    applyCommand(address, data);
    return;
  }

  if (address == kUlaPlusDataAddress) {
    if (!queueRasterUlaPlusWrite(ulaPlusSelectedRegister_, data)) {
      applyUlaPlusRegister(ulaPlusSelectedRegister_, data);
    }
    return;
  }

  if (address == kResetAddress && data == kResetData) {
    ulaPlusSelectedRegister_ = 0;
    resetMachineState();
    resetRasterEvents();
    setHdmiOsdText(nullptr, 0);
    return;
  }

  // Keep expanded video runs on the normal display path; only unhandled
  // addresses need the speech ROM and control decoder.
  if (!applyCommand(address, data) && !uspeech.command(address, data)) {
    protocolCounters.unknownCommands =
        protocolCounters.unknownCommands + 1;
  }
}

}  // namespace zx
