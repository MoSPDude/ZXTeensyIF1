
#ifndef TZX_PLAYER_ZX_TEENSY_H
#define TZX_PLAYER_ZX_TEENSY_H

#include "imxrt.h"
#include "core_pins.h"
#include "WString.h"
#include "RingBuffer.h"
#include "DefinesZXTeensy.h"
#include <SD.h>
#include <SdFat.h>

//#define DEBUG_TAPE_OUTPUT

class TzxPlayerZXTeensy
{
    public :
        typedef enum {
            BLOCK_IDLE,
            BLOCK_PILOT,
            BLOCK_SYNC,
            BLOCK_DATA,
            BLOCK_PULSES,
            // NOTE: These blocks require special handling in runTape and getTapeByte
            BLOCK_STOP,
            BLOCK_PAUSE,
            BLOCK_LOW,
            BLOCK_HIGH,
            BLOCK_SAMPLES
        } block_type_t;

    protected :
        // Buffered commands are 14 bytes
        // A standard block can queue pilot, sync, data and three pause commands.
        static const size_t COMMAND_COUNT_OFFSET = 5;
        static const size_t COMMAND_FINAL_BITS_OFFSET = COMMAND_COUNT_OFFSET + sizeof(uint32_t);
        static const size_t COMMAND_POSITION_OFFSET = COMMAND_FINAL_BITS_OFFSET + 1;
        static const size_t COMMAND_SIZE = COMMAND_POSITION_OFFSET + sizeof(uint32_t);
        static const size_t COMMAND_BUFFER_RESERVE = (6 * COMMAND_SIZE) + 4;

        static const size_t DATA_BUFFER_SIZE = 1024;
        static const size_t TAPE_BUFFER_SIZE = 128;
        RingBuffer<DATA_BUFFER_SIZE> dataBuffer;
        volatile bool enabled;
        volatile bool isBuffering;
        volatile bool isPlaying;
        volatile bool isPaused;
        volatile bool currentLevel;
        volatile block_type_t currentBlock;
        volatile uint16_t zeroDuration;
        volatile uint16_t oneDuration;
        volatile uint32_t numBytes;
        volatile uint8_t numFinalBits;

        volatile bool doublePulse;
        volatile uint8_t pulseData;
        volatile int pulseShiftCount;
        volatile uint32_t pulseDuration;
        volatile uint32_t edgeCycleCount;

        static const size_t BUFFER_SIZE = (0x2000 * 48);
        static const size_t FILE_BUFFER_SIZE = (0x2000 * 4);
        static const size_t FILE_BUFFER_MARK = (FILE_BUFFER_SIZE - DATA_BUFFER_SIZE);
        File tapeFile;
        bool isStreamed;
        volatile bool isTzxTapeFile;
        volatile uint8_t* tapeBuffer;
        volatile size_t bufferPosition;
        volatile size_t tapeFillPosition;
        volatile size_t bufferFillPosition;
        volatile size_t tapePosition;
        volatile size_t tapeLength;
        size_t tapeBlockPosition;
        volatile size_t playbackPosition;
        volatile uint32_t dataBlockSize;
        volatile uint16_t pauseAfterBlock;
        volatile bool tapeBufferStarted;
        volatile bool tapeBufferEnded;
        volatile bool tapeBufferAutoPlay;

        typedef struct {
            size_t endPosition;
            size_t pilotTablePosition;
            size_t pilotEndPosition;
            size_t dataPosition;
            uint32_t dataBits;
            uint16_t pilotSymbols;
            uint16_t pilotSymbolSize;
            uint16_t zeroLength;
            uint16_t oneLength;
            uint16_t pauseMs;
        } generalized_block_t;

        generalized_block_t generalizedBlock;
        uint16_t generalizedPilotRepeats;
        uint8_t generalizedPilotSymbol;
        uint8_t generalizedPilotPulse;
        uint8_t generalizedPilotPulses;

        typedef struct {
            size_t position;
            uint16_t argument;
        } tape_stack_t;

        static const size_t TAPE_STACK_SIZE = 8;
        tape_stack_t tapeStack[TAPE_STACK_SIZE];
        uint8_t tapeStackCount;

        bool stopOn48k;

    public :
        size_t tapeMarkPosition[255];
        uint8_t tapeMarkCount;

    protected :
        void sendTapeCommand(block_type_t block, uint16_t zero, uint16_t one,
            uint32_t count, uint8_t finalBits, size_t position,
            uint16_t firstData = 0, uint8_t firstDataSize = 0);
        void sendStopCommand();
        void sendLevelCommand(uint8_t level, size_t position);
        void sendPulseSeqCommand(uint8_t numPulses, uint16_t firstLength);
        void sendPauseCommand(uint16_t durationMs, size_t position);
        void sendPilotCommand(uint32_t numPulses, uint16_t pulseLength);
        void sendSyncCommand(uint16_t firstLength, uint16_t secondLength);
        void sendDataCommand(uint16_t zeroLength, uint16_t oneLength,
            uint32_t numBytes, uint8_t numFinalBits, uint8_t firstByte);
        void sendSamplesCommand(uint16_t pulseLength, uint32_t numBytes,
            uint8_t numFinalBits, uint8_t firstByte);

        void insertStandardSpeedBlock(uint32_t numBytes, uint8_t flag);
        void insertPauseBlock(uint16_t durationMs, size_t position);

        bool loadStandardSpeedBlock();
        bool loadTurboSpeedBlock();
        bool loadPureDataBlock();
        bool loadPulseSequenceBlock();
        bool loadDirectRecordingBlock();
        bool loadGeneralizedDataBlock();
        bool readGeneralizedDataBlock(generalized_block_t& block, bool cachePilot);
        void bufferGeneralizedDataBlock();
        bool loadFromTape();
        void manageTape(bool reload);

        inline bool runTapeNextByte() __attribute__((always_inline, optimize("O3")))
        {
            switch (currentBlock)
            {
                case BLOCK_SYNC :
                    pulseData = 0x40;
                    break;
                case BLOCK_DATA :
                    doublePulse = true;
                    if (dataBuffer.canRead())
                    {
                        pulseData = dataBuffer.readRaw();
                    } else {
                        pulseData = 0xAA;
                        pulseShiftCount = 0;
                        return false;
                    }
                    break;
                case BLOCK_SAMPLES :
                    if (dataBuffer.canRead())
                    {
                        pulseData = dataBuffer.readRaw();
                    } else {
                        pulseData = 0xAA;
                        pulseShiftCount = 0;
                        return false;
                    }
                    break;
                case BLOCK_PULSES :
                    if (dataBuffer.canRead())
                    {
                        pulseData = 0x40;
                        zeroDuration = dataBuffer.readRaw();
                        zeroDuration |= (dataBuffer.readRaw() << 8);
                        if (dataBuffer.canRead() && (numBytes > 1))
                        {
                            pulseShiftCount = 6;
                            oneDuration = dataBuffer.readRaw();
                            oneDuration |= (dataBuffer.readRaw() << 8);
                            --numBytes;
                        } else {
                            pulseShiftCount = 7;
                        }
                    } else {
                        return false;
                    }
                    break;
                case BLOCK_PAUSE :
                    pulseData = 0x00;
                    break;
                case BLOCK_LOW :
                    currentLevel = false;
                    return runTapeNextBlock();
                case BLOCK_HIGH :
                    currentLevel = true;
                    return runTapeNextBlock();
                case BLOCK_STOP :
                    return false;
                default :
                    pulseData = 0xAA;
                    break;
            }
            --numBytes;
            if (currentBlock != BLOCK_PULSES)
            {
                if (numBytes > 0)
                {
                    pulseShiftCount = 0;
                } else {
                    pulseShiftCount = (8 - numFinalBits);
                }
            }
            return true;
        }

        inline bool runTapeNextBlock() __attribute__((optimize("O3")))
        {
            if (dataBuffer.canRead())
            {
                uint8_t command[COMMAND_SIZE];
                dataBuffer.readFixedBlock(command);
                currentBlock = (block_type_t)command[0];
                zeroDuration = command[1] | (uint16_t(command[2]) << 8);
                oneDuration = command[3] | (uint16_t(command[4]) << 8);
                uint32_t count;
                memcpy(&count, command + COMMAND_COUNT_OFFSET, sizeof(count));
                numBytes = count;
                numFinalBits = command[COMMAND_FINAL_BITS_OFFSET];
                uint32_t position;
                memcpy(&position, command + COMMAND_POSITION_OFFSET, sizeof(position));
                playbackPosition = position;
            } else {
                currentBlock = BLOCK_IDLE;
                if (tapeBufferEnded)
                {
                    playbackPosition = tapeLength;
                }
            }
            if (currentBlock != BLOCK_IDLE)
            {
                return runTapeNextByte();
            }
            return false;
        }

        // NOTE: runTape is called from ISR, so optimize
        bool runTape() __attribute__((hot, optimize("O3")));

        bool startTape();
        void bufferTape();
        void jumpRelative(int16_t target);
        bool decodeBasicHeader(char* blockName);
        uint32_t doScanTape(bool seekBlock, bool seekRelative,
            uint32_t blockNum, char (*tapeMarkNames)[MENU_STR_LEN]);

        uint8_t readTapeByte()
        {
            uint8_t data = *(getTapeBufferPtr());
            tapePosition += 1;
            return data;
        }

        uint16_t readTapeWord()
        {
            volatile uint8_t* ptr = getTapeBufferPtr();
            uint16_t data = *ptr++;
            data |= (*ptr << 8);
            tapePosition += 2;
            return data;
        }

        uint32_t readTapeDword()
        {
            uint32_t data = readTapeWord();
            return data | (uint32_t(readTapeWord()) << 16);
        }

        void insertTapeData(size_t size)
        {
            dataBuffer.writeBlock((uint8_t*)getTapeBufferPtr(), size);
            tapePosition += size;
        }

        size_t truncateTapeLength(size_t size)
        {
            if (size > (tapeLength - tapePosition))
            {
                size = (tapeLength - tapePosition);
            }
            return size;
        }

        inline __attribute__((always_inline)) bool hasTapeLength(size_t size)
        {
            return ((tapePosition + size) <= tapeLength);
        }

        inline __attribute__((always_inline)) void ignoreTapeData(size_t size)
        {
            tapePosition += size;
        }

        inline __attribute__((always_inline)) volatile uint8_t* getTapeBufferPtr()
        {
            return tapeBuffer + (tapePosition - bufferPosition);
        }

    public :
        constexpr TzxPlayerZXTeensy() : enabled(false), isBuffering(false), isPlaying(false),
            isPaused(false), currentLevel(false), currentBlock(BLOCK_IDLE),
            zeroDuration(0), oneDuration(0), numBytes(0), numFinalBits(0),
            doublePulse(false), pulseData(0xAA), pulseShiftCount(0),
            pulseDuration(0), edgeCycleCount(0), tapeFile(), isStreamed(false),
            isTzxTapeFile(false), tapeBuffer(0), bufferPosition(0), tapeFillPosition(0),
            bufferFillPosition(0), tapePosition(0), tapeLength(0), tapeBlockPosition(0),
            playbackPosition(0), dataBlockSize(0),
            pauseAfterBlock(0), tapeBufferStarted(false), tapeBufferEnded(false),
            tapeBufferAutoPlay(false), generalizedBlock{}, generalizedPilotRepeats(0),
            generalizedPilotSymbol(0), generalizedPilotPulse(0), generalizedPilotPulses(0),
            tapeStack{}, tapeStackCount(0), stopOn48k(false),
            tapeMarkPosition{}, tapeMarkCount(0)
        {
        }

        void scanTape(char (*tapeMarkNames)[MENU_STR_LEN]);
        void seek(uint8_t index);
        bool begin(char* fileName, volatile uint8_t* buffer, size_t length, bool is48k);
        bool reopen(char* fileName);
        void close();
        void end();

        // NOTE: onTick is main loop, so optimize
        void onTick() __attribute__((hot, optimize("O3")))
        {
            if (isBuffering)
            {
                bufferTape();
            }
            if (isPlaying && !isPaused)
            {
                isPlaying = runTape();
            }
        }

        inline void play() __attribute__((always_inline, hot, optimize("O3")))
        {
            if (enabled && !isPlaying)
            {
                if (startTape())
                {
                    edgeCycleCount = ARM_DWT_CYCCNT;
                    isPlaying = true;
                    isPaused = false;
                } else if (!tapeBufferEnded)
                {
                    isBuffering = true;
                    tapeBufferAutoPlay = true;
                }
            }
        }

        inline void pause() __attribute__((always_inline, hot, optimize("O3")))
        {
            if (enabled && isPlaying && !isPaused)
            {
                isPaused = true;
            }
        }

        void unpause()
        {
            if (enabled && isPlaying && isPaused)
            {
                edgeCycleCount = ARM_DWT_CYCCNT;
                pulseDuration = TEENSY_CLK_FREQ;
                isPaused = false;
            }
        }

        inline __attribute__((always_inline)) bool isTapePlaying()
        {
            return (isPlaying && !isPaused);
        }

        inline __attribute__((always_inline)) bool isTapePaused()
        {
            return isPaused;
        }

        inline uint8_t getTapeByte() __attribute__((always_inline, hot, optimize("O3")))
        {
            // Detect if an edge has been missed
            if ((currentBlock <= BLOCK_STOP) &&
                ((ARM_DWT_CYCCNT - edgeCycleCount) >= pulseDuration))
            {
                return (currentLevel ? 0x40 : 0x00);
            }

            // NOTE: TZX "low" means pull-ups active ie. bit high
            return (currentLevel ? 0x00 : 0x40);
        }

        unsigned int getProgress() const
        {
            const size_t length = tapeLength;
            const size_t position = playbackPosition;
            if (length != 0)
            {
                if (position < length)
                {
                    return 10000.0 * position / length;
                }
                // Reserve 100.00% until the final pulse or pause has finished.
                return isPlaying ? 9999 : 10000;
            }
            return 0;
        }

        inline size_t savePositionState(size_t* position, size_t* tapeBufferPosition,
                size_t* fillPosition, size_t* tapeBufferFillPosition)
        {
            *position = tapePosition;
            *tapeBufferPosition = bufferPosition;
            *fillPosition = tapeFillPosition;
            *tapeBufferFillPosition = bufferFillPosition;
            if (generalizedBlock.endPosition != 0)
            {
                // Restart at the header to rebuild the pilot and data commands.
                *position = tapeBlockPosition;
                if (isStreamed)
                {
                    // Save an empty SD window to reload the block from the file on restore.
                    *tapeBufferPosition = tapeLength;
                    *fillPosition = tapeLength;
                    *tapeBufferFillPosition = tapeLength;
                }
            }
            return tapeLength;
        }

        inline void restorePositionState(size_t position, size_t tapeBufferPosition,
            size_t fillPosition, size_t tapeBufferFillPosition)
        {
            isPlaying = false;
            isPaused = false;
            isBuffering = false;
            tapeBufferEnded = false;
            dataBlockSize = 0;
            pauseAfterBlock = 0;
            generalizedBlock.endPosition = 0;
            currentBlock = BLOCK_IDLE;
            dataBuffer.clear();
            tapePosition = position;
            playbackPosition = position;
            bufferPosition = tapeBufferPosition;
            tapeFillPosition = fillPosition;
            bufferFillPosition = tapeBufferFillPosition;
        }

        inline bool isStreamingFile()
        {
            return isStreamed;
        }

        inline bool isTzxFile() const
        {
            return isTzxTapeFile;
        }
};

#endif
