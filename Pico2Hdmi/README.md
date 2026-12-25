# Pico2Hdmi - HDMI over USB Serial

Arduino firmware for a Raspberry Pi Pico 2 and Adafruit PiCowBell HSTX DVI
Output. It receives ZX Spectrum ULA, ULAplus, Timex-video, and AY writes from the
ZXTeensyIF1 over USB CDC and produces 720x576p50 HDMI video with 44.1 kHz
stereo audio.

It supports effects such as Gigascreen and horizontal border changes with 128
positions per source scanline. Screen, palette, mode and paging writes retain
scanline precision.

## Upstream

Credits to the following projects and sources,

- [Adafruit DVI HSTX](https://github.com/adafruit/Adafruit-DVI-HSTX)
- [Adafruit PiCowBell HSTX DVI Output guide](https://learn.adafruit.com/adafruit-picowbell-hstx-dvi-output)
- [fruit-bat/pico-zxspectrum](https://github.com/fruit-bat/pico-zxspectrum)
- [MAME SP0256](https://github.com/mamedev/mame/blob/master/src/devices/sound/sp0256.cpp)
  by Joseph Zbiciak and Tim Lindner (BSD-3-Clause; see `LICENSE.SP0256`).

## Hardware

Attach the Pico 2 directly to the Adafruit PiCowBell HSTX DVI Output board.

The ZX Spectrum powers both the ZXTeensyIF1 and the Pico 2/Cowbell board.
If USB is not initalising, then check the power arrangements, before attaching
a separate powered USB hub.

## Building

Prerequisites:

- Arduino CLI or Arduino IDE 2.x.
- Earle Philhower's Arduino-Pico core 6.4.0.
- Adafruit DVI HSTX 2.1.0, Adafruit GFX Library 2.0.0, and Adafruit BusIO 1.17.4.
- Adafruit TinyUSB Library 3.8.1, installed in the Arduino sketchbook.
- Board: **Raspberry Pi Pico 2**, ARM architecture.
- CPU Speed menu: **150 MHz**. Adafruit DVI HSTX requires this build setting and
  configures the runtime clock itself.
- USB stack: **Adafruit TinyUSB**.
- Flash: **4MB (no FS)**.

Install the display library through Arduino CLI if needed:

```powershell
arduino-cli lib install "Adafruit DVI HSTX@2.1.0"
```

From the ZXTeensyIF1 repository root:

```powershell
& "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile --clean `
  --fqbn "rp2040:rp2040:rpipico2:arch=arm,freq=150,usbstack=tinyusb,flash=4194304_0" `
  --build-path "build/Pico2Hdmi" `
  "Pico2Hdmi"
```

The flashable artifact is `build/Pico2Hdmi/Pico2Hdmi.ino.uf2`. The repository copy
is moved to `PICOHDMI.uf2`.

Adafruit DVI HSTX 2.1.0 emits a default-pinout warning while compiling its own
source even though this sketch explicitly uses `ADAFRUIT_HSTXDVIBELL_CFG`. The
warning does not affect the selected Cowbell mapping or the build.

## USB command protocol

USB CDC is a byte stream. The Teensy always transmits a complete 64-byte packet,
and the Pico waits for all 64 bytes before parsing it.

### Packet format

Every 64 byte message begins with:

| Byte | Meaning |
| --- | --- |
| 0 | Encoded address bits 7-0 |
| 1 | Encoded address bits 15-8 |
| 2 | Write data |
| 3 | Status/extension flags |

Decode a command as:

```text
address = byte0 | (byte1 << 8)
data    = byte2
flags   = byte3
```

Multiple messages exist in a packet, until terminated by one `FF FF 00 00` header
(see below).

### Encoded address format

The address is not a direct ZX Spectrum bus address, but is translated into:

| Encoded address | Size | Meaning |
| --- | ---: | --- |
| `0x0000`-`0x1AFF` | `0x1B00` | Screen 0 bitmap and attributes |
| `0x2000`-`0x3AFF` | `0x1B00` | Screen 0 second Timex display file |
| `0x7FFD` | 1 | Complete 128K memory-control value; bit 3 selects the screen |
| `0x8000`-`0x9AFF` | `0x1B00` | Screen 1/shadow bitmap and attributes |
| `0xA000`-`0xBAFF` | `0x1B00` | Screen 1/shadow second Timex display file |
| `0xBF3B` | 1 | ULAplus register select |
| `0xBFFD` | 1 | AY data for the selected register |
| `0xD000`-`0xD7FF` | 2048 | Sequential SP0256-AL2 ROM upload |
| `0xF000` | 1 | Queue an allophone (data bits 0-5) |
| `0xFC00`-`0xFCFF` | 1 | Raster timestamp metadata; address low byte is timestamp bits 7-0 and data is bits 15-8 |
| `0xFD00`-`0xFD7F` | 1 | Timed border change; address bits 6-0 give horizontal phase 0-127, data bits 2-0 give colour |
| `0xFF3B` | 1 | ULAplus data |
| `0xFFF0` | 1 | Currah control: 0 disable/reset, 1 begin ROM upload, 2 enable complete ROM |
| `0xFFF1` | 1 | Currah pitch latch (0 low, 1 high) |
| `0xFFF5` | 0-32 | HDMI OSD text; data is the following glyph byte count, flags must be zero |
| `0xFFF6` | 1-255 | Held beeper PCM; data is the sample value, fourth byte is its duration in samples |
| `0xFFF7` | 1-255 | Held SpecDrum PCM; data is the DAC value, fourth byte is its duration in samples |
| `0xFFF8` | 1 | SpecDrum stream enable (`1`) or disable (`0`); flags must be zero |
| `0xFFF9` | 1-60 | SpecDrum PCM block; data is the following raw sample count, flags must be zero |
| `0xFFFA` | 1-60 | Beeper PCM block; data is the following raw sample count, flags must be zero |
| `0xFFFB` | 1 | Timex video-control port `FF` |
| `0xFFFC` | 1 | Source-frame marker; data is an 8-bit wrapping frame sequence |
| `0xFFFD` | 1 | AY register select |
| `0xFFFE` | 1 | ULA border colour in bits 2-0; EAR/MIC use separate PCM blocks |
| `0xFFFF`, data `0x00` | 1 | Audio-only packet terminator |
| `0xFFFF`, data `0xFF` | 1 | Reset notification |

### Status/extension flags

USB commands travel only from the Teensy to the Pico. The Teensy models the
SP0256 busy latch from a 128-byte table of native sample counts decoded from the
AL2 ROM. An idle write holds busy for approximately 32 us; a second allophone
waits until the current sound finishes. Foreground code advances the clock and
publishes readiness atomically, leaving GPIO capture running. Timing follows
the low/high pitch clocks and approximates oscillator settling.

The Teensy HDMI scheduler packs speech alongside video and held PCM, sharing
the existing packet writer. ROM upload advances without blocking other work;
local ROM banking stays available and the busy latch holds off allophones until
upload, enable and pitch commands have been queued in order. Full PCM packets
alternate with queued commands so audio cannot starve speech or video.

The Pico retains up to 64 allophones, reserving sixteen free slots before
parsing a USB packet. If speech backs up, it leaves packets staged and USB
backpressure bounds input while synthesis continues draining speech. Reset
packets can always clear the queue. Save/load keeps the configuration, ROM
banking and pitch latches and resets speech playback. There is no speech-state
upload, snapshot request or USB return packet.

Normal video and audio commands are decoded before trying the speech handler,
so compressed screen runs do not pay a speech-decoder cost for each expanded
write. Disabled speech skips the Pico mixer call and the Teensy's foreground
timing service. Enabled idle speech keeps oscillator phase, pitch settling and
the filter tail, but skips the halted sequencer and interpolation of zero
samples. Neither disabled nor idle speech produces ongoing speech USB traffic.

The Teensy maps the 2 KB Currah system ROM separately from its larger ROM banks.
Any memory or IN/OUT access to exact address `0038h` toggles it. With it paged in,
`1xxxh` reads status or writes an allophone; writes to even/odd `3xxxh` select
low/high intonation. Other ROM reads mirror the 2 KB image. Menu and cartridge
ROMs retain priority. The Pico runs the SP0256 sequencer and 12-pole LPC filter,
resamples its oscillator/312 output to HDMI's 44.1 kHz, and mixes speech into both
channels with eightfold gain (18 dB) to balance its low average level against the
other sources. Gain is applied in the 32-bit mixer before final signed 16-bit
saturation. Intonation slews between approximately 3.05 and 3.2635 MHz. This models
the oscillator's frequency change; exact analogue settling and GPIO latency
still require hardware comparison.

The ROMs are supplied on the Teensy SD card, with neither image compiled into
the Pico firmware. Original MSB-first `al2.bin` and the byte-reversed MAME form
are accepted. Incomplete uploads stay disabled. To run the ARM regressions after
a clean Teensy build:

```powershell
python tools/test_uspeech.py --al2 path/to/al2.bin
```

Except for held PCM commands `FFF6`/`FFF7`, the status/extension bits are:

| Bit | Meaning |
| ---: | --- |
| 0 | Start an incremental-address run |
| 1 | Legacy EAR/MIC level sample in bits 3-4; new senders use PCM blocks |
| 2 | Decrement addresses in a bit-0 run; clear to increment |
| 3 | MIC level for the beeper sample; matches ULA-port bit 3 |
| 4 | EAR level for the beeper sample; matches ULA-port bit 4 |
| 5-7 | Reserved; currently ignored |

With bit 0 clear, the message is complete. For example, `10 00 AA 00` writes
`0xAA` to encoded address `0x0010`.

With bit 0 set, bytes following the message write to successive addresses. Bit 2
selects descending addresses, preserving the write order of stack-based screen
fills without sending a header for every byte. The sequence `B6 E0` ends the run.
A data byte of `B6` is escaped as `B6 B6`.
For example, `10 00 AA 01 FF B6 B6 CC B6 E0` writes `AA FF B6 CC` to addresses
`0x0010` through `0x0013`. Runs always terminate within their 64-byte packet.
For example, `13 00 AA 05 FF B6 B6 CC B6 E0` writes the same values to
`0x0013`, `0x0012`, `0x0011`, and `0x0010`. Update both Teensy and Pico firmware
to use descending runs; older Pico firmware only understands ascending runs.

Inside either direction of run, `B6 N` with `N <= 7F` (hex) repeats the last
data value for `N` copies in total, including the copy already written.
For example, `10 00 AA 01 FF B6 08 CC B6 E0` writes `AA`, eight `FF` bytes,
then `CC` to addresses `0010` through `0019`. Counts zero and one add no writes.
`B6 B6` still writes a literal `B6`; that literal can itself be repeated.
Long repetitions use several markers, each adding at most 126 more copies.
The sender emits repetition markers only when they save space, and never
extends a run past its packet boundary. Update both firmwares to enable this
encoding; older Pico firmware rejects the new repetition markers.

### Packet protocol

After its commands and incremental runs, one `FF FF 00 00` header terminates
the useful packet contents. The Pico discards that header and every remaining
filler byte; when fewer than four bytes remain, it discards those bytes directly.
Audio-bearing no-ops have a nonzero extension byte and do not terminate the packet.

The OSD command `F5 FF nn 00` is followed by `nn` glyph bytes in the same
packet. The Pico accepts printable ASCII and the Menu ROM icon codes `0x14`
(Microdrive), `0x15` (microSD), `0x17` (floppy), and `0x1E` and `0x1F` (the
two halves of the cassette). A zero length clears the OSD, as does a reset
notification. The Teensy queues new text at activity start and once per second
after that. It uses room left after audio and video commands or sends a
dedicated packet if the update has been pending for 100 ms. The Pico prepares
the Menu ROM glyph rows on core 0 and adopts each update at an HDMI frame
boundary. At 720x576, the text starts 26 pixels from the left and has a
24-pixel bottom margin, one quarter of the respective border widths.

The Teensy sends unsigned 8-bit beeper PCM in blocks. Header `FA FF nn 00`
is followed by `nn` raw sample bytes (1-60), with no escaping. Every byte value,
including `B6` and `FF`, is valid PCM. The block must fit in its 64-byte packet;
normal senders use 60 samples, filling the packet exactly. Short blocks can be
followed by ordinary commands or the packet terminator. Zero/oversized lengths,
nonzero flags, and blocks extending beyond their packet are framing errors.

Every sample represents one 44.1 kHz period, including unchanged values. Zero
means EAR and MIC both low; 255 means both high. The Teensy applies a 55:14
EAR/MIC weighting while averaging measured high time between foreground
snapshots. Its 256-byte sample ring holds about 5.8 ms; full 60-sample packets
carry audio at 47,040 bytes/s, including their headers.

The Pico reuses its 2048-byte beeper ring, starts after 120 samples (about
2.7 ms) have arrived, and consumes one sample per HDMI PCM frame. If it runs
dry, it holds the previous level and refills before restarting. Debugger-visible
`beeperSampleUnderflows` and `beeperSampleOverflows` count these events.

Legacy extension samples remain supported: audio-only headers are
`FF FF 00 02`, `FF FF 00 0A`, `FF FF 00 12`, or `FF FF 00 1A`.
They are converted to the same weighted PCM range and applied without prefill.
New PCM-block senders require the updated Pico firmware.

SpecDrum uses separate `F9 FF nn 00` blocks with the same packet-local length
rules and unrestricted sample bytes. Each unsigned byte is the held external
DAC level for one 44.1 kHz period; neither endpoint assumes a silence code or
subtracts a fixed PCM midpoint. The Teensy samples the latest port-`DF` latch in
the foreground on the beeper clock. This preserves held levels, but cannot
reconstruct DAC writes between foreground snapshots or recover missed sample
boundaries after a stall.

The Teensy sends `F8 FF 01 00` before starting the SpecDrum stream. It captures
and sends SpecDrum PCM only while enabled, adding 47,040 bytes/s for full blocks.
Disabling sends one `F8 FF 00 00` command and discards the sender's queued DAC
samples. The Pico clears that source's queue and filter state and mutes it;
reset also disables it. Repeating the same enable command leaves playback
undisturbed. Older Pico firmware does not implement these two new addresses;
update both boards before enabling SpecDrum.

The SpecDrum sender has its own 256-byte ring and the Pico its own 2048-byte
ring, with the same 120-sample prefill as the beeper. Empty receive queues hold
their last DAC level while refilling, allowing the analogue filter to settle.
Both audio sources take alternate audio turns, with queued video getting the
turn between full PCM packets. Held audio can share its turn with video.
`hdmiCdcSpecDrumOverflows`,
`machineState.specDrum.sampleOverflows`/`sampleUnderflows`, and
`protocolCounters.specDrumSamples` expose diagnostics without printing on CDC.

When all 60 samples in an audio block are identical, the Teensy replaces the
64-byte PCM block with one four-byte held-sample command. `F7 FF 80 3C` means
60 SpecDrum samples at DAC code `80`; `F6 FF 00 3C` means 60 beeper samples at
zero. The fourth byte is a duration from 1 to 255, not extension flags; zero
is a framing error. Every sample value is valid, including `B6` and `FF`.
Neither stream assumes a special silence code. The Pico queues exactly that
many samples and continues running the normal filters, preserving timing,
prefill and DC decay across raw and held blocks.

Queued video follows immediately after the four-byte command, using the
remaining 60 bytes with the normal runs, escaping and packet terminator.
This reclaims 93.75% of a held audio block's packet space during video traffic.
The USB transport still sends complete 64-byte packets; a held-only packet is
padded normally. Changing audio retains the raw PCM format. Update both boards
before using held-sample compression; older Pico firmware cannot decode it.

The reset message is `FF FF FF 00`. It clears all display files and restores
the ULA, ULAplus, Timex, AY, and beeper state without resetting protocol
diagnostics or discarding bytes after that message.
The Teensy follows it with `FE FF <border> 00` in the same packet to restore
the current border colour, then the `FF FF 00 00` packet terminator.

The 16-bit raster timestamp uses bits 15-7 for a logical source scanline and
bit 0 for the PAL timing profile (0 = 48K, 1 = 128K); bits 6-1 are reserved.
A timestamp is stateful and applies
to following screen-memory, ULAplus data, Timex control, ULA border, or 128K
memory-control writes until another timestamp or frame marker arrives. All
writes in one source scanline share a timestamp. A new timestamp ends any
incremental screen-write run. For example, a timestamp value of
`0x3200` means logical line 100 with 48K timing, encoded as `00 FC 32 00`;
`0x3201` selects the same logical line with 128K timing (`01 FC 32 00`).

Timed border writes carry their own phase without changing that shared timestamp:
`address = 0xFD00 | phase`, `data = colour & 7`. For example,
`40 FD 02 00` sets red at phase 64 of the current source line. Phase zero starts
the visible left border; 64 is halfway through the complete line, including
horizontal blanking. The 360-pixel viewport comes first, followed by blanking.
The sender continues to send timestamp metadata only when the source line
changes. Normal writes and border changes therefore use the same command sizes
and timestamp frequency as before. Consecutive phase addresses can form
incremental runs using the normal bit-0 extension flag.
The legacy `0xFFFE` command remains a phase-zero border write for startup/reset.
Both firmwares must be updated to use the new timed commands.

ULAplus implements the official 64-entry `GGGRRRBB` palette. While mode bit 0
is set, attribute bits 7-6 choose one of four 16-colour CLUTs, FLASH animation
is disabled, and border colours use paper entries 8-15 in the first CLUT.
Reading `FF3B` is handled synchronously by a palette/mode mirror on the Teensy;
the register port `BF3B` remains write-only. The selected ULAplus mode-group
sub-register mirrors Timex mode and colour selection, including the bank-7
extensions from the version 1.1 specification.

Timex port `FF` modes `0`, `1`, `2`, and `6` select the primary display file,
second display file, 256x192 hi-colour, and 512x192 hi-res respectively.
Hi-colour takes each 8x1 attribute byte from the corresponding offset in the
second display file. Hi-res alternates eight-pixel columns from the two bitmap
files and uses bits 5-3 for complementary ink/paper colours; with ULAplus on,
those colours use palette entries 24-31.

## Hardware details

Adafruit DVI HSTX supplies the PiCowBell mapping as
`ADAFRUIT_HSTXDVIBELL_CFG`:

| HDMI signal | RP2350 GPIO |
| --- | --- |
| TMDS clock | 14 (+), 15 (-) |
| TMDS data 0 | 12 (+), 13 (-) |
| TMDS data 1 | 18 (+), 19 (-) |
| TMDS data 2 | 16 (+), 17 (-) |

The HSTX library owns DMA channels 0-2 for video and channel 3 when HDMI audio
is enabled. HSTX is initialized on Arduino core 1, so its DMA interrupt and
scanline renderer cannot delay TinyUSB command reception on core 0.

## Video and audio path

`DVHSTX_RESOLUTION_360x288` selects the CEA 720x576p50 output timing. The HSTX
DMA interrupt requests complete 720-pixel RGB565 lines from `drawVideoScanline`.
The ULA renderer works at 360x288. Its 256-pixel modes write each logical pixel
twice into one packed 32-bit word; Timex hi-res instead packs two distinct
pixels per word for a native 512-pixel active area. Consecutive Spectrum frames
are woven into alternate physical HDMI lines: the first completed source frame
occupies lines 0, 2, 4 and so on, and the next occupies lines 1, 3, 5 and so on.
The HDMI timing remains progressive, but two 50 Hz source frames form one
complete interlaced image.

The Timex hi-res renderer expands each bitmap byte with four packed RGB565
pixel-pair lookups and fills only the side borders on active lines. This keeps
the per-line work down when weaving requires a new 512-pixel render on every
physical HDMI line. The output timing remains 720x576p50 in all video modes.

The scanline path has no RGB framebuffer. Core 0 reconstructs each source
scanline from timestamped screen-memory writes and saves its bitmap and
attribute bytes. Completed lines are immutable: restoring a sprite's background
after its line has been fetched cannot erase it from that frame. The collected
lines are selected together with that frame's raster events at an HDMI frame
boundary, without copying a whole display file in the HSTX DMA interrupt.

Screen-memory, ULAplus palette/mode, Timex control, ULA border, and 128K
memory-control writes use source-frame raster timestamps. The Teensy records
timing when capturing each bus write, detects the Z80 maskable-
interrupt acknowledge cycle (`M1` and `IORQ` active), divides the measured
frame into 312 physical lines for a 48K or 311 for a 128K. Define
`HDMI_CDC_ULA_128K` in `ZXTeensyIF1/DefinesZXTeensy.h` for the 128K ULA;
comment it out for a 48K ULA. The current build selects 128K timing. Frame-period
measurements track clock drift within that fixed profile. A timestamp bit
carries the selected profile without
extra commands. The sender sends a frame marker plus a timestamp whenever the
source scanline changes. Consecutive screen addresses still form incremental
runs within each timestamp bucket. A 128K's physical lines have a one-line bias
in the protocol, keeping display line zero at logical line 64 on both models.
Line boundaries start 26 T-states before the display fetch, at the visible left
edge, so late left-border writes belong to the following display row.
The Teensy publishes measured line length in one aligned 32-bit word,
keeping the GPIO bus-capture interrupt enabled throughout timing updates.

The Pico buffers up to 6144 video-control events plus 192 reconstructed display
lines in each of six source-frame buffers. Two buffers retain the even and odd
output fields, three hold completed frames awaiting playback, and one collects
the next source frame. If a burst needs another buffer, the Pico reuses the
oldest unplayed frame so collection continues. Each display line holds both Timex
files' bitmap and attribute bytes from the screen selected at that source line.
Screen writes update the source RAM image directly and consume no event slots,
so full-screen redraws cannot exhaust the control-event buffer. The source RAM
image persists between frames, including while a frame is dropped.
Repeated writes to the same video-state target at one timestamp are coalesced
to their final value; border changes coalesce only at the same horizontal phase.
State changes in the cropped lines before and after the
visible area are captured as bounded state snapshots instead of being replayed
as an unbounded event burst inside the HSTX DMA interrupt.

Source lines 16-303 map to the 288 logical HDMI lines; writes in the cropped lines
are applied before or after the visible area. Shared timestamps retain scanline
precision. Border commands supply their own seven-bit phase, and each output
field renders that line's ordered colour spans without changing display pixels.
The complete line contains 448 pixel times on a 48K or 456 on a 128K, giving
3.5 or 3.5625 source pixels per phase. Each buffered field retains its own timing
profile. Fine placement still depends on interrupt-acknowledge latency and phase
quantization. Timex hi-res retains its fixed
paper-colour border. All screen writes in a line are applied before capturing that line when
the next timestamp arrives; the next frame marker completes any remaining
lines. Writes racing the ULA within one scanline are therefore approximate.
Each buffered frame also carries its starting palette, Timex mode, border
colour, and 128K memory-control value. If a marker or whole frame is lost, the
Pico discards ambiguous raster timing and restores persistent video state from
the next complete frame instead of replaying a multi-frame event list as one
frame.

Before the first source-frame marker, both HDMI fields render the live mirrored
screen RAM. This displays Spectrum RAM testing and ESXDOS initialisation while
the Spectrum has interrupts disabled. A reset returns to this untimed display
without waiting for a new interrupt acknowledge. Once source timing starts,
live RAM remains visible until the first completed frame is handed off for HDMI
output. That frame fills both output fields until the next completed frame is
handed off, then consecutive frames are woven into their normal even/odd fields.

The acknowledge cycle is a software-only frame reference rather than the
ULA's physical vertical-sync edge. It is absent while the Spectrum has
maskable interrupts disabled, and other hardware sharing `INT` can produce an
acknowledge. The sender rejects acknowledgements that are too close together
or do not fit the measured frame phase. Debugger-visible counters record
accepted and rejected acknowledgements, event overflow, and dropped frames.
After a long gap it accepts a fresh reference, allowing recovery from a wrap
of the Teensy's 32-bit cycle counter.

The Teensy advances a predicted raster clock while interrupt acknowledgements
are absent. At the end of each Z80 read cycle, a lightweight ISR tick closes
any elapsed source frame with a synthetic marker. This also runs during normal
RAM reads and HALT fetch cycles, without adding another producer to the CDC
ring buffer. A sequence jump represents multiple elapsed frames. When real
acknowledgements resume, their sequence is reconciled with the predicted
markers so an already represented frame is not marked twice.

After initial synchronization or a frame containing video writes, the Teensy
closes two following quiet frames to settle both output fields, then stops
sending markers until another display change.

If a frame sequence is lost or the video-control event buffer overflows, core 0
requests local recovery. After USB input has drained and no video commands have
arrived for 100 ms, it rebuilds two frames from its existing
screen RAM and source palette, mode, border and paging state. Each frame is
copied outside the shared lock and published through the normal HDMI-boundary
handoff. New video activity postpones recovery; reset cancels it. No screen
copy is requested from the Teensy. `recoveredFrames` counts recovery frames
published by the Pico.

Adafruit DVI HSTX inserts HDMI data islands and accepts interleaved signed
16-bit stereo frames through `audioWrite()`. The foreground loop keeps a
256-frame queue target, about 5.8 ms at 44.1 kHz, fed in 16-frame batches. USB
command parsing is limited to four packets per foreground pass so sustained
video or beeper traffic cannot starve audio generation. Audio synthesis stays
on core 0 with USB command application, while HSTX consumes the encoded audio
queue from its core-1 interrupt.

Core 0 drains TinyUSB before audio, after each parsed command packet, and
between synthesis/encoding batches. Up to four batches retain the previous
64-frame catch-up capacity without holding off reception for one long audio
service. This matters because TinyUSB's CDC receive FIFO holds only 256 bytes,
even though the application staging ring holds 4096 bytes. Raw PCM blocks use
bulk ring copies and held blocks use fills, avoiding per-sample parser work.

An emulated-ARM comparison of clean firmware ELFs measured the following
executed instruction counts. These are synthetic workloads, not measurements
of RP2350 cycles, USB throughput or HNYF2023 playback on hardware.

| Work | Before | After |
| --- | ---: | ---: |
| Mixed AY/beeper/SpecDrum sample | 507.3 | 496.1 |
| Raw 60-sample beeper receive block | 3631.2 | 198.2 |
| Raw 60-sample SpecDrum receive block | 3751.2 | 162.8 |

`tools/profile_pico_audio.py <before.elf> <after.elf>` checks identical PCM,
filter state, receive queues and counters while collecting these counts.
`tools/test_pico_usb.py` models arrivals during parsing and audio encoding,
partial reads, staging-ring wrap, backpressure and bounded audio catch-up.

At each HDMI frame boundary, the core-1 scanline interrupt uses a short, fixed
retry window to assign completed raster buffers to alternating output fields.
It normally advances one source frame per refresh and keeps a completed frame
in reserve, adding about 20 ms of video latency to absorb late USB arrivals.
With three completed frames ready, it advances two and retains the reserve to
catch up when the source and HDMI clocks drift. During startup or after the
queue runs dry, a lone completed frame waits one extra refresh for a successor,
then plays so quiet screens can settle.

Each field independently replays its palette, mode, border and screen selection
events. If core 0 still holds the buffer lock, core 1 keeps the old fields and
retries on subsequent even physical lines in the top border. This
avoids repeatedly missing the same phase on every output frame. A delayed
handoff can leave a prefix of that frame's top border from the held fields;
once the Spectrum pixel area begins, field selection stays fixed until the
next output frame. Each attempt remains bounded, so the DMA interrupt never
waits indefinitely for USB processing on core 0.

The entire sketch scanline callback path, including raster playback, state
application, Timex decoding, and normal/BRIGHT colour tables, resides in SRAM.
This prevents USB/audio processing on core 0 from evicting code or lookup data
needed by the core-1 video interrupt from the shared flash cache. Core 0 also
prepares RGB565 palette snapshots: the video interrupt copies prepared colours
at frame boundaries instead of making 64 palette-conversion calls. These
snapshots add 1,536 bytes across the six raster buffers.

Debugger-visible `hdmiTimingCounters` records the longest scanline callback in
microseconds, callbacks lasting at least the 32 us physical line period, and
the HSTX audio-queue underrun count. Callback time excludes DMA handler work
outside the sketch and time waiting to enter the interrupt, so a value below
32 us does not by itself prove that every DMA deadline was met.

The ULA beeper uses resistor-weighted unipolar EAR and MIC levels followed by a
fixed-point 160 Hz high-pass and 10 kHz low-pass at the HDMI sample rate. This
approximates the AC-coupled grey +2 SOUND output: a held ULA level decays to
silence, while edges and audible square-wave content pass without the previous
per-source hard clipping.

SpecDrum is filtered independently, then added equally to left and right after
the ULA and AY paths. No `/2` is applied to either sampled source; the sum uses
32-bit headroom and saturates only at the final signed 16-bit HDMI output.

Its output model follows the two low-pass sections and output coupling in
[R. Koning's original SpecDrum schematic](https://worldofspectrum.net/pub/sinclair/technical-docs/CheetahSpecDrum_Schematics.gif).
The drawing labels only one filter capacitor as 0.01 uF and leaves the input
coupling capacitor unspecified, so it does not establish the complete response.
The initial equal-10-nF approximation produced an overall corner near 1.1 kHz
and excessively suppressed the factory hi-hat samples.

The provisional reconstruction filter now uses four coincident 11.668 kHz
poles, equivalent to equal 6.2 kohm/2.2 nF RC sections. Its combined digital
-3 dB point is about 4.87 kHz at 44.1 kHz, preserving more hi-hat body. The
1 uF output capacitor, 680 ohm series resistor and 100 kohm load give a 1.58 Hz
high-pass. Trapezoidal sections use Q16 state and Q30 coefficients. Filter state
starts at the first received DAC level to avoid an artificial startup transient,
so a held code of either 0 or 128 (or any other value) produces silence after
coupling. The unspecified input coupling pole and op-amp rail distortion are
omitted; this is not a measured original-hardware response.

The implementation scales the coefficients exactly to Q32 and uses the high
multiply word on sample magnitudes, restoring the sign afterward. This retains
the original truncation toward zero while avoiding multiword rounding and
shifting in each pole. Output scaling uses an equivalent 32-bit division;
coefficients, filter states, gain and PCM output are unchanged.

The factory kit leaves headroom for three simultaneously mixed drums; sound 6,
HIHAT C, uses only about +/-20 DAC steps. The 8192-unit PCM span for the complete
DAC range is adjusted for the output resistor/load, then given a separate x4
gain (12 dB) after filtering. This raises SpecDrum relative to the ULA while
preserving fixed-point state headroom and the relative levels of its instruments.
The original external amplifier gives no calibrated level relative to the
Spectrum speaker. Final HDMI saturation remains after all sources are summed.

On each EAR/MIC transition, the Teensy GPIO ISR adds the elapsed CPU cycles to
two unsigned high-time counters and publishes the new level and timestamp.
This path has no division, multiplication, modulo, loops, or sample-buffer work.
Foreground code takes coherent snapshots without masking GPIO interrupts,
includes the unfinished held level, normalizes to 8-bit PCM, and queues samples
independently of USB availability. Unsigned differences handle cycle/counter wrap.

This pulse-area averaging reduces point-sampling aliasing but is not a steep
anti-alias filter. Snapshots have foreground scheduling jitter. If a snapshot
spans multiple sample periods, its average is repeated for those periods;
individual missed boundaries cannot be recovered without edge history.
`hdmiCdcAudioLateSamples` counts those extra periods, while
`hdmiCdcAudioOverflows` counts samples discarded when the 256-byte transmit ring
fills. Oldest samples are discarded to bound latency after a long USB stall.

### Transport backlog investigation

Previously had a strange issue where it worked via a USB hub, but was showing screen
corruption when connected directly. After investigation, it was found that
USBHost_t36 coalesces completions before refilling its two transmit buffers -
and this was able to overflow and drop writes.

Now, the Teensy selects immediate USB host completion interrupts (`USBCMD.ITC=0`)
after starting the USB host in `setup()`. The register update masks only the USB
host interrupt, preserving its enable state and allowing Spectrum GPIO bus
interrupts throughout. The capture-ring size and 64-byte protocol are unchanged.

The direct-USB retest confirmed that the partial-update corruption had gone.
