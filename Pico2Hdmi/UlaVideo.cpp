#include "UlaVideo.h"

#include <pico.h>

#include "EmulationState.h"
#include "RasterEvents.h"

// Spectrum scanline layout adapted from fruit-bat/pico-zxspectrum's
// ZxSpectrumPrepareDviScanline.cpp (MIT, copyright fruit-bat contributors).

namespace zx {
namespace {

// RGB565 approximations of the Spectrum's normal (0xcd) and BRIGHT (0xff)
// component levels. Spectrum colour numbers are encoded as G-R-B.
// Keep lookup data in SRAM too: a RAM renderer must not fetch its palette
// through the flash cache while USB/audio processing runs on the other core.
uint16_t kNormalColours[8] = {
    0x0000,  // black
    0x0019,  // blue
    0xc800,  // red
    0xc819,  // magenta
    0x0660,  // green
    0x0679,  // cyan
    0xce60,  // yellow
    0xce79,  // white
};

uint16_t kBrightColours[8] = {
    0x0000,  // black remains black
    0x001f,  // blue
    0xf800,  // red
    0xf81f,  // magenta
    0x07e0,  // green
    0x07ff,  // cyan
    0xffe0,  // yellow
    0xffff,  // white
};

constexpr uint32_t duplicatePixel(uint16_t colour) {
  return colour | (static_cast<uint32_t>(colour) << 16);
}

constexpr uint32_t packPixels(uint16_t left, uint16_t right) {
  return left | (static_cast<uint32_t>(right) << 16);
}

constexpr size_t bitmapOffset(size_t y) {
  // The ULA stores scanlines in thirds, then character rows, then pixel rows.
  return ((y & 0xc0) << 5) | ((y & 0x07) << 8) |
         ((y & 0x38) << 2);
}

inline __attribute__((always_inline)) void attributeColours(
    uint8_t attribute, bool ulaPlusEnabled, uint32_t frameNumber, uint16_t &ink,
    uint16_t &paper) {
  if (ulaPlusEnabled) {
    const size_t group = static_cast<size_t>(attribute >> 6) << 4;
    ink = machineState.ulaPlus.paletteRgb565[group + (attribute & 0x07)];
    paper = machineState.ulaPlus.paletteRgb565[
        group + 8 + ((attribute >> 3) & 0x07)];
    return;
  }

  const uint16_t *palette =
      (attribute & 0x40) != 0 ? kBrightColours : kNormalColours;
  ink = palette[attribute & 0x07];
  paper = palette[(attribute >> 3) & 0x07];

  // A Spectrum toggles FLASH every 16 50 Hz frames. Swapping the colours
  // instead of modifying the bitmap also handles identical values.
  if ((attribute & 0x80) != 0 && (frameNumber & 0x10) != 0) {
    const uint16_t temporary = ink;
    ink = paper;
    paper = temporary;
  }
}

inline __attribute__((always_inline)) void highResolutionColours(
    bool ulaPlusEnabled, uint8_t colour, uint16_t &ink, uint16_t &paper) {
  const uint8_t inkIndex = colour & 0x07;
  const uint8_t paperIndex = 7 - inkIndex;
  if (ulaPlusEnabled) {
    // ULAplus assigns Timex hi-res to the paper half of CLUT 1.
    ink = machineState.ulaPlus.paletteRgb565[24 + inkIndex];
    paper = machineState.ulaPlus.paletteRgb565[24 + paperIndex];
  } else {
    ink = kBrightColours[inkIndex];
    paper = kBrightColours[paperIndex];
  }
}

inline __attribute__((always_inline)) void fillBorderSpan(
    uint32_t *pixels, size_t begin, size_t end, uint32_t colour,
    bool displayLine) {
  if (!displayLine) {
    for (size_t x = begin; x < end; ++x) {
      pixels[x] = colour;
    }
    return;
  }

  // The active renderer fills the middle 256 words in every video mode.
  // Avoid painting that area twice on every physical HDMI scanline.
  const size_t leftEnd = end < kBorderLeft ? end : kBorderLeft;
  for (size_t x = begin; x < leftEnd; ++x) {
    pixels[x] = colour;
  }
  constexpr size_t kRightBorder = kBorderLeft + kSpectrumWidth;
  const size_t rightBegin = begin > kRightBorder ? begin : kRightBorder;
  for (size_t x = rightBegin; x < end; ++x) {
    pixels[x] = colour;
  }
}

void __not_in_flash_func(renderBorderLine)(uint32_t *pixels, size_t y,
                                            uint16_t fallbackColour,
                                            bool ulaPlusEnabled,
                                            bool highResolution,
                                            size_t field) {
  const bool displayLine = y >= kBorderTop &&
                           y < kBorderTop + kSpectrumHeight;
  const RasterBorderLine *line = rasterBorderLine(y, field);
  if (highResolution || !line || line->count == 0) {
    fillBorderSpan(pixels, 0, kVideoWidth, duplicatePixel(fallbackColour),
                   displayLine);
    return;
  }

  // Phase zero is the visible left edge. The remaining pixel times after
  // the 360-pixel viewport are horizontal blanking, not a centred crop.
  size_t begin = 0;
  uint8_t colour = line->initialColour;
  for (size_t change = 0; change < line->count; ++change) {
    const RasterBorderChange &event = line->changes[change];
    const int position = static_cast<int>(
        (event.phase * line->linePixels + kRasterPhaseMask) /
        kRasterPhaseCount);
    const size_t end = position < 0 ? 0 :
        (position > static_cast<int>(kVideoWidth) ? kVideoWidth : position);
    const uint16_t rgb = ulaPlusEnabled
        ? machineState.ulaPlus.paletteRgb565[8 + (colour & 0x07)]
        : kNormalColours[colour & 0x07];
    fillBorderSpan(pixels, begin, end, duplicatePixel(rgb), displayLine);
    begin = end;
    colour = event.colour;
  }
  const uint16_t rgb = ulaPlusEnabled
      ? machineState.ulaPlus.paletteRgb565[8 + (colour & 0x07)]
      : kNormalColours[colour & 0x07];
  fillBorderSpan(pixels, begin, kVideoWidth, duplicatePixel(rgb), displayLine);
}

}  // namespace

void __not_in_flash_func(renderUlaScanline)(uint32_t *pixels, size_t y,
                                            uint32_t frameNumber,
                                            size_t field) {
  const bool ulaPlusEnabled = (machineState.ulaPlus.mode & 0x01) != 0;
  const uint8_t timexMode = machineState.timex.active
                                ? machineState.timex.mode
                                : 0;
  uint16_t highResolutionInk = 0;
  uint16_t highResolutionPaper = 0;
  uint16_t borderRgb;
  if (timexMode == 0x06) {
    highResolutionColours(ulaPlusEnabled, machineState.timex.colour,
                          highResolutionInk, highResolutionPaper);
    borderRgb = highResolutionPaper;
  } else {
    const uint8_t borderColour = machineState.ula.borderColour & 0x07;
    borderRgb = ulaPlusEnabled
                    ? machineState.ulaPlus.paletteRgb565[8 + borderColour]
                    : kNormalColours[borderColour];
  }
  renderBorderLine(pixels, y, borderRgb, ulaPlusEnabled, timexMode == 0x06,
                    field);
  if (y < kBorderTop || y >= kBorderTop + kSpectrumHeight) {
    return;
  }

  const size_t screenY = y - kBorderTop;
  const size_t screenNumber = machineState.timex.active
                                  ? machineState.timex.screen
                                  : ((machineState.memoryControl & 0x08) != 0
                                         ? 1
                                         : 0);
  const uint8_t *display = machineState.displayFile[screenNumber];
  const RasterDisplayLine *line = rasterDisplayLine(screenY, field);
  uint32_t *output = pixels + kBorderLeft;
  const size_t bitmapRow = bitmapOffset(screenY);

  if (timexMode == 0x06) {
    // The SCLD alternates an eight-pixel column from the primary file with
    // one from the second file, producing 512 physical pixels in the same
    // active width used by doubled 256-pixel modes.
    const uint32_t pairs[4] = {
        packPixels(highResolutionPaper, highResolutionPaper),
        packPixels(highResolutionPaper, highResolutionInk),
        packPixels(highResolutionInk, highResolutionPaper),
        packPixels(highResolutionInk, highResolutionInk),
    };
    const uint8_t *primary = line ? line->bitmap[0] : display + bitmapRow;
    const uint8_t *secondary = line ? line->bitmap[1]
                                    : display + kTimexSecondDisplayOffset + bitmapRow;
    // Decode four packed pixel pairs per byte without per-pixel branches.
    // Weaving needs a fresh 512-pixel render on every physical HDMI line.
    for (size_t column = 0; column < 32; ++column) {
      const uint8_t first = primary[column];
      const uint8_t second = secondary[column];
      output[0] = pairs[first >> 6];
      output[1] = pairs[(first >> 4) & 3];
      output[2] = pairs[(first >> 2) & 3];
      output[3] = pairs[first & 3];
      output[4] = pairs[second >> 6];
      output[5] = pairs[(second >> 4) & 3];
      output[6] = pairs[(second >> 2) & 3];
      output[7] = pairs[second & 3];
      output += 8;
    }
    return;
  }

  const size_t displayBase =
      timexMode == 0x01 ? kTimexSecondDisplayOffset : 0;
  const size_t displayFile = timexMode == 0x01 ? 1 : 0;
  const size_t attributeRow =
      displayBase + kBitmapSize + (screenY >> 3) * 32;
  const uint8_t *bitmap = line ? line->bitmap[displayFile]
                               : display + displayBase + bitmapRow;
  const uint8_t *attributes = line ? line->attributes[displayFile]
                                   : display + attributeRow;
  if (timexMode == 0x02) {
    attributes = line ? line->bitmap[1]
                      : display + kTimexSecondDisplayOffset + bitmapRow;
  }

  // Select the rows once and expand eight doubled pixels per attribute.
  for (size_t column = 0; column < 32; ++column) {
    const uint8_t bits = bitmap[column];
    uint16_t ink;
    uint16_t paper;
    attributeColours(attributes[column], ulaPlusEnabled, frameNumber, ink, paper);
    const uint32_t inkPixels = duplicatePixel(ink);
    const uint32_t paperPixels = duplicatePixel(paper);
#pragma GCC unroll 8
    for (int bit = 7; bit >= 0; --bit) {
      *output++ = (bits & (1u << bit)) != 0 ? inkPixels : paperPixels;
    }
  }
}

}  // namespace zx
