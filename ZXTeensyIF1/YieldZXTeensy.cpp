/* Teensyduino Core Library
 * http://www.pjrc.com/teensy/
 * Copyright (c) 2017 PJRC.COM, LLC.
 *
 * Permission is hereby granted, free of charge, to any person obtaining
 * a copy of this software and associated documentation files (the
 * "Software"), to deal in the Software without restriction, including
 * without limitation the rights to use, copy, modify, merge, publish,
 * distribute, sublicense, and/or sell copies of the Software, and to
 * permit persons to whom the Software is furnished to do so, subject to
 * the following conditions:
 *
 * 1. The above copyright notice and this permission notice shall be
 * included in all copies or substantial portions of the Software.
 *
 * 2. If the Software is incorporated into a build system that allows
 * selection among a list of target devices, then similar target
 * devices manufactured by PJRC.COM must be included in the list of
 * target devices and selectable in the same manner.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 * NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS
 * BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN
 * ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#include <Arduino.h>
#include "EventResponder.h"
#include "DefinesZXTeensy.h"

#ifdef HDMI_CDC_OUTPUT
void hdmiOnYield();

static inline uint32_t yieldIpsr()
{
    uint32_t ipsr;
    __asm__ volatile("mrs %0, ipsr" : "=r" (ipsr));
    return ipsr;
}

// Preserve Teensy core 1.62 serial/event dispatch while servicing HDMI in library waits.
__attribute__((noinline)) void yield(void)
{
    if (yieldIpsr() == 0)
    {
        // Nested waits in serial/event callbacks must still be able to drain video.
        hdmiOnYield();

        const uint8_t check_flags = yield_active_check_flags;
        static bool running = false;
        if (check_flags && !running)
        {
            running = true;
            if (check_flags & YIELD_CHECK_USB_SERIAL)
            {
                if (Serial.available()) serialEvent();
            }
#if defined(USB_DUAL_SERIAL) || defined(USB_TRIPLE_SERIAL)
            if (check_flags & YIELD_CHECK_USB_SERIALUSB1)
            {
                if (SerialUSB1.available()) serialEventUSB1();
            }
#endif
#ifdef USB_TRIPLE_SERIAL
            if (check_flags & YIELD_CHECK_USB_SERIALUSB2)
            {
                if (SerialUSB2.available()) serialEventUSB2();
            }
#endif
            if (check_flags & YIELD_CHECK_HARDWARE_SERIAL)
            {
                HardwareSerialIMXRT::processSerialEventsList();
            }
            running = false;
            if (check_flags & YIELD_CHECK_EVENT_RESPONDER)
            {
                EventResponder::runFromYield();
            }
        }
    }
}
#endif
