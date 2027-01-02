/* Teensyduino Core Library
 * http://www.pjrc.com/teensy/
 * Copyright (c) 2026 PJRC.COM, LLC.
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

#include "usb_midi2.h"
#include "usb_midi.h"

#if defined(MIDI2_HAS_DESCRIPTORS)

volatile uint8_t usb_midi2_alt_setting = 0;
static uint32_t rx_words[4];
static uint8_t rx_have = 0;
static uint8_t rx_need = 0;
static volatile uint8_t rx_restart = 0;

// called by USB interrupt when the host selects a configuration or interface
void usb_midi2_configure(uint8_t setting)
{
	usb_midi2_alt_setting = setting;
	rx_restart = 1;
}

// message size in 32 bit words, UMP spec, Table 4
static uint8_t ump_words_for_mt(uint8_t mt)
{
	switch (mt) {
	  case 0x3:
	  case 0x4:
	  case 0x8:
	  case 0x9:
	  case 0xA:
		return 2;
	  case 0xB:
	  case 0xC:
		return 3;
	  case 0x5:
	  case 0xD:
	  case 0xE:
	  case 0xF:
		return 4;
	}
	return 1;
}

int usb_midi2_read_message(uint32_t *words, uint8_t *count)
{
	for (;;) {
		if (rx_restart) {
			rx_restart = 0;
			rx_have = 0;
		}
		if (usb_midi2_alt_setting == 0) return 0; // host is using MIDI 1.0
		if (usb_midi_available() == 0) return 0;
		uint32_t w = usb_midi_read_message();
		if (rx_restart) continue; // w can be from before the restart
		if (rx_have == 0) {
			rx_need = ump_words_for_mt((uint8_t)((w >> 28) & 0x0F));
		}
		if (rx_have < 4) rx_words[rx_have++] = w;
		if (rx_have >= rx_need) {
			uint8_t i;
			for (i=0; i < rx_have; i++) words[i] = rx_words[i];
			*count = rx_have;
			rx_have = 0;
			return 1;
		}
	}
}

int usb_midi2_write_message(const uint32_t *words, uint8_t count)
{
	return usb_midi_write_packed_n(words, count, 1); // only while host is using UMP
}

#endif // MIDI2_HAS_DESCRIPTORS
