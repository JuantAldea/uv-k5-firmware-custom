/* Bell 202 from the BK4819's tone generator: real 1200/2200 Hz.
 *
 * The chip's own modem only has 1200/1800 and 1200/2400 Hz (see
 * APRS_SendModem in aprs_minimal.c), so here the processor switches tone 1
 * between the two at every bit that changes the line. BD1EEA's firmware for the
 * UV-K6 (github.com/LerwinB/uv-k6v3-aprs, Apache-2.0) sends APRS this way.
 */
#ifndef APP_APRS_TONES_H
#define APP_APRS_TONES_H

#include <stdint.h>

#define APRS_TONES_BIT_US 833u
#define APRS_TONES_LEVEL  66u    // the one an RT-950 PRO decoded 10 of 10 packets with

// Sends `bits` line levels (after NRZI), highest bit of each byte first: 1 is
// 1200 Hz, 0 is 2200 Hz. RADIO_PrepareTX() must have keyed the transmitter.
// `level` is the tone's, 0 to 127, and sets the deviation. `clock_hz` is what the
// processor really runs at, SYSTEM_ClockHz(): it times the bits, and receivers
// want them right within about 0.7%. Blocks for 50 ms and the bits. Returns how long after its bit began the latest tone change was
// written, in us: about the same small figure every time is right, and more than
// APRS_TONES_BIT_US means the processor can't keep up.
uint16_t APRS_SendTones(const uint8_t *line, uint16_t bits, uint8_t level, uint32_t clock_hz);

#endif
