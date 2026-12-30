// The PC's part in RS41, through commands 0x0720 to 0x0726 in app/uart.c. For both
// sending and receiving it opens and closes the screen and sets the frequency. For
// sending (ENABLE_RS41_TX_PC) it also hands over whole frames and presses PTT:
// utils/rs41_send.py. What is received (ENABLE_RS41_RX_PC) goes out as text, see
// app/rs41_log.h: utils/rs41_log.py.

#ifndef APP_RS41_SERIAL_H
#define APP_RS41_SERIAL_H

#include <stdint.h>
#include <stdbool.h>

#define RS41_SERIAL_HALF    160u    // a frame comes in two: the UART buffer holds 256 bytes

enum {                              // what the PC is told
    RS41_SERIAL_CLOSED  = 0,        // the Sonde screen isn't open
    RS41_SERIAL_OK      = 1,
    RS41_SERIAL_BUSY    = 2,        // the frame before is still waiting, or the radio is not on its main screen: try again
    RS41_SERIAL_STOPPED = 3,        // EXIT on the radio, or it refused to transmit; until PTT is released
    RS41_SERIAL_ORDER   = 4,        // second half without a first
    RS41_SERIAL_RANGE   = 5,        // a frequency the Sonde screen doesn't go to
};

enum {                              // what RS41_SerialScreen() can do
    RS41_SCREEN_ASK     = 0,
    RS41_SCREEN_OPEN    = 1,        // as F + 9 does, from the main screen
    RS41_SCREEN_CLOSE   = 2,
};

#define RS41_SERIAL_SAME_POWER 0xFFu

#ifdef ENABLE_RS41_PC
uint8_t RS41_SerialScreen(uint8_t action);
bool RS41_SerialIsOpen(void);
bool RS41_SerialWantsOpen(void);    // once
bool RS41_SerialWantsClose(void);

// Commands. Any of them keeps the PC's PTT pressed and its data valid for 3 s more.
uint8_t RS41_SerialHalf(uint8_t half, const uint8_t *data);     // as sent on air: scrambled
uint8_t RS41_SerialPtt(uint8_t on, uint8_t power);              // on: 0, 1, or 2 = only set the power
// In 10 Hz; 0 only asks. Afterwards it is what the Sonde screen is on. Busy while sending.
uint8_t RS41_SerialTune(uint32_t *freq);

void RS41_SerialOpen(bool open);
void RS41_SerialSending(bool sending);   // however it was keyed
void RS41_SerialStop(void);
bool RS41_SerialKeyed(void);        // the PC presses PTT
bool RS41_SerialFed(void);          // it sends its own frames: none of the pretended flight's
const uint8_t *RS41_SerialFrame(void);  // the one to send, or NULL
void RS41_SerialSent(void);
uint8_t RS41_SerialTakePower(void);     // the level it asked for since the last call, or RS41_SERIAL_SAME_POWER
#else
static inline void RS41_SerialOpen(bool open) { (void)open; }
static inline bool RS41_SerialWantsClose(void) { return false; }
#endif

#ifndef ENABLE_RS41_TX_PC
// Nobody at the other end
#define RS41_SerialSending(sending) ((void)(sending))
#define RS41_SerialStop()           ((void)0)
#define RS41_SerialKeyed()          false
#define RS41_SerialFed()            false
#define RS41_SerialFrame()          ((const uint8_t *)NULL)
#define RS41_SerialSent()           ((void)0)
#define RS41_SerialTakePower()      RS41_SERIAL_SAME_POWER
#endif

#endif
