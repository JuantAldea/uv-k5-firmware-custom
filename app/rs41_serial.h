// The PC's part in sending RS41 (ENABLE_RS41_TX): it hands over whole frames and
// presses PTT, through commands 0x0720, 0x0722 and 0x0724 (the frequency) in
// app/uart.c.
// utils/rs41_send.py is the other end.

#ifndef APP_RS41_SERIAL_H
#define APP_RS41_SERIAL_H

#include <stdint.h>
#include <stdbool.h>

#define RS41_SERIAL_HALF    160u    // a frame comes in two: the UART buffer holds 256 bytes

enum {                              // what the PC is told
    RS41_SERIAL_CLOSED  = 0,        // the Sonde screen isn't open
    RS41_SERIAL_OK      = 1,
    RS41_SERIAL_BUSY    = 2,        // the frame before is still waiting: try again
    RS41_SERIAL_STOPPED = 3,        // EXIT on the radio, or it refused to transmit; until PTT is released
    RS41_SERIAL_ORDER   = 4,        // second half without a first
    RS41_SERIAL_RANGE   = 5,        // a frequency the Sonde screen doesn't go to
};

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
#define RS41_SERIAL_SAME_POWER 0xFFu
uint8_t RS41_SerialTakePower(void);     // the level it asked for since the last call, or that

#endif
