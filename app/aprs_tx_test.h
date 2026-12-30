#ifndef APP_APRS_TX_TEST_H
#define APP_APRS_TX_TEST_H

#include <stdint.h>
#include <stdbool.h>

void APP_RunAprsTxTest(void);

// The PC's part (utils/aprs_test.py): command 0x0740 in app/uart.c, answered with
// 0x0741. It can open the screen and have one packet sent at a time.

enum {                          // Action
    APRS_TEST_STATUS = 0,
    APRS_TEST_OPEN   = 1,       // the screen, from the main one
    APRS_TEST_SEND   = 2,
};

enum {                          // Result
    APRS_TEST_OK     = 0,
    APRS_TEST_CLOSED = 1,       // to send, open the screen first
    APRS_TEST_BUSY   = 2,       // to open: not on the main screen, scanning, or transmitting
    APRS_TEST_RANGE  = 3,       // to send: one of the settings
};

enum {                          // State, of the last packet
    APRS_TEST_NONE    = 0,      // none since the screen was opened
    APRS_TEST_WAITING = 1,
    APRS_TEST_SENT    = 2,
    APRS_TEST_REFUSED = 3,
};

typedef struct {
    uint8_t  Action;
    uint8_t  Token;             // comes back with the reply
    uint16_t Number;            // of the packet, 1 to 999. The last one's again: it isn't sent twice
    uint8_t  Level;             // of the tones, 1 to 99, or 0 for the modem
    int8_t   Trim;              // of the clock, in 0.5%, -4 to 4
    uint8_t  Power;             // 1 to 7
    uint8_t  Pad;
    uint32_t Frequency;         // 10 Hz
} APRS_TestCommand_t;

typedef struct {
    uint8_t  Token, Result, Open, State;
    uint16_t Number;            // of the last packet, whoever had it sent
    uint16_t LateUs;            // the most a tone change of it was late
    uint32_t Frequency;         // 10 Hz
    uint32_t ClockHz;
    uint8_t  Power, FLock;      // gSetting_F_LOCK
    uint8_t  Level;             // as in the command
    int8_t   Trim;
    char     Callsign[10];
    uint8_t  Ssid, Pad;
    char     Text[2][20];       // what the screen says of the last packet
} APRS_TestReply_t;

void APRS_TestCommand(const APRS_TestCommand_t *cmd, APRS_TestReply_t *reply);
bool APRS_TestWantsOpen(void);  // once for each time the PC asked

#endif
