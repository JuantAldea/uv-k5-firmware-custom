#include <stddef.h>
#include <string.h>

#include "rs41_serial.h"
#include "chFrScanner.h"
#include "radiosonde.h"
#include "../functions.h"
#include "../misc.h"
#include "../ui/ui.h"

extern volatile uint32_t gGlobalSysTickCounter;  // scheduler.c, 10 ms

#define ALIVE_10MS  300u

static bool want_open;

static struct {
    bool     open, want_close;
#ifdef ENABLE_RS41_TX_PC
    bool     stopped, sending;
    bool     ptt, fed, first, waiting;
    uint8_t  power;
    uint32_t last;
    uint8_t  frame[RS41_SERIAL_HALF * 2u];
#endif
} pc;

uint8_t RS41_SerialScreen(uint8_t action)
{
    if (action == RS41_SCREEN_CLOSE && pc.open)
        pc.want_close = true;
    if (action == RS41_SCREEN_OPEN && !pc.open) {
        want_open = gScreenToDisplay == DISPLAY_MAIN && gScanStateDir == SCAN_OFF && gCurrentFunction != FUNCTION_TRANSMIT;
        return want_open ? RS41_SERIAL_OK : RS41_SERIAL_BUSY;
    }
    return RS41_SERIAL_OK;
}

bool RS41_SerialIsOpen(void)     { return pc.open; }
bool RS41_SerialWantsClose(void) { return pc.want_close; }

bool RS41_SerialWantsOpen(void)
{
    const bool wanted = want_open;
    want_open = false;
    return wanted;
}

#ifdef ENABLE_RS41_TX_PC

static bool Alive(void) { return gGlobalSysTickCounter - pc.last < ALIVE_10MS; }

static void Command(void)
{
    // After a silence nothing from before counts, or a new command would press an
    // old PTT again.
    if (!Alive())
        pc.ptt = pc.fed = pc.first = pc.waiting = false;
    pc.last = gGlobalSysTickCounter;
}

uint8_t RS41_SerialHalf(uint8_t half, const uint8_t *data)
{
    if (!pc.open)
        return RS41_SERIAL_CLOSED;
    Command();
    if (pc.stopped)
        return RS41_SERIAL_STOPPED;
    if (pc.waiting)
        return RS41_SERIAL_BUSY;
    if (half > 1u || (half == 1u && !pc.first))
        return RS41_SERIAL_ORDER;

    memcpy(&pc.frame[half * RS41_SERIAL_HALF], data, RS41_SERIAL_HALF);
    pc.first = half == 0;
    if (half == 1u)
        pc.waiting = pc.fed = true;
    return RS41_SERIAL_OK;
}

uint8_t RS41_SerialPtt(uint8_t on, uint8_t power)
{
    if (!pc.open)
        return RS41_SERIAL_CLOSED;
    Command();
    if (power != RS41_SERIAL_SAME_POWER)
        pc.power = power;
    if (on == 2u)
        return pc.stopped ? RS41_SERIAL_STOPPED : RS41_SERIAL_OK;
    if (!on)
        pc.ptt = pc.fed = pc.first = pc.waiting = pc.stopped = false;
    else if (pc.stopped)
        return RS41_SERIAL_STOPPED;
    else
        pc.ptt = true;
    return RS41_SERIAL_OK;
}

#endif // ENABLE_RS41_TX_PC

uint8_t RS41_SerialTune(uint32_t *freq)
{
    const uint32_t wanted = *freq;
    uint8_t result = RS41_SERIAL_OK;

    *freq = 0;
    if (!pc.open)
        return RS41_SERIAL_CLOSED;
#ifdef ENABLE_RS41_TX_PC
    Command();
#endif
    if (wanted != 0) {
#ifdef ENABLE_RS41_TX_PC
        if (pc.sending)
            result = RS41_SERIAL_BUSY;
        else
#endif
        if (!APP_RadiosondeTune(wanted))
            result = RS41_SERIAL_RANGE;
    }
    *freq = APP_RadiosondeFrequency();
    return result;
}

void RS41_SerialOpen(bool open)
{
    memset(&pc, 0, sizeof(pc));
    pc.open  = open;
#ifdef ENABLE_RS41_TX_PC
    pc.power = RS41_SERIAL_SAME_POWER;
#endif
}

#ifdef ENABLE_RS41_TX_PC
void RS41_SerialSending(bool sending) { pc.sending = sending; }

uint8_t RS41_SerialTakePower(void)
{
    const uint8_t power = pc.power;
    pc.power = RS41_SERIAL_SAME_POWER;
    return power;
}

void RS41_SerialStop(void)
{
    pc.ptt = pc.fed = pc.first = pc.waiting = false;
    pc.stopped = true;
}

bool RS41_SerialKeyed(void) { return pc.ptt && Alive(); }
bool RS41_SerialFed(void)   { return pc.fed && Alive(); }
const uint8_t *RS41_SerialFrame(void) { return (pc.waiting && Alive()) ? pc.frame : NULL; }
void RS41_SerialSent(void)  { pc.waiting = false; }
#endif // ENABLE_RS41_TX_PC
