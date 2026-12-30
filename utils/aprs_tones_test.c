// Host-side test of the real app/aprs_tones.c, which switches the BK4819's tone
// generator between 1200 and 2200 Hz: against a pretended chip and clock, are
// the right tones on the air at the right times? The clock starts again every
// 10 ms with an interrupt, as the radio's does.
//
// Build/run:
//   cc -Wall -DAPRS_TONES_HOST_TEST -o /tmp/aprs_tones_test utils/aprs_tones_test.c app/aprs_tones.c && /tmp/aprs_tones_test
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "aprs_tones_test.h"
#include "../app/aprs_tones.h"

#define TICKS_PER_US 48u
#define PERIOD       480000u                  // SYSTICK_Init(): 10 ms
#define MAX_BITS     1920u                    // HDLC_BUF_SIZE * 8

static uint32_t clock_hz = 48000000u;
#define BIT_TICKS    (clock_hz / 1200u)

static uint64_t now;                          // ticks of 1/48 us
static uint32_t write_us;                     // what a register write takes
static uint32_t irq_us;                       // and an interrupt, at most
static uint16_t regs[128];
static bool     muted, tones;

static struct { uint64_t at; uint16_t word; } change[MAX_BITS + 8];
static unsigned changes;

static void Spend(uint32_t ticks)
{
    const uint64_t before = now / PERIOD;
    now += ticks;
    if (now / PERIOD != before && irq_us)
        now += (uint32_t)rand() % (irq_us * TICKS_PER_US);
}

SysTick_Mock_t *Mock_SysTick(void)
{
    static SysTick_Mock_t t;
    Spend(10);
    t.LOAD = PERIOD - 1u;
    t.VAL  = PERIOD - 1u - (uint32_t)(now % PERIOD);
    return &t;
}

uint16_t BK4819_ReadRegister(BK4819_REGISTER_t reg) { return regs[reg]; }

void BK4819_WriteRegister(BK4819_REGISTER_t reg, uint16_t value)
{
    Spend(write_us * TICKS_PER_US);
    regs[reg] = value;
    if (reg == BK4819_REG_71 && changes < sizeof(change) / sizeof(change[0])) {
        change[changes].at     = now;
        change[changes++].word = value;
    }
}

void BK4819_SetAF(int af)       { (void)af; }
void BK4819_EnterTxMute(void)   { muted = true; }
void BK4819_ExitTxMute(void)    { muted = false; tones = (regs[BK4819_REG_70] >> 15) != 0; }
void BK4819_EnableTXLink(void)  { BK4819_WriteRegister(BK4819_REG_30, 0xC3FA); }
void SYSTEM_DelayMs(uint32_t ms)
{
    // The first bit begins after this one, anywhere in the clock's 10 ms
    now += (uint64_t)ms * 1000u * TICKS_PER_US + (uint32_t)rand() % PERIOD;
}

static int failed;
static void Check(bool ok, const char *what)
{
    if (!ok) {
        failed++;
        printf("FAILED: %s\n", what);
    }
}

// Sends random bits; returns the furthest any tone change was from where it
// belongs, in us, less the time a write takes.
static double Send(uint16_t bits, uint16_t *late_us)
{
    static uint8_t line[MAX_BITS / 8u];
    for (unsigned i = 0; i < sizeof(line); i++)
        line[i] = (uint8_t)(rand() >> 4);

    changes = 0;
    regs[BK4819_REG_30] = 0xC1FE;
    *late_us = APRS_SendTones(line, bits, 66, clock_hz);
    const uint64_t end = now;

    Check(changes > 1 && change[0].word == 12389, "starts on 1200 Hz");
    Check(regs[BK4819_REG_70] == 0 && regs[BK4819_REG_30] == 0xC1FE && !muted && !tones, "leaves the chip as it was");

    // The first change tells where the bits begin
    unsigned first = 0;
    while (first < bits && ((line[first >> 3] >> (7u - (first & 7u))) & 1u))
        first++;
    const double origin = (double)change[1].at - (double)first * BIT_TICKS;

    double   worst = 0;
    uint8_t  last  = 1;
    unsigned n     = 1;
    for (unsigned i = 0; i < bits; i++) {
        const uint8_t bit = (line[i >> 3] >> (7u - (i & 7u))) & 1u;
        if (bit == last)
            continue;
        last = bit;
        if (n >= changes || change[n].word != (bit ? 12389 : 22714)) {
            Check(false, "every change is sent, with the right tone");
            return 0;
        }
        double off = ((double)change[n++].at - origin - (double)i * BIT_TICKS) / TICKS_PER_US;
        if (off < 0)
            off = -off;
        if (off > worst)
            worst = off;
    }
    Check(n == changes, "nothing else is sent");

    const double length = ((double)end - origin) / BIT_TICKS;
    Check(length > bits - 1.0 && length < bits + 1.0, "the last bit has its full length");
    return worst;
}

int main(void)
{
    double   worst = 0;
    uint16_t late, most_late = 0;

    srand(1);
    for (int i = 0; i < 2000; i++) {
        write_us = 60u + (unsigned)i % 200u;
        irq_us   = 40;
        clock_hz = 48000000u + (unsigned)(rand() % 2000001) - 1000000u;   // within 2%
        const double off = Send((uint16_t)(200 + rand() % (MAX_BITS - 200)), &late);
        if (off > worst)
            worst = off;
        if (late > most_late)
            most_late = late;
        Check(late >= write_us && late <= write_us + irq_us + 2u, "reports how late the changes were");
    }
    printf("2000 packets: tone changes at most %.0f us off, reported lateness at most %u us\n", worst, most_late);
    Check(worst < 85, "two interrupts of 40 us are all that moves a change");

    // Too slow to keep up has to show. That packet is ruined, so only this counts.
    static const uint8_t flags[25] = {0x01, 0x01, 0x01, 0x01};
    write_us = 900;
    late     = APRS_SendTones(flags, 200, 66, clock_hz);
    Check(late > APRS_TONES_BIT_US, "says so when it can't keep up");

    printf(failed ? "FAILED\n" : "ALL OK\n");
    return failed != 0;
}
