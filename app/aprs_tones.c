#include "aprs_tones.h"

#ifdef APRS_TONES_HOST_TEST
#include "../utils/aprs_tones_test.h"   // a pretended chip and clock
#else
#include "ARMCM0.h"
#include "../driver/bk4819.h"
#include "../driver/system.h"
#endif

#define TICKS_PER_US 48u

// How long since SysTick read `since`. It counts down and starts again every
// 10 ms, so for less than that.
static uint32_t Tones_Elapsed(uint32_t since)
{
    const uint32_t now = SysTick->VAL;
    return (since >= now) ? since - now : since + SysTick->LOAD + 1u - now;
}

uint16_t APRS_SendTones(const uint8_t *line, uint16_t bits, uint8_t level, uint32_t clock_hz)
{
    static const uint16_t tone[2] = {22714, 12389};   // 2200 and 1200 Hz, * 10.32444

    const uint32_t bit_ticks = clock_hz / 1200u;
    const uint16_t power     = BK4819_ReadRegister(BK4819_REG_30);

    // As the roger beep does it: tones in place of the microphone, muted until
    // they have settled.
    BK4819_EnterTxMute();
    BK4819_SetAF(BK4819_AF_MUTE);
    BK4819_WriteRegister(BK4819_REG_71, tone[1]);
    BK4819_WriteRegister(BK4819_REG_70,
        BK4819_REG_70_ENABLE_TONE1 | ((level & 0x7Fu) << BK4819_REG_70_SHIFT_TONE1_TUNING_GAIN));
    BK4819_EnableTXLink();
    BK4819_ExitTxMute();
    SYSTEM_DelayMs(50);

    uint32_t start  = SysTick->VAL;   // of this bit
    uint32_t latest = 0;
    uint8_t  last   = 1;

    for (uint16_t i = 0; i < bits; i++) {
        const uint8_t bit = (line[i >> 3] >> (7u - (i & 7u))) & 1u;

        // Only a change is written, always first thing in the bit, so that each
        // comes equally late.
        if (bit != last) {
            BK4819_WriteRegister(BK4819_REG_71, tone[bit]);
            last = bit;
            const uint32_t late = Tones_Elapsed(start);
            if (late > latest)
                latest = late;
        }

        while (Tones_Elapsed(start) < bit_ticks) {}
        // From the bit's own start, not from now: errors must not add up.
        start = (start >= bit_ticks) ? start - bit_ticks : start + SysTick->LOAD + 1u - bit_ticks;
    }

    BK4819_EnterTxMute();
    BK4819_WriteRegister(BK4819_REG_70, 0);
    BK4819_WriteRegister(BK4819_REG_30, power);
    BK4819_ExitTxMute();

    return (uint16_t)(latest / TICKS_PER_US);
}
