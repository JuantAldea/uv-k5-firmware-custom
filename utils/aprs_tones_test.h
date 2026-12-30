// The parts of the radio that app/aprs_tones.c uses, pretended by
// aprs_tones_test.c.
#include <stdbool.h>
#include <stdint.h>

#include "../driver/bk4819-regs.h"

typedef struct { uint32_t LOAD, VAL; } SysTick_Mock_t;

SysTick_Mock_t *Mock_SysTick(void);       // every look at it takes a moment
#define SysTick Mock_SysTick()

enum { BK4819_AF_MUTE };

uint16_t BK4819_ReadRegister(BK4819_REGISTER_t reg);
void     BK4819_WriteRegister(BK4819_REGISTER_t reg, uint16_t value);
void     BK4819_SetAF(int af);
void     BK4819_EnterTxMute(void);
void     BK4819_ExitTxMute(void);
void     BK4819_EnableTXLink(void);
void     SYSTEM_DelayMs(uint32_t ms);
