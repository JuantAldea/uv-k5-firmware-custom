// The real app/aprs_minimal.c, with a way in for a received packet: as if the modem had
// just taken it and its check had been right. `frame` is without the two check bytes.
#include <stdint.h>

#ifdef ENABLE_APRS
#include "app/aprs_minimal.c"
#endif

void Bench_Heard(const uint8_t *frame, uint16_t size)
{
#ifdef ENABLE_APRS_RX
    static uint8_t received[sizeof(gRxFrame)];
    if (size + 2u > sizeof(received))
        return;                          // the radio doesn't take these either
    memset(received, 0, sizeof(received));
    memcpy(received, frame, size);
#ifdef ENABLE_APRS_RX_PC
    gRxCaptures++;
#endif
    APRS_ShowFrame(received, size + 2);
#endif
}
