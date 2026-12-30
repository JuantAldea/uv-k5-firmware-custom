#include "rs41_log.h"

#include <stdarg.h>
#include <string.h>

#include "../driver/uart.h"
#include "../external/printf/printf.h"

static void Log_Start(void)
{
    char s[24];
    sprintf(s, "RS41 %lu ", (unsigned long)gGlobalSysTickCounter * 10u);
    UART_Send(s, strlen(s));
}

void RS41_Log(const char *fmt, ...)
{
    char s[160];
    va_list va;
    va_start(va, fmt);
    vsnprintf(s, sizeof(s), fmt, va);
    va_end(va);

    Log_Start();
    UART_Send(s, strlen(s));
    UART_Send("\r\n", 2);
}

void RS41_LogHex(const char *event, const uint8_t *data, uint16_t len)
{
    Log_Start();
    UART_Send(event, strlen(event));
    UART_Send(" ", 1);
    while (len--) {
        char s[3];
        sprintf(s, "%02X", *data++);
        UART_Send(s, 2);
    }
    UART_Send("\r\n", 2);
}

// The units are the decoder's own: degrees * 1e6, cm, cm/s, degrees * 10.
void RS41_LogFrame(const RS41_Data_t *d)
{
    RS41_Log("FRAME id=%.8s nr=%u crc=%02X batt_mv=%u week=%u tow_ms=%lu",
             d->sonde_id, d->frame_nr, d->crc_ok, d->batt_mv, d->gps_week, (unsigned long)d->gps_tow_ms);
    RS41_Log("POS lat_1e6=%ld lon_1e6=%ld alt_cm=%ld vh_cm=%d vv_cm=%d hdg_10=%u sats=%u",
             (long)d->lat_1e6, (long)d->lon_1e6, (long)d->alt_cm, d->vH_cm, d->vV_cm, d->heading, d->numSV);
}
