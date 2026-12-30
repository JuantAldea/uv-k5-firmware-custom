// Runs recorded captures through the real app/rs41.c. Reads a log with "RS41 <ms> HEX
// <bytes>" lines on standard input (utils/rs41_log.py, record.py) and prints a line for
// each: the good blocks (RS41_CRC_... bits), the repairs tried, ID, frame number,
// latitude, longitude (degrees * 1e6) and altitude (cm). Every capture is decoded by
// itself, without what the ones before it told.
//
//   cc -I. -o /tmp/replay utils/bench/replay.c app/rs41.c -lm && /tmp/replay < LOG
//
// -DENABLE_RS41_REPAIR adds the Reed-Solomon repair. compare.py does all of this.
#include <stdio.h>
#include <string.h>

#include "app/rs41.h"

#define CAPTURE_BYTES 360

int main(void)
{
    static char line[6000];
    static RS41_Decoder_t dec;

    while (fgets(line, sizeof(line), stdin)) {
        const char *hex = strstr(line, " HEX ");
        if (hex == NULL)
            continue;
        hex += 5;

        uint8_t  capture[CAPTURE_BYTES];
        unsigned byte, n = 0;
        while (n < CAPTURE_BYTES && sscanf(hex + 2 * n, "%2x", &byte) == 1)
            capture[n++] = (uint8_t)byte;

        RS41_Init(&dec);
        RS41_Decode(&dec, capture, (uint16_t)(n * 8));
        const RS41_Data_t *d = &dec.data;
#ifdef ENABLE_RS41_REPAIR
        const unsigned tries = dec.repair_tries;
#else
        const unsigned tries = 0;
#endif
        printf("%u %u %.8s %u %ld %ld %ld\n", d->crc_ok, tries, d->valid ? d->sonde_id : "-", d->frame_nr,
               (long)d->lat_1e6, (long)d->lon_1e6, (long)d->alt_cm);
    }
    return 0;
}
