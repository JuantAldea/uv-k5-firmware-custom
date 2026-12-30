/* Serial log of what the RS41 screens receive (ENABLE_RS41_LOG).
 *
 * Text lines on the programming cable, 38400 8N1, transmit only:
 *     RS41 <ms since power-on> <EVENT> key=value ...
 * utils/rs41_log.py reads and saves them. Sending blocks (about 0.26 ms a
 * character), so log between frames, never while one is coming in.
 */
#ifndef APP_RS41_LOG_H
#define APP_RS41_LOG_H

#include "rs41.h"

#ifdef ENABLE_RS41_LOG
extern volatile uint32_t gGlobalSysTickCounter;  // scheduler.c, 10 ms

void RS41_Log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void RS41_LogHex(const char *event, const uint8_t *data, uint16_t len);
void RS41_LogFrame(const RS41_Data_t *d);
#endif

#endif
