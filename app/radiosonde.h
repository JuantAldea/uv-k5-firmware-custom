/* Radiosonde Application Module for UV-K5
 * Provides the main application loop for RS41 decoding mode
 */

#ifndef APP_RADIOSONDE_H
#define APP_RADIOSONDE_H

#include <stdint.h>
#include <stdbool.h>
#include "rs41.h"

// Radiosonde app states
typedef enum {
    SONDE_MODE_DIAGNOSTIC,
    SONDE_MODE_MONITOR,
    SONDE_MODE_QR,
} SondeMode_t;


// Application context
typedef struct {
    SondeMode_t mode;
    RS41_Decoder_t decoder;
    uint32_t frequency;        // in 10 Hz
    uint32_t last_frame_s;     // when the last one was decoded, seconds since power-on
    uint16_t syncs;            // times the modem started: frames, and noise
    uint16_t positions;        // frames with a position
    int16_t  last_rssi;        // dBm
    uint8_t  step_idx;         // index into SONDE_STEPS
    bool     audio_enabled;
    char     history[8];       // what the last seconds brought
    uint8_t  history_ptr;
    char     pending_history;  // this second's

#if defined(ENABLE_APRS) && defined(ENABLE_RS41_RELAY)
    bool     relay_armed;      // PTT toggles this: auto-relay fixes over APRS
    uint16_t relay_cooldown;   // seconds until the next relay is allowed
#ifdef ENABLE_RS41_RELAY_TEST
    uint8_t     relay_wait;    // seconds until relay_fix is sent, 0: none waiting
    RS41_Data_t relay_fix;
#endif
#endif
} SondeApp_t;

extern SondeApp_t gSondeApp;

// Main entry point — takes over the main loop (similar to APP_RunSpectrum)
void APP_RunRadiosonde(void);

// For the PC's commands (app/rs41_serial.c), while the screen is open; in 10 Hz.
bool     APP_RadiosondeTune(uint32_t freq);      // false: not 400 to 406 MHz
uint32_t APP_RadiosondeFrequency(void);

#endif // APP_RADIOSONDE_H
