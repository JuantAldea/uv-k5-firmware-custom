/* Copyright 2024 UV-K5 Firmware Custom
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 *     Unless required by applicable law or agreed to in writing, software
 *     distributed under the License is distributed on an "AS IS" BASIS,
 *     WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *     See the License for the specific language governing permissions and
 *     limitations under the License.
 */

#ifndef APP_APRS_MINIMAL_H
#define APP_APRS_MINIMAL_H

#include <stdbool.h>
#include <stdint.h>

// APRS configuration - simplified to use integer coordinates
// Latitude/Longitude stored as integer degrees * 1000000 (millionths)
// Example: 40.7128° = 40712800

#define APRS_MAX_PACKET_SIZE      256
#define APRS_MAX_CALLSIGN_LEN     9

// Initialize APRS system
void APRS_Init(void);

#ifdef ENABLE_APRS_TX
// Manual transmission trigger. This and the other two: true if it went out.
bool APRS_TransmitNow(void);
#endif

// (Re)start the automatic beacon interval timer (call when APRS/Intv changes)
void APRS_ResetBeaconTimer(void);

#ifdef ENABLE_APRS_TX
// Beacon a specific position in micro-degrees (UART 0x0704 / live GPS)
bool APRS_BeaconAt(int32_t lat_udeg, int32_t lon_udeg);

// True once after a packet went out, or was refused: the chip and the frequency
// are the main screen's again. For a screen that sets them otherwise.
bool APRS_TookRadio(void);
#endif

#ifdef ENABLE_APRS_RX_PC
// Since power-on: times the modem started, on noise too, and packets decoded.
void APRS_RxCounts(uint16_t *captures, uint16_t *decoded);
#endif

#ifdef ENABLE_RS41_RELAY
// Report a third party's position (name, up to 9 chars) as an APRS Item -
// used to relay a decoded radiosonde fix without claiming it as our own.
void APRS_BeaconItem(const char *name, int32_t lat_udeg, int32_t lon_udeg, int32_t alt_cm);
#endif

#ifdef ENABLE_APRS_TX_TEST
#define APRS_TEST_COMMENT_MAX 23u   // " #999 TONES 99 P7 +0.5%"
uint16_t APRS_SendTestPacket(const char *comment, uint8_t level, uint32_t clock_hz);
#endif

// Main APRS task (called from app loop)
void APRS_Task(void);
void APRS_TxCooldown(void);   // runs even while listening is OFF (TX needs no RX)

#ifdef ENABLE_APRS_TX_PC
// Raw AX.25 TX for a host acting as a KISS TNC. Frame excludes the FCS.
#define APRS_RAWTX_MAX 150u   // see the bitstream-budget note in aprs_minimal.c
bool APRS_QueueRawFrame(const uint8_t *frame, uint16_t len);
#endif

#ifdef ENABLE_APRS_ACOUSTIC
// Blocking: listens on the microphone for a Manchester/OOK position frame.
bool APRS_AcousticReceive(int32_t *lat_out, int32_t *lon_out);
#endif
#ifdef ENABLE_APRS_DIGI
extern bool gAPRS_DIGI;       // fill-in digipeater on/off (EEPROM State[14])
#endif

// Check if APRS is currently transmitting
bool APRS_IsTransmitting(void);

// True once the operator has set a real callsign (not empty / not N0CALL);
// transmit paths refuse to key up until this is true.
bool APRS_Configured(void);

// RX listen mode (active while the APRS menu item is ON)
void APRS_HandleRxInterrupts(uint16_t interrupt_bits);
void APRS_StopListening(void);

// Messaging
#ifdef ENABLE_APRS_MSG
bool APRS_SendMessage(void);
// Re-show the last message addressed to us (menu "RdMsg"). RAM only, so it is
// lost on a power cycle; "NO MESSAGE" if nothing has arrived this session.
void APRS_RecallMessage(void);
extern char gAPRS_MsgText[31];
#endif
bool APRS_DismissMessage(void);

// "41.15N 27.84E" for the Loc menu display
void APRS_FormatLatLon(char *out);
#if defined(ENABLE_APRS_MSG) || defined(ENABLE_APRS_RX)
// The reply target (set by an incoming numbered message under RX, read by
// Send under MSG) and its dirty flag exist whenever either side needs them.
extern char gAPRS_MsgTo[10];
extern bool gAPRS_MsgDirty;
#endif

// Last decoded packet, shown on the main screen while non-empty
extern char    gAPRS_RxDisplay[44];
extern uint8_t gAPRS_RxDisplayTimer;
extern bool    gAPRS_RxSticky;

#endif // APP_APRS_MINIMAL_H
