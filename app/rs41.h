/* RS41 Radiosonde Decoder for Quansheng UV-K5
 * Ported from rs1729/RS (rs41mod.c) - GPL License
 * Adapted for ARM Cortex-M0 (DP32G030) with limited RAM/Flash
 *
 * RS41 Protocol:
 *   - 4800 baud GFSK on 400-406 MHz
 *   - 320 byte frames, XOR scrambled
 *   - CRC-16 per block, Reed-Solomon ECC (48 bytes)
 *   - Blocks: STATUS(0x79), GPS_TIME(0x7C), GPS_POS(0x7B), PTU(0x7A)
 */

#ifndef APP_RS41_H
#define APP_RS41_H

#include <stdint.h>
#include <stdbool.h>

// RS41 frame constants
#define RS41_FRAME_LEN       320   // standard frame length
#define RS41_HEADER_LEN      8     // sync header bytes (after XOR descramble)
#define RS41_ECC_LEN         48    // Reed-Solomon ECC bytes (for ENABLE_RS41_REPAIR)
#define RS41_XOR_MASK_LEN    64    // LFSR XOR mask length
#define RS41_PREAMBLE_BITS   320   // preamble 0101... bits
#define RS41_SYNC_BITS       64    // header sync = 8 bytes

// Block IDs
#define RS41_BLK_STATUS      0x79
#define RS41_BLK_MEAS        0x7A  // PTU measurements
#define RS41_BLK_GPS_INFO    0x7C  // GPS week + TOW
#define RS41_BLK_GPS_POS     0x7B  // ECEF position + velocity
#define RS41_BLK_GPS_RAW     0x7D  // raw satellite data, not read
#define RS41_BLK_EMPTY       0x76  // zeros

// CRC bitmask for validation
#define RS41_CRC_STATUS      (1 << 0)
#define RS41_CRC_PTU         (1 << 1)
#define RS41_CRC_GPS1        (1 << 2)
#define RS41_CRC_GPS3        (1 << 3)
#define RS41_CRC_GPS2        (1 << 4)
#define RS41_CRC_EMPTY       (1 << 5)

// Decoded telemetry data — minimal struct (~60 bytes without frame buffer)
typedef struct {
    // STATUS block
    uint16_t frame_nr;
    char     sonde_id[10];    // 8 chars + NUL + pad
    uint16_t batt_mv;         // battery millivolts

    // GPS TIME block (GPS1 / 0x7C)
    uint16_t gps_week;
    uint32_t gps_tow_ms;      // GPS time of week in ms
    uint8_t  gps_hour;
    uint8_t  gps_min;
    uint8_t  gps_sec;

    // GPS POSITION block (GPS3 / 0x7B)
    // Stored as fixed-point to avoid float: value * 1e6
    int32_t  lat_1e6;         // latitude  * 1e6 (degrees)
    int32_t  lon_1e6;         // longitude * 1e6 (degrees)
    int32_t  alt_cm;          // altitude in centimeters
    int16_t  vH_cm;           // horizontal speed cm/s
    int16_t  vV_cm;           // vertical speed cm/s
    uint16_t heading;         // degrees * 10
    uint8_t  numSV;           // number of satellites

    // CRC validation
    uint8_t  crc_ok;          // the blocks the last frame had: RS41_CRC_...

    // Decode status
    bool     valid;           // the ID is known
    bool     has_pos;         // and the position is that sonde's
} RS41_Data_t;

typedef struct {
    uint8_t     frame[RS41_FRAME_LEN];   // descrambled; only the blocks just read
    RS41_Data_t data;
    uint32_t    frames_received;         // with any good block
    uint32_t    frames_crc_ok;           // with a good STATUS block: the ID
#ifdef ENABLE_RS41_REPAIR
    uint16_t    frames_repaired;         // made whole with the check bytes
    uint8_t     repair_tries;            // what that took for the last frame; 0 if it wasn't
#endif
} RS41_Decoder_t;

void RS41_Init(RS41_Decoder_t *dec);

// Decodes what there is in `count` received bits (first one highest in its
// byte), in either polarity: a frame, whole or not. True if dec->data has
// something new; its crc_ok says what. A position whose ID was lost is only
// taken when it is close to the last one of the sonde already known.
// With ENABLE_RS41_REPAIR, if a block is damaged but another or the header isn't,
// it tries to get the whole frame with the check bytes.
bool RS41_Decode(RS41_Decoder_t *dec, const uint8_t *bits, uint16_t count);

#ifdef ENABLE_RS41_MODEM_TEST
typedef struct {
    uint8_t header_errors;       // in the first 32 bits
    uint16_t start;              // where the header begins, in bits
    int16_t status, position;    // where these blocks were found: bits lost before them, negative
} RS41_Slip_t;

// Decodes what it can of a frame with some bits missing. True if any block's CRC passed.
bool RS41_DecodeSlipped(RS41_Decoder_t *dec, const uint8_t *bits, uint16_t count, RS41_Slip_t *slip);
#endif

#ifdef ENABLE_RS41_TX
typedef struct {
    char     id[8];              // not a real sonde's: a letter and seven digits
    uint16_t frame_nr;
    uint16_t gps_week;
    uint32_t gps_tow_ms;
    int32_t  ecef_cm[3];         // position and speed, earth-fixed (WGS84)
    int16_t  ecef_cm_s[3];
} RS41_TxData_t;

// The pretended flight's start, and how it moves: a straight line. Degrees, m, m/s.
#ifndef RS41_TX_LAT
#define RS41_TX_LAT     45.0
#define RS41_TX_LON     -93.0
#define RS41_TX_ALT     1000.0
#endif
#define RS41_TX_SPEED   12.0
#define RS41_TX_COURSE  60.0
#define RS41_TX_CLIMB   5.0

// Everything but the ID, `second` seconds into it. That is the frame number, too:
// a sonde sends one a second.
void RS41_TxFlight(RS41_TxData_t *d, uint16_t second);

// A whole frame as a real sonde sends it, scrambled and with its check bytes, but
// without sensors. Bytes are in frame order; each goes out lowest bit first.
void RS41_BuildFrame(uint8_t onair[RS41_FRAME_LEN], const RS41_TxData_t *d);
#endif

#endif // APP_RS41_H
