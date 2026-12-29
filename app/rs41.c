/* RS41 Radiosonde Decoder - Core Implementation
 * Ported from rs1729/RS (rs41mod.c) - GPL License
 * Stripped down for ARM Cortex-M0 (DP32G030)
 *
 * Changes from original:
 *   - No Reed-Solomon ECC (saves ~3KB flash)
 *   - Integer math for ECEF->LLA conversion (no double/float)
 *   - No stdio/printf/file I/O
 *   - Minimal RAM footprint
 *   - Works on a stretch of received bits, block by block, not on a frame
 *     found by its header: see RS41_Decode()
 */

#include "rs41.h"
#include <string.h>

// ============================================================
// RS41 XOR Mask (64 bytes) — LFSR-generated pseudorandom sequence
// Used for data whitening/descrambling
// ============================================================
static const uint8_t rs41_xor_mask[RS41_XOR_MASK_LEN] = {
    0x96, 0x83, 0x3E, 0x51, 0xB1, 0x49, 0x08, 0x98,
    0x32, 0x05, 0x59, 0x0E, 0xF9, 0x44, 0xC6, 0x26,
    0x21, 0x60, 0xC2, 0xEA, 0x79, 0x5D, 0x6D, 0xA1,
    0x54, 0x69, 0x47, 0x0C, 0xDC, 0xE8, 0x5C, 0xF1,
    0xF7, 0x76, 0x82, 0x7F, 0x07, 0x99, 0xA2, 0x2C,
    0x93, 0x7C, 0x30, 0x63, 0xF5, 0x10, 0x2E, 0x61,
    0xD0, 0xBC, 0xB4, 0xB6, 0x06, 0xAA, 0xF4, 0x23,
    0x78, 0x6E, 0x3B, 0xAE, 0xBF, 0x7B, 0x4C, 0xC1
};

#ifdef ENABLE_RS41_TX
// The header, which isn't whitened, lowest bit first.
static const uint8_t rs41_header[RS41_HEADER_LEN] = {
    0x10, 0xB6, 0xCA, 0x11, 0x22, 0x96, 0x12, 0xF8
};
#endif

#ifdef ENABLE_RS41_MODEM_TEST
// As sent, first bit highest.
static const uint64_t rs41_header_64 = 0x086D53884469481FULL;
#endif

// The blocks looked for, and where they are in a frame. The position matters for
// the whitening. (Header 0x00, check bytes 0x08, frame type 0x38, blocks from
// 0x39.) The repair also uses those that aren't read, to tell where bits were lost.
enum {
    B_STATUS,
#ifdef ENABLE_RS41_REPAIR
    B_MEAS,
#endif
    B_GPS_INFO,
#ifdef ENABLE_RS41_REPAIR
    B_GPS_RAW,
#endif
    B_GPS_POS,
#ifdef ENABLE_RS41_REPAIR
    B_EMPTY,
#endif
    RS41_BLOCKS
};

static const struct {
    uint16_t pos;
    uint8_t  id, len, crc_bit;
} rs41_blocks[RS41_BLOCKS] = {
    [B_STATUS]   = {0x039, RS41_BLK_STATUS,   0x28, RS41_CRC_STATUS},
    [B_GPS_INFO] = {0x093, RS41_BLK_GPS_INFO, 0x1E, RS41_CRC_GPS1},
    [B_GPS_POS]  = {0x112, RS41_BLK_GPS_POS,  0x15, RS41_CRC_GPS3},
#ifdef ENABLE_RS41_REPAIR
    [B_MEAS]     = {0x065, RS41_BLK_MEAS,     0x2A, RS41_CRC_PTU},
    [B_GPS_RAW]  = {0x0B5, RS41_BLK_GPS_RAW,  0x59, RS41_CRC_GPS2},
    [B_EMPTY]    = {0x12B, RS41_BLK_EMPTY,    0x11, RS41_CRC_EMPTY},
#endif
};

// What the decoder reads
#define RS41_CRC_WANTED (RS41_CRC_STATUS | RS41_CRC_GPS1 | RS41_CRC_GPS3)

// First received bit highest.
#define RS41_BIT(bits, n) (((bits)[(n) >> 3] >> (7u - ((n) & 7u))) & 1u)

// ============================================================
// CRC-16 CCITT (polynomial 0x1021)
// Used per-block in RS41 frames
// ============================================================
static uint16_t rs41_crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= ((uint16_t)data[i] << 8);
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x1021;
            else
                crc <<= 1;
        }
    }
    return crc;
}

// ============================================================
// Check CRC for a block at given position
// Block structure: [ID][LEN][DATA...][CRC_LO][CRC_HI]
// Returns true if CRC matches
// ============================================================
static bool rs41_check_block_crc(const uint8_t *frame, uint16_t pos)
{
    if (pos + 2 >= RS41_FRAME_LEN)
        return false;

    uint8_t blk_id  = frame[pos];
    uint8_t blk_len = frame[pos + 1];

    (void)blk_id;

    // Bounds check
    if (pos + 2 + blk_len + 2 > RS41_FRAME_LEN)
        return false;

    // CRC is computed over block data (not including ID and LEN bytes)
    uint16_t crc_calc = rs41_crc16(&frame[pos + 2], blk_len);

    // CRC stored little-endian after data
    uint16_t crc_frame = (uint16_t)frame[pos + 2 + blk_len]
                       | ((uint16_t)frame[pos + 2 + blk_len + 1] << 8);

    return (crc_calc == crc_frame);
}

// ============================================================
// Read 16-bit little-endian value from frame
// ============================================================
static inline uint16_t read_u16_le(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

// ============================================================
// Read 32-bit little-endian value from frame
// ============================================================
static inline uint32_t read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

// ============================================================
// Read signed 16-bit little-endian value from frame
// ============================================================
static inline int16_t read_i16_le(const uint8_t *p)
{
    return (int16_t)read_u16_le(p);
}

// ============================================================
// Read signed 32-bit little-endian value from frame
// ============================================================
static inline int32_t read_i32_le(const uint8_t *p)
{
    return (int32_t)read_u32_le(p);
}

// ECEF->LLA (Bowring's method) in pure integer/fixed-point math - no libm.
// This firmware links no floating point anywhere else, so pulling in sqrtf/
// atan2f here alone drags in the whole Cortex-M0 soft-float runtime for one
// function; isqrt64 + a CORDIC atan2 avoid that entirely. Verified on the
// host against the float version this replaced, across equator/mid/high
// latitude, both hemispheres and 0-50km altitude: sub-meter lat/lon error,
// sub-10cm altitude error - comfortably inside APRS's own ~18m wire-format
// resolution. (Degrades to ~1-2m / ~200m alt within 0.001 degree of a pole,
// a case radiosondes don't fly.)

// Exact integer square root (digit-by-digit), any 64-bit input.
static uint32_t isqrt64(uint64_t v)
{
    uint64_t res = 0;
    uint64_t bit = 1ULL << 62;
    while (bit > v) bit >>= 2;
    while (bit != 0) {
        if (v >= res + bit) {
            v -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return (uint32_t)res;
}

#define FXQ          30 // Q-format bits for sin/cos ratios (|value| <= 1)
#define ANGLE_Q      28 // Q-format bits for CORDIC angles (radians)
// 20 iterations (not the textbook 28): verified on the host against the
// float version this replaced, worst case ~11.6m of lat/lon error across the
// same latitude/altitude sweep used to validate the full table - still under
// APRS's own ~18m wire-format resolution, though with less margin than 22+
// iterations gave (~3.3m there). Traded down from 22 for the flash this
// build's margin needs (see the ENABLE_RS41 Makefile comment) - go back up
// first if this ever gets another few bytes to spare.
#define CORDIC_ITERS 20

// atan(2^-i) for i=0..19, in Q28 radians (generated with atan()/double on a
// host, not computed on-device).
static const int32_t atan_table_q28[CORDIC_ITERS] = {
    210828714, 124459457, 65760959, 33381290, 16755422, 8385879, 4193963,
    2097109, 1048571, 524287, 262144, 131072, 65536, 32768, 16384, 8192,
    4096, 2048, 1024, 512
};
static const int32_t ANGLE_PI_Q28 = 843314857; // round(pi * 2^28)

static int32_t cordic_core(int64_t y, int64_t x)
{
    int64_t cx = x, cy = y;
    int32_t angle = 0;
    for (int i = 0; i < CORDIC_ITERS; i++) {
        if (cy > 0) {
            int64_t nx = cx + (cy >> i);
            int64_t ny = cy - (cx >> i);
            cx = nx; cy = ny;
            angle += atan_table_q28[i];
        } else if (cy < 0) {
            int64_t nx = cx - (cy >> i);
            int64_t ny = cy + (cx >> i);
            cx = nx; cy = ny;
            angle -= atan_table_q28[i];
        } else {
            break;
        }
    }
    return angle;
}

// atan2(y,x) -> Q28 radians, full range (-pi, pi].
static int32_t fx_atan2(int64_t y, int64_t x)
{
    if (x == 0 && y == 0) return 0;
    if (x < 0) {
        int32_t base = cordic_core(-y, -x);
        return base + (y >= 0 ? ANGLE_PI_Q28 : -ANGLE_PI_Q28);
    }
    return cordic_core(y, x);
}

// Q28 radians -> micro-degrees.
static int32_t angle_q28_to_udeg(int32_t aq)
{
    return (int32_t)(((int64_t)aq * 57295780LL) >> 28);
}

// (vy,vx) -> (sin,cos) as Q30 ratios, without ever squaring the raw
// (potentially huge) inputs: scale both down by the same shift first.
static void fx_normalize(int64_t vy, int64_t vx, int32_t *sin_q, int32_t *cos_q)
{
    int64_t ax = vx < 0 ? -vx : vx;
    int64_t ay = vy < 0 ? -vy : vy;
    int64_t m = ax > ay ? ax : ay;
    int shift = 0;
    while (m >= (1LL << 30)) { m >>= 1; shift++; }
    int64_t vxs = vx >> shift;
    int64_t vys = vy >> shift;
    uint64_t hyp = isqrt64((uint64_t)(vxs*vxs + vys*vys));
    if (hyp == 0) { *sin_q = 0; *cos_q = 0; return; }
    *sin_q = (int32_t)(((int64_t)vys << FXQ) / (int64_t)hyp);
    *cos_q = (int32_t)(((int64_t)vxs << FXQ) / (int64_t)hyp);
}

// Sines/cosines (Q30) of the decoded position, needed to rotate the ECEF
// velocity into the local east/north/up frame.
typedef struct {
    int32_t sin_lat, cos_lat, sin_lon, cos_lon;
} LocalFrame_t;

static void rs41_ecef_to_lla(int32_t ecef_x_cm, int32_t ecef_y_cm, int32_t ecef_z_cm,
                              int32_t *lat_1e6, int32_t *lon_1e6, int32_t *alt_cm,
                              LocalFrame_t *local)
{
    int64_t x = ecef_x_cm, y = ecef_y_cm, z = ecef_z_cm; // cm

    const int64_t a       = 637813700LL; // 6378137.0 m, in cm
    const int64_t b       = 635675231LL; // 6356752.3142 m, in cm (rounded)
    const int32_t e2_q30  = 7188036;     // round(0.00669437999014 * 2^30)
    const int32_t ep2_q30 = 7236480;     // round(0.00673949674228 * 2^30)

    int64_t p = (int64_t)isqrt64((uint64_t)(x*x + y*y)); // cm

    int64_t th_y = a * z; // cm^2-scale, magnitude ~4e17 - fine for int64
    int64_t th_x = b * p;

    int32_t sin_th, cos_th;
    fx_normalize(th_y, th_x, &sin_th, &cos_th);

    int64_t sin_th3 = ((int64_t)sin_th * sin_th) >> FXQ;
    sin_th3 = (sin_th3 * sin_th) >> FXQ;
    int64_t cos_th3 = ((int64_t)cos_th * cos_th) >> FXQ;
    cos_th3 = (cos_th3 * cos_th) >> FXQ;

    // ep2*b*sin_th^3 and e2*a*cos_th^3, both in cm, staged to avoid overflow.
    int64_t term_y = (((int64_t)ep2_q30 * sin_th3) >> FXQ) * b >> FXQ;
    int64_t term_x = (((int64_t)e2_q30  * cos_th3) >> FXQ) * a >> FXQ;

    int64_t lat_y = z + term_y;
    int64_t lat_x = p - term_x;

    int32_t lat_q28 = fx_atan2(lat_y, lat_x);

    int32_t sin_lat, cos_lat;
    fx_normalize(lat_y, lat_x, &sin_lat, &cos_lat);

    int64_t sin_lat2_q30 = ((int64_t)sin_lat * sin_lat) >> FXQ;
    int64_t e2sl2_q30 = ((int64_t)e2_q30 * sin_lat2_q30) >> FXQ;
    int64_t oneminus_q30 = (1LL << FXQ) - e2sl2_q30;

    // sqrt(1-e2*sin^2(lat)) is within ~0.3% of 1.0, so a Q15 result (the
    // "natural" isqrt64-of-a-Q30-value precision) loses too many bits here -
    // its ~3e-5 relative resolution alone is worth ~190m of error in N once
    // multiplied back out by `a`. Go to Q30 instead (isqrt64 of a Q60 value).
    int64_t sqrt_q30 = (int64_t)isqrt64((uint64_t)oneminus_q30 << FXQ);

    int64_t N_cm = (sqrt_q30 != 0) ? ((a << FXQ) / sqrt_q30) : a;

    int64_t alt_cm_v;
    if (cos_lat != 0) {
        alt_cm_v = ((p << FXQ) / cos_lat) - N_cm;
    } else {
        alt_cm_v = p - N_cm; // degenerate (pole); negligible for our use case
    }

    int32_t lon_q28 = fx_atan2(y, x);

    local->sin_lat = sin_lat;
    local->cos_lat = cos_lat;
    fx_normalize(y, x, &local->sin_lon, &local->cos_lon);

    *lon_1e6 = angle_q28_to_udeg(lon_q28);
    *lat_1e6 = angle_q28_to_udeg(lat_q28);
    *alt_cm  = (int32_t)alt_cm_v;
}

// ============================================================
// Parse STATUS block (0x79)
// ============================================================
static void rs41_parse_status(RS41_Decoder_t *dec)
{
    const uint16_t pos = rs41_blocks[B_STATUS].pos;

    // Frame number: 2 bytes at offset +2 from block start (after ID+LEN)
    dec->data.frame_nr = read_u16_le(&dec->frame[pos + 2]);

    // Sonde ID: 8 bytes ASCII at offset +4. The position so far belongs to the
    // sonde that had the old one.
    if (memcmp(dec->data.sonde_id, &dec->frame[pos + 4], 8) != 0) {
        memset(&dec->data, 0, sizeof(dec->data));
        dec->data.frame_nr = read_u16_le(&dec->frame[pos + 2]);
        memcpy(dec->data.sonde_id, &dec->frame[pos + 4], 8);
    }

    // Battery voltage: 1 byte at offset +12 (in tenths of a volt)
    dec->data.batt_mv = (uint16_t)dec->frame[pos + 12] * 100;
}

// ============================================================
// Parse GPS TIME block (0x7C / GPS1)
// ============================================================
static void rs41_parse_gps_time(RS41_Decoder_t *dec)
{
    const uint16_t pos = rs41_blocks[B_GPS_INFO].pos;

    // GPS week: 2 bytes LE at data offset 0
    dec->data.gps_week = read_u16_le(&dec->frame[pos + 2]);

    // GPS TOW: 4 bytes LE at data offset 2 (milliseconds)
    dec->data.gps_tow_ms = read_u32_le(&dec->frame[pos + 4]);

    // Convert TOW to H:M:S
    uint32_t tow_sec = dec->data.gps_tow_ms / 1000;
    uint32_t time_of_day = tow_sec % (24 * 3600);
    dec->data.gps_hour = time_of_day / 3600;
    dec->data.gps_min  = (time_of_day % 3600) / 60;
    dec->data.gps_sec  = time_of_day % 60;
}

// ============================================================
// Parse GPS POSITION block (0x7B / GPS3)
// ============================================================
static void rs41_parse_gps_pos(RS41_Decoder_t *dec)
{
    const uint16_t pos = rs41_blocks[B_GPS_POS].pos;

    // ECEF X, Y, Z in centimeters (4 bytes each, signed LE)
    int32_t ecef_x = read_i32_le(&dec->frame[pos + 2]);
    int32_t ecef_y = read_i32_le(&dec->frame[pos + 6]);
    int32_t ecef_z = read_i32_le(&dec->frame[pos + 10]);

    // Velocity X, Y, Z in cm/s (2 bytes each, signed LE)
    int16_t vel_x = read_i16_le(&dec->frame[pos + 14]);
    int16_t vel_y = read_i16_le(&dec->frame[pos + 16]);
    int16_t vel_z = read_i16_le(&dec->frame[pos + 18]);

    // Number of satellites
    dec->data.numSV = dec->frame[pos + 20];

    // Convert ECEF to LLA (integer math)
    LocalFrame_t l;
    rs41_ecef_to_lla(ecef_x, ecef_y, ecef_z,
                     &dec->data.lat_1e6,
                     &dec->data.lon_1e6,
                     &dec->data.alt_cm,
                     &l);

    // The velocity is ECEF too: rotate it into local east/north/up, in cm/s.
    // `out` is the component pointing away from the Earth's axis.
    int32_t east  = (int32_t)(((int64_t)l.cos_lon * vel_y - (int64_t)l.sin_lon * vel_x) >> FXQ);
    int32_t out   = (int32_t)(((int64_t)l.cos_lon * vel_x + (int64_t)l.sin_lon * vel_y) >> FXQ);
    int32_t north = (int32_t)(((int64_t)l.cos_lat * vel_z - (int64_t)l.sin_lat * out) >> FXQ);
    int32_t up    = (int32_t)(((int64_t)l.sin_lat * vel_z + (int64_t)l.cos_lat * out) >> FXQ);

    dec->data.vH_cm = (int16_t)isqrt64((uint64_t)((int64_t)east*east + (int64_t)north*north));
    dec->data.vV_cm = (int16_t)up;

    // Heading: degrees * 10, clockwise from north. Scaled up because the CORDIC
    // shifts would otherwise eat most of the bits of these small values.
    if (dec->data.vH_cm > 0) {
        int32_t heading_x10 = angle_q28_to_udeg(fx_atan2((int64_t)east << 16, (int64_t)north << 16)) / 100000;
        if (heading_x10 < 0) heading_x10 += 3600;
        dec->data.heading = (uint16_t)heading_x10;
    }
}

// ============================================================
// PUBLIC API
// ============================================================

void RS41_Init(RS41_Decoder_t *dec)
{
    memset(dec, 0, sizeof(RS41_Decoder_t));
}

// Byte `pos` of the frame, descrambled, from bit n on. Sent lowest bit first.
static uint8_t rs41_read_byte(const uint8_t *bits, uint16_t n, uint16_t pos, bool inverted)
{
    uint8_t v = 0;
    for (uint8_t k = 0; k < 8; k++, n++)
        v |= (uint8_t)((RS41_BIT(bits, n) ^ inverted) << k);
    return v ^ rs41_xor_mask[pos & (RS41_XOR_MASK_LEN - 1u)];
}

// Is block b in its place in the frame, with its CRC right?
static bool rs41_is_block(const uint8_t *frame, uint8_t b)
{
    const uint16_t pos = rs41_blocks[b].pos;
    return frame[pos] == rs41_blocks[b].id && frame[pos + 1u] == rs41_blocks[b].len && rs41_check_block_crc(frame, pos);
}

// Reads block b from bit n on into its place in dec->frame. True if it is that
// block and its CRC is right.
static bool rs41_read_block(RS41_Decoder_t *dec, uint8_t b, const uint8_t *bits, uint16_t count, uint16_t n, bool inverted)
{
    const uint16_t pos = rs41_blocks[b].pos;
    const uint8_t  len = rs41_blocks[b].len + 4u;      // with the ID, the length and the CRC

    if (n + len * 8u > count)
        return false;
    for (uint8_t i = 0; i < len; i++)
        dec->frame[pos + i] = rs41_read_byte(bits, n + i * 8u, pos + i, inverted);
    return rs41_is_block(dec->frame, b);
}

// A frame's position without its ID: is it the sonde we know? RS41s share
// frequencies, but not places. 0.05 degrees is up to 5 km, a minute of fast wind.
static bool rs41_near(int32_t a_1e6, int32_t b_1e6)
{
    const int32_t d = a_1e6 - b_1e6;
    return d > -50000 && d < 50000;
}

// Where the frame would begin, in bits, going by each block found: [1 + b] for
// block b, [0] for the header, which only the repair looks for. It's less for
// every bit lost before the block, and can be negative.
typedef struct {
    int16_t at[1 + RS41_BLOCKS];
    bool    inverted;
} RS41_Found_t;

#define NOT_FOUND       INT16_MAX

#ifdef ENABLE_RS41_REPAIR
// ============================================================
// Repair. The check bytes are a Reed-Solomon code, RS(255,231), over GF(256)
// with polynomial 0x11D and the roots 2^0 to 2^23. A frame has two codewords:
// 24 check bytes each, at 0x08 and 0x20, for every other byte from 0x38 on. Each
// can put right 12 wrong bytes, wherever they are.
// ============================================================
#define ECC_CHECK       24u
#define ECC_LEN         (ECC_CHECK + (RS41_FRAME_LEN - 0x38u) / 2u)   // the rest of the 255 are zeros
#define REPAIR_TRIES    5u      // more never helped
#define LOST_BITS_MAX   12      // between two blocks

// Powers of 2 and their logarithms. In RAM, where there is more room, and made
// at every repair: that takes no time to speak of.
static uint8_t gf_exp[256], gf_log[256];

static void gf_init(void)
{
    uint8_t x = 1;
    for (uint8_t i = 0; i < 255u; i++) {
        gf_exp[i] = x;
        gf_log[x] = i;
        x = (uint8_t)((x << 1) ^ ((x >> 7) * 0x1Du));
    }
}

// a * 2^n, n below 255
static uint8_t gf_shift(uint8_t a, uint8_t n)
{
    if (!a)
        return 0;
    uint16_t sum = gf_log[a] + n;
    if (sum >= 255u)
        sum -= 255u;
    return gf_exp[sum];
}

static uint8_t gf_mul(uint8_t a, uint8_t b) { return b ? gf_shift(a, gf_log[b]) : 0; }

// a / b
static uint8_t gf_div(uint8_t a, uint8_t b)
{
    const uint8_t n = gf_log[b];
    return n ? gf_shift(a, 255u - n) : a;
}

// Where byte i of codeword c is in the frame
static uint16_t ecc_pos(uint8_t c, uint8_t i)
{
    return (i < ECC_CHECK) ? 0x08u + ECC_CHECK * c + i : 0x38u + 2u * (i - ECC_CHECK) + c;
}

// Corrects codeword c. False if it can't. It can also "correct" garbage into a
// valid codeword, so check the CRCs.
static bool ecc_correct(uint8_t *frame, uint8_t c)
{
    uint8_t syn[ECC_CHECK], loc[ECC_CHECK + 1], prev[ECC_CHECK + 1], tmp[ECC_CHECK + 1], val[ECC_CHECK];
    uint8_t any = 0;

    for (uint8_t j = 0; j < ECC_CHECK; j++) {
        uint8_t v = 0;
        for (uint8_t i = ECC_LEN; i--; )
            v = gf_shift(v, j) ^ frame[ecc_pos(c, i)];
        syn[j] = v;
        any |= v;
    }
    if (!any)
        return true;

    // The locator, a polynomial that is zero at every wrong byte (Berlekamp-Massey)
    memset(loc, 0, sizeof(loc));
    loc[0] = 1;
    memcpy(prev, loc, sizeof(prev));
    uint8_t len = 0;
    for (uint8_t r = 1; r <= ECC_CHECK; r++) {
        uint8_t d = 0;
        for (uint8_t i = 0; i < r; i++)
            d ^= gf_mul(loc[i], syn[r - 1u - i]);
        memmove(prev + 1, prev, ECC_CHECK);
        prev[0] = 0;
        if (!d)
            continue;
        for (uint8_t i = 0; i <= ECC_CHECK; i++)
            tmp[i] = loc[i] ^ gf_mul(d, prev[i]);
        if (2u * len < r) {
            len = r - len;
            for (uint8_t i = 0; i <= ECC_CHECK; i++)
                prev[i] = gf_div(loc[i], d);
        }
        memcpy(loc, tmp, sizeof(loc));
    }
    uint8_t deg = ECC_CHECK;
    while (!loc[deg])                   // loc[0] is 1
        deg--;
    if (deg != len || 2u * deg > ECC_CHECK)
        return false;

    for (uint8_t i = 0; i < deg; i++) {
        val[i] = 0;
        for (uint8_t j = 0; j <= i; j++)
            val[i] ^= gf_mul(loc[j], syn[i - j]);
    }

    // Try every byte, and work out by how much it's wrong (Forney). At byte i the
    // polynomials are taken at 2^-i, which is 2^x.
    uint8_t found = 0;
    for (uint8_t i = 0; i < ECC_LEN; i++) {
        const uint8_t x = i ? 255u - i : 0;
        uint8_t v = 0, top = 0, bottom = 0;
        for (uint8_t k = deg + 1u; k--; )
            v = gf_shift(v, x) ^ loc[k];
        if (v)
            continue;
        for (uint8_t k = deg + 1u; k--; )       // the derivative, times 2^x: the odd terms
            bottom = gf_shift(bottom, x) ^ ((k & 1u) ? loc[k] : 0);
        if (!bottom)
            return false;
        for (uint8_t k = deg; k--; )
            top = gf_shift(top, x) ^ val[k];
        frame[ecc_pos(c, i)] ^= gf_div(top, bottom);
        if (++found == deg)
            return true;
    }
    return false;
}

// Puts the whole frame together from the blocks found, and corrects it. Between
// two blocks that are out of step bits were lost, but not known where: so it
// supposes the middle, and then up to 16 bytes to either side; the bytes that
// then come out wrong are for the check bytes to put right. True if dec->frame
// is a frame, with every block that is read good; if not, it is spoilt.
static bool rs41_repair(RS41_Decoder_t *dec, const uint8_t *bits, uint16_t count, const RS41_Found_t *found, uint8_t ok)
{
    uint8_t done = 0;           // codewords that are right, 1 and 2: those stay

    gf_init();
    for (uint8_t t = 0; t < REPAIR_TRIES; t++) {
        for (uint16_t p = 0x08; p < RS41_FRAME_LEN; p++) {
            if (done & (1u << ((p < 0x38u) ? (p >= 0x20u) : (p & 1u))))
                continue;

            // The nearest found before and after, or the one this is in
            uint16_t from = 0x08, to = RS41_FRAME_LEN;
            int16_t  before = NOT_FOUND, after = NOT_FOUND;
            for (uint8_t b = 0; b <= RS41_BLOCKS; b++) {
                if (found->at[b] == NOT_FOUND)
                    continue;
                uint16_t start = 0x04, end = 0x08;
                if (b) {
                    start = rs41_blocks[b - 1u].pos;
                    end   = start + ((ok & rs41_blocks[b - 1u].crc_bit) ? rs41_blocks[b - 1u].len + 4u : 2u);
                }
                if (p >= end) {
                    before = found->at[b];
                    from   = end;
                } else {
                    after = found->at[b];
                    to    = start;
                    if (p >= start)
                        before = after;
                    break;
                }
            }
            if (before == NOT_FOUND)
                before = after;
            if (after == NOT_FOUND)
                after = before;

            const int16_t  move = (int16_t)((t + 1u) / 2u * 8u);
            const int16_t  cut  = (int16_t)((from + to) / 2u) + ((t & 1u) ? move : -move);
            const int16_t  n    = (((int16_t)p < cut) ? before : after) + (int16_t)(p * 8u);
            // What wasn't received at all counts as wrong, too
            dec->frame[p] = (n >= 0 && n + 8 <= (int16_t)count) ? rs41_read_byte(bits, (uint16_t)n, p, found->inverted) : 0;
        }

        for (uint8_t c = 0; c < 2; c++)
            if (!(done & (1u << c)) && ecc_correct(dec->frame, c))
                done |= 1u << c;
        if (done == 3u) {
            if (!rs41_is_block(dec->frame, B_STATUS) || !rs41_is_block(dec->frame, B_GPS_INFO) ||
                !rs41_is_block(dec->frame, B_GPS_POS))
                break;
            dec->repair_tries = t + 1u;
            return true;
        }
    }
    return false;
}

// Could block (or header) b begin the frame at `at`, given those already found?
// Bits are only lost, never added, so it can't be later than one before it.
static bool rs41_fits(const RS41_Found_t *found, uint8_t b, int16_t at)
{
    for (uint8_t k = 0; k <= RS41_BLOCKS; k++) {
        const int16_t lost = (k < b) ? found->at[k] - at : at - found->at[k];
        if (found->at[k] != NOT_FOUND && k != b && (lost < 0 || lost > LOST_BITS_MAX * ((k < b) ? b - k : k - b)))
            return false;
    }
    return true;
}
#endif

// Looks for the blocks at every bit, by their ID and length, and believes them
// only if their CRC passes. Returns the crc_bits of those good, now in dec->frame.
// For the repair it also looks for the header, and in a second pass for the other
// blocks, without the CRC if they fit in: they show where the frame is, no more.
static uint8_t rs41_find(RS41_Decoder_t *dec, const uint8_t *bits, uint16_t count, RS41_Found_t *found, bool second)
{
#ifndef ENABLE_RS41_REPAIR
    (void)second;
#endif
    uint8_t  ok  = 0;
    uint32_t reg = 0;

    for (uint16_t i = 0; i < count; i++) {
        reg = (reg >> 1) | ((uint32_t)RS41_BIT(bits, i) << 31);
        if (i < 31u)
            continue;
        const uint16_t n = i - 31u;             // reg holds bits n to i
#ifdef ENABLE_RS41_REPAIR
        if (found->at[0] == NOT_FOUND && (reg == 0xF8129622u || reg == ~0xF8129622u)) {
            found->at[0]    = (int16_t)(n - 4u * 8u);   // that is its second half
            found->inverted = reg != 0xF8129622u;
        }
#endif
        for (uint8_t b = 0; b < RS41_BLOCKS; b++) {
            const uint16_t pos = rs41_blocks[b].pos;
            if (found->at[1u + b] != NOT_FOUND)
                continue;
            const uint16_t diff = (uint16_t)reg ^ (uint16_t)(rs41_blocks[b].id | (rs41_blocks[b].len << 8)) ^
                (uint16_t)(rs41_xor_mask[pos & (RS41_XOR_MASK_LEN - 1u)] | (rs41_xor_mask[(pos + 1u) & (RS41_XOR_MASK_LEN - 1u)] << 8));
            if (diff != 0 && diff != 0xFFFFu)
                continue;
            const int16_t at = (int16_t)(n - pos * 8u);
#ifdef ENABLE_RS41_REPAIR
            if (second) {
                if ((diff != 0) == found->inverted && rs41_fits(found, 1u + b, at))
                    found->at[1u + b] = at;
                continue;
            }
#endif
            if (rs41_read_block(dec, b, bits, count, n, diff != 0)) {
                found->at[1u + b] = at;
                found->inverted   = diff != 0;
                ok |= rs41_blocks[b].crc_bit;
            }
        }
    }
    return ok;
}

// The BK4819's modem gets nearly all of RS41's bits right, but now and then it
// drops one, so what follows arrives early, and it may damage the header while
// it settles. So this doesn't look for the header, but for each block.
bool RS41_Decode(RS41_Decoder_t *dec, const uint8_t *bits, uint16_t count)
{
    RS41_Data_t *d = &dec->data;
    RS41_Found_t found;
    for (uint8_t b = 0; b <= RS41_BLOCKS; b++)
        found.at[b] = NOT_FOUND;

    uint8_t ok = rs41_find(dec, bits, count, &found, false);

#ifdef ENABLE_RS41_REPAIR
    dec->repair_tries = 0;
    if ((ok != 0 || found.at[0] != NOT_FOUND) && (ok & RS41_CRC_WANTED) != RS41_CRC_WANTED) {
        rs41_find(dec, bits, count, &found, true);
        if (rs41_repair(dec, bits, count, &found, ok)) {
            ok |= RS41_CRC_WANTED;
            dec->frames_repaired++;
        } else {
            // Take the good blocks again
            for (uint8_t b = 0; b < RS41_BLOCKS; b++)
                if (ok & rs41_blocks[b].crc_bit)
                    rs41_read_block(dec, b, bits, count, (uint16_t)(found.at[1u + b] + rs41_blocks[b].pos * 8u), found.inverted);
        }
    }
#endif

    d->crc_ok = ok;
    if (ok == 0)
        return false;
    dec->frames_received++;

    const RS41_Data_t before = *d;
    if (ok & RS41_CRC_STATUS) {
        rs41_parse_status(dec);
        d->valid = true;
        dec->frames_crc_ok++;
    }
    if (ok & RS41_CRC_GPS1)
        rs41_parse_gps_time(dec);
    if (ok & RS41_CRC_GPS3) {
        rs41_parse_gps_pos(dec);
        d->has_pos = true;
    }

    // Nothing without an ID counts, unless the position says whose it is.
    if (!(ok & RS41_CRC_STATUS) &&
        !((ok & RS41_CRC_GPS3) && before.valid && before.has_pos &&
          rs41_near(d->lat_1e6, before.lat_1e6) && rs41_near(d->lon_1e6, before.lon_1e6))) {
        *d = before;
        return false;
    }
    d->crc_ok = ok;
    return true;
}

#ifdef ENABLE_RS41_MODEM_TEST
// The bench test's decoder: finds the frame by its header and follows it, to
// tell how many bits were lost where. True if any block's CRC passed.
bool RS41_DecodeSlipped(RS41_Decoder_t *dec, const uint8_t *bits, uint16_t count, RS41_Slip_t *slip)
{
    // The start: 32 bits are enough to find it, and leave little room for a slip.
    const uint32_t header = (uint32_t)(rs41_header_64 >> 32);
    uint32_t reg = 0;
    uint16_t start = 0;
    bool     inverted = false;

    slip->header_errors = 32;
    slip->status = slip->position = 0;
    dec->data.crc_ok = 0;

    for (uint16_t i = 0; i < count && i < 400u; i++) {
        reg = (reg << 1) | RS41_BIT(bits, i);
        if (i < 31u)
            continue;
        const uint8_t e = (uint8_t)__builtin_popcount(reg ^ header);
        if (e < slip->header_errors || 32u - e < slip->header_errors) {
            inverted            = (e > 16u);
            slip->header_errors = inverted ? 32u - e : e;
            start               = i - 31u;
        }
    }
    slip->start = start;
    if (slip->header_errors > 4u)
        return false;

    int16_t last = 0;
    for (uint8_t b = 0; b < RS41_BLOCKS; b++) {
        for (int16_t shift = last + 4; shift >= last - 40; shift--) {
            if (!rs41_read_block(dec, b, bits, count, (uint16_t)(start + rs41_blocks[b].pos * 8u + shift), inverted))
                continue;
            last = shift;
            if (b == B_STATUS) { slip->status = shift; rs41_parse_status(dec); }
            if (b == B_GPS_INFO) rs41_parse_gps_time(dec);
            if (b == B_GPS_POS) { slip->position = shift; rs41_parse_gps_pos(dec); }
            dec->data.crc_ok |= rs41_blocks[b].crc_bit;
            break;
        }
    }
    return dec->data.crc_ok != 0;
}
#endif

#ifdef ENABLE_RS41_TX
// ============================================================
// Sending: see ENABLE_RS41_TX in the Makefile
// ============================================================

static void rs41_put_u16_le(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void rs41_put_u32_le(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static void rs41_put_i16_le(uint8_t *p, int16_t v)  { rs41_put_u16_le(p, (uint16_t)v); }
static void rs41_put_i32_le(uint8_t *p, int32_t v)  { rs41_put_u32_le(p, (uint32_t)v); }

// Writes [ID][LEN][DATA(len)][CRC16 LE] at *pos, advances *pos past it,
// and returns a pointer to the data region for the caller to fill in
// (finalize_block_crc below fills the CRC once the data is written).
static uint8_t *rs41_write_block_header(uint8_t *frame, uint16_t *pos, uint8_t id, uint8_t len)
{
    frame[*pos] = id;
    frame[*pos + 1] = len;
    uint8_t *data = &frame[*pos + 2];
    *pos = (uint16_t)(*pos + 2u + len + 2u);
    return data;
}

static void rs41_finalize_block_crc(uint8_t *data_start, uint8_t len)
{
    uint16_t crc = rs41_crc16(data_start, len);
    rs41_put_u16_le(data_start + len, crc);
}

// RS(255,231) over GF(256) with 0x11D and roots a^0..a^23, shortened: the
// generator's coefficients, x^0 first (x^24's is 1).
static const uint8_t rs41_rs_generator[24] = {
    0x75, 0x90, 0xD9, 0x7F, 0xF7, 0xED, 0x01, 0xCE, 0x2B, 0x3D, 0x48, 0x82,
    0x49, 0xE5, 0x96, 0x73, 0x66, 0xD8, 0xED, 0xB2, 0x46, 0xA9, 0x76, 0x7A
};

static uint8_t rs41_gf_mul(uint8_t a, uint8_t b)
{
    uint8_t p = 0;
    while (b) {
        if (b & 1u) p ^= a;
        a = (uint8_t)((a << 1) ^ ((a & 0x80u) ? 0x1Du : 0u));
        b >>= 1;
    }
    return p;
}

// Two interleaved codewords: codeword k covers every second byte from 56 + k,
// its check bytes are at 8 + 24k. The highest power is the last byte sent.
static void rs41_add_ecc(uint8_t *plain)
{
    for (uint8_t k = 0; k < 2; k++) {
        uint8_t *r = &plain[RS41_HEADER_LEN + 24u * k];
        memset(r, 0, 24);
        for (int i = RS41_FRAME_LEN - 2 + k; i >= 56; i -= 2) {
            const uint8_t f = plain[i] ^ r[23];
            for (uint8_t j = 23; j > 0; j--)
                r[j] = r[j - 1] ^ rs41_gf_mul(f, rs41_rs_generator[j]);
            r[0] = rs41_gf_mul(f, rs41_rs_generator[0]);
        }
    }
}

void RS41_BuildFrame(uint8_t onair[RS41_FRAME_LEN], const RS41_TxData_t *d)
{
    uint8_t plain[RS41_FRAME_LEN];
    memset(plain, 0, sizeof(plain));
    memcpy(plain, rs41_header, RS41_HEADER_LEN);

    plain[0x38] = 0x0F;  // frame type: standard length
    uint16_t pos = 0x39; // the first block

    uint8_t *status = rs41_write_block_header(plain, &pos, RS41_BLK_STATUS, 0x28);
    rs41_put_u16_le(status + 0, d->frame_nr);
    memcpy(status + 2, d->id, 8);
    status[10] = 30;                                     // battery, 0.1 V
    status[13] = 1;                                      // in flight
    status[16] = 21;                                     // inside temperature
    status[22] = 50;                                     // the calibration has pieces 0 to 50; this says
                                                         // it's piece 0, always: so nobody gets it all
    rs41_finalize_block_crc(status, 0x28);

    // No sensors
    rs41_finalize_block_crc(rs41_write_block_header(plain, &pos, RS41_BLK_MEAS, 0x2A), 0x2A);

    uint8_t *time = rs41_write_block_header(plain, &pos, RS41_BLK_GPS_INFO, 0x1E);
    rs41_put_u16_le(time + 0, d->gps_week);
    rs41_put_u32_le(time + 2, d->gps_tow_ms);
    rs41_finalize_block_crc(time, 0x1E);

    // No raw satellite data
    rs41_finalize_block_crc(rs41_write_block_header(plain, &pos, RS41_BLK_GPS_RAW, 0x59), 0x59);

    uint8_t *place = rs41_write_block_header(plain, &pos, RS41_BLK_GPS_POS, 0x15);
    for (uint8_t i = 0; i < 3; i++) {
        rs41_put_i32_le(place + 4u * i, d->ecef_cm[i]);
        rs41_put_i16_le(place + 12u + 2u * i, d->ecef_cm_s[i]);
    }
    place[18] = 9;                                       // satellites
    place[19] = 3;                                       // the speed's accuracy
    place[20] = 15;                                      // PDOP, 0.1
    rs41_finalize_block_crc(place, 0x15);

    // Empty block (0x76) up to the end, as real frames have, then the check bytes.
    const uint8_t left = (uint8_t)(RS41_FRAME_LEN - pos - 4u);
    uint8_t *empty_data = rs41_write_block_header(plain, &pos, 0x76, left);
    rs41_finalize_block_crc(empty_data, left);
    rs41_add_ecc(plain);

    // Scramble: sync header is transmitted raw/unscrambled (real RS41
    // protocol), everything from byte 8 on is XORed with the running mask -
    // exactly what the RX side undoes.
    memcpy(onair, plain, RS41_HEADER_LEN);
    for (uint16_t i = RS41_HEADER_LEN; i < RS41_FRAME_LEN; i++)
        onair[i] = plain[i] ^ rs41_xor_mask[i % RS41_XOR_MASK_LEN];
}

// A pretended flight, for a receiver to be checked against. The compiler works
// these out: the target links no sin() or sqrt().
#define TX_RAD(deg)     ((deg) * 0.017453292519943295)
#define TX_SIN_LAT      __builtin_sin(TX_RAD(RS41_TX_LAT))
#define TX_COS_LAT      __builtin_cos(TX_RAD(RS41_TX_LAT))
#define TX_SIN_LON      __builtin_sin(TX_RAD(RS41_TX_LON))
#define TX_COS_LON      __builtin_cos(TX_RAD(RS41_TX_LON))
#define TX_E2           0.00669437999014
#define TX_N            (6378137.0 / __builtin_sqrt(1.0 - TX_E2 * TX_SIN_LAT * TX_SIN_LAT))
#define TX_EAST         (100.0 * RS41_TX_SPEED * __builtin_sin(TX_RAD(RS41_TX_COURSE)))
#define TX_NORTH        (100.0 * RS41_TX_SPEED * __builtin_cos(TX_RAD(RS41_TX_COURSE)))
#define TX_OUT          (100.0 * RS41_TX_CLIMB * TX_COS_LAT - TX_NORTH * TX_SIN_LAT)    // from the axis

static const int32_t tx_start_cm[3] = {
    (int32_t)__builtin_round(100.0 * (TX_N + RS41_TX_ALT) * TX_COS_LAT * TX_COS_LON),
    (int32_t)__builtin_round(100.0 * (TX_N + RS41_TX_ALT) * TX_COS_LAT * TX_SIN_LON),
    (int32_t)__builtin_round(100.0 * (TX_N * (1.0 - TX_E2) + RS41_TX_ALT) * TX_SIN_LAT),
};

static const int16_t tx_cm_s[3] = {
    (int16_t)__builtin_round(TX_OUT * TX_COS_LON - TX_EAST * TX_SIN_LON),
    (int16_t)__builtin_round(TX_OUT * TX_SIN_LON + TX_EAST * TX_COS_LON),
    (int16_t)__builtin_round(TX_NORTH * TX_COS_LAT + 100.0 * RS41_TX_CLIMB * TX_SIN_LAT),
};

void RS41_TxFlight(RS41_TxData_t *d, uint16_t second)
{
    d->frame_nr   = second;
    d->gps_week   = 2451;                                // it starts on 2026-12-27 at 12:00:00, GPS time
    d->gps_tow_ms = (43200u + second) * 1000u;
    for (uint8_t i = 0; i < 3; i++) {
        d->ecef_cm[i]   = tx_start_cm[i] + (int32_t)tx_cm_s[i] * second;
        d->ecef_cm_s[i] = tx_cm_s[i];
    }
}
#endif // ENABLE_RS41_TX

