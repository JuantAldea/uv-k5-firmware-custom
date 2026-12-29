// Host-side verification of the real RS41 decoder in app/rs41.c.
// Unlike aprs_hdlc_test.c (which has to copy the firmware's logic because
// aprs_minimal.c pulls in BK4819/GPIO headers), rs41.c has zero MCU
// dependencies, so this links the actual decoder unmodified. Builds a
// byte-correct RS41 frame (real sync header, STATUS/GPS_TIME/GPS_POS blocks
// with correct CRC16 and XOR scrambling - the same framing a real RS41
// transmits), hands it to RS41_Decode() as the BK4819's modem would, and checks
// the decoded fields round-trip: also with bits dropped, in either polarity, with
// a ruined header, and with one sonde's position beside another's ID.
//
// Build/run:
//   cc -Wall -o /tmp/rs41_test utils/rs41_test.c app/rs41.c -lm && /tmp/rs41_test
// and again with -DENABLE_RS41_REPAIR -DENABLE_RS41_TX
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "../app/rs41.h"

// ---- copied from app/rs41.c (both are `static` there, not exported) ----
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
static const uint8_t rs41_header[RS41_HEADER_LEN] = {
    0x10, 0xB6, 0xCA, 0x11, 0x22, 0x96, 0x12, 0xF8
};

static uint16_t rs41_crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= ((uint16_t)data[i] << 8);
        for (uint8_t j = 0; j < 8; j++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

static void put_u16_le(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; }
static void put_u32_le(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
static void put_i16_le(uint8_t *p, int16_t v)  { put_u16_le(p, (uint16_t)v); }
static void put_i32_le(uint8_t *p, int32_t v)  { put_u32_le(p, (uint32_t)v); }

// Writes a block [ID][LEN][DATA(len)][CRC16 LE] at *pos, advances *pos.
// Returns a pointer to the data region so the caller can fill it in.
static uint8_t *write_block_header(uint8_t *frame, uint16_t *pos, uint8_t id, uint8_t len)
{
    frame[*pos] = id;
    frame[*pos + 1] = len;
    uint8_t *data = &frame[*pos + 2];
    *pos += 2 + len + 2; // ID + LEN + DATA + CRC, caller fills DATA then we CRC it below
    return data;
}

static void finalize_block_crc(uint8_t *data_start, uint8_t len)
{
    uint16_t crc = rs41_crc16(data_start, len);
    put_u16_le(data_start + len, crc);
}

// Standard WGS84 LLA -> ECEF, double precision (host-only - the firmware's
// own rs41_ecef_to_lla goes the other way, in fixed-point/CORDIC, since it
// can't afford libm on the Cortex-M0 target; here we're the "transmitter"
// simulating what a real sonde's GPS would report, so plain doubles are fine).
static void lla_to_ecef(double lat_deg, double lon_deg, double alt_m,
                         int32_t *x_cm, int32_t *y_cm, int32_t *z_cm)
{
    const double a = 6378137.0;
    const double f = 1.0 / 298.257223563;
    const double e2 = f * (2.0 - f);
    double lat = lat_deg * M_PI / 180.0;
    double lon = lon_deg * M_PI / 180.0;
    double sin_lat = sin(lat), cos_lat = cos(lat);
    double N = a / sqrt(1.0 - e2 * sin_lat * sin_lat);
    double x = (N + alt_m) * cos_lat * cos(lon);
    double y = (N + alt_m) * cos_lat * sin(lon);
    double z = (N * (1.0 - e2) + alt_m) * sin_lat;
    *x_cm = (int32_t)lround(x * 100.0);
    *y_cm = (int32_t)lround(y * 100.0);
    *z_cm = (int32_t)lround(z * 100.0);
}

// Builds a complete, correctly-scrambled 320-byte "on air" RS41 frame for
// the given test telemetry. Mirrors exactly what a real RS41 transmits:
// unscrambled sync header, then XOR-scrambled blocks.
static void build_test_frame(uint8_t onair[RS41_FRAME_LEN],
                              const char *sonde_id, uint16_t frame_nr, uint8_t batt_decivolt_x10,
                              double lat_deg, double lon_deg, double alt_m,
                              int16_t vel_x_cms, int16_t vel_y_cms, int16_t vel_z_cms, uint8_t numSV,
                              uint16_t gps_week, uint32_t gps_tow_ms)
{
    uint8_t plain[RS41_FRAME_LEN];
    memset(plain, 0, sizeof(plain));
    memcpy(plain, rs41_header, RS41_HEADER_LEN);

    uint16_t pos = 0x39; // the first block

    // STATUS block (0x79, len 0x28): frame_nr, sonde_id, battery.
    uint8_t *status_data = write_block_header(plain, &pos, RS41_BLK_STATUS, 0x28);
    put_u16_le(status_data + 0, frame_nr);          // pos+2  (rs41_parse_status)
    memcpy(status_data + 2, sonde_id, 8);            // pos+4
    status_data[10] = batt_decivolt_x10;             // pos+12 (* 100 -> mV)
    finalize_block_crc(status_data, 0x28);

    // Sensors, empty
    finalize_block_crc(write_block_header(plain, &pos, RS41_BLK_MEAS, 0x2A), 0x2A);

    // GPS_INFO block (0x7C, len 0x1E): GPS week + time-of-week.
    uint8_t *gps1_data = write_block_header(plain, &pos, RS41_BLK_GPS_INFO, 0x1E);
    put_u16_le(gps1_data + 0, gps_week);             // pos+2
    put_u32_le(gps1_data + 2, gps_tow_ms);            // pos+4
    finalize_block_crc(gps1_data, 0x1E);

    // Raw satellite data, empty
    finalize_block_crc(write_block_header(plain, &pos, 0x7D, 0x59), 0x59);

    // GPS_POS block (0x7B, len 0x15): ECEF position + velocity + sat count.
    int32_t ecef_x, ecef_y, ecef_z;
    lla_to_ecef(lat_deg, lon_deg, alt_m, &ecef_x, &ecef_y, &ecef_z);
    uint8_t *gps3_data = write_block_header(plain, &pos, RS41_BLK_GPS_POS, 0x15);
    put_i32_le(gps3_data + 0, ecef_x);               // pos+2
    put_i32_le(gps3_data + 4, ecef_y);               // pos+6
    put_i32_le(gps3_data + 8, ecef_z);               // pos+10
    put_i16_le(gps3_data + 12, vel_x_cms);            // pos+14
    put_i16_le(gps3_data + 14, vel_y_cms);            // pos+16
    put_i16_le(gps3_data + 16, vel_z_cms);            // pos+18
    gps3_data[18] = numSV;                            // pos+20
    finalize_block_crc(gps3_data, 0x15);

    // Scramble: sync header is transmitted raw/unscrambled (real RS41
    // protocol), everything from byte 8 on is XORed with the running mask -
    // exactly what the RX side undoes.
    memcpy(onair, plain, RS41_HEADER_LEN);
    for (uint16_t i = RS41_HEADER_LEN; i < RS41_FRAME_LEN; i++)
        onair[i] = plain[i] ^ rs41_xor_mask[i % RS41_XOR_MASK_LEN];
}

// The two Reed-Solomon codewords' check bytes, worked out apart from the decoder's
// code: the remainder of the data by the polynomial with the roots 2^0 to 2^23.
static uint8_t gmul(uint8_t a, uint8_t b)
{
    int r = 0;
    for (int i = 7; i >= 0; i--) {
        r <<= 1;
        if (r & 0x100) r ^= 0x11D;
        if (b >> i & 1) r ^= a;
    }
    return r;
}

static void add_check_bytes(uint8_t onair[RS41_FRAME_LEN])
{
    uint8_t gen[25] = {1}, root = 1;
    for (int k = 0; k < 24; k++, root = gmul(root, 2))
        for (int i = k + 1; i >= 0; i--)
            gen[i] = (i ? gen[i - 1] : 0) ^ gmul(gen[i], root);
    for (int c = 0; c < 2; c++) {
        uint8_t rem[24] = {0};
        for (int i = 131; i >= 0; i--) {
            const int pos = 56 + 2 * i + c;
            const uint8_t top = rem[23] ^ onair[pos] ^ rs41_xor_mask[pos & 63];
            for (int k = 23; k >= 0; k--)
                rem[k] = (k ? rem[k - 1] : 0) ^ gmul(top, gen[k]);
        }
        for (int k = 0; k < 24; k++)
            onair[8 + 24 * c + k] = rem[k] ^ rs41_xor_mask[(8 + 24 * c + k) & 63];
    }
}

#define CAPTURE_BYTES 360
#define BROKEN_STATUS 1
#define BROKEN_HEADER 2

// What the modem hands over: `lead` bits of preamble, the frame with `drops`
// bits missing at random, then noise; first bit highest.
static void capture(uint8_t bits[CAPTURE_BYTES], const uint8_t onair[RS41_FRAME_LEN], int lead, int drops, bool invert, int broken)
{
    static uint8_t b[RS41_PREAMBLE_BITS + RS41_FRAME_LEN * 8 + CAPTURE_BYTES * 8];
    int n = 0;
    for (int i = 0; i < lead; i++)
        b[n++] = (i + lead) & 1;
    for (int i = 0; i < RS41_FRAME_LEN * 8; i++)
        b[n++] = (onair[i / 8] >> (i % 8)) & 1;  // lowest bit first
    if (broken & BROKEN_HEADER)
        for (int i = 0; i < 64; i++)
            b[lead + i] = rand() >> 7 & 1;
    if (broken & BROKEN_STATUS)
        b[lead + 0x40 * 8] ^= 1;
    for (int k = 0; k < drops; k++) {
        const int at = rand() % n;
        memmove(b + at, b + at + 1, n - at - 1);
        n--;
    }
    while (n < CAPTURE_BYTES * 8)
        b[n++] = rand() >> 7 & 1;
    memset(bits, 0, CAPTURE_BYTES);
    for (int i = 0; i < CAPTURE_BYTES * 8; i++)
        if (b[i] ^ invert)
            bits[i / 8] |= 0x80 >> (i % 8);
}

static bool decode(RS41_Decoder_t *dec, const uint8_t onair[RS41_FRAME_LEN], int lead, int drops, bool invert, int broken)
{
    uint8_t bits[CAPTURE_BYTES];
    capture(bits, onair, lead, drops, invert, broken);
    return RS41_Decode(dec, bits, CAPTURE_BYTES * 8);
}

static int failures = 0;
#define CHECK(cond, fmt, ...) do { \
    if (!(cond)) { failures++; printf("  FAIL: " fmt "\n", ##__VA_ARGS__); } \
    else { printf("  ok:   " fmt "\n", ##__VA_ARGS__); } \
} while (0)

// Encodes a known local (east/north/up, cm/s) velocity as the ECEF vector a
// sonde sends, and checks the decoder gets the local one back.
static void test_velocity(double lat_deg, double lon_deg, double e, double n, double u)
{
    const double lat = lat_deg * M_PI / 180.0, lon = lon_deg * M_PI / 180.0;
    const double out = cos(lat) * u - sin(lat) * n;
    uint8_t onair[RS41_FRAME_LEN];
    build_test_frame(onair, "TEST0001", 1, 33, lat_deg, lon_deg, 10000.0,
                     (int16_t)lround(cos(lon) * out - sin(lon) * e),
                     (int16_t)lround(sin(lon) * out + cos(lon) * e),
                     (int16_t)lround(sin(lat) * u + cos(lat) * n), 9, 2300, 0);

    RS41_Decoder_t dec;
    RS41_Init(&dec);
    decode(&dec, onair, 100, 0, false, 0);

    const RS41_Data_t *d = &dec.data;
    const double vh = hypot(e, n);
    CHECK(fabs(d->vH_cm - vh) <= 3.0, "%.1f,%.1f: vH_cm ~= %.0f (got %d)", lat_deg, lon_deg, vh, d->vH_cm);
    CHECK(fabs(d->vV_cm - u) <= 3.0, "%.1f,%.1f: vV_cm ~= %.0f (got %d)", lat_deg, lon_deg, u, d->vV_cm);
    if (vh > 0) {
        double hdg = atan2(e, n) * 180.0 / M_PI;
        if (hdg < 0) hdg += 360.0;
        CHECK(fabs(d->heading / 10.0 - hdg) <= 0.5, "%.1f,%.1f: heading ~= %.1f (got %.1f)",
              lat_deg, lon_deg, hdg, d->heading / 10.0);
    }
}

// Dropped bits cost blocks, but must never give a wrong value.
static void test_drops(void)
{
    for (int drops = 0; drops <= 20; drops += 5) {
        int ids = 0, positions = 0, wrong = 0;
        for (int t = 0; t < 400; t++) {
            uint8_t onair[RS41_FRAME_LEN];
            build_test_frame(onair, "TEST0001", t + 1, 33, 45.0, -93.0, 10000.0, 0, 0, 0, 9, 2300, 0);
            RS41_Decoder_t dec;
            RS41_Init(&dec);
            decode(&dec, onair, rand() % 300, drops, t & 1, (t & 2) ? BROKEN_HEADER : 0);
            const RS41_Data_t *d = &dec.data;
            ids += d->valid;
            positions += d->has_pos;
            wrong += d->valid && (strcmp(d->sonde_id, "TEST0001") != 0 || d->frame_nr != t + 1);
            wrong += d->has_pos && (abs(d->lat_1e6 - 45000000) > 150 || abs(d->lon_1e6 + 93000000) > 150);
        }
        CHECK(wrong == 0, "%2d bits dropped: ID %d, ID and position %d of 400, wrong %d", drops, ids, positions, wrong);
        if (drops == 0)
            CHECK(ids == 400 && positions == 400, "nothing dropped: all read, either polarity, header or not");
    }

    int found = 0;
    for (int t = 0; t < 3000; t++) {
        uint8_t bits[CAPTURE_BYTES];
        for (int i = 0; i < CAPTURE_BYTES; i++)
            bits[i] = rand() >> 7;
        RS41_Decoder_t dec;
        RS41_Init(&dec);
        RS41_Decode(&dec, bits, CAPTURE_BYTES * 8);
        found += dec.data.crc_ok != 0;
    }
    CHECK(found == 0, "noise: nothing found in 3000 captures (got %d)", found);
}

// A position never goes with another sonde's ID.
static void test_owner(void)
{
    uint8_t a1[RS41_FRAME_LEN], a2[RS41_FRAME_LEN], b[RS41_FRAME_LEN];
    build_test_frame(a1, "SONDE00A", 1, 33, 45.00, -93.0, 10000.0, 0, 0, 0, 9, 2300, 1000);
    build_test_frame(a2, "SONDE00A", 2, 33, 45.01, -93.0, 10010.0, 0, 0, 0, 9, 2300, 2000);
    build_test_frame(b,  "SONDE00B", 7, 33, 46.00, -92.0, 20000.0, 0, 0, 0, 9, 2300, 3000);

    RS41_Decoder_t dec;
    RS41_Init(&dec);
    const RS41_Data_t *d = &dec.data;
    CHECK(!decode(&dec, a1, 50, 0, false, BROKEN_STATUS) && !d->valid && !d->has_pos, "a position before any ID is left out");
    CHECK(decode(&dec, a1, 50, 0, false, 0) && d->has_pos, "sonde A, whole");
    CHECK(decode(&dec, a2, 50, 0, false, BROKEN_STATUS) && abs(d->lat_1e6 - 45010000) < 150 && d->gps_tow_ms == 2000,
          "A again without its ID, 1 km on: taken");
    const RS41_Data_t before = *d;
    CHECK(!decode(&dec, b, 50, 0, false, BROKEN_STATUS) && d->lat_1e6 == before.lat_1e6 && d->alt_cm == before.alt_cm &&
          d->gps_tow_ms == before.gps_tow_ms && strcmp(d->sonde_id, "SONDE00A") == 0, "B without its ID: left out");
    CHECK(decode(&dec, b, 50, 0, false, 0) && strcmp(d->sonde_id, "SONDE00B") == 0 && abs(d->lat_1e6 - 46000000) < 150,
          "B, whole: B with B's position");
}

// Wrong bits, as from a weak signal, and dropped ones. With the repair most must
// come through; without it, only see that nothing is wrong.
static void test_repair(void)
{
    static const struct { int wrong_bits, drops, at_least; } T[] = {{0, 0, 400}, {5, 0, 395}, {12, 0, 380}, {0, 1, 300}, {0, 3, 200}, {60, 0, 0}};
    for (unsigned k = 0; k < sizeof(T) / sizeof(T[0]); k++) {
        int whole = 0, wrong = 0;
        for (int t = 0; t < 400; t++) {
            uint8_t onair[RS41_FRAME_LEN];
            build_test_frame(onair, "TEST0001", t + 1, 33, 45.0, -93.0, 10000.0, 0, 0, 0, 9, 2300, 0);
            add_check_bytes(onair);
            for (int i = 0; i < T[k].wrong_bits; i++)
                onair[8 + rand() % 312] ^= 1 << (rand() >> 7) % 8;
            RS41_Decoder_t dec;
            RS41_Init(&dec);
            decode(&dec, onair, rand() % 300, T[k].drops, t & 1, 0);
            const RS41_Data_t *d = &dec.data;
            whole += d->valid && d->has_pos;
            wrong += d->valid && (strcmp(d->sonde_id, "TEST0001") != 0 || d->frame_nr != t + 1);
            wrong += d->has_pos && (abs(d->lat_1e6 - 45000000) > 150 || abs(d->lon_1e6 + 93000000) > 150);
        }
#ifndef ENABLE_RS41_REPAIR
        const int at_least = 0;
#else
        const int at_least = T[k].at_least;
#endif
        CHECK(wrong == 0 && whole >= at_least, "%2d bits wrong, %d dropped: ID and position %d of 400, wrong %d",
              T[k].wrong_bits, T[k].drops, whole, wrong);
    }

    // Two frames run together: half of one, half of the other
    int mixed = 0;
    for (int t = 0; t < 600; t++) {
        uint8_t a[RS41_FRAME_LEN], b[RS41_FRAME_LEN];
        build_test_frame(a, "SONDE00A", 1, 33, 45.0, -93.0, 10000.0, 0, 0, 0, 9, 2300, 0);
        build_test_frame(b, "SONDE00B", 2, 33, 46.0, -92.0, 20000.0, 0, 0, 0, 9, 2300, 0);
        add_check_bytes(a);
        add_check_bytes(b);
        const int at = 0x65 + rand() % (0x112 - 0x65);
        memcpy(a + at, b + at, RS41_FRAME_LEN - at);
        a[0x40] ^= 1;            // no ID: the repair has to try
        RS41_Decoder_t dec;
        RS41_Init(&dec);
        decode(&dec, a, 100, 0, false, 0);
        const RS41_Data_t *d = &dec.data;
        mixed += d->valid && d->has_pos && (strcmp(d->sonde_id, "SONDE00A") == 0) != (abs(d->lat_1e6 - 45000000) < 150);
    }
    CHECK(mixed == 0, "halves of two sondes: never one's ID with the other's position (got %d)", mixed);
}

#ifdef ENABLE_RS41_TX
// The frames the radio sends: through the decoder, and against the check bytes
// worked out here.
static void test_sender(void)
{
    static const uint16_t T[] = {1, 2, 600, 3600};
    for (unsigned k = 0; k < sizeof(T) / sizeof(T[0]); k++) {
        RS41_TxData_t tx;
        uint8_t onair[RS41_FRAME_LEN], again[RS41_FRAME_LEN];
        memcpy(tx.id, "TEST00K5", 8);
        RS41_TxFlight(&tx, T[k]);
        RS41_BuildFrame(onair, &tx);
        memcpy(again, onair, sizeof(again));
        memset(again + 8, 0, 48);
        add_check_bytes(again);
        CHECK(memcmp(onair, again, sizeof(again)) == 0, "second %u: check bytes", T[k]);

        RS41_Decoder_t dec;
        RS41_Init(&dec);
        decode(&dec, onair, 100, 0, false, 0);
        const RS41_Data_t *d = &dec.data;
        // Straight on for t seconds, over a round earth
        const double t = T[k], east = 12 * t * sin(M_PI / 3), north = 12 * t * cos(M_PI / 3), up = 1000 + 5 * t;
        const double lat = 45 + north / 111132, lon = -93 + east / (111320 * cos(M_PI / 4));
        const double slack = t < 1000 ? 0.0003 : 0.005;
        CHECK(d->valid && d->has_pos && strcmp(d->sonde_id, "TEST00K5") == 0 && d->frame_nr == T[k] && d->batt_mv == 3000,
              "  ID %s, frame %u", d->sonde_id, d->frame_nr);
        CHECK(fabs(d->lat_1e6 / 1e6 - lat) < slack && fabs(d->lon_1e6 / 1e6 - lon) < slack && fabs(d->alt_cm / 100.0 - up) < (t < 1000 ? 15 : 200),
              "  at %.4f %.4f %.0f m, expected %.4f %.4f %.0f m", d->lat_1e6 / 1e6, d->lon_1e6 / 1e6, d->alt_cm / 100.0, lat, lon, up);
        CHECK(abs(d->vH_cm - 1200) < 25 && abs(d->vV_cm - 500) < 25 && abs(d->heading - 600) < 10 && d->numSV == 9,
              "  %.2f m/s to %.1f degrees, climbing %.2f m/s", d->vH_cm / 100.0, d->heading / 10.0, d->vV_cm / 100.0);
        CHECK(d->gps_week == 2451 && d->gps_tow_ms == (43200u + T[k]) * 1000u, "  GPS time");
    }
}
#endif

int main(void)
{
    const char *sonde_id = "TEST0001";
    const double lat = 45.0, lon = -93.0, alt = 10000.0;
    const int16_t vel_x = 100, vel_y = 150, vel_z = 500; // cm/s
    const uint8_t numSV = 9, batt_byte = 33;             // -> 3300 mV
    const uint16_t frame_nr = 42, gps_week = 2300;
    const uint32_t gps_tow_ms = 45296000; // -> 12:34:56

    uint8_t onair[RS41_FRAME_LEN];
    build_test_frame(onair, sonde_id, frame_nr, batt_byte, lat, lon, alt,
                      vel_x, vel_y, vel_z, numSV, gps_week, gps_tow_ms);

    RS41_Decoder_t dec;
    RS41_Init(&dec);

    const bool frame_decoded = decode(&dec, onair, 200, 0, false, 0);

    printf("\n--- frame-level ---\n");
    CHECK(frame_decoded, "RS41_Decode returned true");
    CHECK(dec.frames_received == 1, "frames_received == 1 (got %d)", (int)dec.frames_received);
    CHECK(dec.frames_crc_ok == 1, "frames_crc_ok == 1 (got %d)", (int)dec.frames_crc_ok);

    const RS41_Data_t *d = &dec.data;
    printf("\n--- decoded fields vs. what we encoded ---\n");
    CHECK(d->valid, "data.valid == true");
    CHECK(d->crc_ok & RS41_CRC_STATUS, "STATUS block CRC passed");
    CHECK(d->crc_ok & RS41_CRC_GPS1, "GPS_INFO block CRC passed");
    CHECK(d->crc_ok & RS41_CRC_GPS3, "GPS_POS block CRC passed");
    CHECK(strcmp(d->sonde_id, sonde_id) == 0, "sonde_id == \"%s\" (got \"%s\")", sonde_id, d->sonde_id);
    CHECK(d->frame_nr == frame_nr, "frame_nr == %u (got %u)", frame_nr, d->frame_nr);
    CHECK(d->batt_mv == (uint16_t)batt_byte * 100, "batt_mv == %u (got %u)", (unsigned)batt_byte * 100, d->batt_mv);
    CHECK(d->numSV == numSV, "numSV == %u (got %u)", numSV, d->numSV);
    CHECK(d->gps_week == gps_week, "gps_week == %u (got %u)", gps_week, d->gps_week);
    CHECK(d->gps_tow_ms == gps_tow_ms, "gps_tow_ms == %u (got %u)", gps_tow_ms, d->gps_tow_ms);
    CHECK(d->gps_hour == 12 && d->gps_min == 34 && d->gps_sec == 56,
          "gps time == 12:34:56 (got %02u:%02u:%02u)", d->gps_hour, d->gps_min, d->gps_sec);

    // lat/lon/alt go through the firmware's own fixed-point/CORDIC ECEF->LLA
    // (rs41_ecef_to_lla) on the way back out, which the code's own comments
    // document as sub-meter/sub-10cm accurate vs. the float math it replaced -
    // so this tolerance is checking that conversion, not just field plumbing.
    double got_lat = d->lat_1e6 / 1e6, got_lon = d->lon_1e6 / 1e6, got_alt = d->alt_cm / 100.0;
    CHECK(fabs(got_lat - lat) < 0.0001, "lat ~= %.4f (got %.6f, diff %.6f deg)", lat, got_lat, got_lat - lat);
    CHECK(fabs(got_lon - lon) < 0.0001, "lon ~= %.4f (got %.6f, diff %.6f deg)", lon, got_lon, got_lon - lon);
    CHECK(fabs(got_alt - alt) < 1.0, "alt ~= %.2fm (got %.2fm, diff %.2fm)", alt, got_alt, got_alt - alt);

    printf("\n--- velocity (ECEF on air -> local horizontal/vertical/heading) ---\n");
    test_velocity(45.0, -93.0, 0, 0, 500);        // straight up: no horizontal speed
    test_velocity(40.4, -3.7, 1200, -900, 500);
    test_velocity(-33.9, 151.2, -2500, 100, -1500);
    test_velocity(0.0, 0.0, 300, 400, 500);
    test_velocity(69.6, 18.9, -6000, -4000, 550);

    printf("\n--- dropped bits, noise ---\n");
    test_drops();

    printf("\n--- repair ---\n");
    test_repair();

#ifdef ENABLE_RS41_TX
    printf("\n--- sending ---\n");
    test_sender();
#endif

    printf("\n--- whose position ---\n");
    test_owner();

    printf("\n%s (%d check%s failed)\n", failures == 0 ? "PASS" : "FAIL",
           failures, failures == 1 ? "" : "s");
    return failures == 0 ? 0 : 1;
}
