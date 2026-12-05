#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "aircraft_protocol.h"

static int failures;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

static const uint8_t MA_BODY[] = {0x01,0x81,0x01,0x00,0x06,0x00,0x34,0x12,0x01,0x01,0x01,0x02};
static const uint8_t MA_FRAME[] = {0xA5,0x01,0x81,0x01,0x00,0x06,0x00,0x34,0x12,0x01,0x01,0x01,0x02,0xE2,0x02};

static void test_crc_vector(void) {
    CHECK(AircraftCrc16(MA_BODY, sizeof MA_BODY) == 0x02E2);
}

static void test_struct_sizes(void) {
    CHECK(sizeof(Aircraft_DroneStatus_s) == 7);
    CHECK(sizeof(Aircraft_MissionReport_s) == 7);
    CHECK(sizeof(Aircraft_MissionAck_s) == 5);
    CHECK(sizeof(Aircraft_MissionAssign_s) == 6);
    CHECK(sizeof(Aircraft_PushOutCmd_s) == 3);
    CHECK(sizeof(Aircraft_Ack_s) == 5);
}

static void test_encode_mission_assign(void) {
    Aircraft_MissionAssign_s ma = {0};
    ma.mission_id = 0x1234; ma.drone_id = 1;
    ma.target_pos = AIR_TARGET_B; ma.target_part = AIR_PART_MIDDLE; ma.hit_count = 2;
    uint8_t out[AIR_MAX_FRAME];
    uint16_t n = AircraftProtocolEncode(out, AIR_MSG_MISSION_ASSIGN, 1, &ma, sizeof ma);
    CHECK(n == sizeof MA_FRAME);
    CHECK(memcmp(out, MA_FRAME, sizeof MA_FRAME) == 0);
}

typedef struct { int count; uint8_t type; uint16_t seq; uint8_t payload[AIR_MAX_PAYLOAD]; uint16_t len; } Capture;
static void on_frame(void *ctx, uint8_t type, uint16_t seq, const uint8_t *payload, uint16_t len) {
    Capture *c = (Capture *)ctx;
    c->count++; c->type = type; c->seq = seq; c->len = len;
    if (len <= AIR_MAX_PAYLOAD) memcpy(c->payload, payload, len);
}
static void feed(AircraftFrameParser_t *p, const uint8_t *d, uint16_t n) { AircraftParserFeed(p, d, n); }

static void test_parser_single_frame(void) {
    AircraftFrameParser_t p; Capture c = {0};
    AircraftParserInit(&p, on_frame, &c);
    feed(&p, MA_FRAME, sizeof MA_FRAME);
    CHECK(c.count == 1); CHECK(c.type == AIR_MSG_MISSION_ASSIGN); CHECK(c.seq == 1);
    CHECK(c.len == 6); CHECK(memcmp(c.payload, &MA_FRAME[7], 6) == 0);
}
static void test_bad_crc(void) {
    uint8_t bad[sizeof MA_FRAME]; memcpy(bad, MA_FRAME, sizeof bad); bad[sizeof bad - 1] ^= 0xFF;
    AircraftFrameParser_t p; Capture c = {0};
    AircraftParserInit(&p, on_frame, &c);
    feed(&p, bad, sizeof bad);
    CHECK(c.count == 0);
}
static void test_bad_version(void) {
    uint8_t bad[sizeof MA_FRAME]; memcpy(bad, MA_FRAME, sizeof bad); bad[1] = 0x02;
    AircraftFrameParser_t p; Capture c = {0};
    AircraftParserInit(&p, on_frame, &c);
    feed(&p, bad, sizeof bad);
    CHECK(c.count == 0);
}
static void test_resync(void) {
    const uint8_t junk[] = {0x00,0x11,0xA5,0x00};
    AircraftFrameParser_t p; Capture c = {0};
    AircraftParserInit(&p, on_frame, &c);
    feed(&p, junk, sizeof junk);
    feed(&p, MA_FRAME, sizeof MA_FRAME);
    CHECK(c.count == 1); CHECK(c.type == AIR_MSG_MISSION_ASSIGN);
}
static void test_two_frames_in_one_feed(void) {
    uint8_t both[2 * sizeof MA_FRAME];
    memcpy(both, MA_FRAME, sizeof MA_FRAME);
    memcpy(both + sizeof MA_FRAME, MA_FRAME, sizeof MA_FRAME);
    AircraftFrameParser_t p; Capture c = {0};
    AircraftParserInit(&p, on_frame, &c);
    feed(&p, both, sizeof both);
    CHECK(c.count == 2);
}

static int err_count;
static uint8_t err_reason;
static void on_error(void *ctx, uint8_t reason) { (void)ctx; err_count++; err_reason = reason; }

static void test_error_crc(void) {
    uint8_t bad[sizeof MA_FRAME]; memcpy(bad, MA_FRAME, sizeof bad); bad[sizeof bad - 1] ^= 0xFF;
    AircraftFrameParser_t p; Capture c = {0};
    err_count = 0; err_reason = 0xFF;
    AircraftParserInit(&p, on_frame, &c);
    AircraftParserSetErrorCallback(&p, on_error, NULL);
    feed(&p, bad, sizeof bad);
    CHECK(c.count == 0); CHECK(err_count == 1); CHECK(err_reason == AIR_PARSE_ERR_CRC);
}
static void test_error_version(void) {
    uint8_t bad[sizeof MA_FRAME]; memcpy(bad, MA_FRAME, sizeof bad); bad[1] = 0x02;
    AircraftFrameParser_t p; Capture c = {0};
    err_count = 0; err_reason = 0xFF;
    AircraftParserInit(&p, on_frame, &c);
    AircraftParserSetErrorCallback(&p, on_error, NULL);
    feed(&p, bad, sizeof bad);
    CHECK(c.count == 0); CHECK(err_count == 1); CHECK(err_reason == AIR_PARSE_ERR_VERSION);
}
static void test_error_length(void) {
    uint8_t bad[sizeof MA_FRAME]; memcpy(bad, MA_FRAME, sizeof bad); bad[5] = 97; bad[6] = 0;
    AircraftFrameParser_t p; Capture c = {0};
    err_count = 0; err_reason = 0xFF;
    AircraftParserInit(&p, on_frame, &c);
    AircraftParserSetErrorCallback(&p, on_error, NULL);
    feed(&p, bad, sizeof bad);
    CHECK(c.count == 0); CHECK(err_count == 1); CHECK(err_reason == AIR_PARSE_ERR_LENGTH);
}

int main(void) {
    test_crc_vector(); test_struct_sizes(); test_encode_mission_assign();
    test_parser_single_frame(); test_bad_crc(); test_bad_version();
    test_resync(); test_two_frames_in_one_feed();
    test_error_crc(); test_error_version(); test_error_length();
    if (failures) { printf("%d failure(s)\n", failures); return 1; }
    printf("all aircraft_protocol tests passed\n");
    return 0;
}
