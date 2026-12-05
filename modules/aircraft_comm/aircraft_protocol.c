/**
 * @file aircraft_protocol.c
 * @brief 纯协议层实现: CRC16-CCITT / 帧编码 / 逐字节流式解析(含重同步).
 */
#include "aircraft_protocol.h"

#include <string.h>

uint16_t AircraftCrc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    while (len--)
    {
        crc ^= (uint16_t)(*data++) << 8;
        for (uint8_t i = 0; i < 8u; i++)
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
    }
    return crc;
}

uint16_t AircraftProtocolEncode(uint8_t *out, uint8_t type, uint16_t seq,
                                const void *payload, uint16_t len)
{
    if (out == NULL || len > AIR_MAX_PAYLOAD || (len > 0u && payload == NULL))
        return 0;

    out[0] = AIR_FRAME_SOF;
    out[1] = AIR_PROTOCOL_VERSION;
    out[2] = type;
    out[3] = (uint8_t)(seq & 0xFFu);
    out[4] = (uint8_t)(seq >> 8);
    out[5] = (uint8_t)(len & 0xFFu);
    out[6] = (uint8_t)(len >> 8);
    if (len > 0u)
        memcpy(&out[AIR_HEADER_LEN], payload, len);

    uint16_t crc = AircraftCrc16(&out[1], (uint16_t)(6u + len));
    out[AIR_HEADER_LEN + len]     = (uint8_t)(crc & 0xFFu);
    out[AIR_HEADER_LEN + len + 1] = (uint8_t)(crc >> 8);

    return (uint16_t)(AIR_HEADER_LEN + len + AIR_CRC_LEN);
}

static void parser_shift(AircraftFrameParser_t *p, uint16_t n)
{
    if (n >= p->idx)
    {
        p->idx = 0;
        return;
    }
    memmove(p->buf, p->buf + n, (size_t)(p->idx - n));
    p->idx = (uint16_t)(p->idx - n);
}

void AircraftParserInit(AircraftFrameParser_t *p, AircraftFrameCallback_t cb, void *ctx)
{
    if (p == NULL)
        return;
    p->idx = 0;
    p->cb = cb;
    p->ctx = ctx;
    p->on_error = NULL;
    p->err_ctx = NULL;
}

void AircraftParserSetErrorCallback(AircraftFrameParser_t *p, AircraftParserErrorCallback_t on_error, void *ctx)
{
    if (p == NULL)
        return;
    p->on_error = on_error;
    p->err_ctx = ctx;
}

static void parser_error(AircraftFrameParser_t *p, uint8_t reason)
{
    if (p->on_error != NULL)
        p->on_error(p->err_ctx, reason);
}

void AircraftParserFeedByte(AircraftFrameParser_t *p, uint8_t byte)
{
    if (p == NULL)
        return;

    if (p->idx >= AIR_MAX_FRAME)
        parser_shift(p, 1);

    p->buf[p->idx++] = byte;

    for (;;)
    {
        if (p->idx == 0)
            return;
        if (p->buf[0] != AIR_FRAME_SOF)
        {
            parser_shift(p, 1);
            continue;
        }
        if (p->idx < AIR_HEADER_LEN)
            return;
        if (p->buf[1] != AIR_PROTOCOL_VERSION)
        {
            parser_error(p, AIR_PARSE_ERR_VERSION);
            parser_shift(p, 1);
            continue;
        }

        uint16_t plen = (uint16_t)p->buf[5] | ((uint16_t)p->buf[6] << 8);
        if (plen > AIR_MAX_PAYLOAD)
        {
            parser_error(p, AIR_PARSE_ERR_LENGTH);
            parser_shift(p, 1);
            continue;
        }

        uint16_t need = (uint16_t)(AIR_HEADER_LEN + plen + AIR_CRC_LEN);
        if (p->idx < need)
            return;

        uint16_t crc_rx = (uint16_t)p->buf[need - 2] | ((uint16_t)p->buf[need - 1] << 8);
        if (AircraftCrc16(&p->buf[1], (uint16_t)(6u + plen)) != crc_rx)
        {
            parser_error(p, AIR_PARSE_ERR_CRC);
            parser_shift(p, 1);
            continue;
        }

        uint16_t seq = (uint16_t)p->buf[3] | ((uint16_t)p->buf[4] << 8);
        if (p->cb != NULL)
            p->cb(p->ctx, p->buf[2], seq, &p->buf[AIR_HEADER_LEN], plen);

        parser_shift(p, need);
    }
}

void AircraftParserFeed(AircraftFrameParser_t *p, const uint8_t *data, uint16_t len)
{
    if (p == NULL || data == NULL)
        return;
    for (uint16_t i = 0; i < len; i++)
        AircraftParserFeedByte(p, data[i]);
}
