#include "stm32_protocol.h"
#include <string.h>
uint16_t proto_crc16(const uint8_t *p, uint16_t n)
{
  uint16_t crc = 0xFFFFU;
  for (uint16_t i = 0; i < n; ++i) {
    crc ^= p[i];
    for (uint8_t b = 0; b < 8; ++b)
      crc = (uint16_t)((crc & 1U) ? (crc >> 1) ^ 0xA001U : crc >> 1);
  }
  return crc;
}
void Proto_Reset(ProtoParser *p)
{
  p->used = 0;
}
void Proto_Poll(ProtoParser *p, uint32_t now)
{
  if (p->used && (uint32_t)(now - p->started_ms) >= PROTO_PARTIAL_TIMEOUT_MS) {
    p->used = 0;
    ++p->partial_timeouts;
  }
}
static void discard(ProtoParser *p, uint8_t n)
{
  p->used = (uint8_t)(p->used - n);
  memmove(p->bytes, p->bytes + n, p->used);
}
void Proto_Feed(ProtoParser *p, const uint8_t *data, size_t n, uint32_t now,
                ProtoFrameHandler handler, void *context)
{
  if (!p || !data)
    return;
  Proto_Poll(p, now);
  for (size_t i = 0; i < n; ++i) {
    if (!p->used)
      p->started_ms = now;
    if (p->used == PROTO_MAX_FRAME)
      discard(p, 1);
    p->bytes[p->used++] = data[i];
    for (;;) {
      if (p->used && p->bytes[0] != PROTO_HEADER0) {
        discard(p, 1);
        continue;
      }
      if (p->used < 2)
        break;
      if (p->bytes[1] != PROTO_HEADER1) {
        discard(p, 1);
        continue;
      }
      if (p->used < 4)
        break;
      uint8_t len = p->bytes[3];
      if (len > PROTO_MAX_PAYLOAD) {
        ++p->length_errors;
        discard(p, 1);
        continue;
      }
      uint8_t total = (uint8_t)(len + 6U);
      if (p->used < total)
        break;
      uint16_t expected = (uint16_t)(p->bytes[total - 2U] | ((uint16_t)p->bytes[total - 1U] << 8));
      if (proto_crc16(p->bytes + 2, (uint16_t)(len + 2U)) != expected) {
        ++p->crc_errors;
        discard(p, 1);
        continue;
      }
      ++p->frames;
      if (handler)
        handler(p->bytes[2], p->bytes + 4, len, context);
      discard(p, total);
      if (p->used)
        p->started_ms = now;
    }
  }
}
static int16_t read16(const uint8_t *p)
{
  uint16_t u = (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
  return (int16_t)(u <= INT16_MAX ? (int32_t)u : (int32_t)u - 65536);
}
int Proto_DecodeMotion(const uint8_t *p, uint8_t n, proto_motion_t *m)
{
  if (!p || !m || n != PROTO_MOTION_PAYLOAD_SIZE)
    return 0;
  m->seq = p[0];
  m->mode = p[1];
  m->v_y_mm_s = read16(p + 2);
  m->v_x_mm_s = read16(p + 4);
  m->omega_mrad_s = read16(p + 6);
  m->servo = p[8];
  m->mech = p[9];
  return m->mode <= PROTO_PUSH && m->servo <= PROTO_DOWN && m->mech <= PROTO_CLOSE;
}
static void write16(uint8_t *p, uint16_t u)
{
  p[0] = (uint8_t)u;
  p[1] = (uint8_t)(u >> 8);
}
static void write32(uint8_t *p, uint32_t u)
{
  for (unsigned i = 0; i < 4; ++i)
    p[i] = (uint8_t)(u >> (8U * i));
}
size_t Proto_EncodeState(const proto_state_t *s, uint8_t p[29])
{
  if (!s || !p)
    return 0;
  p[0] = PROTO_HEADER0;
  p[1] = PROTO_HEADER1;
  p[2] = PROTO_TYPE_STATE;
  p[3] = PROTO_STATE_PAYLOAD_SIZE;
  p[4] = s->seq;
  p[5] = s->mode;
  write32(p + 6, (uint32_t)s->x_mm);
  write32(p + 10, (uint32_t)s->y_mm);
  write32(p + 14, (uint32_t)s->yaw_cdeg);
  write16(p + 18, (uint16_t)s->v_y_mm_s);
  write16(p + 20, (uint16_t)s->v_x_mm_s);
  write16(p + 22, (uint16_t)s->omega_mrad_s);
  p[24] = (uint8_t)(s->flags & 3U);
  write16(p + 25, s->voltage_mv);
  write16(p + 27, proto_crc16(p + 2, 25U));
  return 29U;
}
