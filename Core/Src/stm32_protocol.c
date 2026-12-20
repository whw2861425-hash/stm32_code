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
static int valid_speed(int16_t speed)
{
  return speed >= -PROTO_SPEED_LIMIT && speed <= PROTO_SPEED_LIMIT;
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
  m->gimbal_deg = read16(p + 10);
  if (m->mode > PROTO_NAV || m->servo > PROTO_DOWN || m->mech > PROTO_OPEN ||
      m->gimbal_deg < 0 || m->gimbal_deg > PROTO_GIMBAL_MAX_DEG)
    return 0;
  if (m->mode == PROTO_STOP) {
    m->v_y_mm_s = m->v_x_mm_s = m->omega_mrad_s = 0;
    return 1;
  }
  return valid_speed(m->v_y_mm_s) && valid_speed(m->v_x_mm_s) && valid_speed(m->omega_mrad_s);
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
static uint32_t read32(const uint8_t *p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}
int Proto_DecodeNavCommand(const uint8_t *p, uint8_t n, proto_motion_t *m,
                           ProtoNavCommand *nav)
{
  if (!nav || n != PROTO_NAV_COMMAND_PAYLOAD_SIZE ||
      !Proto_DecodeMotion(p, PROTO_MOTION_PAYLOAD_SIZE, m))
    return 0;
  *nav = (ProtoNavCommand){read32(p + PROTO_MOTION_PAYLOAD_SIZE),
                           read32(p + PROTO_MOTION_PAYLOAD_SIZE + 4U),
                           read32(p + PROTO_MOTION_PAYLOAD_SIZE + 8U),
                           p[PROTO_MOTION_PAYLOAD_SIZE + 12U]};
  return nav->flags <= PROTO_NAV_ACTUATORS &&
         (nav->flags != PROTO_NAV_ARM || (m->mode == PROTO_STOP && nav->session));
}
static void finish_frame(uint8_t *p, uint8_t type, uint8_t size)
{
  p[0] = PROTO_HEADER0;
  p[1] = PROTO_HEADER1;
  p[2] = type;
  p[3] = size;
  write16(p + size + 4U, proto_crc16(p + 2, size + 2U));
}
size_t Proto_EncodeStart(uint8_t seq, uint8_t keys, uint8_t dip, uint8_t p[PROTO_START_FRAME_SIZE])
{
  if (!p || !keys || keys > 3U || dip > 15U)
    return 0;
  p[4] = seq;
  p[5] = keys;
  p[6] = dip;
  finish_frame(p, PROTO_TYPE_START, PROTO_START_PAYLOAD_SIZE);
  return PROTO_START_FRAME_SIZE;
}
static void encode_state_base(const proto_state_t *s, uint8_t *p)
{
  p[0] = s->seq;
  write32(p + 1, (uint32_t)s->x_mm);
  write32(p + 5, (uint32_t)s->y_mm);
  write32(p + 9, (uint32_t)s->yaw_cdeg);
  write16(p + 13, (uint16_t)s->v_y_mm_s);
  write16(p + 15, (uint16_t)s->v_x_mm_s);
  write16(p + 17, (uint16_t)s->omega_mrad_s);
  write16(p + 19, s->voltage_mv);
}
size_t Proto_EncodeState(const proto_state_t *s, uint8_t p[PROTO_STATE_FRAME_SIZE])
{
  if (!s || !p)
    return 0;
  encode_state_base(s, p + 4);
  write32(p + 4 + 21U, s->stamp_ms);
  write16(p + 4 + 25U, (uint16_t)s->servo_cdeg);
  finish_frame(p, PROTO_TYPE_STATE, PROTO_STATE_PAYLOAD_SIZE);
  return PROTO_STATE_FRAME_SIZE;
}
size_t Proto_EncodeNavState(const proto_state_t *s, const ProtoNavState *nav,
                            uint8_t p[PROTO_NAV_STATE_FRAME_SIZE])
{
  if (!s || !nav || !p)
    return 0;
  encode_state_base(s, p + 4);
  uint8_t *extension = p + 4 + PROTO_STATE_V3_PAYLOAD_SIZE;
  write32(extension, nav->session);
  write32(extension + 4, nav->epoch);
  write32(extension + 8, nav->stamp_ms);
  write32(extension + 12, nav->odom_flags);
  write32(extension + 16, nav->faults);
  extension[20] = nav->status;
  extension[21] = nav->mode;
  finish_frame(p, PROTO_TYPE_NAV_STATE, PROTO_NAV_STATE_PAYLOAD_SIZE);
  return PROTO_NAV_STATE_FRAME_SIZE;
}
