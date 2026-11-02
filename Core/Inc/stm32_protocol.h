#ifndef STM32_PROTOCOL_H
#define STM32_PROTOCOL_H
#include <stddef.h>
#include <stdint.h>
#include "app_config.h"
#define PROTO_HEADER0 0xAAU
#define PROTO_HEADER1 0x55U
#define PROTO_TYPE_MOTION 0x10U
#define PROTO_TYPE_STATE 0x11U
#define PROTO_MAX_PAYLOAD 64U
#define PROTO_MAX_FRAME (PROTO_MAX_PAYLOAD + 6U)
#define PROTO_MOTION_PAYLOAD_SIZE 10U
#define PROTO_STATE_PAYLOAD_SIZE 23U
enum { PROTO_STOP = 0, PROTO_NAV = 1, PROTO_ALIGN = 2, PROTO_PUSH = 3 };
enum { PROTO_HOLD = 0, PROTO_UP = 1, PROTO_DOWN = 2 };
enum { PROTO_MECH_HOLD = 0, PROTO_OPEN = 1, PROTO_CLOSE = 2 };
#pragma pack(push, 1)
typedef struct {
  uint8_t seq, mode;
  int16_t v_y_mm_s; /* Forward positive. */
  int16_t v_x_mm_s; /* Right positive; differs from odometry y. */
  int16_t omega_mrad_s;
  uint8_t servo, mech;
} proto_motion_t;
typedef struct {
  uint8_t seq, mode;
  int32_t x_mm, y_mm, yaw_cdeg;
  int16_t v_y_mm_s, v_x_mm_s, omega_mrad_s;
  uint8_t flags;
  uint16_t voltage_mv;
} proto_state_t;
#pragma pack(pop)
_Static_assert(sizeof(proto_motion_t) == 10, "motion payload must be 10 bytes");
_Static_assert(sizeof(proto_state_t) == 23, "state payload must be 23 bytes");
_Static_assert(offsetof(proto_motion_t, v_x_mm_s) == 4 && offsetof(proto_motion_t, servo) == 8,
               "v2 motion field offsets");
_Static_assert(offsetof(proto_state_t, v_x_mm_s) == 16 && offsetof(proto_state_t, flags) == 20 &&
                   offsetof(proto_state_t, voltage_mv) == 21,
               "v2 state field offsets");
typedef struct {
  uint8_t bytes[PROTO_MAX_FRAME];
  uint8_t used;
  uint32_t started_ms, crc_errors, length_errors, partial_timeouts, frames;
} ProtoParser;
typedef void (*ProtoFrameHandler)(uint8_t type, const uint8_t *payload, uint8_t length,
                                  void *context);
uint16_t proto_crc16(const uint8_t *data, uint16_t length);
void Proto_Reset(ProtoParser *parser);
void Proto_Poll(ProtoParser *parser, uint32_t now_ms);
void Proto_Feed(ProtoParser *parser, const uint8_t *data, size_t length, uint32_t now_ms,
                ProtoFrameHandler handler, void *context);
int Proto_DecodeMotion(const uint8_t *payload, uint8_t length, proto_motion_t *out);
/* Explicit little-endian encoding; independent of host endianness/alignment. */
size_t Proto_EncodeState(const proto_state_t *state, uint8_t frame[29]);
#endif
