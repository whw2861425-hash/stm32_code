#ifndef STM32_PROTOCOL_H
#define STM32_PROTOCOL_H
#include <stddef.h>
#include <stdint.h>
#include "app_config.h"
#define PROTO_HEADER0 0xAAU
#define PROTO_HEADER1 0x55U
#define PROTO_TYPE_MOTION 0x10U
#define PROTO_TYPE_STATE 0x11U
#define PROTO_TYPE_NAV_COMMAND 0x12U
#define PROTO_TYPE_NAV_STATE 0x13U
#define PROTO_TYPE_START 0x14U
#define PROTO_START_PAYLOAD_SIZE 3U
#define PROTO_START_FRAME_SIZE (PROTO_START_PAYLOAD_SIZE + 6U)
#define PROTO_MAX_PAYLOAD 64U
#define PROTO_MAX_FRAME (PROTO_MAX_PAYLOAD + 6U)
#define PROTO_MOTION_PAYLOAD_SIZE 12U
#define PROTO_STATE_V3_PAYLOAD_SIZE 21U
#define PROTO_STATE_PAYLOAD_SIZE 27U
#define PROTO_MOTION_FRAME_SIZE (PROTO_MOTION_PAYLOAD_SIZE + 6U)
#define PROTO_STATE_FRAME_SIZE (PROTO_STATE_PAYLOAD_SIZE + 6U)
#define PROTO_NAV_COMMAND_PAYLOAD_SIZE 25U
#define PROTO_NAV_STATE_PAYLOAD_SIZE 43U
#define PROTO_NAV_STATE_FRAME_SIZE (PROTO_NAV_STATE_PAYLOAD_SIZE + 6U)
#define PROTO_SPEED_LIMIT 30000
#define PROTO_GIMBAL_MAX_DEG 300
#define PROTO_SERVO_CDEG_UNKNOWN ((int16_t)0x7FFF)
enum { PROTO_STOP = 0, PROTO_NAV = 1 };
enum { PROTO_HOLD = 0, PROTO_UP = 1, PROTO_DOWN = 2 };
enum { PROTO_MECH_HOLD = 0, PROTO_CLOSE = 1, PROTO_OPEN = 2 };
enum { PROTO_NAV_READY = 1, PROTO_NAV_STILL = 2 };
enum { PROTO_NAV_ARM = 1, PROTO_NAV_ACTUATORS = 2 };
#pragma pack(push, 1)
typedef struct {
  uint8_t seq, mode;
  int16_t v_y_mm_s; /* Forward positive. */
  int16_t v_x_mm_s; /* Right positive; differs from odometry y. */
  int16_t omega_mrad_s;
  uint8_t servo, mech;
  int16_t gimbal_deg; /* 0..300 deg; 150 = reset/home center. */
} proto_motion_t;
typedef struct {
  uint8_t seq;
  int32_t x_mm, y_mm, yaw_cdeg;
  int16_t v_y_mm_s, v_x_mm_s, omega_mrad_s;
  uint16_t voltage_mv;
  uint32_t stamp_ms;
  int16_t servo_cdeg; /* Rear servo angle in 0.01 deg; 0x7FFF = unknown. */
} proto_state_t;
#pragma pack(pop)
_Static_assert(sizeof(proto_motion_t) == PROTO_MOTION_PAYLOAD_SIZE, "motion payload size");
_Static_assert(sizeof(proto_state_t) == PROTO_STATE_PAYLOAD_SIZE, "v4 state payload size");
_Static_assert(offsetof(proto_motion_t, v_x_mm_s) == 4 && offsetof(proto_motion_t, servo) == 8 &&
                   offsetof(proto_motion_t, gimbal_deg) == 10,
               "motion field offsets");
_Static_assert(offsetof(proto_state_t, x_mm) == 1 && offsetof(proto_state_t, v_x_mm_s) == 15 &&
                   offsetof(proto_state_t, voltage_mv) == 19 &&
                   offsetof(proto_state_t, stamp_ms) == 21 &&
                   offsetof(proto_state_t, servo_cdeg) == 25,
               "v4 state field offsets");
typedef struct {
  uint8_t bytes[PROTO_MAX_FRAME];
  uint8_t used;
  uint32_t started_ms, crc_errors, length_errors, partial_timeouts, frames;
} ProtoParser;
typedef struct {
  uint32_t session, epoch, stamp_ms;
  uint8_t flags;
} ProtoNavCommand;
typedef struct {
  uint32_t session, epoch, stamp_ms, odom_flags, faults;
  uint8_t status, mode;
} ProtoNavState;
typedef void (*ProtoFrameHandler)(uint8_t type, const uint8_t *payload, uint8_t length,
                                  void *context);
uint16_t proto_crc16(const uint8_t *data, uint16_t length);
void Proto_Reset(ProtoParser *parser);
void Proto_Poll(ProtoParser *parser, uint32_t now_ms);
void Proto_Feed(ProtoParser *parser, const uint8_t *data, size_t length, uint32_t now_ms,
                ProtoFrameHandler handler, void *context);
int Proto_DecodeMotion(const uint8_t *payload, uint8_t length, proto_motion_t *out);
int Proto_DecodeNavCommand(const uint8_t *payload, uint8_t length, proto_motion_t *motion,
                           ProtoNavCommand *nav);
/* Explicit little-endian encoding; independent of host endianness/alignment. */
size_t Proto_EncodeStart(uint8_t seq, uint8_t keys, uint8_t dip, uint8_t out[PROTO_START_FRAME_SIZE]);
size_t Proto_EncodeState(const proto_state_t *state, uint8_t frame[PROTO_STATE_FRAME_SIZE]);
size_t Proto_EncodeNavState(const proto_state_t *state, const ProtoNavState *nav,
                            uint8_t frame[PROTO_NAV_STATE_FRAME_SIZE]);
#endif
