#include "s288_protocol.h"
#include "s288_crc32.h"

#define S288_SATURATE(_IN, _MIN, _MAX) \
  do {                                 \
    if ((_IN) < (_MIN))                \
      (_IN) = (_MIN);                  \
    else if ((_IN) > (_MAX))           \
      (_IN) = (_MAX);                  \
  } while (0)

void S288Proto_Pack(S288Cmd_t *motor_s)
{
  motor_s->motor_send_data.head[0] = 0xFEU;
  motor_s->motor_send_data.head[1] = 0xEEU;
  motor_s->motor_send_data.res = 0U;

  S288_SATURATE(motor_s->id, 0U, 15U);
  S288_SATURATE(motor_s->mode, 0U, 1U);
  S288_SATURATE(motor_s->timeout, 0U, 1U);
  S288_SATURATE(motor_s->Kp, 0.0f, 2128.523254f);
  S288_SATURATE(motor_s->Kd, 0.0f, 21.285233f);
  S288_SATURATE(motor_s->outputTor, -36.9093f, 36.908174f);
  S288_SATURATE(motor_s->outputSpd, -278.90143f, 278.90143f);
  S288_SATURATE(motor_s->outputPos, -1428.018898f, 1428.018898f);

  motor_s->motor_send_data.mode.id = (uint8_t)motor_s->id;
  motor_s->motor_send_data.mode.status = (uint8_t)motor_s->mode;
  motor_s->motor_send_data.mode.timeout = (uint8_t)motor_s->timeout;
  motor_s->motor_send_data.comd.k_pos =
      (int16_t)(motor_s->Kp / (S288_RATIO * S288_RATIO) * 1280000.0f);
  motor_s->motor_send_data.comd.k_spd =
      (int16_t)(motor_s->Kd / (S288_RATIO * S288_RATIO) * 128000000.0f);
  motor_s->motor_send_data.comd.pos_des =
      (int32_t)(motor_s->outputPos * S288_RATIO * 32768.0f / S288_PI / 2.0f);
  motor_s->motor_send_data.comd.spd_des =
      (int16_t)(motor_s->outputSpd * S288_RATIO * 2.560f / S288_PI / 2.0f);
  motor_s->motor_send_data.comd.tor_des = (int16_t)(motor_s->outputTor / S288_RATIO * 256000.0f);
  motor_s->motor_send_data.CRC32 =
      s288_crc32_lookup((const uint8_t *)&motor_s->motor_send_data, sizeof(S288ControlData_t) - 4U);
}

void S288Proto_Unpack(S288Data_t *motor_r)
{
  if (motor_r->rxlen != (sizeof(motor_r->motor_recv_data) - 2U)) {
    motor_r->correct = 0;
    return;
  }
  if (motor_r->motor_recv_data.head[0] != 0xFCU || motor_r->motor_recv_data.head[1] != 0xEEU) {
    motor_r->correct = 0;
    return;
  }
  if (motor_r->motor_recv_data.CRC32 !=
      s288_crc32_lookup((const uint8_t *)&motor_r->motor_recv_data.mode,
                        sizeof(motor_r->motor_recv_data) - 8U)) {
    motor_r->correct = 0;
    return;
  }
  motor_r->motor_id = motor_r->motor_recv_data.mode.id;
  motor_r->mode = motor_r->motor_recv_data.mode.status;
  motor_r->timeout = motor_r->motor_recv_data.mode.timeout;
  motor_r->Temp = motor_r->motor_recv_data.fbk.temp;
  motor_r->sensor = motor_r->motor_recv_data.fbk.sensor;
  motor_r->vol = (float)motor_r->motor_recv_data.fbk.vol / 2.0f;
  motor_r->MError = motor_r->motor_recv_data.fbk.MError;
  motor_r->MWarn = motor_r->motor_recv_data.fbk.ExFlag;
  motor_r->ExPos = 2.0f * S288_PI * ((float)motor_r->motor_recv_data.fbk.OutPos) / 8192.0f;
  motor_r->outputSpd = ((float)motor_r->motor_recv_data.fbk.speed / 2.56f) * 2.0f * S288_PI / S288_RATIO;
  motor_r->outputTor = ((float)motor_r->motor_recv_data.fbk.torque) / 256000.0f * S288_RATIO;
  motor_r->outputPos = 2.0f * S288_PI * ((float)motor_r->motor_recv_data.fbk.pos) / 32768.0f / S288_RATIO;
  motor_r->correct = 1;
}
