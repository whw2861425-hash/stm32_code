#ifndef S288_PROTOCOL_H
#define S288_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#pragma pack(push, 1)
typedef struct {
  uint8_t id : 4;
  uint8_t status : 3;
  uint8_t timeout : 1;
} S288Mode_t;

typedef struct {
  int16_t tor_des;
  int16_t spd_des;
  int32_t pos_des;
  int16_t k_pos;
  int16_t k_spd;
} S288Comd_t;

typedef struct {
  int8_t temp;
  uint8_t sensor;
  uint8_t vol;
  int16_t torque;
  int16_t speed;
  int32_t pos;
  uint32_t MError;
  uint16_t OutPos : 13;
  uint16_t ExFlag : 3;
  uint8_t ExSensor2;
  uint8_t ExCom;
} S288Fbk_t;

typedef struct {
  uint8_t head[2];
  S288Mode_t mode;
  uint8_t res;
  S288Comd_t comd;
  uint32_t CRC32;
} S288ControlData_t;

typedef struct {
  uint8_t NoUse[2];
  uint8_t head[2];
  S288Mode_t mode;
  S288Fbk_t fbk;
  uint32_t CRC32;
} S288RecvData_t;
#pragma pack(pop)

_Static_assert(sizeof(S288ControlData_t) == 20U, "S288 TX packet must be 20 bytes");
_Static_assert(sizeof(S288RecvData_t) == 28U, "S288 RX struct must be 28 bytes (26B wire)");

typedef struct {
  uint16_t id;
  uint16_t mode;
  uint16_t timeout;
  float outputTor;
  float outputSpd;
  float outputPos;
  float Kp;
  float Kd;
  S288ControlData_t motor_send_data;
} S288Cmd_t;

typedef struct {
  uint16_t rxlen;
  uint8_t motor_id;
  uint8_t mode;
  uint16_t timeout;
  int8_t Temp;
  uint8_t sensor;
  float vol;
  uint32_t MError;
  uint16_t MWarn;
  float ExPos;
  float outputTor;
  float outputSpd;
  float outputPos;
  int correct;
  S288RecvData_t motor_recv_data;
} S288Data_t;

#define S288_PI 3.14159265358979323846f
#define S288_RATIO (70070.0f / 243.0f)

void S288Proto_Pack(S288Cmd_t *motor_s);
void S288Proto_Unpack(S288Data_t *motor_r);

#endif
