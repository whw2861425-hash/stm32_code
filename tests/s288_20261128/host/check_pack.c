/* Host check: dump control packets from the vendor C code for several parameter sets. */
#include <stdio.h>
#include <string.h>
#include "s288_protocol.h"

int main(void)
{
    static const float cases[][8] = {
        /* id mode timeout tor spd pos kp kd */
        {0, 0, 1, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
        {0, 1, 1, 0.0f, 0.0f, 0.5f, 1.0f, 0.1f},
        {3, 1, 0, 0.12f, -0.8f, -1.25f, 2.5f, 0.25f},
        {14, 1, 1, -0.3f, 2.0f, 12.0f, 20.0f, 2.0f},
        {15, 0, 0, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        MotorCmd_t c;
        memset(&c, 0, sizeof c);
        c.id = (unsigned short)cases[i][0];
        c.mode = (unsigned short)cases[i][1];
        c.timeout = (unsigned short)cases[i][2];
        c.outputTor = cases[i][3];
        c.outputSpd = cases[i][4];
        c.outputPos = cases[i][5];
        c.Kp = cases[i][6];
        c.Kd = cases[i][7];
        modify_data(&c);
        const unsigned char *p = (const unsigned char *)&c.motor_send_data;
        for (int k = 0; k < 20; k++) printf("%02x", p[k]);
        printf("\n");
    }
    /* feedback decode of a synthetic frame is covered by host/s288_test.py selftest */
    return 0;
}
