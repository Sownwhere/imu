#include <stdio.h>
#include <termios.h>
#include <stdlib.h>
#include <unistd.h>
#include <math.h>
#include "Communication/Inc/app.h"
#include "Communication/Inc/decode_usart.h"


int main(int argc, char *argv[])
{
    int ret;
    Imu_t imu;
    const char *device = argc > 1 ? argv[1] : "/dev/ttyUSB0";
    ret = demo_app_init(device);
    if(ret)
    {
        exit(EXIT_FAILURE);
    }
    printf("skin_demo run: %s\n", device);

    unsigned int lastFrameCount = 0;
    while(1)
    {
        imu_get(&imu);
        if(imu.frame_count == lastFrameCount)
        {
            continue;
        }
        lastFrameCount = imu.frame_count;
        float accMs2[3] = {
            imu.acc_g[0] * 9.80665f,
            imu.acc_g[1] * 9.80665f,
            imu.acc_g[2] * 9.80665f,
        };
        float accNorm = sqrtf(accMs2[0] * accMs2[0] + accMs2[1] * accMs2[1] + accMs2[2] * accMs2[2]);
        printf("frame:%u\tacc[g]:(%.4f, %.4f, %.4f)\tacc[m/s2]:(%.3f, %.3f, %.3f)|%.3f\tgyro[dps]:(%.2f, %.2f, %.2f)\tmag[G]:(%.4f, %.4f, %.4f)\terr:mpu=%u,mmc=%u\r\n",
               imu.frame_count,
               imu.acc_g[0], imu.acc_g[1], imu.acc_g[2],
               accMs2[0], accMs2[1], accMs2[2], accNorm,
               imu.gyro_dps[0], imu.gyro_dps[1], imu.gyro_dps[2],
               imu.mag_g[0], imu.mag_g[1], imu.mag_g[2],
               imu.mpu_error, imu.mmc_error);
    }
    
    /* 退出 */
    demo_app_exit();
    exit(EXIT_SUCCESS);
}
