/********************************************************************
🔥 ABSOLUTE FINAL PRODUCTION CODE (single file)
Arty Z7 + RPLIDAR C1
Baremetal / Vitis

UART0 -> PC      460800
UART1 -> LiDAR   460800

OUTPUT TO PC:
x y

Stable standard-scan decoder with auto resync.
If descriptor unknown, still tries standard nodes.

********************************************************************/

#include <stdio.h>
#include <stdint.h>
#include <math.h>

#include "xparameters.h"
#include "xuartps.h"
#include "xil_printf.h"
#include "sleep.h"

#define UART_PC_ID      XPAR_XUARTPS_0_DEVICE_ID
#define UART_LIDAR_ID   XPAR_XUARTPS_1_DEVICE_ID

#define BAUD_PC         460800
#define BAUD_LIDAR      460800

#define CMD_SYNC        0xA5
#define CMD_SCAN        0x20
#define CMD_RESET       0x40
#define CMD_GET_INFO    0x50
#define CMD_PWM         0xF0

#ifndef M_PI
#define M_PI 3.1415926535f
#endif

XUartPs Pc;
XUartPs Lidar;

/* ============================================================ */
static void delay_ms(int ms)
{
    usleep(ms * 1000);
}

/* ============================================================ */
static void uart_init_all(void)
{
    XUartPs_Config *cfg;

    cfg = XUartPs_LookupConfig(UART_PC_ID);
    XUartPs_CfgInitialize(&Pc, cfg, cfg->BaseAddress);
    XUartPs_SetBaudRate(&Pc, BAUD_PC);

    cfg = XUartPs_LookupConfig(UART_LIDAR_ID);
    XUartPs_CfgInitialize(&Lidar, cfg, cfg->BaseAddress);
    XUartPs_SetBaudRate(&Lidar, BAUD_LIDAR);
}

/* ============================================================ */
static int rb(uint8_t *b)
{
    while (1)
    {
        if (XUartPs_Recv(&Lidar, b, 1) == 1)
            return 1;
    }
}

/* ============================================================ */
static void flush_rx(void)
{
    uint8_t t[64];

    while (XUartPs_Recv(&Lidar, t, sizeof(t)) > 0) {}
}

/* ============================================================ */
static void send2(uint8_t a, uint8_t b)
{
    uint8_t d[2] = {a,b};
    XUartPs_Send(&Lidar, d, 2);
}

/* ============================================================ */
static void motor_pwm(uint16_t pwm)
{
    uint8_t p[6];

    p[0]=0xA5;
    p[1]=0xF0;
    p[2]=0x02;
    p[3]=pwm & 0xFF;
    p[4]=(pwm>>8) & 0xFF;
    p[5]=p[0]^p[1]^p[2]^p[3]^p[4];

    XUartPs_Send(&Lidar, p, 6);
}

/* ============================================================ */
static void wait_descriptor(void)
{
    uint8_t a,b,h[5];

    while (1)
    {
        rb(&a);

        if (a == 0xA5)
        {
            rb(&b);

            if (b == 0x5A)
            {
                for (int i=0;i<5;i++) rb(&h[i]);
                xil_printf("DESC %02X\r\n", h[4]);
                return;
            }
        }
    }
}

/* ============================================================ */
/* find valid 5-byte standard node */
static int read_valid_node(uint8_t n[5])
{
    uint8_t b0,b1;

    while (1)
    {
        rb(&b0);
        rb(&b1);

        uint8_t s   =  b0 & 1;
        uint8_t ns  = (b0 >> 1) & 1;
        uint8_t chk =  b1 & 1;

        if (chk == 1 && s != ns)
        {
            n[0]=b0;
            n[1]=b1;

            rb(&n[2]);
            rb(&n[3]);
            rb(&n[4]);

            return 1;
        }

        /* descriptor skip if appears in stream */
        if (b0==0xA5 && b1==0x5A)
        {
            uint8_t skip[5];
            for(int i=0;i<5;i++) rb(&skip[i]);
        }
    }
}

/* ============================================================ */
static void output_xy(float ang_deg, float dist_mm)
{
    static int decim = 0;

    /* bandwidth control */
    decim++;
    if (decim < 2) return;
    decim = 0;

    if (dist_mm < 80.0f || dist_mm > 6000.0f)
        return;

    float r = ang_deg * M_PI / 180.0f;

    int x = (int)(dist_mm * cosf(r));
    int y = (int)(dist_mm * sinf(r));

    xil_printf("%d %d\r\n", x, y);
}

/* ============================================================ */
static void run_standard_decoder(void)
{
    uint8_t n[5];

    while (1)
    {
        if (!read_valid_node(n))
            continue;

        uint8_t quality = n[0] >> 2;

        uint16_t angle_q6 =
            ((uint16_t)(n[1] >> 1)) |
            ((uint16_t)n[2] << 7);

        uint16_t dist_q2 =
            ((uint16_t)n[3]) |
            ((uint16_t)n[4] << 8);

        float ang  = angle_q6 / 64.0f;
        float dist = dist_q2 / 4.0f;

        if (quality < 5) continue;
        if (ang < 0.0f || ang > 360.0f) continue;

        output_xy(ang, dist);
    }
}

/* ============================================================ */
int main(void)
{
    uart_init_all();

    xil_printf("\r\nABSOLUTE FINAL START\r\n");

    delay_ms(1000);

    flush_rx();

    /* reset lidar */
    send2(CMD_SYNC, CMD_RESET);
    xil_printf("RESET\r\n");
    delay_ms(3000);

    flush_rx();

    /* motor on */
    motor_pwm(600);
    xil_printf("MOTOR ON\r\n");
    delay_ms(1200);

    flush_rx();

    /* optional info command */
    send2(CMD_SYNC, CMD_GET_INFO);
    delay_ms(150);
    flush_rx();

    /* start scan */
    send2(CMD_SYNC, CMD_SCAN);
    xil_printf("SCAN CMD\r\n");

    delay_ms(300);

    xil_printf("DIRECT DECODER RUN\r\n");
    run_standard_decoder();

    return 0;
}
