/**
 ******************************************************************************
 * @file     main.c
 * @author   正点原子团队(ALIENTEK)
 * @version  V2.0
 * @date     2026-05-30
 * @brief    串口PID风扇调速实验 (编码器测速 + PID闭环, 量纲统一RPM)
 * @license  Copyright (c) 2020-2032, 广州市星翼电子科技有限公司
 ******************************************************************************
 * @attention
 *
 * 实验平台:正点原子 M48Z-M3最小系统板STM32F103版
 * 硬件: ATK-MB022 OLED + ATK-MB023 小风扇 + ATK-MB013 EC11编码器
 *
 * 引脚:
 *   OLED:  PA2(SCL) PA3(SDA) — 软件I2C
 *   风扇:  PA8(TIM1_CH1) PB13(TIM1_CH1N) — 互补PWM
 *   编码器: PA6(TIM3_CH1) PA7(TIM3_CH2) — 正交解码 80脉冲/圈
 *   串口:  PA9(TX) PA10(RX) — 115200bps
 *
 * PID: 设定值=目标RPM, 反馈值=编码器实测RPM, 量纲统一
 *   Kp=0.05 / Ki=0.01 / Kd=0.02  (需根据实际电机标定微调)
 ******************************************************************************
 */

#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/usart/usart.h"
#include "./SYSTEM/delay/delay.h"
#include "./BSP/LED/led.h"
#include "./BSP/ATK_FAN/atk_fan.h"
#include "./BSP/ATK_OLED/atk_oled.h"
#include "./BSP/ATK_OLED/chinese_font.h"
#include "./BSP/ATK_ENCODER/atk_encoder.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>


/* ========================== 系统参数 ========================== */
#define ENCODER_PPR     80              /* 编码器脉冲/圈 (20线×4倍频) */
#define PID_DT          0.1f            /* PID采样周期 100ms */
#define PWM_MAX         49              /* PWM最大值 (TIM1 ARR=49) */
#define RPM_MAX         3000.0f         /* 电机最大转速 (RPM) — 需根据实际标定! */

/* PID 系数 (误差量纲=RPM, 输出量纲=PWM) */
static float g_kp = 0.05f;
static float g_ki = 0.01f;
static float g_kd = 0.02f;


/* ========================== 主函数 ========================== */
int main(void)
{
    uint16_t len;
    int val;
    float target_rpm = 0;                       /* 目标转速 (RPM) — PID设定值 */
    int32_t last_enc = 0, cur_enc, delta;
    float actual_rpm = 0;                       /* 实际转速 (RPM) — PID反馈值 */
    uint8_t dir = 0;
    char buf[16];

    /* PID 状态 */
    float error = 0, last_error = 0;
    float integral = 0;
    float pid_out;
    int32_t pwm_out = 0;
    uint32_t last_tick = 0;

    HAL_Init();
    sys_stm32_clock_init(RCC_PLL_MUL9);
    delay_init(72);
    usart_init(115200);
    led_init();
    atk_oled_init();
    atk_fan_init();
    atk_encoder_timx_init(0xFFFF, 0);

    /* OLED 欢迎界面 */
    {
        uint8_t i1[] = {CN_FENG, CN_SHAN};
        uint8_t i2[] = {CN_ZHUAN, CN_SU};
        uint8_t i3[] = {CN_TING};

        atk_oled_clear();
        atk_oled_show_chinese_str(0, 0, i1, 2);
        atk_oled_show_string(32, 0, "PID Ctrl", 16);
        atk_oled_show_chinese_str(0, 24, i2, 2);
        atk_oled_show_string(32, 24, ": --RPM", 16);
        atk_oled_show_chinese_str(72, 48, i3, 1);
        atk_oled_refresh_gram();
    }

    printf("\r\n===== 风扇 PID 调速 V2.0 (闭环RPM) =====\r\n");
    printf("RPM_MAX=%.0f  Kp=%.4f Ki=%.4f Kd=%.4f\r\n", RPM_MAX, g_kp, g_ki, g_kd);
    printf("调速: 0~50/SPD:XX/FWD/REV/STOP  PID调参: KP:X/KI:X/KD:X/PID\r\n\r\n");

    while (1)
    {
        /* ---- 串口命令处理 ---- */
        if (g_usart_rx_sta & 0x8000)
        {
            len = g_usart_rx_sta & 0x3FFF;
            g_usart_rx_buf[len] = '\0';

            printf("收到: %s\r\n", g_usart_rx_buf);

            /* 调速命令 */
            if (strncmp((char *)g_usart_rx_buf, "STOP", 4) == 0
             || strncmp((char *)g_usart_rx_buf, "stop", 4) == 0)
            {
                target_rpm = 0; pwm_out = 0; integral = 0;
                atk_fan_stop();
                printf(">> 已停止\r\n");
            }
            else if (strncmp((char *)g_usart_rx_buf, "FWD", 3) == 0
                  || strncmp((char *)g_usart_rx_buf, "fwd", 3) == 0)
            {
                dir = 0;
                if (target_rpm == 0) target_rpm = RPM_MAX * 0.2f;
                printf(">> 正转\r\n");
            }
            else if (strncmp((char *)g_usart_rx_buf, "REV", 3) == 0
                  || strncmp((char *)g_usart_rx_buf, "rev", 3) == 0)
            {
                dir = 1;
                if (target_rpm == 0) target_rpm = RPM_MAX * 0.2f;
                printf(">> 反转\r\n");
            }
            else if (strncmp((char *)g_usart_rx_buf, "SPD:", 4) == 0
                  || strncmp((char *)g_usart_rx_buf, "spd:", 4) == 0)
            {
                val = atoi((char *)g_usart_rx_buf + 4);
                if (val < 0) val = 0;
                if (val > 50) val = 50;
                target_rpm = (float)val * RPM_MAX / 50.0f;       /* 0~50 → 0~RPM_MAX */
                printf(">> 目标: %.0f RPM\r\n", target_rpm);
            }
            else if (g_usart_rx_buf[0] >= '0' && g_usart_rx_buf[0] <= '9')
            {
                val = atoi((char *)g_usart_rx_buf);
                if (val < 0) val = 0;
                if (val > 50) val = 50;
                target_rpm = (float)val * RPM_MAX / 50.0f;
                printf(">> 目标: %.0f RPM\r\n", target_rpm);
            }
            /* PID调参命令 */
            else if (strncmp((char *)g_usart_rx_buf, "KP:", 3) == 0
                  || strncmp((char *)g_usart_rx_buf, "kp:", 3) == 0)
            {
                float v = (float)atof((char *)g_usart_rx_buf + 3);
                if (v > 0) g_kp = v;
                printf(">> Kp=%.4f\r\n", g_kp);
            }
            else if (strncmp((char *)g_usart_rx_buf, "KI:", 3) == 0
                  || strncmp((char *)g_usart_rx_buf, "ki:", 3) == 0)
            {
                float v = (float)atof((char *)g_usart_rx_buf + 3);
                if (v > 0) { g_ki = v; integral = 0; }
                printf(">> Ki=%.4f\r\n", g_ki);
            }
            else if (strncmp((char *)g_usart_rx_buf, "KD:", 3) == 0
                  || strncmp((char *)g_usart_rx_buf, "kd:", 3) == 0)
            {
                float v = (float)atof((char *)g_usart_rx_buf + 3);
                if (v > 0) g_kd = v;
                printf(">> Kd=%.4f\r\n", g_kd);
            }
            else if (strncmp((char *)g_usart_rx_buf, "PID", 3) == 0
                  || strncmp((char *)g_usart_rx_buf, "pid", 3) == 0)
            {
                printf(">> Kp=%.4f Ki=%.4f Kd=%.4f\r\n", g_kp, g_ki, g_kd);
            }
            else
            {
                printf(">> 未知命令\r\n");
            }

            g_usart_rx_sta = 0;
            memset(g_usart_rx_buf, 0, USART_REC_LEN);
        }

        /* ---- PID 调速, 每100ms执行一次 ---- */
        if (delay_ms(10), (HAL_GetTick() - last_tick) >= 100)
        {
            last_tick = HAL_GetTick();

            /* 1. 测速: 读编码器增量 → 换算 RPM */
            cur_enc    = atk_encoder_get_count();      /* 32位总脉冲 */
            delta      = cur_enc - last_enc;           /* 100ms内的脉冲数 */
            last_enc   = cur_enc;
            actual_rpm = (float)delta * 60.0f / (ENCODER_PPR * PID_DT);
            if (actual_rpm < 0) actual_rpm = -actual_rpm;

            /* 2. PID: error(设定-实测) → P+I+D → PWM输出 */
            if (target_rpm > 0)
            {
                error     = target_rpm - actual_rpm;   /* 单位: RPM */
                integral += error * PID_DT;             /* 积分累加 */

                if (integral >  80.0f) integral =  80.0f;
                if (integral < -10.0f) integral = -10.0f;

                pid_out   = g_kp * error                /* P: 比例, 快速缩小误差 */
                          + g_ki * integral              /* I: 积分, 消除稳态残差 */
                          + g_kd * (error - last_error) / PID_DT;  /* D: 微分, 抑制突变 */

                last_error = error;

                pwm_out   = (int32_t)pid_out;           /* PID输出钳位到PWM范围 */
                if (pwm_out < 1)       pwm_out = 1;
                if (pwm_out > PWM_MAX) pwm_out = PWM_MAX;

                if (dir == 0)
                    atk_fan_pwm_set((float)pwm_out);    /* 正转 */
                else
                    atk_fan_pwm_set((float)(-pwm_out)); /* 反转 */
            }

            /* 3. 串口回显: T=目标(A) RPM, A=实际 RPM, P=PWM值, E=误差 */
            printf("[PID] T:%.0f A:%.0fRPM P:%d E:%+.0f\r\n",
                   target_rpm, actual_rpm, (int)pwm_out,
                   target_rpm > 0 ? error : 0.0f);

            /* 4. OLED 刷新 */
            {
                uint8_t x, y;

                /* 清上一帧残留 */
                for (x = 32; x <= 127; x++)
                    for (y = 24; y <= 39; y++)
                        atk_oled_draw_point(x, y, 0);
                for (x = 0; x <= 127; x++)
                    for (y = 48; y <= 63; y++)
                        atk_oled_draw_point(x, y, 0);

                /* 行2: 转速 XXXX RPM */
                {
                    uint8_t i[] = {CN_ZHUAN, CN_SU};
                    atk_oled_show_chinese_str(0, 24, i, 2);
                    atk_oled_show_num(32, 24, (uint32_t)target_rpm, 4, 16);
                    atk_oled_show_string(64, 24, "RPM", 16);
                }

                /* 行3: 实际RPM + PWM值 + 方向 */
                atk_oled_show_num(0, 48, (uint32_t)actual_rpm, 4, 12);
                atk_oled_show_string(24, 48, "R ", 12);
                sprintf(buf, "P%d", (int)pwm_out);
                atk_oled_show_string(36, 48, buf, 12);

                if (target_rpm == 0)
                {
                    uint8_t i[] = {CN_TING};
                    atk_oled_show_chinese_str(72, 48, i, 1);
                }
                else if (dir == 0)
                {
                    uint8_t i[] = {CN_ZHENG, CN_ZHUAN};
                    atk_oled_show_chinese_str(72, 48, i, 2);
                }
                else
                {
                    uint8_t i[] = {CN_FAN, CN_ZHUAN};
                    atk_oled_show_chinese_str(72, 48, i, 2);
                }

                atk_oled_refresh_gram();
            }
        }
    }
}
