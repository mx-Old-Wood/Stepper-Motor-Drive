#include "EncoderMotion.h"
#include "stm32f10x.h"
#include "MT6816.h"
#include "Delay.h"
#include "OLED.h"

MT6816_DATA Encoder;
ENCODER_MOTION motion = {0};
float speed_fast;
float speed_slow;

int main(void)
{
    MT6816_Init();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);
    System_Tick_Init();
    __enable_irq();

    OLED_Init();

    uint32_t last_sample = GetTick() - 1;
    uint32_t last_display = GetTick() - 100;
    uint32_t last_fast = 0;
    uint32_t last_slow = 0;

    OLED_ShowString(6, 0, "Angle:", OLED_6X8);
    OLED_ShowString(6, 8, "Raw:", OLED_6X8);
    OLED_ShowString(68, 8, "Err:", OLED_6X8);
    OLED_ShowString(6, 16, "Pos:", OLED_6X8);
    OLED_ShowString(6, 24, "V5:", OLED_6X8);
    OLED_ShowString(68, 24, "V10:", OLED_6X8);
    OLED_Update();

    while (1)
    {
        uint32_t now = GetTick();
        if (now != last_sample)
        {
            last_sample = now;
            if (MT6816_ReadAngle(&Encoder))
            {
                float degrees = Encoder.angle * (360.0f / 16384.0f);
                Motion_UpdatePosition(&motion, Encoder.angle);
                if ((uint32_t)(now - last_fast) >= 5)
                {
                    last_fast = now;
                    Motion_GetRPM(&motion, 5, &speed_fast);
                    OLED_ShowFloatNum(24, 24, speed_fast, 3, 1, OLED_6X8);
                }
                if ((uint32_t)(now - last_slow) >= 10)
                {
                    last_slow = now;
                    Motion_GetRPM(&motion, 10, &speed_slow);
                    OLED_ShowFloatNum(92, 24, speed_slow, 3, 1, OLED_6X8);
                }
                if ((uint32_t)(now - last_display) >= 100)
                {
                    last_display = now;
                    OLED_ShowFloatNum(42, 0, degrees, 3, 2, OLED_6X8);
                    OLED_ShowNum(30, 8, Encoder.angle, 5, OLED_6X8);
                    OLED_ShowString(104, 0, " OK", OLED_6X8);
                    OLED_ShowNum(86, 8, Encoder.error_count, 5, OLED_6X8);
                    OLED_ShowSignedNum(36, 16, motion.position, 6, OLED_6X8);
                }
            }
            else
            {
                OLED_ShowString(42, 0, "--.-", OLED_6X8);
                OLED_ShowString(30, 24, "--.-", OLED_6X8);
                OLED_ShowString(92, 24, "---.--", OLED_6X8);
                OLED_ShowString(104, 0, Encoder.no_mag ? "MAG" : "ERR", OLED_6X8);
                OLED_ShowString(30, 8, "-----", OLED_6X8);
            }
            OLED_Update();
        }
        __WFI();
    }
}
