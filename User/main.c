#include "stm32f10x.h"
#include "Delay.h"
#include "OLED.h"

// XDrive H1.1，先拉低两相方向和限流参考引脚，再切换为推挽输出。
static void Motor_Safe_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Pin = GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_5;
    GPIO_ResetBits(GPIOA, gpio.GPIO_Pin);
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
    GPIO_ResetBits(GPIOB, gpio.GPIO_Pin);
    GPIO_Init(GPIOB, &gpio);
}

int main(void)
{
    Motor_Safe_Init();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);
    System_Tick_Init();
    __enable_irq();

    OLED_Init();
    OLED_ShowString(1, 1, "Motor OFF");
    OLED_ShowString(2, 1, "Time 0000000 s");

    uint32_t last_second = 0;
    while (1)
    {
        // 显示刷新留在主循环，避免在 50 us 中断中阻塞。
        uint32_t second = GetTick() / 1000U;
        if (second != last_second)
        {
            last_second = second;
            OLED_ShowNum(2, 6, second, 7);
        }
        __WFI();
    }
}
