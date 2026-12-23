#include "stm32f10x.h"
#include "Delay.h"

static volatile uint32_t System_Tick_ms = 0;

void System_Tick_Init(void)
{
    SystemCoreClockUpdate();
    // 72 MHz / 20 kHz = 3600，SysTick 重装值为 3599。
    if (SystemCoreClock != 72000000U ||
        SysTick_Config(SystemCoreClock / SYSTEM_TICK_HZ) != 0U)
    {
        // 主时钟异常时保持电桥关闭，不进入后续初始化。
        for (;;) {}
    }
    NVIC_SetPriority(SysTick_IRQn, 2U);
}

// 每次 SysTick 中断调用一次，每 20 拍累加 1 ms。
void System_Tick_Update(void)
{
    static uint16_t count = 0;
    if (++count >= SYSTEM_TICK_HZ / 1000U)
    {
        count = 0;
        ++System_Tick_ms;
    }
}

uint32_t GetTick(void)
{
    return System_Tick_ms;
}

// 仅在 SysTick 启动且允许中断后，供主循环或外设初始化使用。
void Delay_ms(uint32_t ms)
{
    uint32_t start = GetTick();

    while((uint32_t)(GetTick() - start) < ms)
    {
    }
}
