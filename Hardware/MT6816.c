#include "stm32f10x.h"
#include "MT6816.h"

void MT6816_Init(void)
{
    RCC_APB2PeriphClockCmd(MT6816_GPIO_RCC | MT6816_CS_GPIO_RCC, ENABLE);                   // 使能编码器GPIO时钟
    RCC_APB2PeriphClockCmd(MT6816_SPI_RCC | MT6816_AF_RCC, ENABLE);

    GPIO_PinRemapConfig(MT6816_SWJ_REMAP, ENABLE); 
    GPIO_PinRemapConfig(MT6816_SPI_REMAP, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = MT6816_SCK_PIN | MT6816_MOSI_PIN;                            // A/B两相引脚
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;                                            // 复用功能模式，引脚交由定时器接管
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;                                        // 无上下拉（开集输出编码器需改为上拉）
    GPIO_Init(MT6816_GPIO_PORT, &GPIO_InitStructure);                                       // 按上述配置初始化GPIO

    GPIO_InitStructure.GPIO_Pin = MT6816_MISO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(MT6816_GPIO_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = MT6816_CS_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(MT6816_CS_GPIO_PORT, &GPIO_InitStructure);
}
