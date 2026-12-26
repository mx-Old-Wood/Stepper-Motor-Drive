#ifndef __MT6816_H__
#define __MT6816_H__

#include <stdint.h>

#define MT6816_SPI          SPI1                        // 磁阻编码器使用的SPI
#define MT6816_SPI_RCC      RCC_APB2Periph_SPI1         // 磁阻编码器SPI时钟
#define MT6816_AF_RCC       RCC_APB2Periph_AFIO         // 磁阻编码器复用时钟
#define MT6816_GPIO_RCC     RCC_APB2Periph_GPIOB        // 磁阻编码器SPI引脚GPIO时钟
#define MT6816_CS_GPIO_RCC  RCC_APB2Periph_GPIOA        // 磁阻编码器片选引脚GPIO时钟
#define MT6816_GPIO_PORT    GPIOB                       // 磁阻编码器SPI引脚端口
#define MT6816_CS_GPIO_PORT GPIOA                       // 磁阻编码器片选引脚端口
#define MT6816_SCK_PIN      GPIO_Pin_3                  // SPI1时钟引脚
#define MT6816_MISO_PIN     GPIO_Pin_4                  // SPI1主入从出引脚
#define MT6816_MOSI_PIN     GPIO_Pin_5                  // SPI1主出从入引脚
#define MT6816_CS_PIN       GPIO_Pin_15                 // 磁阻编码器片选引脚
#define MT6816_SPI_REMAP    GPIO_Remap_SPI1             // SPI1重映射到PB3/PB4/PB5
#define MT6816_SWJ_REMAP    GPIO_Remap_SWJ_JTAGDisable  // 关闭JTAG释放PB3/PB4/PA15，保留SWD

#define MT6816_SPI_TIMEOUT  128                         // 轮询次数上限

typedef struct
{
    uint16_t raw_data;                          // SPI原始数据
    uint16_t angle;                             // 14位机械角度
    uint8_t parity_ok;                          // 奇偶校验
    uint8_t no_mag;                             // 磁场异常
    uint32_t error_count;                       // 错误统计
} MT6816_DATA;

void MT6816_Init(void);
uint8_t MT6816_ReadAngle(MT6816_DATA *Encoder);

#endif
