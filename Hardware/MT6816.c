#include "stm32f10x.h"
#include "MT6816.h"

static uint8_t MT6816_CheckParity(uint16_t Data)
{
    Data ^= Data >> 8;
    Data ^= Data >> 4;
    Data ^= Data >> 2;
    Data ^= Data >> 1;

    return (uint8_t)((Data & 0x01U) == 0U);
}

static uint8_t MT6816_SPI_TransmitReceive(uint16_t TxData, uint16_t *RxData)
{
    uint32_t timeout = MT6816_SPI_TIMEOUT;
    uint16_t data;

    if (RxData == 0 || SPI_I2S_GetFlagStatus(MT6816_SPI, SPI_I2S_FLAG_BSY) == SET)
        return 0;
    if  (SPI_I2S_GetFlagStatus(MT6816_SPI, SPI_I2S_FLAG_RXNE) == SET || SPI_I2S_GetFlagStatus(MT6816_SPI, SPI_I2S_FLAG_OVR) == SET)
    {
        (void)SPI_I2S_ReceiveData(MT6816_SPI);
        (void)MT6816_SPI -> SR;
    }

    while (SPI_I2S_GetFlagStatus(MT6816_SPI, SPI_I2S_FLAG_TXE) == RESET)
    {
        if (--timeout == 0)
            return 0;
    }

    GPIO_ResetBits(MT6816_CS_GPIO_PORT, MT6816_CS_PIN);
    SPI_I2S_SendData(MT6816_SPI, TxData);
    while (SPI_I2S_GetFlagStatus(MT6816_SPI, SPI_I2S_FLAG_RXNE) == RESET)
    {
        if (--timeout == 0)
        {
            GPIO_SetBits(MT6816_CS_GPIO_PORT, MT6816_CS_PIN);
            return 0U;
        }
    }

    data = SPI_I2S_ReceiveData(MT6816_SPI);
    while (SPI_I2S_GetFlagStatus(MT6816_SPI, SPI_I2S_FLAG_BSY) == SET)
    {
        if (--timeout == 0)
        {
            GPIO_SetBits(MT6816_CS_GPIO_PORT, MT6816_CS_PIN);
            return 0U;
        }
    }

    GPIO_SetBits(MT6816_CS_GPIO_PORT, MT6816_CS_PIN);
    *RxData = data;
    
    return 1;
}

/**
  *  @brief		MT6816初始化(SPI1)
  *  @param		无
  *  @retval	无
  *  @memo		SPI1重映射到PB3/PB4/PB5，CS使用PA15；SPI模式3、16位、9MHz
  **/

void MT6816_Init(void)
{
    RCC_APB2PeriphClockCmd(MT6816_GPIO_RCC | MT6816_CS_GPIO_RCC, ENABLE);         // 使能SPI引脚与片选引脚GPIO时钟
    RCC_APB2PeriphClockCmd(MT6816_SPI_RCC | MT6816_AF_RCC, ENABLE);               // 使能SPI1时钟与AFIO复用时钟

    GPIO_PinRemapConfig(MT6816_SWJ_REMAP, ENABLE);                                 // 关闭JTAG释放PB3/PB4/PA15，保留SWD调试
    GPIO_PinRemapConfig(MT6816_SPI_REMAP, ENABLE);                                 // SPI1重映射到
    GPIO_SetBits(MT6816_CS_GPIO_PORT, MT6816_CS_PIN);                              // 片选先拉高，避免切为输出时短暂拉低误选中

    GPIO_InitTypeDef GPIO_InitStructure;                                           // 定义GPIO结构体
    GPIO_InitStructure.GPIO_Pin = MT6816_SCK_PIN | MT6816_MOSI_PIN;                // SCK(PB3)与MOSI(PB5)
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;                                // 复用推挽，交由SPI1硬件控制
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;                              // 高速输出
    GPIO_Init(MT6816_GPIO_PORT, &GPIO_InitStructure);                              // 初始化SCK与MOSI

    GPIO_InitStructure.GPIO_Pin = MT6816_MISO_PIN;                                 // MISO(PB4)
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;                          // 浮空输入，由MT6816驱动
    GPIO_Init(MT6816_GPIO_PORT, &GPIO_InitStructure);                              // 初始化MISO

    GPIO_InitStructure.GPIO_Pin = MT6816_CS_PIN;                                   // 片选CS(PA15)
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;                               // 推挽输出，软件控制片选
    GPIO_Init(MT6816_CS_GPIO_PORT, &GPIO_InitStructure);                           // 初始化CS

    SPI_InitTypeDef SPI_InitStructure;                                             // 定义SPI结构体
    SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_8;             // 8分频，72MHz/8=9MHz
    SPI_InitStructure.SPI_CPHA = SPI_CPHA_2Edge;                                   // 第二个边沿采样
    SPI_InitStructure.SPI_CPOL = SPI_CPOL_High;                                    // 时钟空闲为高，即SPI模式3
    SPI_InitStructure.SPI_CRCPolynomial = 7;                                       // CRC多项式，未使用CRC时任意非零值
    SPI_InitStructure.SPI_DataSize = SPI_DataSize_16b;                             // 16位数据帧，命令在高字节、响应在低字节
    SPI_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex;             // 双线全双工，需要读取MISO
    SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;                             // 高位先行
    SPI_InitStructure.SPI_Mode = SPI_Mode_Master;                                  // 主机模式
    SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;                                      // 软件NSS，片选由GPIO控制
    SPI_Init(MT6816_SPI, &SPI_InitStructure);                                      // 初始化SPI1
    SPI_Cmd(MT6816_SPI, ENABLE);                                                   // 使能SPI1
}

uint8_t MT6816_ReadAngle(MT6816_DATA *Encoder)
{
    uint16_t RxData_H;
    uint16_t RxData_L;

    if (Encoder == 0)
        return 0;
    
    Encoder->parity_ok = 0U;
    Encoder->no_mag = 0U;
    if (!MT6816_SPI_TransmitReceive(0x8300U, &RxData_H) || !MT6816_SPI_TransmitReceive(0x8400U, &RxData_L))
    {
        Encoder -> error_count++;
        return 0;
    }

    Encoder -> raw_data = ((RxData_H & 0x00FF) << 8) | (RxData_L & 0x00FF);
    Encoder->parity_ok = MT6816_CheckParity(Encoder->raw_data);
    if (!Encoder -> parity_ok)
    {
        Encoder -> error_count++;
        return 0;
    }

    Encoder -> no_mag = (Encoder -> raw_data >> 1) & 0x01;
    if (Encoder -> no_mag)
    {
        Encoder -> error_count++;
        return 0;
    }

    Encoder -> angle = Encoder -> raw_data >> 2;
    return 1;   
}
